"""Runs the task board firmware in QEMU and talks to it like the outside world does."""
import json
import os
import shutil
import socket
import subprocess
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, HTTPServer

ASSETS = os.environ.get("DRJ_ASSETS", "/opt/drj")
HTTP = "http://127.0.0.1:8080"


class Emulator:
    """QEMU with the emulated board; network ports are forwarded to 127.0.0.1."""

    def __init__(self, out_dir):
        self.log_path = os.path.join(out_dir, "firmware_serial.log")
        flash = os.path.join(out_dir, "flash.bin")
        efuse = os.path.join(out_dir, "efuse.bin")
        shutil.copy(os.path.join(ASSETS, "flash.bin"), flash)
        shutil.copy(os.path.join(ASSETS, "efuse.bin"), efuse)
        forward = ("user,model=open_eth,hostfwd=tcp:127.0.0.1:8080-:80,"
                   "hostfwd=udp:127.0.0.1:9000-:9000")
        self.log = open(self.log_path, "wb")
        self.process = subprocess.Popen(
            ["qemu-system-xtensa", "-M", "esp32", "-m", "4M", "-nographic",
             "-drive", f"file={flash},if=mtd,format=raw",
             "-drive", f"file={efuse},if=none,format=raw,id=efuse",
             "-global", "driver=nvram.esp32.efuse,property=drive,value=efuse",
             "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true",
             "-nic", forward, "-serial", "mon:stdio"],
            stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.settimeout(1.0)

    def set(self, name, value=0):
        """Changes an input of the virtual board; returns (value, board time in s)."""
        for _ in range(10):
            self.udp.sendto(f"{name} {value}".encode(), ("127.0.0.1", 9000))
            try:
                while True:
                    fields = self.udp.recv(100).decode().split()
                    if fields[0] == name:
                        return int(fields[1]), int(fields[2]) / 1e6
            except socket.timeout:
                continue
        raise RuntimeError("the emulated board does not answer")

    def stop(self):
        self.process.terminate()
        self.process.wait(timeout=20)
        self.log.close()


def get(path):
    with urllib.request.urlopen(HTTP + path, timeout=10) as reply:
        return reply.read().decode()


def post(path, data):
    request = urllib.request.Request(HTTP + path, json.dumps(data).encode(),
                                     {"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=10) as reply:
        return reply.read().decode()


def wait_for_api(limit=180):
    end = time.time() + limit
    while time.time() < end:
        try:
            return json.loads(get("/taskboard_status"))
        except (OSError, ValueError):
            time.sleep(1)
    raise RuntimeError("the REST API of the board did not start")


class LocalCloud:
    """Local replacement of the telemetry server (nothing leaves the container).

    A DNS answer sends every host name to the machine that runs QEMU, where an
    HTTP server keeps the telemetry messages.
    """

    def __init__(self):
        self.messages = []
        messages = self.messages

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def do_POST(self):
                body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
                messages.append((time.time(), body.decode(errors="replace")))
                self.send_response(200)
                self.send_header("Content-Length", "0")
                self.end_headers()

            def log_message(self, *args):
                pass

        self.http = HTTPServer(("127.0.0.1", 80), Handler)
        threading.Thread(target=self.http.serve_forever, daemon=True).start()
        self.dns = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dns.bind(("127.0.0.1", 53))
        threading.Thread(target=self.answer_dns, daemon=True).start()

    def answer_dns(self):
        while True:
            query, peer = self.dns.recvfrom(512)
            end = query.index(b"\0", 12) + 5
            answer = b"\xc0\x0c\0\x01\0\x01\0\0\0\x05\0\x04" + bytes([10, 0, 2, 2])
            header = query[:2] + b"\x81\x80\0\x01\0\x01\0\0\0\0"
            self.dns.sendto(header + query[12:end] + answer, peer)
