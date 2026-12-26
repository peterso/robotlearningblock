# Task board firmware (DR.J, TBv2023) without the hardware.
#
#   docker build -t robotlearningblock:demo .
#   docker run --rm --dns 127.0.0.1 --network none robotlearningblock:demo
#
# Options:
#   docker build --build-arg FIXES=1 -t robotlearningblock:fixes .   the emulated firmware with
#                                                                    docker/patches/random_slider.patch
#   docker build --target tbv2025 .                                  only checks that the TBv2025
#                                                                    builds with tbv2025_headers.patch
#
# What runs (about 4 minutes, CPU only, no network):
#   - the ESP-IDF firmware for the TBv2023 in Espressif's QEMU. The firmware sources are not
#     edited; docker/virtual_board stands in for the PbHub, the buttons and the Wi-Fi link;
#   - timed trials started from ROS 2 through a micro-ROS agent, compared with the REST API;
#   - the legacy Arduino sketches (current ones and the one shipped for Robothon 2023), compiled
#     for the PC against docker/legacy_host;
#   - the class of the random slider target, compiled for the PC against docker/firmware_host.
# --network none keeps the telemetry of the firmware inside the container; --dns 127.0.0.1 lets a
# small local server receive it. Keep the logs with: -e DRJ_OUT=/out -v <directory>:/out

FROM ubuntu:22.04 AS idf
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git wget curl ca-certificates flex bison gperf python3 python3-pip python3-venv \
      cmake ninja-build make g++ libffi-dev libssl-dev libusb-1.0-0 \
      libgcrypt20 libglib2.0-0 libpixman-1-0 libsdl2-2.0-0 libslirp0 \
    && rm -rf /var/lib/apt/lists/*
ENV IDF_PATH=/opt/esp/idf IDF_TOOLS_PATH=/opt/esp
ARG IDF_COMMIT=ccbc98f74afdd4295ced33dc69b0a233a37fe1f4
RUN mkdir -p $IDF_PATH && cd $IDF_PATH && git init -q \
    && git remote add origin https://github.com/espressif/esp-idf.git \
    && for i in 1 2 3 4 5; do git fetch -q --depth 1 origin $IDF_COMMIT && break; sleep 10; done \
    && git checkout -q FETCH_HEAD
RUN cd $IDF_PATH && for i in 1 2 3 4 5; do git submodule update --init --recursive --depth 1 --jobs 2 && break; sleep 10; done \
    && git submodule status --recursive | (! grep '^-')
RUN cd $IDF_PATH && ./install.sh esp32
RUN python3 $IDF_PATH/tools/idf_tools.py install qemu-xtensa && rm -rf /opt/esp/dist
RUN . $IDF_PATH/export.sh >/dev/null && pip install --no-cache-dir catkin_pkg lark-parser colcon-common-extensions empy==3.3.4

FROM idf AS firmware
# At most two build jobs (the ESP-IDF calls ninja without -j; colcon runs one package per CPU)
RUN printf '#!/bin/sh\nexec /usr/bin/ninja -j2 "$@"\n' > /usr/local/bin/ninja && chmod +x /usr/local/bin/ninja \
    && printf '{"build":{"parallel-workers":2,"event-handlers":["console_direct-"]}}\n' > /etc/colcon.json
ENV COLCON_DEFAULTS_FILE=/etc/colcon.json MAKEFLAGS=-j1 IDF_CCACHE_ENABLE=0
WORKDIR /src
COPY idf/taskboard/ /src/taskboard/
ARG MICROROS_COMMIT=df752687ea877151359f29f7d5d941ec082e7569
RUN cd taskboard/components && rm -rf micro_ros_espidf_component \
    && git clone -q https://github.com/micro-ROS/micro_ros_espidf_component \
    && git -C micro_ros_espidf_component checkout -q $MICROROS_COMMIT
COPY docker/config/make_sdkconfig.sh /usr/local/bin/
# 1. The authors' firmware for the TBv2023, no changes
RUN . $IDF_PATH/export.sh >/dev/null && cd taskboard \
    && make_sdkconfig.sh M5STACK_STICKC_PLUS2_TBV2023 plain /src/plain.cfg \
    && idf.py -B /src/build_plain -D SDKCONFIG=/src/plain.cfg build
# 2. The same sources plus the stand-in component, for the emulator
COPY docker/virtual_board/ /src/taskboard/components/virtual_board/
ARG FIXES=0
COPY docker/patches/random_slider.patch /src/
RUN if [ "$FIXES" = 1 ]; then cd /src && sed -i 's#idf/taskboard/#taskboard/#g' random_slider.patch && git apply random_slider.patch; fi
RUN . $IDF_PATH/export.sh >/dev/null && cd taskboard \
    && make_sdkconfig.sh M5STACK_STICKC_PLUS2_TBV2023 qemu /src/qemu.cfg \
    && idf.py -B /src/build_qemu -D SDKCONFIG=/src/qemu.cfg build \
    && cd /src/build_qemu && mkdir -p /out && sed -i 's/ detect/ 16MB/' flash_args \
    && python -m esptool --chip=esp32 merge_bin --output=/out/flash.bin --fill-flash-size=16MB @flash_args \
    && python -c "import sys; sys.path.insert(0, '$IDF_PATH/tools'); from idf_py_actions.qemu_ext import QEMU_TARGETS; open('/out/efuse.bin', 'wb').write(QEMU_TARGETS['esp32'].default_efuse)" \
    && cp /src/build_plain/taskboard.bin /out/taskboard_plain.bin && ls -l /out

# Optional (--target tbv2025): the firmware for the TBv2025 with the corrected macro in two headers
FROM firmware AS tbv2025
COPY docker/patches/tbv2025_headers.patch /src/
RUN . $IDF_PATH/export.sh >/dev/null && rm -rf taskboard/components/virtual_board \
    && sed -i 's#idf/taskboard/#taskboard/#g' tbv2025_headers.patch && git apply tbv2025_headers.patch \
    && cd taskboard && make_sdkconfig.sh M5STACK_CORE2_TBV2025 plain /src/tbv2025.cfg \
    && idf.py -B /src/build_tbv2025 -D SDKCONFIG=/src/tbv2025.cfg build

# 3. The legacy Arduino sketches and the random slider target on the PC
FROM ubuntu:22.04 AS legacy
RUN apt-get update && apt-get install -y --no-install-recommends g++ curl ca-certificates patch \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /legacy
ARG SHIPPED=https://raw.githubusercontent.com/peterso/robotlearningblock/4b2d598280c754e4006f77ed9de70d274c9e5dbb/arduino/iot-task-board-m5stickcplus
RUN curl -sSfL --retry 5 -o ArduinoJson.h https://github.com/bblanchon/ArduinoJson/releases/download/v6.21.5/ArduinoJson-v6.21.5.h \
    && echo "47eca7985cf619dfa1a60d5cc1a6b3b7213a233bd45119eb4af56dd4f12e1962  ArduinoJson.h" | sha256sum -c \
    && mkdir shipped && for f in iot-task-board-m5stickcplus.ino porthub.cpp porthub.h; do \
         curl -sSfL --retry 5 -o shipped/$f $SHIPPED/$f || exit 1; done
COPY arduino/iot-task-board-m5stickcplus/ arduino/iot-task-board-m5stickcplus/
COPY arduino/iot-task-board-m5stickcplus2/ arduino/iot-task-board-m5stickcplus2/
COPY idf/taskboard/main/ idf/taskboard/main/
COPY docker/legacy_host/ host/
COPY docker/firmware_host/ firmware_host/
COPY docker/patches/ patches/
RUN build() { g++ -std=c++17 -O2 -fpermissive -w $4 -DARDUINOJSON_ENABLE_ARDUINO_STRING=1 \
        -DARDUINOJSON_ENABLE_ARDUINO_STREAM=0 -DARDUINOJSON_ENABLE_ARDUINO_PRINT=0 -DARDUINOJSON_ENABLE_PROGMEM=0 \
        -Ihost/stubs -I. -I$1 "-DSKETCH=\"$1/$2.ino\"" host/trial.cpp $1/porthub.cpp -o /out/$3; } \
    && random_target() { g++ -std=c++17 -O2 -w -Ifirmware_host/stubs -Iidf/taskboard/main \
        firmware_host/random_target.cpp -o /out/$1; } \
    && P=iot-task-board-m5stickcplus && A=/legacy/arduino \
    && mkdir /out && build /legacy/shipped $P legacy_2023 -DSHIPPED_2023 \
    && build $A/$P $P legacy_main && build $A/${P}2 ${P}2 legacy_plus2 -DPLUS2 && random_target random_target \
    && for p in legacy_latches legacy_plus2_limit random_slider; do patch -p1 < patches/$p.patch || exit 1; done \
    && build $A/$P $P legacy_fixed && build $A/${P}2 ${P}2 legacy_plus2_fixed -DPLUS2 && random_target random_target_fixed

# 4. The ROS 2 packages of the repository (the firmware uses the Jazzy branch of micro-ROS)
FROM ros:jazzy-ros-base AS messages
COPY idf/taskboard/extra_ros_packages/ /ws/src/
RUN cd /ws && . /opt/ros/jazzy/setup.sh && MAKEFLAGS=-j2 colcon build --parallel-workers 2 --merge-install

FROM microros/micro-ros-agent:jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
      libgcrypt20 libglib2.0-0 libpixman-1-0 libsdl2-2.0-0 libslirp0 ros-jazzy-geometry-msgs \
    && rm -rf /var/lib/apt/lists/* && useradd -m demo
COPY --from=idf /opt/esp/tools/qemu-xtensa/ /opt/qemu-xtensa/
RUN ln -s "$(find /opt/qemu-xtensa -name qemu-system-xtensa -type f)" /usr/local/bin/qemu-system-xtensa \
    && qemu-system-xtensa --version
COPY --from=messages /ws/install/ /opt/drj_ws/
COPY --from=firmware /out/ /opt/drj/
COPY --from=legacy /out/ /opt/drj/
COPY docker/demo/ /opt/drj/demo/
ARG FIXES=0
ENV PYTHONUNBUFFERED=1 DRJ_FIXES=$FIXES
ENTRYPOINT []
USER demo
CMD ["bash", "-c", ". /opt/ros/jazzy/setup.bash && . /uros_ws/install/setup.bash && . /opt/drj_ws/setup.bash && exec python3 /opt/drj/demo/run_demo.py"]
