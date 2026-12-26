---
venue: ICRA
year: 2025
repo: peterso__robotlearningblock
url: https://github.com/peterso/robotlearningblock
commit: ea23980
paper: "Evaluating Human-Robot Skill Gaps in Electrical Circuit Inspection: A New Electronic Task Board for Benchmarking Manipulation"
languages: C++, Arduino, Python, HTML/JavaScript
ros: "ROS 2 Jazzy (micro-ROS on the board, action and status topics)"
upstream_docker: "no Dockerfile (the README uses the images espressif/idf and microros/micro-ros-agent)"
replication_files: Dockerfile, Dockerfile.dockerignore, docker/config/make_sdkconfig.sh, docker/virtual_board/ (stand-in for the hardware), docker/legacy_host/ (Arduino stand-in), docker/firmware_host/ (slider target on the PC), docker/demo/board.py, docker/demo/run_demo.py, docker/patches/ (four optional patches)
base_image: "microros/micro-ros-agent:jazzy (build stages: ubuntu:22.04 with ESP-IDF release/v5.3 at ccbc98f, ros:jazzy-ros-base)"
gpu_required: "no"
data: "none (no trial recordings of the paper found in public); synthetic trials"
demo: "the TBv2023 firmware in QEMU with emulated sensors, trials started from ROS 2; the legacy sketch compiled for the PC; board times against the true times"
run_command: docker build -t robotlearningblock:demo . && docker run --rm --dns 127.0.0.1 --network none robotlearningblock:demo
result: partial
result_detail: "no result of the paper reproduced (robot teams and 30 people on a physical board, no public recordings); only the measuring instrument tested, without hardware: the ESP-IDF firmware for the TBv2023 builds unmodified and, in QEMU with emulated sensors, timed 12 of 12 complete trials (20, 30, 57 s) with a total within 0.012 s; criterion written before NOT met: the legacy sketch on main reports 0 s for door and cable in every trial after the first (the version shipped for Robothon 2023 is right), and in 1 of 4 runs the random slider step was counted 2.9 s before the slider moved"
fixes: "none in the authors' files; stand-ins for the I/O hub, buttons and Wi-Fi in an extra component; board selected and flash mode DIO in a derived configuration; optional patch for the latches of the legacy sketch, tested as a separate variant"
image_size: 807 MB
build_minutes: 12
work_minutes: 80
date: "2026-12-25"
---

## Summary

The Digital Robot Judge (DR.J) is an electronic task board that times manipulation tasks. The paper compares 16 robot
teams of the Robothon 2023 with 30 people on the board TBv2023. **None of its results could be reproduced**: they need the
board, robots and people, and no recordings of the trials were found. The paper is closed access, so only its abstract and
the public scorecards and protocol were read.

What was tested is the measuring instrument: does the authors' firmware time a trial correctly? Two firmwares are in the
repository, and both were run **without hardware**, with emulated sensors:

- the current ESP-IDF firmware, built from unmodified sources, in Espressif's QEMU: totals within 0.012 s in 12 of 12 trials;
- the legacy Arduino sketch, compiled for the PC: the 2023 version is right, the one on `main` loses two subtask times
  in every trial after the first.

The criterion written before the first run is **not met** (details below), so the demo of the replication ended with `RESULT: FAIL`. The demo of this
branch prints the same checks, with the same limits (see "Test of this branch").

## Repository

- Commit ea23980 (2026-12-03) is the current `main` upstream, the only branch. No licence is declared.
- The submodule `micro_ros_espidf_component` is not in the clone; the Dockerfile fetches it at the recorded commit df75268.
- Issues read: 2, 40, 41 open; 11, 12, 43 closed. Issue 43 (the agent crashes with the example goal on Jazzy) did not
  occur here: the same three-step goal was accepted and succeeded in all four runs.
- Upstream has no Dockerfile. Its only CI run failed and the log has expired.

## Steps

1. Public material: the scorecards give a best time of 57 s (used as the length of one trial), a 600 s limit and six tasks.
   Public repositories of nine teams were searched for trial recordings; none found.
2. Built the TBv2023 firmware with the authors' sources: `taskboard.bin` 0x174800 bytes, 26 % of the partition free.
3. Built it again with `docker/virtual_board`, which replaces (linker `--wrap`) the I2C access to the PbHub, the Wi-Fi
   link and the random generator's read-out. The PbHub, buttons, slider and door are **emulated**.
4. Compiled the legacy sketch for the PC with stand-in Arduino headers and a virtual clock.
5. Ran trials T1 to T6 and compared the board's times with the times at which the inputs were changed.

Problems of my own set-up, solved before the runs that count: a wrong symbol name in a wrapper (the firmware
stopped at boot), wrong data from the emulated flash in QIO mode (DIO is used), ROS domain (below), and a client that asked
for the result only after the trial (see Notes, item 5). Three demo runs had these
problems: one was stopped, two ended with A1-A4 all failed (5 of 10 checks passed).

No GPU and no network in the runs, two build jobs.

## Result

Criterion (written before the first run, not changed): all of A1-A4 and B1-B3; limit 0.25 s for times.

| Check | Run 2 | Run 3 | Run 4 | Run 5 |
|---|---|---|---|---|
| A1 step times, ESP-IDF firmware (largest difference) | PASS 0.099 s | **FAIL 2.894 s** | PASS 0.097 s | PASS 0.098 s |
| A2 total time, trials of 57, 20, 30 s (largest difference) | PASS 0.012 s | PASS 0.007 s | PASS 0.007 s | PASS 0.008 s |
| A3 red button too early does not end the trial | PASS | PASS | PASS | PASS |
| A4 REST leaderboard equals the ROS 2 result | PASS | PASS | PASS | PASS |
| B1 legacy sketch of 2023, all times | PASS | PASS | PASS | PASS |
| B1 legacy sketch on `main`, all times | **FAIL** | **FAIL** | **FAIL** | **FAIL** |
| B2 stop at 600 s, B3 wrong start refused (both sketches) | PASS | PASS | PASS | PASS |

Runs 2 to 5 are all the runs after the set-up was complete (run 2 with the scripts mounted, 3 to 5 from the image; run 5
prints one more line). Part B is deterministic, so its four runs are identical.

| Paper / public scorecard | Paper | Ours |
|---|---|---|
| Times of 16 robot teams (best 57 s) | measured on the physical board | not reproducible; 57 s only used as the length of an emulated trial (board: 57.002 to 57.009 s) |
| Best of 30 people against the best robot | in the abstract | not reproducible, no public data |
| Automatic timing of the six tasks | function of the board | works with emulated sensors, with the two faults below |

**Why A1 failed in run 3.** The second slider target is random between 0 and 1 (`TaskStepEqualToRandom.hpp` line 42) with a
tolerance of 0.05, and the slider is already at 0.5. The target was 0.483, so the firmware counted the step 0.01 s after the
previous one, 2.9 s before the slider moved. By the code this happens in about 1 of 10 trials; measured: 6 of 100.

**Why B1 fails on `main`.** `Count Reset` (`iot-task-board-m5stickcplus.ino` line 1029) does not reset `angleDoorLatch` and
`cableWrapLatch`. From the second trial after power-on, the door and cable times stay 0.000 s. Points and total are right.
The sketch shipped for Robothon 2023 (commit 4b2d598) does not have the fault, **so the 2023 times are not affected by it**
(it came with ce7199a of July 2024, see below).
With `docker/patches/legacy_latches.patch` all 27 times are right. The Plus2 sketch has the same fault (run later, see below).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/peterso__robotlearningblock.git
cd peterso__robotlearningblock
docker build -t robotlearningblock:demo .
docker run --rm --dns 127.0.0.1 --network none robotlearningblock:demo
```

The run takes about 4 minutes. To keep the logs, add `-e DRJ_OUT=/out -v <directory>:/out` (writable by any user).
This clones the setup of the replication, where `RESULT: FAIL` is expected: `B(main) B1` always fails, and A1 fails in some runs.

## Limitations / notes

- The ESP-IDF firmware also ends an unfinished ROS 2 trial at the limit: aborted after 600.01 s (one separate run).
- **Emulated, not measured**: sensor noise, contact bounce, the real PbHub, the display and Wi-Fi are not covered. QEMU did not
  find the PSRAM, and the firmware went on without it. The host was shared, so timings are indicative.
- The runs use ROS domain 0: the firmware asks for domain 0, and `XRCE_DOMAIN_ID_OVERRIDE` had no
  effect in this agent. Without network the domain cannot reach other machines.
- ESP-IDF was cloned at a pinned commit of `release/v5.3` instead of the README's image of that release (5.2 GB).
- Nothing was sent to the authors' servers. The firmware sends telemetry to a public Kaa server; here a local server received it.

Observations on the code, outside the criterion (3 and 4 are already reworked in the authors' branch `etb2025-enhancements`):

1. **Board selection.** The committed `sdkconfig` has `CONFIG_M5STACK_CORE2=y`, also the default of the menu, but
   `main_core0.cpp` lines 7-13 include no board driver for it, so this build fails (tested). The README does ask to
   select the board in `menuconfig`.
2. **TBv2025 does not compile**: `HardwareLowLevelController.hpp` line 20 and `ScreenController.hpp` line 13 still test
   `CONFIG_M5STACK_CORE2`. With `CONFIG_M5STACK_CORE2_TBV2025` accepted in both lines it builds. TBv2021 builds unchanged. None of
   these builds was run.
3. **Dashboard telemetry** always has `time` 0 and `waiting_precondition` true during a trial, because `KaaHandler.hpp`
   line 70 always passes the precondition (`JSONHandler.hpp` lines 240-242). In a trial started from ROS 2 it also describes
   the default task, not the running one.
4. **Leaderboard CSV**: the header has 5 names, the rows 6 values (the score has no name), and `timestamp` holds a duration.
5. **ROS 2 result**: the board delivers it only to a client that asked before the trial ended, as the authors' example
   clients do. After a client that never asked, the next two goals got no answer within 20 s (one goal handle,
   `MicroROSController.hpp` line 379).
6. The random slider target is not visible over ROS 2: the status message gives `true` instead of the value.
7. Question for the authors: with button B the trial waits until the blue button is pressed, and T1 is then done at
   0.000 s, whereas a start from ROS 2 includes the time for T1. Is this intended? It matters when both are compared.
8. `python/scripts/read-serial.py` writes the text `b'...` and a literal `\n`, so the CSV is a single line (tested on a
   pseudo-terminal with the port name replaced).

## Test of this branch

The branch was prepared after the replication. The checks and limits of the criterion are the same. New are the Plus2 sketch,
the slider target on the PC, three patches, `FIXES=1`, the target `tbv2025`, and the exit code: it covers only the
parts that work, and `STRICT=1` asks for the whole criterion.

| Run | Criterion | Largest error of a total | Exit code |
|---|---|---|---|
| Default image, plus 200 slider trials | 8 of 10 checks (B1 of the sketch on `main`; A1: target 0.457, step counted 5.602 s too early, other steps within 0.096 s) | 0.006 s | 0 |
| `FIXES=1` and `STRICT=1`, plus 200 slider trials | 9 of 10 checks (B1 of the sketch on `main`) | 0.006 s | 1, as expected |

**Latches.** The README resets the board between trials with button B, not with a restart, and this reset is the line in question.
Until July 2024 `cableWrapLatch` was reset. In ce7199a (Plus) and 6e3d58b (Plus2) it got a new meaning, `angleDoorLatch` was
added, and neither is in the reset. The README calls both sketches legacy; the ESP-IDF firmware does not have this
fault. The Plus2 sketch, compiled for the PC in the same way, gives 23 of 27 times right, and 27 of 27 with the patch.

**Time limit of the Plus2 sketch.** A trial with a missing step still runs after 620 s. The limit is computed from `usecCount`,
which stands still since the timer interrupt was replaced by `millis()` (f554749). With
`legacy_plus2_limit.patch` the clock stops at 600.007 s.

**Random slider target.** The target is uniform between 0 and 1 and the tolerance is 0.05, so with the slider anywhere between
0.05 and 0.95 the step is already done in 10 % of the trials.

| | Reached without moving the slider |
|---|---|
| By the code | 10 % |
| The authors' class on the PC, 100000 draws, slider at 0.45, 0.50, 0.55 | 10.01, 9.87, 10.21 % |
| Firmware in QEMU, replication | 6 of 100 |
| Firmware in QEMU, this branch | 25 of 200 (all targets between 0.458 and 0.540) |
| With `random_slider.patch`, on the PC | 0 of 300000 |
| With `random_slider.patch`, in QEMU | 0 of 200 |

A demo run has three trials, so A1 fails in about 27 % of the runs. For the legacy sketch the authors already excluded such targets
("to prevent free wins", 83aa5d6). The patch draws again, at most 100 times, while the slider is at the target. It only looks at
the moment of the draw: a slider that is still moving can reach a target close by.

**TBv2025.** With `tbv2025_headers.patch` (the new macro name alone in both lines) the firmware builds, 0x177dd0 bytes. In the replication, the
condition was "old or new name". The build was not run.

**Not tested**: a build without the Docker cache, and anything on a physical board.

## Reviewer note (2026-12-25)

- The logs of runs 2 to 5 were read again: 9, 8, 9 and 9 of 10 checks; the largest error of the total time is 0.012 s; in run 3 the slider target was 0.483 and the step was counted 2.894 s too early.
- Latches confirmed in the source: in both sketches on `main`, `angleDoorLatch` and `cableWrapLatch` are set to 1 in a trial and set to 0 only where they are declared.
- `HardwareLowLevelController.hpp:20` and `ScreenController.hpp:13` test `CONFIG_M5STACK_CORE2`, `main_core0.cpp:7` tests `CONFIG_M5STACK_CORE2_TBV2025`: confirmed.
- `partial` stays, in its weakest form: the instrument was tested with emulated sensors, and no result of the paper was checked. The full text of the paper was not available.
