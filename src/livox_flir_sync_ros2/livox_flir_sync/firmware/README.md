# ESP32 clock firmware: current rig

Target: classic **ESP32 WROOM-32 / ESP32 Dev Module**. The GPIO27 mirror build uses
Arduino-ESP32 **3.3.12** and Arduino CLI **1.6.0**; the earlier review used 3.3.13.
ESP32-S3/C3 boards and the
Arduino-ESP32 2.x timer API are not supported by this sketch.

Open [mid360_flir_clock/mid360_flir_clock.ino](mid360_flir_clock/mid360_flir_clock.ino)
in Arduino IDE, select **ESP32 Dev Module** and the matching serial port, then
set **Arduino Runs On → Core 1** and **Events Run On → Core 1**. Compile/upload.
Its directory already matches the sketch name. The standalone
`src/mid360_flir_clock/mid360_flir_clock.ino` in the workspace contains identical
firmware (Arduino IDE moved the original standalone sketch into this folder).
**Upload this revision to enable GPIO27.** The existing `HELLO,2,10` message is
unchanged and cannot distinguish old firmware from the GPIO27 revision.

## Core assignment

- **Core 0:** a FreeRTOS task pinned with `xTaskCreatePinnedToCore` creates,
  attaches and starts the hardware timer. Its 1 kHz ISR generates the PPS and
  camera trigger edges. The owner task suspends after startup; pulse generation
  uses the hardware interrupt, without a busy loop.
- **Core 1:** Arduino `setup()/loop()` initialize the UARTs, parse USB commands,
  send edge metadata and generate GPRMC sentences on GPIO17.
- Clock state and the edge ring are exchanged under the shared ESP32 spinlock.
  UART writes and formatting stay outside the ISR and its critical section.

Startup waits for an actual timer callback on core 0 before sending
`HELLO,2,10`. Missing task/timer/IRQ readiness fails with F,4; a core mismatch
fails with **F,8**. The compiler rejects a core-0 Arduino loop configuration or
a single-core build. Runtime checks also stop pulses if the ISR runs on the
wrong core. The readiness semaphore remains valid for the lifetime of the boot
so a delayed core-0 startup cannot signal a freed object.

Equivalent Arduino CLI build from the workspace root:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32:LoopCore=1,EventsCore=1 \
  --warnings all \
  src/livox_flir_sync_ros2/livox_flir_sync/firmware/mid360_flir_clock
```

## Wiring for the user's labelled cables

| ESP32 | Connection |
| --- | --- |
| GPIO25 | LiDAR **brown**, labelled second pulse / PPS |
| GPIO17 TX | LiDAR **white**, labelled GPS input; UART 9600 baud, 8N1 |
| GPIO26 | Camera **red**, pin 1 / Line3 trigger input |
| GPIO27 | New 3.3 V camera-trigger mirror → Jetson A603 **W8 physical pin 29**, GPIO input |
| GND | LiDAR **black** Ground and camera **black**, pin 6 / GND |
| USB | Host PC/Jetson; clock commands and events at 115200 baud |

The camera is the cased FLIR BFS-U3-51S5C-C. Its cable tag maps pins 1–6 to
red, green, blue, white, yellow, black. These are this cable's colours, not the
generic FLIR colour convention. Use the pin/function labels when changing cables.
Signals from the ESP32 are 3.3 V. Power the camera and LiDAR from their proper
supplies; keep auxiliary power away from ESP32 outputs.

## Clock behaviour

- PPS: **1 Hz**, 20 ms high. Camera trigger and GPIO27 mirror: **10 Hz**, 1 ms high.
- GPIO26 and GPIO27 rise and fall in the **same** W1TS/W1TC register write.
  At each full second PPS rises in that same write. No extra timer, ISR, serial
  messages or event-queue entries are added for the mirror.
- Each PPS is followed by a checksummed synthetic GPRMC sentence on GPIO17.
- Setup preloads all three output latches low before enabling their drivers.
  Pulses require an explicit host ARM. Reset/boot-ROM behaviour still needs a
  physical check; use an external pulldown if a defined reset level is required.
- A matching heartbeat is required at least once per second; loss for 3 seconds
  stops all pulse outputs. `X` stops the clock and clears pending errors/events.
  All existing fault paths and rearming also clear GPIO27 with GPIO26.
- A missed timer deadline stops the session with **F,7**, rather than silently
  changing the PPS/trigger periods. The active 1 ms schedule allows ±500 µs
  interrupt timing variation; the first timer callback must occur within
  1.5 ms after the requested start time.

The epoch is assigned by the host; this is not a GNSS receiver or an independent
UTC reference. GPRMC position fields are placeholders and must not be used for
navigation. PPS aligns timestamps; it does not trigger a LiDAR scan start.

## Test GPIO27 with Jetson A603 physical pin 29

GPIO27 is unused by the previous sketch and is an output-capable, non-strapping
pin on the classic ESP32-WROOM-32. Use the development-board label **27 / IO27**,
not the module pad number or a header's physical pin 27. Confirm no additional
peripheral on your actual board uses it. GPIO25 PPS, GPIO26 camera trigger,
GPIO17 GPRMC UART (9600 8N1), USB Serial (115200), ARM/heartbeat and CRC framing
retain their existing assignments and behaviour.

The [A603 datasheet, W8 table on page 6](https://files.seeedstudio.com/products/NVIDIA/A603-Carrier-Board-for-Jetsson-Orin-NX-Nano-Datasheet.pdf)
labels **physical pin 29 = GPIO1_(3.3V_LEVEL)** (module pin 118 / CAM_AF_EN),
and physical pin 30 = GND. Locate W8 pin 1 from the PCB marking: pin 29 is the
15th contact along the odd-numbered row from pin 1. Do not infer orientation
from an unrelated board photograph.

1. Upload either identical sketch above. Close Arduino Serial Monitor.
2. On Jetson, use the matching **A603 BSP/pinmux configuration** to select GPIO
   input on W8-29, enable its input buffer and disable/tristate its output.
   Follow the [NVIDIA Orin NX/Nano pinmux guide](https://docs.nvidia.com/jetson/archives/r36.2/DeveloperGuide/HR/JetsonModuleAdaptationAndBringUp/JetsonOrinNxNanoSeries.html#changing-the-pinmux)
   for the installed JetPack release. A userspace GPIO request alone may not
   configure the padmux. Do not run a blind `devmem` write from another BSP.
3. Install the Jetson distribution's `gpiod` and `python3-libgpiod` packages if
   needed (`sudo apt install gpiod python3-libgpiod`). Inspect the controller and
   line names before connecting:

   ```bash
   gpiodetect
   gpioinfo --help
   # libgpiod 1.x:
   gpioinfo gpiochip0
   # libgpiod 2.x equivalent:
   gpioinfo --chip /dev/gpiochip0
   ```

   Replace `gpiochip0` with the controller named **tegra234-gpio** in your output.
   [NVIDIA's Orin NX/Nano mapping](https://github.com/NVIDIA/jetson-gpio/blob/master/lib/python/Jetson/GPIO/gpio_pin_data.py)
   identifies BOARD29 as **PQ.05 / GPIO01**, offset **105** in that controller.
   Check this against the installed BSP and W8 pinout; chip numbering can vary.
   Confirm that the line is unused and input, with no conflicting consumer.
   **Physical 29 is not Linux line offset 29** and the signal name GPIO1 is not
   offset 1. If the mapping/input state cannot be verified, stop before wiring.
4. Power down before wiring **ESP32 GPIO27 → A603 W8-29**. A common signal ground
   is required: a direct, non-isolated USB connection normally already provides
   it; verify continuity with power off. Otherwise connect ESP32 GND to W8-30.
   Keep wires short. Do not connect GPIO27 to a power pin or a driven output.
   Keep existing camera, LiDAR and USB connections in place.
5. After power-up, start the input diagnostic from the repository root. The
   following is an **example only after verifying chip0/105 above**:

   ```bash
   sudo /usr/bin/python3 scripts/gpio_edge_timestamps.py \
     --chip /dev/gpiochip0 --line 105 --duration 30 --output trigger_edges.csv
   ```

   It supports libgpiod Python 1.x and 2.x, requests both-edge input events, and
   never opens the ESP32 serial port or changes ROS timestamps. It does not
   configure pinmux. Use `--help` for capture options. No events before ARM is
   expected; the diagnostic has a finite timeout and reports an empty capture
   as failure. Start it before arming in another terminal or the GUI.
   This is a diagnostic only: production frame timestamps still use the
   existing ESP32 event mapping; this revision does not integrate GPIO capture
   into the recorder.
6. Use the normal GUI **Start Sensors** (which maintains heartbeats), or the
   existing clock-only launcher below if that package is built. Do not run both
   serial owners. With the launcher, from the repository root:

   ```bash
   bash run_esp32_sync.sh port:=/dev/ttyUSB0
   ```

   Expect alternating rising/falling edges, roughly **100 ms rise-to-rise** and
   **1 ms high**. A partial first/last pulse is possible at capture boundaries.
   Stop Sensors / Ctrl+C on the launcher sends X: GPIO27 and GPIO26 go low
   together. To check watchdog loss, terminate the clock owner without X;
   after 3 seconds without a matching heartbeat all outputs must be low.
   Keep this separate from a recording session.
7. Compare GPIO26 and GPIO27 on an oscilloscope/logic analyzer to verify both
   polarities, voltage, width and physical skew. They use the same register
   write, but pad/wire skew is not measured by host tests. Observe GPIO25 too
   if validating PPS timing. Confirm camera triggering and LiDAR GPS lock as
   described below before recording.

The CSV stores **kernel edge-event timestamps**, not Python callback times.
The summary measures observed period/width deviations from 100/1 ms. Linux
interrupt latency, pad configuration and lost events can affect those results;
they are not oscilloscope measurements or a guaranteed timing bound. The
firmware still permits ±500 µs ISR schedule variation and fails closed beyond
that limit. `T.us` is sampled just after the shared register write, not at the
exact electrical edge.

libgpiod 2.x explicitly requests CLOCK_MONOTONIC and reports sequence gaps.
The 1.x ABI uses monotonic timestamps on Linux ≥5.7 and realtime on older
kernels; `--v1-event-clock` can declare a vendor backport's clock. Realtime can
jump. The 1.x 16-event kernel buffer can overflow without a loss counter, so a
zero reported gap count cannot prove losslessness. See the kernel's
[v1 event ABI](https://docs.kernel.org/userspace-api/gpio/gpio-lineevent-data-read.html)
and [v2 event ABI](https://docs.kernel.org/userspace-api/gpio/gpio-v2-line-event-read.html).
GPIO timestamps use a different clock/epoch from ESP32 `T.us`, ROS system time
and the camera; this diagnostic does not correlate them or replace the current
USB-based clock mapping or camera timestamp logic.

No ESP32 flash, A603 input capture, physical timing/skew measurement or LiDAR
lock verification was performed for this revision. The voltage/pin mapping
comes from the cited manufacturer documentation; reception on the user's board
still requires the test above. GPIO27 pin suitability is documented by
[Espressif's ESP32 GPIO table](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/gpio.html).

## Protocol and tests

Protocol v2 is unchanged: CRC16-CCITT-FALSE framed ASCII, `HELLO,2,10`, Q/R clock
probes, `A,id,target_esp_us,epoch_seconds`, `K,id`, `X`, and P/T edge events.
Decimal fields reject signs, trailing characters and integer overflow. The host
fault decoder includes timer deadline error F,7 and core affinity error F,8.

From the workspace root, run the deterministic host firmware tests:

```bash
bash scripts/test_esp32_firmware.sh
python3 -m unittest discover -s scripts -p 'test_gpio_edge_timestamps.py' -v
```

The 25 cases check modeled task/IRQ core affinity, readiness/allocation failures,
pulse periods/widths, NMEA UTC/checksum, CRC compatibility,
malformed commands, heartbeat loss, queue/UART errors, stopped-state cleanup,
late timer interrupts and bounded jitter. They run the actual sketch with fake
Arduino peripherals, including simultaneous GPIO26/27 writes, unchanged event
traffic, LOW startup, stop/fault cleanup while high, and rearm. They do not
measure physical GPIO timing. Test the standalone diagnostic without hardware:
the separate suite checks libgpiod 1.x/2.x adapters, timestamp/width accounting,
sequence loss, finite idle timeout, input cleanup and cancellation.

The review also compiled the GPIO27 sketch for `esp32:esp32:esp32` with core
3.3.12 and all compiler warnings enabled, and checked that the ISR, its edge
writer, timer clock reader and critical-section helpers reside in IRAM.
Results are recorded in the workspace `BUILD_VERIFICATION.json`.

## Host control

The touchscreen GUI now handles hardware triggering automatically. Set the
ESP32 USB port in Settings and press Start Sensors. It confirms X before
opening drivers, configures Line3 triggering, then sends ARM only after the
camera is ready. Heartbeats run in a dedicated thread. Stop Sensors or closing
the GUI sends X and waits for acknowledgement before finalizing bags and
closing drivers. Camera-only preview remains free-running without the ESP32.
See the [GUI guide](../../../../gui/README.md#esp32-hardware-triggering).

### Start ARM and heartbeats on the current machine

Close Arduino Serial Monitor and the GUI. A separate clock-only launcher is
also available for manual diagnostics:

```bash
bash /home/dat/my_ws/mid360s/run_esp32_sync.sh port:=/dev/ttyUSB0
```

After copying the workspace, use its new absolute path. On a fresh Jetson,
source `scripts/ros_env.sh` and build the optional package first:

```bash
colcon build --symlink-install --packages-select livox_flir_sync
```

The node probes the ESP32 clock, chooses a future Unix second, sends a
CRC-protected four-field ARM and maintains one heartbeat per second. Look for
`"state":"armed"`; keep that terminal open. Ctrl+C or SIGTERM requests X,
waits for its acknowledgement and reports `"state":"stopped"` with
`"stop_acknowledged":true`. The firmware watchdog remains the fallback if
the host process disappears. PPS/trigger events are published on `/sync/pps`
and `/sync/trigger` and saved as CSV under `~/.ros/livox_flir_sync/`.

This launcher controls the ESP32; camera/LiDAR acquisition is separate. For a
camera check in SpinView, stop other camera drivers, set TriggerMode Off while
configuring FrameStart / Line3 / RisingEdge, ExposureMode Timed, and
AcquisitionFrameRateEnable false, then set TriggerMode On and start continuous
acquisition before arming the ESP32. Use the saved exposure/gain values. The
current camera requires at least 40 microseconds of TriggerDelay. Camera images
should arrive at 10 Hz while pulses run and stop after X. In Livox Viewer,
check that Sync Type is GPS (or verify raw packet `timestamp_type == 2`);
receiving point clouds alone does not prove GPS lock.

The optional Python `livox_flir_sync` coordinator implements ARM/heartbeats and
camera trigger matching. Its legacy `run_mid360_flir.sh` and combined launch
still contain defaults from another machine (`/home/ntd`, an external PySpin
environment, ROS Jazzy, and the old MID360 network configuration). Those defaults
must be adapted before using the combined hardware-sync launcher on this rig.
The GUI uses the bundled protocol directly and does not need this legacy script.

No physical board was flashed during this review. Before calling the rig
synchronized, measure GPIO25/GPIO26/GPIO27 pulse timing on hardware, enable camera
Line3 rising-edge triggering, and verify LiDAR GPS synchronization using Livox
Viewer or raw `timestamp_type == 2`. Disable a competing PTP master during
GPS/PPS tests; discard data from before synchronization lock.

References: [Livox time synchronization](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html),
[Arduino-ESP32 timer API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/timer.html),
[FLIR BFS-U3-51S5 GPIO](https://softwareservices.flir.com/BFS-U3-51S5/latest/40-Installation/InputOutputControl.htm).
