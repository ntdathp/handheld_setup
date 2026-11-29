# ESP32 clock firmware: current rig

Target: classic **ESP32 WROOM-32 / ESP32 Dev Module**. The reviewed build uses
Arduino-ESP32 **3.3.13** and Arduino CLI **1.6.0**. ESP32-S3/C3 boards and the
Arduino-ESP32 2.x timer API are not supported by this sketch.

Open [mid360_flir_clock/mid360_flir_clock.ino](mid360_flir_clock/mid360_flir_clock.ino)
in Arduino IDE, select **ESP32 Dev Module** and the matching serial port, then
set **Arduino Runs On → Core 1** and **Events Run On → Core 1**. Compile/upload.
Its directory already matches the sketch name. The standalone
`src/mid360_flir_clock/mid360_flir_clock.ino` in the workspace contains identical
firmware (Arduino IDE moved the original standalone sketch into this folder).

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
| GND | LiDAR **black** Ground and camera **black**, pin 6 / GND |
| USB | Host PC/Jetson; clock commands and events at 115200 baud |

The camera is the cased FLIR BFS-U3-51S5C-C. Its cable tag maps pins 1–6 to
red, green, blue, white, yellow, black. These are this cable's colours, not the
generic FLIR colour convention. Use the pin/function labels when changing cables.
Signals from the ESP32 are 3.3 V. Power the camera and LiDAR from their proper
supplies; keep auxiliary power away from ESP32 outputs.

## Clock behaviour

- PPS: **1 Hz**, 20 ms high. Camera trigger: **10 Hz**, 1 ms high.
- Both rising edges at each full second use one GPIO register write.
- Each PPS is followed by a checksummed synthetic GPRMC sentence on GPIO17.
- Boot leaves both pulse outputs low. Pulses require an explicit host ARM.
- A matching heartbeat is required at least once per second; loss for 3 seconds
  stops both outputs. `X` stops the clock and clears pending errors/events.
- A missed timer deadline stops the session with **F,7**, rather than silently
  changing the PPS/trigger periods. The active 1 ms schedule allows ±500 µs
  interrupt timing variation; the first timer callback must occur within
  1.5 ms after the requested start time.

The epoch is assigned by the host; this is not a GNSS receiver or an independent
UTC reference. GPRMC position fields are placeholders and must not be used for
navigation. PPS aligns timestamps; it does not trigger a LiDAR scan start.

## Protocol and tests

Protocol v2 is unchanged: CRC16-CCITT-FALSE framed ASCII, `HELLO,2,10`, Q/R clock
probes, `A,id,target_esp_us,epoch_seconds`, `K,id`, `X`, and P/T edge events.
Decimal fields reject signs, trailing characters and integer overflow. The host
fault decoder includes timer deadline error F,7 and core affinity error F,8.

From the workspace root, run the deterministic host firmware tests:

```bash
bash scripts/test_esp32_firmware.sh
```

The 24 cases check modeled task/IRQ core affinity, readiness/allocation failures,
pulse periods/widths, NMEA UTC/checksum, CRC compatibility,
malformed commands, heartbeat loss, queue/UART errors, stopped-state cleanup,
late timer interrupts and bounded jitter. They run the actual sketch with fake
Arduino peripherals. They do not measure physical GPIO timing.

The review also compiled the real sketch for `esp32:esp32:esp32` with core
3.3.13 and all compiler warnings enabled, and checked that the ISR, its edge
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
synchronized, measure GPIO25/GPIO26 pulse timing on hardware, enable camera
Line3 rising-edge triggering, and verify LiDAR GPS synchronization using Livox
Viewer or raw `timestamp_type == 2`. Disable a competing PTP master during
GPS/PPS tests; discard data from before synchronization lock.

References: [Livox time synchronization](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html),
[Arduino-ESP32 timer API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/timer.html),
[FLIR BFS-U3-51S5 GPIO](https://softwareservices.flir.com/BFS-U3-51S5/latest/40-Installation/InputOutputControl.htm).
