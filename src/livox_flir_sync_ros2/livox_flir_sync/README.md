# MID360S + FLIR hardware synchronization

**Current firmware/wiring guide:** [ESP32 firmware review](firmware/README.md).
The GPIO27 mirror sketch is compiled/tested for ESP32 WROOM-32 with
Arduino-ESP32 3.3.12 (the earlier firmware review used 3.3.13).
The host-launch examples below describe a legacy setup: their `/home/ntd` paths,
PySpin environment and old MID360 IP defaults need adaptation for the current
machine. The touchscreen GUI now controls ARM/heartbeats/X directly and uses
the native ROS camera driver, independently of this legacy PySpin stack.

`livox_flir_sync` is a ROS 2 Python package that coordinates an ESP32 clock,
Livox MID360(S), and a hardware-triggered FLIR camera. It sends clock commands
over USB, publishes PPS and trigger events, and matches camera hardware
timestamps to trigger events before publishing ROS images.

## Current ARM/heartbeat command

Start Sensors in the GUI already handles ARM/heartbeats/X. For a separate
clock-only diagnostic session, close the GUI and Arduino Serial Monitor and run:

```bash
bash /home/dat/my_ws/mid360s/run_esp32_sync.sh port:=/dev/ttyUSB0
```

This starts the ESP32 coordinator without PySpin or a camera/LiDAR driver.
It automatically probes the clock, sends ARM with CRC, sends one heartbeat
per second and publishes `/sync/pps` and `/sync/trigger`. Wait for
`"state":"armed"` and keep the terminal open. Ctrl+C sends X, waits for
its acknowledgement and reports `"state":"stopped"`.

The current [firmware guide](firmware/README.md#host-control)
describes the Line3 camera settings. The GUI enables Line3 triggering for
Start Sensors and uses free-running mode for camera-only preview.
A clock-only session does not match camera frames or rewrite their ROS
timestamps. GPS lock requires a separate Livox check.

## Legacy PySpin setup reference

The previous setup used ROS 2 Jazzy and the following separate workspaces:

| Setup | Workspace |
| --- | --- |
| MID360S + FLIR | `/home/ntd/my_ws/mid360s` |
| Horizon + FLIR | `/home/ntd/my_ws/fastlio_ws` |

Use the MID360S launch file and `livox_ros_driver2` for this setup. The Horizon
launch file uses a different driver and ARM command format.

## 1. ESP32 firmware and wiring

The supplied ESP32 sketch is:

```text
src/mid360_flir_clock/mid360_flir_clock.ino
```

It is byte-for-byte identical to the packaged sketch:

[firmware/mid360_flir_clock/mid360_flir_clock.ino](firmware/mid360_flir_clock/mid360_flir_clock.ino)

To upload with Arduino IDE:

1. Use a classic ESP32 WROOM/DevKit board with Arduino-ESP32 core **3.x**.
2. Open the packaged sketch above. Its folder already matches the sketch name,
   as required by Arduino IDE. The standalone file in `src` contains the same code.
3. Select the matching board, such as **ESP32 Dev Module**, and the ESP32 USB port.
4. Compile and upload. Close Serial Monitor before starting the ROS node.

If this exact firmware is already installed, another upload is unnecessary.
Upload this revision to enable GPIO27; the boot message is unchanged from the
earlier firmware, so it does not prove that the mirror is installed.
The boot message is `HELLO,2,10` inside a CRC-protected serial packet. Pulses do
not start automatically: the ROS node must first arm the clock.

| ESP32 connection | Device connection in the supplied sketch |
| --- | --- |
| GPIO25 | MID-360 PPS input, pin 8, purple/white on the standard cable |
| GPIO17 TX | MID-360 GPS input, pin 10, gray/white; UART 9600 baud, 8N1 |
| GPIO26 | FLIR external trigger input used by the existing setup |
| GPIO27 | 3.3 V mirror of both GPIO26 trigger edges → A603 W8 physical pin 29 input |
| GND | MID-360 ground, pin 2/3, and camera signal ground |
| USB | Host PC; serial commands at 115200 baud |

These MID-360 connector details come from the supplied sketch. Verify them
against the actual MID360S cable and connector orientation before wiring.
The sketch uses direct 3.3 V signals for MID-360; do not route them through the
Horizon Converter 2.0. The camera configuration selects **Line3, rising edge**.
The original setup identifies FLIR pin 1 as Line3 and pin 6 as ground; confirm
the exact camera model's pinout and electrical requirements before connecting.
Power the LiDAR and camera from their appropriate supplies.

The firmware generates PPS at **1 Hz**, with a 20 ms high pulse, and camera
triggers at **10 Hz**, with a 1 ms high pulse. It sends a synthetic GPRMC
sentence after each PPS through GPIO17. No host-side GPRMC forwarding is needed.
The new GPIO27 mirror rises/falls in the same register writes as GPIO26 and is
cleared on stop/fault/rearm. See the [GPIO27/A603 diagnostic procedure](firmware/README.md#test-gpio27-with-jetson-a603-physical-pin-29)
for input configuration, wiring, edge timestamps and timing limitations.

## 2. Build

The current workspace already contains `livox_ros_driver2` and its build.
Rebuild this companion package in a fresh terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/ntd/my_ws/mid360s
colcon build --symlink-install --packages-select livox_flir_sync
```

The package requires ROS 2 Python/message/launch dependencies, `pyserial`, and
PyYAML. Camera capture additionally requires the Spinnaker SDK and a compatible
PySpin installation. The launcher uses the existing camera environment at:

```text
/home/ntd/miniconda3/envs/horizon_sync
```

The launch script sources ROS Jazzy and the MID360S workspace, makes PySpin
available, and places `/opt/spinnaker/lib` first in the library search path.
This resolves the observed `undefined symbol ...PointCloud...Clear` error caused
by loading an incompatible Spinnaker library from `/opt/ros/jazzy/lib`.
Set `MID360_CAMERA_ENV` to use another compatible Python environment, or
`MID360_WS` to use another workspace location.

## 3. Start MID360S + FLIR

Connect the ESP32 USB cable, FLIR camera, and LiDAR Ethernet/power. Close
Arduino Serial Monitor, SpinView, and any existing camera or sync processes.
Then run:

```bash
/home/ntd/my_ws/mid360s/run_mid360_flir.sh
```

The workspace shortcut points to the package script:

```text
/home/ntd/my_ws/mid360s/src/livox_flir_sync_ros2/livox_flir_sync/scripts/run_mid360_flir.sh
```

This starts the MID360S driver, ESP32 coordinator, and FLIR capture together.
Default settings are inherited from this machine's existing camera setup:

| Launch argument | Default |
| --- | --- |
| `camera_serial` | `25465415` |
| `serial_port` | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` |
| `exposure_us` | `10000.0` (10 ms) |
| `gain_db` | `12.0` |
| `camera_info_file` | Empty: uncalibrated CameraInfo |
| `camera_timestamp_reference` | `end` |
| `timestamp_midpoint` | `false` |
| `exposure_start_offset_us` | `0.0` |
| `log_directory` | `~/.ros/livox_flir_sync` |
| `lidar_config` | Installed `livox_ros_driver2/config/MID360_config.json` |

Override settings as needed:

```bash
/home/ntd/my_ws/mid360s/run_mid360_flir.sh \
  camera_serial:=25465415 \
  serial_port:=/dev/ttyUSB0 \
  exposure_us:=10000.0 \
  gain_db:=12.0
```

List all launch arguments without starting the devices:

```bash
/home/ntd/my_ws/mid360s/run_mid360_flir.sh --show-args
```

The current LiDAR configuration uses host IP **192.168.1.5** and LiDAR IP
**192.168.1.12**. Its source file is:

```text
/home/ntd/my_ws/mid360s/src/livox_ros_driver2/config/MID360_config.json
```

Configure the host Ethernet interface and LiDAR to match your actual network.
Use `lidar_config:=/absolute/path/config.json` for a different configuration.
The combined launch publishes Livox custom messages at 10 Hz on `/livox/lidar`.
Do not start an additional FLIR driver or serial coordinator alongside it.

## 4. Check synchronization and record

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/ntd/my_ws/mid360s/install/local_setup.bash

ros2 topic echo /sync/status --qos-durability transient_local --once
ros2 topic echo /sync/camera_status --qos-durability transient_local --once
ros2 topic echo /sync/frame_metadata --once
```

`armed` means the ESP32 acknowledged ARM. Camera state `streaming` means images
have matched trigger events and a live LiDAR stream has timestamps near the
same epoch. Neither state proves LiDAR GPS lock or physical synchronization
accuracy. The camera status explicitly reports `gps_lock_verified: false`.

Verify GPS synchronization in Livox Viewer or raw packet `timestamp_type == 2`
before recording. PTP takes priority over GPS, so disable the PTP master when
testing this PPS/GPRMC setup. Discard data acquired before LiDAR lock.

Once the setup is ready, record:

```bash
ros2 bag record \
  /livox/lidar /livox/imu \
  /camera/image_raw /camera/camera_info \
  /sync/pps /sync/trigger \
  /sync/status /sync/camera_status /sync/frame_metadata
```

Stop the recorder first and wait for the bag to close, then press Ctrl+C in the
launch terminal. The node requests clock shutdown with `X`; the firmware also
has a 3-second heartbeat watchdog. If either launched process exits, the launch
shuts down the other process.

## 5. Topics and timestamps

| Topic | ROS message type | Contents |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | LiDAR points from the MID360S driver |
| `/livox/imu` | `sensor_msgs/msg/Imu` | LiDAR IMU data |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Raw BayerRG8 image, encoding `bayer_rggb8` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Calibration and the image's timestamp |
| `/sync/pps` | `sensor_msgs/msg/TimeReference` | PPS events, nominally 1 Hz |
| `/sync/trigger` | `sensor_msgs/msg/TimeReference` | Camera trigger events, nominally 10 Hz |
| `/sync/status` | `std_msgs/msg/String` | JSON clock state; reliable, transient-local |
| `/sync/camera_status` | `std_msgs/msg/String` | JSON camera state; reliable, transient-local |
| `/sync/frame_metadata` | `std_msgs/msg/String` | Frame ID, trigger index, timestamps, exposure, and delay |

The companion node uses relative topic names, allowing ROS namespaces and
remapping. Its LiDAR subscription defaults to the absolute name `/livox/lidar`.
PPS and trigger publishers use reliable, volatile QoS with depth 100.

For each `TimeReference` message:

- `header.stamp` is the host receipt time, useful for USB latency diagnostics.
- `time_ref` is the estimated edge timestamp in the epoch assigned to the LiDAR.
- `source` is JSON containing `device`, `kind`, `session`, `index`,
  `second_index`, and `esp_us`. Event indices start at zero and are distinct
  from the FLIR frame ID.

Trigger timestamps are calculated as:

```text
trigger_ns = (epoch_seconds + second_index) * 1_000_000_000
             + (trigger_esp_us - pps_esp_us_for_that_second) * 1000
```

The camera starts acquisition before the ESP32 is armed. Q/R clock probes and
a camera timestamp latch establish the initial clock relationship. Images are
matched using hardware timestamps, allowing serial metadata to arrive after an
image. A dropped frame does not shift subsequent images onto the wrong triggers.

The node discards images from the first two PPS seconds and waits for a live
LiDAR stream with a compatible epoch. It stops on lost ESP32 events, queue
overflow, camera clock reset, repeated matching failures, or missing/misaligned
LiDAR data after startup. Initial LiDAR waiting is limited to 30 seconds.

Images are stamped at estimated exposure start, including the camera's readback
`TriggerDelay` and optional `exposure_start_offset_us`. Select
`timestamp_midpoint:=true` to add half the exposure duration.
`camera_timestamp_reference:=end` inherits the timestamp interpretation used
by the existing FLIR setup; confirm it if the camera or firmware changes.
Use `start` when the camera timestamp represents exposure start.

Pass `camera_info_file:=/absolute/path/calibration.yaml` to load a ROS camera
calibration YAML file at the capture resolution. Without calibration, CameraInfo
has a zero intrinsic matrix, indicating an uncalibrated camera.

Event CSV files are created in `~/.ros/livox_flir_sync/` with unique filenames.
Override their location with `log_directory:=/absolute/path/logs`.

## 6. ESP32-only mode

To run only the ESP32 coordinator and event publishers:

```bash
source /opt/ros/jazzy/setup.bash
source /home/ntd/my_ws/mid360s/install/local_setup.bash
ros2 launch livox_flir_sync sync.launch.py port:=/dev/ttyUSB0
```

This mode does not start the LiDAR driver or open the camera. Do not run it
alongside the combined launch on the same serial port.

A running session can also be stopped through:

```bash
ros2 service call /sync/stop std_srvs/srv/Trigger '{}'
```

The service acknowledges the request; clock state `stopped` confirms the ESP32
returned the stop acknowledgement. Relaunch to start another session.

## 7. Firmware protocol

USB packets use `payload*CRC16_HEX\n`, with CRC16-CCITT-FALSE.

| Command or event | Meaning |
| --- | --- |
| `HELLO,2,10` | Firmware protocol v2, camera trigger rate 10 Hz |
| `Q,id` → `R,id,rx_esp_us,tx_esp_us` | Clock offset probe |
| `A,id,target_esp_us,epoch_seconds` → `A,id,target_esp_us` | Arm a session and label the first PPS with a Unix epoch |
| `K,id` | Heartbeat; the host sends one each second |
| `X` → `X` | Stop outputs |
| `P,session,index,second,esp_us` | PPS rising-edge event |
| `T,session,index,second,esp_us` | Camera trigger rising-edge event |
| `F,code` | Firmware fault |

ARM requires **four fields**. The old Horizon three-field command is rejected
with `F,5`. The target must be 0.2–10 seconds ahead in the ESP32 clock, and the
epoch must be within 2000–2099. The first edge occurs on the first 1 ms timer
tick at or after the target; timestamp mapping uses actual edge events.

| Fault | Meaning |
| --- | --- |
| `F,1` | ESP32 event queue overflow |
| `F,2` | Heartbeat timeout |
| `F,3` | Scheduled start outside the allowed range |
| `F,4` | Timer initialization failure |
| `F,5` | Missing or invalid epoch in ARM |
| `F,6` | GPRMC was late or the UART write failed |

## 8. Troubleshooting and validation

| Symptom | Check |
| --- | --- |
| Serial port missing | Connect ESP32 and inspect `ls /dev/serial/by-id/`; override `serial_port` if needed. |
| Serial permission denied | Check membership of `dialout`; after adding a user to the group, log out and back in. |
| No ESP32 replies or `F,5` | Upload the supplied protocol-v2 sketch and close other serial clients. |
| PySpin undefined symbol | Use the provided launcher so `/opt/spinnaker/lib` takes precedence. |
| Camera not found | Check USB/power and `camera_serial`; close SpinView or other camera applications. |
| Camera timeout after startup | Check Line3 trigger wiring, common ground, and ESP32 firmware. |
| Waiting for LiDAR epoch | Check Ethernet/IP configuration, point-cloud messages, and GPS synchronization. |
| Repeated unmatched frames | Check trigger timing, camera timestamp reference, and USB clock-probe latency. |
| Calibration resolution error | Use calibration matching the captured image dimensions. |

Run the package tests from the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source /home/ntd/my_ws/mid360s/install/local_setup.bash
cd /home/ntd/my_ws/mid360s
colcon test --packages-select livox_flir_sync
colcon test-result --verbose
```

The current software validation completed the ROS 2 Jazzy build and **16 tests
with no failures or skips**. Coverage includes serial CRC and fragmented reads,
four-field ARM, camera preparation failure before ARM, event timestamp mapping,
lost frames, images arriving before USB metadata, and ROS Image creation with
simulated camera data. Two OS-signal tests send repeated SIGINT/SIGTERM while
the serial stop acknowledgement is deliberately delayed. The coordinator
waits for that acknowledgement and exits without a traceback.

On 2026-11-23, a 12-second hardware smoke check received 12 ESP32 PPS events
and 120 trigger events. A native Spinnaker driver configured for Line3 received
images at 10 Hz and stopped receiving images after X; no images arrived before
ARM. The Python ROS observer received only about 6.27 Hz, so this was not a
lossless recorder check. The LiDAR produced point clouds with epoch timestamps,
but raw GPS lock and physical GPIO timing have not been verified. The actual
clock launcher was also tested through ARM, heartbeats and an acknowledged
Ctrl+C stop. No live PySpin frame-matching test was performed on this machine.

The GPRMC source is synthetic: its epoch comes from the PC, and the ESP32 then
runs on its own oscillator. It is not a real GPS position source or a
UTC-disciplined clock. USB timing is asymmetric, and the firmware timer has
1 ms granularity. PPS aligns time; it does not trigger the start of a LiDAR
scan. Physical jitter and trigger-to-exposure latency require measurement.
Hardware synchronization requires `use_sim_time=false`.

## References

- [Livox time synchronization](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html)
- [Livox ROS driver 2](https://github.com/Livox-SDK/livox_ros_driver2)
- [pySerial API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html)
