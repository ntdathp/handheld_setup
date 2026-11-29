# MID360S + FLIR ROS 2 capture GUI for Jetson

Target: **NVIDIA Jetson / Ubuntu 22.04 / ROS 2 Humble / aarch64**.

This package contains the ROS drivers, native Livox SDK source, touchscreen GUI,
ESP32 protocol/firmware, configuration and build helpers. It includes automatic
ARM/heartbeats, Line3 camera triggering, bag recording, camera tuning and LiDAR
overlay. All interface text is English and the theme uses UQ purple.

The package excludes offline calibration software, notebooks, PLY/PCD export
tools, recordings, local settings, virtual environments and laptop build outputs.
The Jetson builds its own native libraries. Existing laptop data is preserved.

## 1. Extract and select ROS

ROS 2 Humble must already be installed. Copy `mid360s_jetson_humble.zip` to the
Jetson, then use a new Terminal:

```bash
mkdir -p ~/my_ws
unzip ~/Downloads/mid360s_jetson_humble.zip -d ~/my_ws
cd ~/my_ws/mid360s
source /opt/ros/humble/setup.bash
uname -m
echo "$ROS_DISTRO"
```

Expected platform: `aarch64` and `humble`. Another extraction location works too.
Use a fresh destination for this source bundle rather than copying a laptop's
`build/` or `install/` directories.

## 2. Install dependencies

```bash
bash scripts/install_jetson_dependencies.sh
```

The helper installs Qt, Python, pyserial, ROS messages/storage dependencies,
build tools and rosdep dependencies. It installs the ROS Spinnaker camera driver
and MCAP storage package when available. SQLite3 recording is supported as a
fallback if MCAP is unavailable. PySpin is not required by the GUI.

Install the vendor's **Ubuntu 22.04 ARM64 Spinnaker SDK**, including development
headers and libraries, then build the bundled camera source. Hardware timestamp
mapping requires its extended metadata even if a system ROS camera driver is
already installed. This proprietary SDK is not included.
Use the SDK's native installer and its camera/USB permission instructions.
For a nonstandard installation prefix, set:

```bash
export SPINNAKER_ROOT_DIR=/path/to/native/spinnaker-prefix
```

See the [Spinnaker SDK](https://www.teledynevisionsolutions.com/products/spinnaker-sdk/)
and the [pinned ROS driver instructions](https://github.com/ros-drivers/flir_camera_driver/blob/3.0.5/spinnaker_camera_driver/doc/index.rst).

## 3. Build natively on the Jetson

```bash
bash scripts/build_jetson.sh --jobs 2
```

This builds the bundled Livox SDK into `.deps/native/aarch64/`, then builds the
LiDAR driver and PointCloud2 bridge. It uses an installed camera driver, or the
bundled source with a native Spinnaker SDK. The SDK's public C API isolation fix
is included to avoid the observed ROS/logger conflict on shutdown.

Useful options:

```bash
bash scripts/build_jetson.sh --dry-run
bash scripts/build_jetson.sh --jobs 1
bash scripts/build_jetson.sh --camera source --jobs 2
```

Use one build job if memory is limited. The GUI uses the bundled ESP32 protocol
directly; its capture workflow does not require building the optional PySpin
coordinator. The source package is retained for the protocol and firmware.

## 4. Connect and configure the sensors

| Item | Current rig value |
| --- | --- |
| LiDAR IP | `192.168.1.107` |
| Example Jetson Ethernet IP | `192.168.1.200/24` |
| Camera serial | `25465415` |
| Camera resolution | `2448 x 2048`, BayerRG8 |
| ESP32 port | `/dev/ttyUSB0`, or its `/dev/serial/by-id/` path |
| Initial exposure / gain | `10000 us` / `12 dB` |

Use USB 3 for the camera. Put the Jetson Ethernet interface on the LiDAR subnet
with an unused host address. Enter the actual address in GUI Settings; leaving
it blank selects the unique available address on that subnet. The GUI writes
a session-specific network configuration and preserves the source JSON.

The ESP32 is the existing WROOM-32 board. Upload the updated dual-core firmware
to enable the new GPIO27 camera-trigger mirror; existing serial protocol and
GPIO25/26/17 functions are preserved. The source/wiring/test guide is included at
[firmware/README.md](src/livox_flir_sync_ros2/livox_flir_sync/firmware/README.md).

For the user's labelled cables: GPIO25 goes to LiDAR brown PPS, GPIO17 TX to
LiDAR white GPS input, GPIO26 to camera red pin 1 / Line3; connect the black
signal grounds to ESP32 GND. Signals are 3.3 V and sensors use their proper
power supplies. Follow the printed labels when using a different cable.
GPIO27 now mirrors GPIO26's 10 Hz, 1 ms trigger on both edges for the A603 W8
physical pin 29 test. Configure that Jetson pin as input and verify its GPIO
mapping before connecting; see the firmware guide's GPIO27 test procedure.

If serial access reports permission denied, add the Jetson user to `dialout`,
then log out and log back in:

```bash
sudo usermod -aG dialout "$USER"
```

## 5. Run and record

Check the screen first without hardware:

```bash
bash run_capture_gui.sh --demo
```

Run real capture on the touchscreen:

```bash
bash run_capture_gui.sh --fullscreen
```

1. In **Settings**, check the Ethernet IP, LiDAR IP, camera serial, ESP32 USB port
   and recording folder. Close Arduino Serial Monitor, SpinView and any other
   sensor/clock controller first.
2. **Start Sensors** confirms that ESP32 outputs are off, opens LiDAR and the
   Line3 rising-edge camera, then sends ARM when the camera is ready. A dedicated
   thread maintains heartbeats. Expected rates for this rig are roughly 10 Hz
   LiDAR, 10 Hz camera, 200 Hz IMU, 1 Hz PPS and 10 Hz trigger events.
3. **Record Bag** becomes available after valid streams, camera intrinsics and
   healthy ESP32 events, unambiguous camera matches and verified GPS/PTP lock are received.
4. **Stop Recording -> Yes** closes the bag and keeps sensors/pulses running.
5. **Stop Sensors -> Yes** drains and finalizes an open bag while streams are live,
   then sends X, waits for acknowledgement and stops the driver processes. Closing a running GUI also asks Yes/No.

Stop and delete confirmations default to **No**. **Delete Last Bag** asks for
confirmation and only deletes the newest eligible GUI-owned bag in the chosen
folder. Recording/finalization locks prevent deleting active bags.

**Camera Tuning** provides a free-running camera-only preview without requiring
ESP32. Apply/Save and Auto Tune validate fresh exposure/gain readback before
saving. Optional LiDAR Overlay includes a range scale. Keep the current rigid
mounting when using the supplied provisional overlay calibration.

For this camera configuration, 10 ms exposure was verified at 10 Hz. Auto Tune
now uses 0.1–10 ms exposure and 0–30 dB gain for daylight and low light. It raises
exposure before gain, then holds both settings during bag recording. F7 toggles
continuous tuning between recordings. The saved starting settings are 10 ms /
12 dB; subsequent tuning adapts to the scene. With TriggerOverlap Off, longer
exposure/readout can cause alternate triggers to be ignored and reduce camera
rate to 5 Hz. If the low-light limit is reached, add light and check the preview.

## Files and checks

Default bags: `data/bags/`. Names include local start time and saved duration.
Driver logs and complete ESP32 event CSVs are under `data/capture_logs/`.
Settings are created locally in `gui/capture_gui_settings.json`.

Real bags contain `/livox/points`, `/livox/imu`, `/camera/image_raw`,
`/camera/camera_info`, `/camera/meta`, `/sync/pps`, `/sync/trigger`, `/sync/status`.
Camera headers in GUI-recorded bags are remapped to `trigger + TriggerDelay +
half exposure`. The Blackfly S USB hardware timestamp denotes exposure end.
The bundled driver samples a camera/host clock latch before ARM; the mapper
requires a unique trigger match and retains frame/session identities. Ambiguous
matches, clock resets or missing clock-latch metadata prevent recording. The
live camera driver topics retain their native headers; the GUI corrects its
internal frames and the bag. Rebuild the bundled camera driver and messages;
`build_jetson.sh` now defaults to `--camera source` even if a system driver exists.
The pulse protocol is unchanged. The optional GPIO27 test output requires
uploading the updated sketch; `HELLO,2,10` alone does not identify this revision.

Bags also contain `/sync/camera` (original timestamps and association provenance)
and `/livox/diagnostics` (raw packet source and counters). Recording requires
fresh, continuous GPS (`time_type=2`) or PTP (`1`) evidence for both point and IMU
streams, with a common source and epoch within 100 ms of the host/ESP32 epoch.
Driver and GUI each settle for two seconds. Loss/change/staleness of evidence
closes the bag as partial; the summary distinguishes GPS from PTP. These checks
verify the selected clock source and frame association, not oscilloscope-level
phase accuracy. The summary retains the USB Q/R epoch uncertainty estimate.

DDS reception and disk writing run on separate threads with bounded queues;
IMU uses reliable QoS depth 2048 instead of the five-sample sensor-data queue.
Queue overflow or IO failure is explicit and makes the bag partial. The summary
contains queue counters and IMU rate/gaps. `complete=true` validates recorder
accounting; inspect `imu_integrity` and raw/ROS counters for sensor continuity.
UDP counters can reset at frame boundaries, so their gap estimates are not an
exact lost-sample count. See [driver diagnostics](src/livox_ros_driver2/DIAGNOSTICS.md).

After sourcing the workspace, audit an old or new recording with:

```bash
python3 scripts/audit_imu_bag.py /path/to/bag --output /tmp/imu_audit.json
python3 scripts/stress_imu_ingress.py --seconds 4 --output /tmp/imu_stress.json
```

The stress tool uses real DDS messages and simulated disk/preview stalls; it
opens no sensors. Older bags without diagnostics cannot locate the loss point.

```bash
source scripts/ros_env.sh
source install/local_setup.bash
python3 scripts/check_setup.py
bash scripts/test_gui.sh
```

The GUI/runtime tests passed on the x86_64 ROS Jazzy laptop, including real
sensor start/record/stop and ESP32 X acknowledgement. Native Jetson/Humble
execution remains to be tested on the device. See `BUILD_VERIFICATION.json`.
`PACKAGE_MANIFEST.json` and `SHA256SUMS.txt` describe the exact packaged sources.
The root [GUI guide](gui/README.md) contains further control details.
