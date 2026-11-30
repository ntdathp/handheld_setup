# MID360S + FLIR touchscreen GUI

Build instructions for **Jetson / Ubuntu 22.04 / ROS 2 Humble** are in the
[workspace README](../README.md).

Run from the workspace root:

```bash
bash gui/run_capture_gui.sh --demo       # Synthetic data; no sensors or DDS
bash gui/run_capture_gui.sh              # Real sensor control
bash gui/run_capture_gui.sh --fullscreen # Touchscreen
```

The launcher locates the parent `src/` directory, selects a ROS environment,
sources the built workspace and loads its native SDK path. It does not depend
on the laptop username or the original extraction location.

## Controls

- **Start Sensors:** connect the ESP32, confirm its outputs are off, start the
  LiDAR/bridge and Line3-triggered camera, then automatically ARM the clock.
- **Stop Sensors:** ask Yes/No, drain and finalize the active bag while streams
  are live, then send X, wait for acknowledgement and stop the nodes.
- **Record Bag:** record LiDAR points, images, IMU, CameraInfo, camera metadata
  and ESP32 PPS/trigger/status messages.
- **Stop Recording:** ask Yes/No and close the bag, leaving sensors running.
- **Delete Last Bag:** show the full path/duration/size and ask Yes/No before
  permanently deleting the newest GUI-owned recording in the selected folder.

Every confirmation defaults to **No**. Delete is locked during recording and
finalization. Active recording locks and ownership/session checks protect open
and unrelated bags. Closing a running GUI also requests confirmation.

The three cards display received message rates. Recording is enabled only
when all required streams and the expected camera intrinsics are available.

Images and CameraInfo use reliable ROS delivery to preserve full-resolution
camera frames. LiDAR points and IMU retain the sensor-data QoS profile.

## ESP32 hardware triggering

Flash the current [dual-core firmware](../src/livox_flir_sync_ros2/livox_flir_sync/firmware/README.md)
once, then set **Settings → ESP32 USB port** (default `/dev/ttyUSB0`). Close
Arduino Serial Monitor, SpinView and any standalone `run_esp32_sync.sh` session
before using **Start Sensors**. The GUI takes exclusive ownership of the port.

The camera uses **FrameStart / Line3 / RisingEdge**, timed manual exposure,
external triggering and a 40 µs trigger delay. TriggerMode is enabled after all
other feature writes. ARM is sent only after the camera driver confirms that
configuration and starts acquisition. A dedicated USB thread maintains one
heartbeat per second independently of preview rendering and bag writing.
The ESP32 generates **1 Hz PPS**, **10 Hz camera triggers** and GPRMC.

The Capture tab shows clock state, PPS/trigger rates and heartbeat count.
Recording waits for healthy clock events, all sensor streams, CameraInfo and
camera metadata, unique frame/trigger associations and stable GPS/PTP lock. An ESP32 fault, disconnect or event queue overflow stops the
session and marks an open bag partial. Stop Sensors and closing the application
stop pulses before finalizing the bag and closing drivers. If USB failure
prevents X acknowledgement, the GUI reports it; the firmware watchdog is the
fallback. Stop Recording leaves sensors and heartbeats running.

Real bags additionally contain `/sync/pps`, `/sync/trigger`, `/sync/status` and
`/camera/meta`; complete ESP32 event CSVs are saved beside the driver log.
The bundled FLIR driver/messages are required (`bash scripts/build_jetson.sh
--camera source`). Camera clock latch + hardware timestamp + frame identity
select a unique ESP32 trigger; headers for images, CameraInfo and camera metadata
in the GUI bag become trigger + actual TriggerDelay + half exposure. Blackfly S
USB chunk time is exposure end. Live driver topics retain native headers.
`/sync/camera` records original header/hardware times and frame/trigger identities.
No fixed receive-latency subtraction is used. Ambiguous matches or camera resets
prevent recording. ESP32 firmware is unchanged and does not need reflashing.

`/livox/diagnostics` records raw GPS/PTP source, fresh point/IMU evidence, SDK/ROS
counters and UDP/timestamp gaps. Recording waits for stable GPS or PTP on both
streams (driver and GUI each require two seconds), and rejects a mismatched host
/ ESP32 epoch. Loss, stale evidence or a source transition closes a partial bag.
The summary reports `time_lock_verified`, `gps_lock_verified`,
`ptp_lock_verified`, `camera_timestamp_remapped` and `hardware_synchronized` from
the verified recording state. These flags do not measure physical edge quality
or submillisecond host epoch accuracy; the USB Q/R uncertainty is also retained.

A dedicated DDS receiver and bounded disk-writer queue keep preview/disk stalls
out of the IMU receive path. Reliable IMU depth 2048 replaces depth 5. Overflow
and IO errors are explicit partial recordings. `imu_integrity`, ingress/recorder
counters and driver diagnostics expose remaining gaps. Recorder completeness is
separate from sensor continuity. Run `scripts/audit_imu_bag.py /path/to/bag` to
compare header gaps and available SDK/ROS counters; an older bag without those
counters cannot locate the missing samples.

On Jetson, the dependency installer includes `python3-serial`. If opening the
port reports permission denied, add the user to `dialout` and log in again:

```bash
sudo usermod -aG dialout "$USER"
```

The GUI loads the bundled Python protocol directly; the optional PySpin
coordinator package does not need to be built for GUI capture.

![Live hardware-triggered capture](previews/capture_gui_sync_preview.png)

## Camera Tuning

1. Open **Camera Tuning** and select **Start Camera Preview** to run just the
   FLIR camera. The LiDAR is not required for this step.
2. Adjust **Exposure** (10–90000 µs) and **Gain** (0–30 dB) using the sliders
   or number fields. Select **Apply and Save** to change the running camera.
   New values are saved only after fresh camera metadata confirms them.
   Alternatively, select **Auto Tune** to adjust both values and save the
   final confirmed settings automatically.
3. Check the live image, received Hz and centre-area brightness/highlight
   statistics. The preview preserves the image aspect ratio. Preview resizing
   and brightness statistics do not change recorded image data.
4. Select **Stop Camera Preview**, confirm **Yes**, then use **Capture →
   Start Sensors** for LiDAR, camera and IMU recording with the saved settings.

The same tuning controls work while all sensors are running, before recording.
Exposure and gain are locked during bag recording and finalization. Unapplied
camera changes must be applied before starting a bag. **Save Settings** can
also store values while the camera is stopped.

The camera-only preview does not record a bag. The Capture tab continues to
require all four recording streams. Stopping the preview asks Yes/No with
**No** as the default. In demo mode, exposure/gain changes simulate preview
brightness; no camera is accessed.

**Auto Tune** measures the centre half of the image and targets a mean brightness
of 110/255 (±8). It prefers lower gain and limits exposure to 10 ms, adding up to
30 dB of gain when needed. Keep the camera pointed at the scene you plan to
capture. The process normally takes a few seconds and stops after at most ten
adjustments, with a 20-second time limit plus any pending camera response.

Each adjustment is checked against fresh camera metadata. Only the final values
are saved to `capture_gui_settings.json`; exposure and gain stay in manual mode
after Auto Tune finishes, so they remain fixed during bag capture. The saved
values also appear in the bag's `capture_summary.json`. If the scene is outside
the adjustment limits, the GUI reports that the target could not be fully met;
check the image before recording. A camera/stream error or cancelling by stopping
the preview does not save an unfinished adjustment.

Auto Tune and manual controls are disabled while recording or finalizing a bag.
Recording waits until the adjustment has finished. Demo mode simulates the full
adjustment and save workflow without using hardware.

The preview uses `cv_bridge`, NumPy and OpenCV. The Jetson dependency installer
includes these packages. A small JPEG preview is generated at up to 4 Hz while
this tab is visible; full-resolution bag data stays untouched.

![Camera Tuning](previews/camera_tuning_preview.png)

## Optional LiDAR overlay

In **Camera Tuning**, enable **LiDAR Overlay** to project range-coloured points
onto the live image. **Near** and **Far** select the displayed distance interval;
the default is 0.5–10 metres. The vertical **Range (m)** legend uses the same
colours as the points: red is near and blue is far. Distance is the straight-line
range from the LiDAR origin, not just the camera's forward-axis depth.

When using camera preview, enabling this option starts the LiDAR and PointCloud2
bridge separately, without restarting the camera. It uses the IP addresses from
**Settings**. Disabling it stops only the preview-owned LiDAR/bridge and keeps
the camera running. If a PointCloud2 publisher already exists, it is used without
taking ownership. With **Capture → Start Sensors**, overlay toggles only affect
the displayed image; the recording sensor nodes keep running.

Projection uses `config/extrinsic_provisional.yaml`, its explicit
`T_camera_lidar` transform, and the selected camera's raw intrinsics and distortion
model. Camera resolution, intrinsics and frame names must match. The provided
two-scene calibration is provisional; recalibrate if the camera/LiDAR mounting
has changed. The preview labels the calibration status.

Clouds are matched to images by their nearest receive time within 0.25 seconds;
clouds older than 0.5 seconds are hidden. This is an approximate visual check
that does not use trigger timestamps or compensate motion. Camera-only preview
is free-running; keep the rig and scene stationary when checking alignment.
A missing or stale cloud shows a waiting
message while the camera continues to display images. An optional LiDAR startup
failure is reported without stopping the camera.

Only the small JPEG preview is painted. ROS images, clouds and saved bag data
are unchanged, and exposure metering/Auto Tune always use the original image.
Projection is limited to 30000 sampled points per displayed cloud. Demo mode
uses synthetic points and an explicitly labelled demo projection.

![LiDAR overlay and distance legend](previews/camera_lidar_overlay_preview.png)

## Settings and files

Connection settings are saved locally in `gui/capture_gui_settings.json`.
Default recordings go to the workspace's `data/bags/` directory. The GUI uses
MCAP when installed, otherwise SQLite3.

Completed bag names contain local start time and actual recorded duration:

```text
capture_2026-11-23_14-30-05__15.2s/
    capture_2026-11-23_14-30-05__15.2s_0.mcap
    metadata.yaml
    capture_summary.json
```

Actual data-file size is displayed after saving. The summary records message
counts, timing, size and whether the bag is complete or partial.

Demo mode uses synthetic 10 Hz points, 10 Hz 320x240 camera images and 200 Hz
IMU messages. Demo bag names begin with `demo_`. They are for GUI/recorder
testing, not calibration. ROS message and storage libraries are still required.

Start Sensors uses ESP32 hardware triggering. Camera-only preview stays
free-running and does not open or ARM the ESP32. Demo mode never opens serial.

## Appearance

English interface, large touch buttons, UQ purple `#51247A` and light purple
`#962A8B`. Stop/delete controls retain distinct warning colours.

![Capture GUI](previews/capture_gui_preview.png)

## Tests

```bash
bash scripts/test_gui.sh
```

The test suite uses temporary synthetic bags and the Qt offscreen backend.
It does not connect to physical sensors. See `BUILD_VERIFICATION.json` for
the environment and checks performed before packaging.
