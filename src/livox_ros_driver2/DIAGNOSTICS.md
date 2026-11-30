# Raw timing and packet diagnostics

The ROS 2 driver publishes `/livox/diagnostics` (`std_msgs/msg/String`) at 10 Hz.
The JSON preserves the raw packet source mode even when the existing driver uses
the host clock as a fallback for ordinary cloud/IMU ROS header timestamps.

`schema_version` is `1`. `driver_session` identifies the driver process instance;
`sequence` increments for each diagnostic snapshot. `published_unix_ns` is the
host wall-clock publication time. `devices` is an array keyed by numeric `handle`.
Each device has independent `points` and `imu` objects:

| Field | Meaning |
| --- | --- |
| `observed`, `packet_count` | Whether the SDK callback has seen this stream, and cumulative raw packet arrivals |
| `time_type` | Raw Livox value: `0` unsynchronized, `1` PTP/gPTP, `2` GPS; other values are unknown |
| `raw_timestamp_ns` | Last packet timestamp, unchanged from its raw eight-byte field |
| `host_receive_unix_ns` | Host wall-clock time at the SDK callback |
| `age_seconds` | Monotonic age of that last callback, or `-1` before any callback |
| `lock_duration_seconds` | Continuous duration of the current GPS/PTP source; zero when stale for 0.5 s |
| `time_type_changes`, `no_sync_packets` | Cumulative observed source transitions and packets without GPS/PTP |
| `timestamp_nonmonotonic` | Non-increasing timestamps within the same source mode |
| `max_timestamp_step_ns`, `timestamp_gaps_over_10ms` | Largest positive same-mode step and number above 10 ms |
| `last_udp_cnt`, `last_frame_cnt` | Raw counter values for independent inspection |
| `udp_discontinuities`, `udp_gap_packets` | Forward counter gaps and the sum of skipped counter values, excluding recognized resets |
| `duplicate_packets` | Same counter and raw timestamp as the previous packet |
| `out_of_order_or_reset_packets` | Backwards/ambiguous counter changes, not an asserted loss count |
| `udp_counter_resets` | Counter resets at zero or changed frame boundaries |
| `ros_published_count`, `last_ros_timestamp_ns` | Successful driver ROS publish calls and last message stamp |

Source transitions, timestamp rollback/duplicates, and a callback gap of at least
0.5 s restart the continuous lock duration. Both streams must independently show
fresh packets with the expected source mode; a cloud stream alone is insufficient
evidence for the IMU. An application must also check that the raw epoch agrees
with its intended reference. Type `2` indicates the device selected GPS mode, not
that an external reference's physical wiring or absolute timing was measured.

The raw callback is upstream of driver queues and DDS. For IMU, compare changes
in `packet_count`, `ros_published_count`, application receipt count and bag write
count over the same interval to locate missing data. Cloud raw packets and ROS
messages have different units: many raw point packets make one ROS cloud frame.
`timestamp_gaps_over_10ms` is observational and does not assume a configured IMU
rate; use the actual device rate when estimating missing samples.

UDP counters are diagnostic evidence, **not an exact dropped-sample count**.
The MID360 protocol resets `udp_cnt` to zero at a cloud frame boundary and marks
`frame_cnt` invalid in non-repeating scan mode. This implementation recognizes
normal uint16 wrap, zero/frame resets, duplicates and backwards changes; missing
entire frames and some resets/reordering remain ambiguous. Preserve the raw
counter fields when investigating unusual firmware behavior.

The counter and timestamp definitions are from the
[official MID360 communication protocol](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md).

Run the focused test after building with `BUILD_TESTING=ON`:

```bash
ctest --test-dir build/livox_ros_driver2 -R '^packet_diagnostics$' --output-on-failure
```
