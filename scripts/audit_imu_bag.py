#!/usr/bin/env python3
"""Audit IMU continuity and available driver counters in an old or new ROS bag.

Uses only the installed ROS Python APIs. Missing samples cannot be recovered,
and old bags without raw packet diagnostics cannot locate the point of loss.
"""
import argparse
import json
from pathlib import Path
import statistics


def quantile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    lo = int(index)
    hi = min(lo + 1, len(ordered) - 1)
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (index - lo)


def analyze(imu, diagnostics, nominal_hz=200.0):
    """imu is (bag_ns,header_ns); diagnostics is (bag_ns,JSON object)."""
    steps = [(b[1] - a[1]) / 1e6 for a, b in zip(imu, imu[1:])]
    period_ms = 1000 / nominal_hz
    span = (imu[-1][1] - imu[0][1]) * 1e-9 if len(imu) > 1 else 0
    report = dict(imu_messages=len(imu), nominal_hz=nominal_hz,
                  header_span_seconds=span,
                  header_rate_hz=(len(imu) - 1) / span if span > 0 else 0,
                  intervals_over_10ms=sum(dt > 10 for dt in steps),
                  intervals_over_20ms=sum(dt > 20 for dt in steps),
                  intervals_over_40ms=sum(dt > 40 for dt in steps),
                  nonmonotonic_timestamps=sum(dt < 0 for dt in steps),
                  duplicate_timestamps=sum(dt == 0 for dt in steps),
                  negative_timestamps=sum(header < 0 for _, header in imu),
                  max_interval_ms=max(steps) if steps else None,
                  median_interval_ms=statistics.median(steps) if steps else None,
                  p99_interval_ms=quantile(steps, .99),
                  nominal_missing_estimate=sum(max(0, round(dt / period_ms) - 1)
                                               for dt in steps if dt > 10),
                  estimate_caveat="A cadence-based estimate, not a measured UDP packet-loss count; no recovery is performed.",
                  driver_diagnostic_messages=len(diagnostics))
    grouped = {}
    for bag_ns, diag in diagnostics:
        for device in diag.get("devices", []):
            stream = device.get("imu", {})
            if stream.get("observed"):
                key = (str(diag.get("driver_session", "unknown")), str(device.get("handle", "unknown")))
                grouped.setdefault(key, []).append((bag_ns, stream))
    comparisons = []
    fields = dict(sdk_imu_packets_delta="packet_count", ros_imu_published_delta="ros_published_count",
                  udp_gap_packets_delta="udp_gap_packets", udp_discontinuities_delta="udp_discontinuities",
                  timestamp_gaps_over_10ms_delta="timestamp_gaps_over_10ms",
                  out_of_order_or_reset_packets_delta="out_of_order_or_reset_packets",
                  duplicate_packets_delta="duplicate_packets")
    for (session, handle), samples in grouped.items():
        first, last = samples[0], samples[-1]
        result = dict(driver_session=session, device_handle=handle, diagnostic_samples=len(samples),
                      diagnostic_interval_seconds=(last[0] - first[0]) * 1e-9,
                      time_types_observed=sorted({item[1].get("time_type") for item in samples
                                                 if item[1].get("time_type") is not None}),
                      bag_imu_between_diagnostics=sum(first[0] <= t <= last[0] for t, _ in imu))
        for target, source in fields.items():
            if source in first[1] and source in last[1]:
                result[target] = int(last[1][source]) - int(first[1][source])
        if "sdk_imu_packets_delta" in result and "ros_imu_published_delta" in result:
            result["sdk_minus_ros_delta"] = result["sdk_imu_packets_delta"] - result["ros_imu_published_delta"]
        if "ros_imu_published_delta" in result:
            result["ros_minus_bag_delta"] = result["ros_imu_published_delta"] - result["bag_imu_between_diagnostics"]
        result["comparison_caveat"] = (
            "Counters are sampled in the driver, while bag timestamps mark receiver callbacks. "
            "First/last diagnostic boundaries, DDS delivery delay, and multi-device topic merging can "
            "shift differences by several samples; negative deltas indicate counter reset or invalid comparison. "
            "UDP gap estimates additionally depend on device frame/counter semantics.")
        comparisons.append(result)
    report["driver_counter_comparisons"] = comparisons
    report["loss_localization"] = (
        "Compare SDK raw packet, ROS published and bag counts together with UDP discontinuities; "
        "differences are evidence with boundary uncertainty, not a hardware fault verdict."
        if comparisons else
        "Cannot localize loss: this bag has no usable raw IMU/driver packet counters.")
    return report


def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    path = Path(path).expanduser().resolve()
    if not path.exists():
        raise FileNotFoundError(path)
    storage = "mcap" if path.suffix == ".mcap" or (path.is_dir() and any(path.glob("*.mcap"))) else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    topics = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
    selected = [name for name in ("/livox/imu", "/livox/diagnostics") if name in topics]
    if "/livox/imu" not in selected:
        raise ValueError("Bag does not contain /livox/imu")
    reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
    imu, diagnostics = [], []
    while reader.has_next():
        topic, raw, bag_ns = reader.read_next()
        if topic == "/livox/imu":
            message = deserialize_message(raw, Imu)
            imu.append((bag_ns, int(message.header.stamp.sec) * 10**9 + int(message.header.stamp.nanosec)))
        else:
            diagnostics.append((bag_ns, json.loads(deserialize_message(raw, String).data)))
    return imu, diagnostics


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="ROS bag directory or single MCAP")
    parser.add_argument("--nominal-hz", type=float, default=200)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.nominal_hz <= 0:
        parser.error("--nominal-hz must be positive")
    imu, diagnostics = read_bag(args.bag)
    report = dict(bag=str(args.bag.resolve()), **analyze(imu, diagnostics, args.nominal_hz))
    output = json.dumps(report, indent=2)
    if args.output:
        args.output.write_text(output + "\n")
    print(output)
