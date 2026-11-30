#!/usr/bin/env python3
"""Exercise DDS ingress at 200 Hz IMU + 10 Hz 5 MB images, without hardware.

This reproduces receiver starvation under controlled preview/disk stalls. It is
not a sensor/UDP test and does not identify the loss point in an older bag.
Run after sourcing ROS: python3 scripts/stress_imu_ingress.py --seconds 4
"""
import argparse
import collections
import json
from pathlib import Path
import sys
import threading
import time
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "gui"))
from async_bag_writer import AsyncBagWriter
from ros_ingress import RosIngress


def exercise(mode, seconds):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, Imu

    context = Context()
    rclpy.init(context=context)
    suffix = uuid.uuid4().hex[:8]
    producer = rclpy.create_node("imu_stress_source_" + suffix, context=context)
    receiver = rclpy.create_node("imu_stress_receiver_" + suffix, context=context)
    offered = QoSProfile(depth=2048, reliability=ReliabilityPolicy.RELIABLE)
    imu_pub = producer.create_publisher(Imu, "/stress_" + suffix + "/imu", offered)
    image_pub = producer.create_publisher(Image, "/stress_" + suffix + "/image", 10)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(receiver)
    ingress = RosIngress()
    observed = collections.Counter()
    published = collections.Counter()
    errors = []

    class DiskSink:
        def __init__(self):
            self.path = Path("/tmp/imu-stress-no-bag")
            self.storage = "simulated-disk"
            self.topics = {"imu": "Imu", "image": "Image"}
            self.started = time.monotonic()
            self.summary = {}
            self.owner = threading.get_ident()

        def write(self, topic, payload, timestamp):
            assert threading.get_ident() == self.owner
            if topic == "image":
                time.sleep(.015)
            observed[topic] += 1

        def close(self, reason, complete):
            self.summary.update(complete=complete, stop_reason=reason)
            return self.summary

    sink = DiskSink() if mode == "baseline" else AsyncBagWriter(DiskSink)
    stop_receiver = threading.Event()

    def callback(topic, raw):
        if mode == "baseline":
            sink.write(topic, raw, time.time_ns())
        else:
            ingress.put(topic, raw, time.time_ns())

    requested = (QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
                 if mode == "baseline" else offered)
    imu_sub = receiver.create_subscription(Imu, "/stress_" + suffix + "/imu",
                                          lambda raw: callback("imu", raw), requested, raw=True)
    image_sub = receiver.create_subscription(Image, "/stress_" + suffix + "/image",
                                            lambda raw: callback("image", raw), 10, raw=True)

    def spin():
        try:
            while not stop_receiver.is_set():
                executor.spin_once(timeout_sec=.005)
        except Exception as error:
            errors.append(str(error))

    receiver_thread = None
    if mode != "baseline":
        receiver_thread = threading.Thread(target=spin, name="stress-dds-receiver")
        receiver_thread.start()
    deadline = time.monotonic() + 5
    while imu_pub.get_subscription_count() == 0 or image_pub.get_subscription_count() == 0:
        if time.monotonic() > deadline:
            raise RuntimeError("DDS discovery timed out")
        time.sleep(.01)

    start = time.monotonic() + .1
    finish = start + seconds

    def publish(kind, period):
        try:
            message = Imu() if kind == "imu" else Image(
                height=2048, width=2448, encoding="bayer_rggb8", step=2448,
                data=bytes(2048 * 2448))
            publisher = imu_pub if kind == "imu" else image_pub
            due = start
            while due < finish:
                remaining = due - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                ns = time.time_ns()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(ns, 10**9)
                publisher.publish(message)
                published[kind] += 1
                due += period
        except Exception as error:
            errors.append(str(error))

    producers = [threading.Thread(target=publish, args=("imu", .005)),
                 threading.Thread(target=publish, args=("image", .1))]
    for thread in producers:
        thread.start()
    preview_due = start + .25
    while time.monotonic() < finish + .1:
        if mode == "baseline":
            executor.spin_once(timeout_sec=.005)
        else:
            ingress.raise_if_failed()
            for topic, payload, timestamp in ingress.drain():
                sink.write(topic, payload, timestamp)
            time.sleep(.001)
        if time.monotonic() >= preview_due:
            time.sleep(.05)  # Main worker busy with a preview/poll/command.
            preview_due += .25
    for thread in producers:
        thread.join()
    # Flush DDS and main ingress before measuring the final deficit.
    deadline = time.monotonic() + .5
    while time.monotonic() < deadline:
        if mode == "baseline":
            executor.spin_once(timeout_sec=.005)
        else:
            for topic, payload, timestamp in ingress.drain():
                sink.write(topic, payload, timestamp)
            time.sleep(.001)
    stop_receiver.set()
    if receiver_thread:
        receiver_thread.join(1)
    if mode != "baseline":
        for topic, payload, timestamp in ingress.drain():
            sink.write(topic, payload, timestamp)
        recorder_summary = sink.close()
    else:
        recorder_summary = sink.close("stress_finished", True)
    executor.shutdown()
    receiver.destroy_node()
    producer.destroy_node()
    context.try_shutdown()
    return dict(mode=mode, duration_seconds=seconds, preview_stall_ms=50,
                simulated_image_write_ms=15, published=dict(published), saved=dict(observed),
                imu_deficit=published["imu"] - observed["imu"], errors=errors,
                ingress=ingress.snapshot() if mode != "baseline" else None,
                recorder=recorder_summary.get("recorder"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=4)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    result = {mode: exercise(mode, args.seconds) for mode in ("baseline", "buffered")}
    text = json.dumps(result, indent=2)
    if args.output:
        args.output.write_text(text + "\n")
    print(text)
    if (result["buffered"]["saved"] != result["buffered"]["published"] or
            result["buffered"]["errors"]):
        raise SystemExit(1)
