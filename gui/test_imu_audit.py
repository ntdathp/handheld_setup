import importlib.util
from pathlib import Path
import unittest

SPEC = importlib.util.spec_from_file_location(
    "audit_imu_bag", Path(__file__).resolve().parents[1] / "scripts/audit_imu_bag.py")
audit = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)


class ImuBagAuditTests(unittest.TestCase):
    def test_old_bag_reports_gap_without_claiming_loss_location(self):
        samples = [(ns, ns) for ns in (0, 5_000_000, 10_000_000, 35_000_000)]
        result = audit.analyze(samples, [])
        self.assertEqual(result["imu_messages"], 4)
        self.assertEqual(result["intervals_over_20ms"], 1)
        self.assertEqual(result["nominal_missing_estimate"], 4)
        self.assertIn("Cannot localize", result["loss_localization"])

    def test_driver_counts_are_compared_per_session_with_boundary_caveat(self):
        def diagnostic(session, raw, published):
            return dict(driver_session=session, devices=[dict(handle=7, imu=dict(
                observed=True, time_type=2, packet_count=raw,
                ros_published_count=published, udp_gap_packets=0))])
        samples = [(ns, ns) for ns in (0, 5_000_000, 10_000_000, 35_000_000)]
        diagnostics = [(0, diagnostic("first", 100, 99)),
                       (35_000_000, diagnostic("first", 108, 107)),
                       (40_000_000, diagnostic("restart", 1, 1))]
        result = audit.analyze(samples, diagnostics)
        first, restart = result["driver_counter_comparisons"]
        self.assertEqual(first["sdk_imu_packets_delta"], 8)
        self.assertEqual(first["ros_minus_bag_delta"], 4)
        self.assertIn("boundaries", first["comparison_caveat"])
        self.assertEqual(restart["sdk_imu_packets_delta"], 0)


if __name__ == "__main__":
    unittest.main()
