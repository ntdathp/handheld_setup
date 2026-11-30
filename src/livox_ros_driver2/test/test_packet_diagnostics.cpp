// Copyright 2026. SPDX-License-Identifier: MIT
#include "comm/packet_diagnostics.h"
#include "rapidjson/document.h"
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>

static void Check(bool value, const char *description) {
  if (!value) {
    std::cerr << "FAILED: " << description << '\n';
    std::exit(1);
  }
}

int main() {
  using livox_ros::StreamDiagnostics;
  const uint64_t second = 1000000000ULL;
  StreamDiagnostics stream;
  stream.Observe(2, 1795875113700000000ULL, 65535, 255, second, 2 * second);
  stream.Observe(2, 1795875113705000000ULL, 0, 255, second + 5000000, 2 * second);
  Check(stream.udp_discontinuities == 0 && stream.udp_counter_resets == 0,
    "16-bit wrap is continuous");
  stream.Observe(2, 1795875113710000000ULL, 3, 255, second + 10000000, 2 * second);
  Check(stream.udp_gap_packets == 2 && stream.udp_discontinuities == 1,
    "forward counter gap is counted");
  stream.Observe(2, 1795875113715000000ULL, 0, 0, second + 15000000, 2 * second);
  Check(stream.udp_counter_resets == 1 && stream.udp_gap_packets == 2,
    "frame reset does not become thousands of false drops");
  stream.Observe(2, 1795875113715000000ULL, 0, 0, second + 20000000, 2 * second);
  Check(stream.duplicate_packets == 1 && stream.timestamp_nonmonotonic == 1,
    "duplicate packet is observable and breaks continuous lock");
  Check(stream.lock_start_ns == second + 20000000, "duplicate resets lock duration");
  stream.Observe(1, 1795875113725000000ULL, 8, 0, second + 25000000, 2 * second);
  Check(stream.time_type_changes == 1 && stream.lock_start_ns == second + 25000000,
    "GPS to PTP transition resets lock duration");
  stream.Observe(1, 1795875113730000000ULL, 2, 0, second + 30000000, 2 * second);
  Check(stream.out_of_order_or_reset_packets == 1, "backwards counter is not an exact loss");
  stream.Observe(1, 1795875114730000000ULL, 3, 0, 2 * second, 3 * second);
  Check(stream.lock_start_ns == 2 * second, "receive gap resets lock duration");
  std::ostringstream stale;
  stream.WriteJson(stale, 3 * second);
  rapidjson::Document doc;
  doc.Parse(stale.str().c_str());
  Check(!doc.HasParseError() && doc["lock_duration_seconds"].GetDouble() == 0.0,
    "stale packet cannot report lock duration");
  stream.Observe(0, 5500000, 4, 0, 3 * second, 4 * second);
  Check(stream.no_sync_packets == 1 && stream.time_type_changes == 2,
    "no-sync mode remains explicit");

  livox_ros::PacketDiagnostics diagnostics;
  const uint64_t epoch = 1795875113700000000ULL;
  diagnostics.Observe(42, true, 2, epoch, 1, 0, second, epoch);
  diagnostics.Published(42, true, epoch);
  diagnostics.Observe(43, false, 0, 13, 1, 0, second, epoch);
  doc.Parse(diagnostics.Json(second + 100000000, epoch).c_str());
  Check(!doc.HasParseError() && doc["schema_version"].GetInt() == 1,
    "diagnostic JSON parses");
  Check(doc["devices"].Size() == 2 && doc["sequence"].GetUint64() == 1,
    "devices tracked independently");
  const auto &imu = doc["devices"][0]["imu"];
  Check(imu["raw_timestamp_ns"].GetUint64() == epoch,
    "64-bit raw timestamp survives JSON exactly");
  Check(imu["ros_published_count"].GetUint64() == 1 &&
    !doc["devices"][0]["points"]["observed"].GetBool(),
    "raw arrivals and ROS publications counted separately by stream");
  const std::string session = doc["driver_session"].GetString();
  doc.Parse(diagnostics.Json(second + 200000000, epoch).c_str());
  Check(session == doc["driver_session"].GetString() && doc["sequence"].GetUint64() == 2,
    "driver session stable and diagnostic sequence advances");
  livox_ros::PacketDiagnostics other;
  rapidjson::Document other_doc;
  other_doc.Parse(other.Json(second, epoch).c_str());
  Check(session != other_doc["driver_session"].GetString(), "new driver instance changes session");

  std::vector<std::thread> writers;
  for (uint32_t id = 1; id <= 4; ++id) {
    writers.emplace_back([id, &diagnostics]() {
      for (uint16_t i = 0; i < 1000; ++i) {
        diagnostics.Observe(id, true, 2, 1000000ULL * (i + 1), i, 0,
          1000000ULL * (i + 1), 1000000ULL * (i + 1));
      }
    });
  }
  for (auto &writer : writers) writer.join();
  doc.Parse(diagnostics.Json(1000000000, epoch).c_str());
  for (rapidjson::SizeType i = 0; i < 4; ++i) {
    Check(doc["devices"][i]["imu"]["packet_count"].GetUint64() == 1000,
      "concurrent per-device callback counters are not lost");
  }
  std::cout << "Packet diagnostics: transitions, freshness, counter resets/wrap, JSON, and concurrency passed\n";
}
