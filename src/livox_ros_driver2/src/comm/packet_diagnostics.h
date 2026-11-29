// Copyright 2026. SPDX-License-Identifier: MIT
#ifndef LIVOX_DRIVER_PACKET_DIAGNOSTICS_H_
#define LIVOX_DRIVER_PACKET_DIAGNOSTICS_H_

#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <sstream>
#include <string>

namespace livox_ros {

inline uint64_t DiagnosticSteadyNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline uint64_t DiagnosticUnixNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// Raw SDK callback evidence. ROS message stamps may instead contain a host-clock
// fallback, so source mode and raw timestamps must be retained independently.
struct StreamDiagnostics {
  bool observed = false;
  uint8_t time_type = 0;
  uint64_t packet_count = 0;
  uint64_t raw_timestamp_ns = 0;
  uint64_t host_receive_unix_ns = 0;
  uint64_t receive_steady_ns = 0;
  uint64_t lock_start_ns = 0;
  uint64_t time_type_changes = 0;
  uint64_t no_sync_packets = 0;
  uint64_t timestamp_nonmonotonic = 0;
  uint64_t max_timestamp_step_ns = 0;
  uint64_t timestamp_gaps_over_10ms = 0;
  uint64_t udp_discontinuities = 0;
  uint64_t udp_gap_packets = 0;
  uint64_t duplicate_packets = 0;
  uint64_t out_of_order_or_reset_packets = 0;
  uint64_t udp_counter_resets = 0;
  uint16_t last_udp_cnt = 0;
  uint8_t last_frame_cnt = 0;
  uint64_t ros_published_count = 0;
  uint64_t last_ros_timestamp_ns = 0;

  void Observe(uint8_t source, uint64_t stamp, uint16_t udp, uint8_t frame,
               uint64_t steady_ns, uint64_t unix_ns) {
    const bool synced = source == 1 || source == 2;
    const bool same_source = observed && source == time_type;
    const bool discontinuous = observed && (steady_ns < receive_steady_ns ||
      steady_ns - receive_steady_ns >= 500000000ULL);
    if (!same_source || discontinuous || (observed && stamp <= raw_timestamp_ns)) {
      lock_start_ns = synced ? steady_ns : 0;
    }
    if (observed) {
      if (!same_source) ++time_type_changes;
      if (same_source && stamp <= raw_timestamp_ns) ++timestamp_nonmonotonic;
      if (same_source && stamp > raw_timestamp_ns) {
        const uint64_t delta_ns = stamp - raw_timestamp_ns;
        if (delta_ns > max_timestamp_step_ns) max_timestamp_step_ns = delta_ns;
        if (delta_ns > 10000000ULL) ++timestamp_gaps_over_10ms;
      }
      const uint16_t delta = static_cast<uint16_t>(udp - last_udp_cnt);
      // MID360 udp_cnt resets to zero at a cloud frame boundary; frame_cnt
      // itself is invalid in non-repeating scan mode. Never count a reset as
      // 65535 lost packets. These are estimates, not an exact loss counter.
      if (udp == last_udp_cnt && stamp == raw_timestamp_ns) {
        ++duplicate_packets;
      } else if (delta == 1) {
        // Includes the uint16 counter wrap 65535 -> 0.
      } else if (udp == 0 || frame != last_frame_cnt) {
        ++udp_counter_resets;
      } else if (delta > 1 && delta < 32768) {
        ++udp_discontinuities;
        udp_gap_packets += delta - 1;
      } else {
        ++out_of_order_or_reset_packets;
      }
    }
    observed = true;
    time_type = source;
    raw_timestamp_ns = stamp;
    host_receive_unix_ns = unix_ns;
    receive_steady_ns = steady_ns;
    last_udp_cnt = udp;
    last_frame_cnt = frame;
    ++packet_count;
    if (!synced) ++no_sync_packets;
  }

  void WriteJson(std::ostream &out, uint64_t now) const {
    const double age = !observed || now < receive_steady_ns ? -1.0 :
      static_cast<double>(now - receive_steady_ns) * 1e-9;
    const bool locked = observed && (time_type == 1 || time_type == 2) &&
      age >= 0 && age < 0.5 && now >= lock_start_ns;
    const double duration = locked ? static_cast<double>(now - lock_start_ns) * 1e-9 : 0.0;
    out << "{\"observed\":" << (observed ? "true" : "false")
        << ",\"packet_count\":" << packet_count
        << ",\"time_type\":" << static_cast<unsigned>(time_type)
        << ",\"raw_timestamp_ns\":" << raw_timestamp_ns
        << ",\"host_receive_unix_ns\":" << host_receive_unix_ns
        << ",\"age_seconds\":" << age
        << ",\"lock_duration_seconds\":" << duration
        << ",\"time_type_changes\":" << time_type_changes
        << ",\"no_sync_packets\":" << no_sync_packets
        << ",\"timestamp_nonmonotonic\":" << timestamp_nonmonotonic
        << ",\"max_timestamp_step_ns\":" << max_timestamp_step_ns
        << ",\"timestamp_gaps_over_10ms\":" << timestamp_gaps_over_10ms
        << ",\"last_udp_cnt\":" << last_udp_cnt
        << ",\"last_frame_cnt\":" << static_cast<unsigned>(last_frame_cnt)
        << ",\"udp_discontinuities\":" << udp_discontinuities
        << ",\"udp_gap_packets\":" << udp_gap_packets
        << ",\"duplicate_packets\":" << duplicate_packets
        << ",\"out_of_order_or_reset_packets\":" << out_of_order_or_reset_packets
        << ",\"udp_counter_resets\":" << udp_counter_resets
        << ",\"ros_published_count\":" << ros_published_count
        << ",\"last_ros_timestamp_ns\":" << last_ros_timestamp_ns << "}";
  }
};

class PacketDiagnostics {
 public:
  PacketDiagnostics() : session_(std::to_string(DiagnosticUnixNs()) + "-" +
                                std::to_string(DiagnosticSteadyNs())) {}

  void Observe(uint32_t handle, bool imu, uint8_t source, uint64_t stamp,
               uint16_t udp, uint8_t frame, uint64_t steady_ns, uint64_t unix_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto &device = devices_[handle];
    (imu ? device.imu : device.points).Observe(source, stamp, udp, frame, steady_ns, unix_ns);
  }

  void Published(uint32_t handle, bool imu, uint64_t stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto &device = devices_[handle];
    auto &stream = imu ? device.imu : device.points;
    ++stream.ros_published_count;
    stream.last_ros_timestamp_ns = stamp;
  }

  std::string Json(uint64_t now, uint64_t unix_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream out;
    out.precision(12);
    out << "{\"schema_version\":1,\"driver_session\":\"" << session_
        << "\",\"sequence\":" << ++sequence_
        << ",\"published_unix_ns\":" << unix_ns << ",\"devices\":[";
    bool comma = false;
    for (const auto &entry : devices_) {
      if (comma) out << ',';
      comma = true;
      out << "{\"handle\":" << entry.first << ",\"points\":";
      entry.second.points.WriteJson(out, now);
      out << ",\"imu\":";
      entry.second.imu.WriteJson(out, now);
      out << '}';
    }
    out << "]}";
    return out.str();
  }

 private:
  struct Device { StreamDiagnostics points; StreamDiagnostics imu; };
  std::mutex mutex_;
  std::map<uint32_t, Device> devices_;
  std::string session_;
  uint64_t sequence_ = 0;
};

}  // namespace livox_ros
#endif  // LIVOX_DRIVER_PACKET_DIAGNOSTICS_H_
