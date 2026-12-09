#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <mavlink/v2.0/ardupilotmega/mavlink.h>

#include "ardurover_ekf_adapter/ekf_health.hpp"

namespace ardurover_ekf_adapter
{

template<typename PayloadContainer>
inline bool decode_ekf_status_report(
  uint8_t magic, uint8_t payload_len, const PayloadContainer & payload64,
  Sample & sample)
{
  // EKF_STATUS_REPORT flags occupy bytes 20..21. MAVLink 2 may truncate a
  // zero high byte, so len=21 is valid and reconstructs flags[15:8] as zero.
  constexpr uint8_t required_visible_bytes = 21U;
  if (magic != MAVLINK_STX || payload_len < required_visible_bytes ||
    payload_len > MAVLINK_MSG_ID_EKF_STATUS_REPORT_LEN)
  {
    return false;
  }
  const std::size_t required_words =
    (static_cast<std::size_t>(payload_len) + 7U) / 8U;
  if (payload64.size() < required_words ||
    payload64.size() > (MAVLINK_MAX_PAYLOAD_LEN + 7U) / 8U)
  {
    return false;
  }

  mavlink_message_t wire{};
  wire.magic = magic;
  wire.len = payload_len;
  wire.msgid = MAVLINK_MSG_ID_EKF_STATUS_REPORT;
  auto * payload = reinterpret_cast<uint8_t *>(wire.payload64);
  for (std::size_t byte_index = 0; byte_index < payload_len; ++byte_index) {
    const auto word = payload64[byte_index / 8U];
    payload[byte_index] = static_cast<uint8_t>(
      (word >> (8U * (byte_index % 8U))) & 0xffU);
  }
  // wire is zero-initialized, which is the MAVLink 2 trailing-zero
  // reconstruction required by the generated dialect decoder.
  mavlink_ekf_status_report_t decoded{};
  mavlink_msg_ekf_status_report_decode(&wire, &decoded);
  sample.flags = decoded.flags;
  sample.velocity_variance = decoded.velocity_variance;
  sample.pos_horiz_variance = decoded.pos_horiz_variance;
  sample.pos_vert_variance = decoded.pos_vert_variance;
  sample.compass_variance = decoded.compass_variance;
  sample.terrain_alt_variance = decoded.terrain_alt_variance;
  sample.airspeed_variance = decoded.airspeed_variance;
  return true;
}

}  // namespace ardurover_ekf_adapter
