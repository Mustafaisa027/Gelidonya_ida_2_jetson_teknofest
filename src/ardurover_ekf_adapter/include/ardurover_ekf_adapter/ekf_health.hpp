#pragma once

#include <cmath>
#include <cstdint>
#include <string>

namespace ardurover_ekf_adapter
{

constexpr uint16_t AP_EKF_ATTITUDE = 1U;
constexpr uint16_t AP_EKF_VELOCITY_HORIZ = 2U;
constexpr uint16_t AP_EKF_POS_HORIZ_ABS = 16U;
constexpr uint16_t AP_EKF_CONST_POS_MODE = 128U;
constexpr uint16_t AP_EKF_PRED_POS_HORIZ_ABS = 512U;
constexpr uint16_t AP_EKF_UNINITIALIZED = 1024U;
constexpr uint16_t AP_EKF_GPS_GLITCHING = 32768U;
constexpr uint16_t REQUIRED_FLAGS =
  AP_EKF_ATTITUDE | AP_EKF_VELOCITY_HORIZ | AP_EKF_POS_HORIZ_ABS |
  AP_EKF_PRED_POS_HORIZ_ABS;
constexpr uint16_t REJECT_FLAGS =
  AP_EKF_CONST_POS_MODE | AP_EKF_UNINITIALIZED | AP_EKF_GPS_GLITCHING;

struct Sample
{
  uint16_t flags{};
  float velocity_variance{};
  float pos_horiz_variance{};
  float pos_vert_variance{};
  float compass_variance{};
  float terrain_alt_variance{};
  float airspeed_variance{};
};

struct Health
{
  bool available{false};
  bool healthy{false};
  bool fresh{false};
  bool degraded{false};
  double age_s{INFINITY};
  std::string reason{"estimator_never_received"};
};

inline std::string validate_frame(
  uint32_t msgid, uint8_t sysid, uint8_t compid, uint8_t framing_status,
  uint8_t payload_len, uint8_t expected_sysid, uint8_t expected_compid,
  uint8_t framing_ok, bool decode_ok)
{
  if (msgid != 193U) {return "not_ekf_status_report";}
  if (sysid != expected_sysid) {return "estimator_wrong_system";}
  if (compid != expected_compid) {return "estimator_wrong_component";}
  if (framing_status != framing_ok) {return "estimator_bad_framing";}
  // MAVLink 2 may remove the zero high byte of flags at offset 21.
  if (payload_len < 21U || !decode_ok) {return "estimator_decode_error";}
  return "";
}

inline Health evaluate(
  const Sample * sample, double age_s, double timeout_s, float hard_limit)
{
  Health out;
  out.age_s = age_s;
  if (sample == nullptr) {
    return out;
  }
  if (!std::isfinite(age_s) || age_s < 0.0 || age_s > timeout_s) {
    out.reason = "estimator_stale";
    return out;
  }
  out.fresh = true;
  if (!std::isfinite(sample->velocity_variance) ||
    !std::isfinite(sample->pos_horiz_variance) ||
    !std::isfinite(sample->compass_variance))
  {
    out.reason = "estimator_nonfinite_variance";
    return out;
  }
  out.available = true;
  if ((sample->flags & AP_EKF_ATTITUDE) == 0U) {
    out.reason = "ekf_attitude_invalid";
  } else if ((sample->flags & AP_EKF_VELOCITY_HORIZ) == 0U) {
    out.reason = "ekf_horizontal_velocity_invalid";
  } else if ((sample->flags & AP_EKF_POS_HORIZ_ABS) == 0U) {
    out.reason = "ekf_absolute_position_invalid";
  } else if ((sample->flags & AP_EKF_PRED_POS_HORIZ_ABS) == 0U) {
    out.reason = "ekf_predicted_position_invalid";
  } else if ((sample->flags & AP_EKF_CONST_POS_MODE) != 0U) {
    out.reason = "ekf_constant_position_mode";
  } else if ((sample->flags & AP_EKF_UNINITIALIZED) != 0U) {
    out.reason = "ekf_uninitialized";
  } else if ((sample->flags & AP_EKF_GPS_GLITCHING) != 0U) {
    out.reason = "ekf_gps_glitching";
  } else if (sample->velocity_variance >= hard_limit) {
    out.reason = "ekf_velocity_variance_high";
  } else if (sample->pos_horiz_variance >= hard_limit) {
    out.reason = "ekf_horizontal_position_variance_high";
  } else if (sample->compass_variance >= hard_limit) {
    out.reason = "ekf_compass_variance_high";
  } else {
    out.healthy = true;
    out.degraded = sample->velocity_variance >= 0.5F ||
      sample->pos_horiz_variance >= 0.5F || sample->compass_variance >= 0.5F;
    out.reason = out.degraded ? "estimator_degraded" : "";
  }
  return out;
}

}  // namespace ardurover_ekf_adapter
