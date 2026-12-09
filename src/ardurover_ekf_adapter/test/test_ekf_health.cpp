#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include <mavlink/v2.0/ardupilotmega/mavlink.h>

#include "ardurover_ekf_adapter/ekf_health.hpp"
#include "ardurover_ekf_adapter/mavlink_decode.hpp"

using ardurover_ekf_adapter::AP_EKF_ATTITUDE;
using ardurover_ekf_adapter::AP_EKF_CONST_POS_MODE;
using ardurover_ekf_adapter::AP_EKF_GPS_GLITCHING;
using ardurover_ekf_adapter::AP_EKF_POS_HORIZ_ABS;
using ardurover_ekf_adapter::AP_EKF_PRED_POS_HORIZ_ABS;
using ardurover_ekf_adapter::AP_EKF_UNINITIALIZED;
using ardurover_ekf_adapter::AP_EKF_VELOCITY_HORIZ;
using ardurover_ekf_adapter::REQUIRED_FLAGS;
using ardurover_ekf_adapter::Sample;
using ardurover_ekf_adapter::evaluate;
using ardurover_ekf_adapter::decode_ekf_status_report;
using ardurover_ekf_adapter::validate_frame;

static Sample healthy_sample()
{
  return Sample{REQUIRED_FLAGS, 0.2F, 0.2F, 0.2F, 0.2F, 0.2F, 0.0F};
}

TEST(EkfHealth, NoMessageIsUnavailable)
{
  const auto h = evaluate(nullptr, INFINITY, 1.5, 0.8F);
  EXPECT_FALSE(h.available); EXPECT_FALSE(h.healthy);
  EXPECT_EQ(h.reason, "estimator_never_received");
}

TEST(EkfHealth, FreshHealthyMessage)
{
  auto s = healthy_sample(); const auto h = evaluate(&s, 0.1, 1.5, 0.8F);
  EXPECT_TRUE(h.available); EXPECT_TRUE(h.healthy); EXPECT_TRUE(h.fresh);
}

TEST(EkfHealth, StaleMessageIsUnavailable)
{
  auto s = healthy_sample(); const auto h = evaluate(&s, 1.5001, 1.5, 0.8F);
  EXPECT_FALSE(h.available); EXPECT_EQ(h.reason, "estimator_stale");
}

TEST(EkfFrame, RejectsWrongSystemComponentFramingAndDecode)
{
  EXPECT_EQ(validate_frame(193, 2, 1, 1, 22, 1, 1, 1, true), "estimator_wrong_system");
  EXPECT_EQ(validate_frame(193, 1, 2, 1, 22, 1, 1, 1, true), "estimator_wrong_component");
  EXPECT_EQ(validate_frame(193, 1, 1, 2, 22, 1, 1, 1, true), "estimator_bad_framing");
  EXPECT_EQ(validate_frame(193, 1, 1, 1, 20, 1, 1, 1, true), "estimator_decode_error");
  EXPECT_EQ(validate_frame(193, 1, 1, 1, 21, 1, 1, 1, true), "");
  EXPECT_EQ(validate_frame(193, 1, 1, 1, 22, 1, 1, 1, false), "estimator_decode_error");
}

class FlagFailure : public testing::TestWithParam<std::pair<uint16_t, const char *>> {};
TEST_P(FlagFailure, IsUnhealthy)
{
  auto s = healthy_sample(); s.flags &= ~GetParam().first;
  const auto h = evaluate(&s, 0.0, 1.5, 0.8F);
  EXPECT_TRUE(h.available); EXPECT_FALSE(h.healthy); EXPECT_EQ(h.reason, GetParam().second);
}
INSTANTIATE_TEST_SUITE_P(RequiredFlags, FlagFailure, testing::Values(
  std::make_pair(AP_EKF_ATTITUDE, "ekf_attitude_invalid"),
  std::make_pair(AP_EKF_VELOCITY_HORIZ, "ekf_horizontal_velocity_invalid"),
  std::make_pair(AP_EKF_POS_HORIZ_ABS, "ekf_absolute_position_invalid"),
  std::make_pair(AP_EKF_PRED_POS_HORIZ_ABS, "ekf_predicted_position_invalid")));

class RejectFlag : public testing::TestWithParam<std::pair<uint16_t, const char *>> {};
TEST_P(RejectFlag, IsUnhealthy)
{
  auto s = healthy_sample(); s.flags |= GetParam().first;
  const auto h = evaluate(&s, 0.0, 1.5, 0.8F);
  EXPECT_TRUE(h.available); EXPECT_FALSE(h.healthy); EXPECT_EQ(h.reason, GetParam().second);
}
INSTANTIATE_TEST_SUITE_P(RejectFlags, RejectFlag, testing::Values(
  std::make_pair(AP_EKF_CONST_POS_MODE, "ekf_constant_position_mode"),
  std::make_pair(AP_EKF_UNINITIALIZED, "ekf_uninitialized"),
  std::make_pair(AP_EKF_GPS_GLITCHING, "ekf_gps_glitching")));

TEST(EkfHealth, VarianceLimitsAndNonFiniteFailClosed)
{
  auto s = healthy_sample();
  s.velocity_variance = 0.8F;
  EXPECT_EQ(evaluate(&s, 0, 1.5, 0.8F).reason, "ekf_velocity_variance_high");
  s = healthy_sample(); s.pos_horiz_variance = 0.8F;
  EXPECT_EQ(evaluate(&s, 0, 1.5, 0.8F).reason, "ekf_horizontal_position_variance_high");
  s = healthy_sample(); s.compass_variance = 0.8F;
  EXPECT_EQ(evaluate(&s, 0, 1.5, 0.8F).reason, "ekf_compass_variance_high");
  s = healthy_sample(); s.velocity_variance = std::numeric_limits<float>::quiet_NaN();
  const auto h = evaluate(&s, 0, 1.5, 0.8F);
  EXPECT_FALSE(h.available); EXPECT_EQ(h.reason, "estimator_nonfinite_variance");
}

TEST(EkfHealth, ReportsDegradedBelowHardLimit)
{
  auto s = healthy_sample(); s.compass_variance = 0.5F;
  const auto h = evaluate(&s, 0, 1.5, 0.8F);
  EXPECT_TRUE(h.healthy); EXPECT_TRUE(h.degraded);
}

TEST(EkfHealth, RecoversUnhealthyAndUnavailableToHealthy)
{
  auto bad = healthy_sample(); bad.flags |= AP_EKF_GPS_GLITCHING;
  EXPECT_FALSE(evaluate(&bad, 0, 1.5, 0.8F).healthy);
  auto good = healthy_sample(); EXPECT_TRUE(evaluate(&good, 0, 1.5, 0.8F).healthy);
  EXPECT_FALSE(evaluate(nullptr, INFINITY, 1.5, 0.8F).available);
  EXPECT_TRUE(evaluate(&good, 0, 1.5, 0.8F).healthy);
}

TEST(EkfDecode, UsesGeneratedArduPilotDecoder)
{
  mavlink_message_t wire{};
  mavlink_msg_ekf_status_report_pack(
    1, 1, &wire, REQUIRED_FLAGS, 0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 0.6F);
  mavlink_ekf_status_report_t decoded{};
  mavlink_msg_ekf_status_report_decode(&wire, &decoded);
  EXPECT_EQ(decoded.flags, REQUIRED_FLAGS);
  EXPECT_FLOAT_EQ(decoded.velocity_variance, 0.1F);
  EXPECT_FLOAT_EQ(decoded.pos_horiz_variance, 0.2F);
  EXPECT_FLOAT_EQ(decoded.compass_variance, 0.4F);
}

TEST(EkfDecode, DecodesLiveMavlink2TruncatedFixture)
{
  const std::vector<uint64_t> payload{
    4232814381877952512ULL, 4271071103963932374ULL, 717259538432ULL};
  Sample sample{};
  ASSERT_TRUE(decode_ekf_status_report(MAVLINK_STX, 21, payload, sample));
  EXPECT_EQ(sample.flags, 167U);
  EXPECT_NEAR(sample.pos_horiz_variance, 0.0014494137F, 1e-9F);
  EXPECT_NEAR(sample.pos_vert_variance, 0.0006891316F, 1e-9F);
  EXPECT_NEAR(sample.compass_variance, 0.0030196034F, 1e-9F);
  const auto health = evaluate(&sample, 0.0, 1.5, 0.8F);
  EXPECT_TRUE(health.available);
  EXPECT_FALSE(health.healthy);
  EXPECT_EQ(health.reason, "ekf_absolute_position_invalid");
}

static std::vector<uint64_t> payload_words(const mavlink_message_t & message)
{
  std::vector<uint64_t> words((message.len + 7U) / 8U, 0U);
  const auto * bytes = reinterpret_cast<const uint8_t *>(message.payload64);
  for (std::size_t i = 0; i < message.len; ++i) {
    words[i / 8U] |= static_cast<uint64_t>(bytes[i]) << (8U * (i % 8U));
  }
  return words;
}

TEST(EkfDecode, FullLengthHealthyAndGpsGlitchFixtures)
{
  for (const auto flags : {static_cast<uint16_t>(831U), static_cast<uint16_t>(33599U)}) {
    mavlink_message_t wire{};
    mavlink_msg_ekf_status_report_pack(
      1, 1, &wire, flags, 0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 0.6F);
    Sample sample{};
    ASSERT_TRUE(decode_ekf_status_report(MAVLINK_STX, wire.len, payload_words(wire), sample));
    EXPECT_EQ(sample.flags, flags);
    const auto health = evaluate(&sample, 0.0, 1.5, 0.8F);
    EXPECT_EQ(health.healthy, flags == 831U);
    if (flags == 33599U) {EXPECT_EQ(health.reason, "ekf_gps_glitching");}
  }
}

TEST(EkfDecode, MalformedPayloadFailsClosed)
{
  Sample sample{};
  EXPECT_FALSE(decode_ekf_status_report(
    MAVLINK_STX, 20, std::vector<uint64_t>{0, 0, 0}, sample));
  EXPECT_FALSE(decode_ekf_status_report(
    MAVLINK_STX, 21, std::vector<uint64_t>{0, 0}, sample));
  EXPECT_FALSE(decode_ekf_status_report(
    0xfe, 21, std::vector<uint64_t>{0, 0, 0}, sample));
  EXPECT_FALSE(decode_ekf_status_report(
    MAVLINK_STX, 27, std::vector<uint64_t>{0, 0, 0, 0}, sample));
}
