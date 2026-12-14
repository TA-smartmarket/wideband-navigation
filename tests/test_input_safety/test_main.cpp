#include <unity.h>
#include <cstring>
#include <string>
#include <cmath>
#include "navigation/position_provider.hpp"
#include "navigation/position_validator.hpp"
#include "navigation/remote_position_provider.hpp"
#include "navigation/navigation_fsm.hpp"
#include "navigation/wheel_encoder.hpp"
#include "navigation/odometry.hpp"
#include "navigation/stepper.hpp"

using namespace nav;
void setUp() {}
void tearDown() {}

static const char* packet = R"({"schema_version":1,"trolley_id":"TROLLEY_01","frame_id":"smart_market_map","timestamp_ms":1000,"position":{"x_m":1,"y_m":2},"quality":0.9,"valid":true})";

struct Stream : IByteStream {
    std::string data;
    std::size_t offset = 0;
    std::size_t read(char* out, std::size_t size) override {
        size = std::min(size, data.size() - offset);
        std::memcpy(out, data.data() + offset, size);
        offset += size;
        return size;
    }
    std::size_t write(const char*, std::size_t size) override { return size; }
};

static void test_overflow_discards_entire_line_and_recovers() {
    Stream stream;
    // The valid-looking suffix belongs to the overflowing line, not a packet.
    stream.data = std::string(320, 'x') + packet + "\n";
    SerialPositionProvider provider(&stream);
    PositionMeasurement sample;
    TEST_ASSERT_FALSE(provider.poll(sample, 1000));
    TEST_ASSERT_EQUAL_UINT32(1, provider.droppedLines());
    stream.data += std::string(packet) + "\n";
    TEST_ASSERT_TRUE(provider.poll(sample, 1000));
}

static void test_numeric_decoding_does_not_truncate_or_overflow() {
    char id[8]{};
    TEST_ASSERT_FALSE(jsonParse("\"12345678\"").asString(id, sizeof(id)));
    TEST_ASSERT_FALSE(jsonParse("\"ok\\u0000bad\"").asString(id, sizeof(id)));
    TEST_ASSERT_EQUAL_INT(-1, jsonParse("1.5").asInt(-1));
    TEST_ASSERT_EQUAL_INT(-1, jsonParse("1e40").asInt(-1));
    TEST_ASSERT_EQUAL_INT(2147483647, jsonParse("2147483647").asInt(-1));
    TEST_ASSERT_EQUAL_UINT64(0, jsonParse("1000.5").asUint64(0));
    TEST_ASSERT_EQUAL_UINT64(0, jsonParse("18446744073709551616").asUint64(0));
    TEST_ASSERT_EQUAL_UINT64(18446744073709551615ull,
                            jsonParse("18446744073709551615").asUint64(0));
    std::string overflow(packet);
    overflow.replace(overflow.find("\"x_m\":1"), 7, "\"x_m\":1e100");
    PositionMeasurement sample;
    TEST_ASSERT_TRUE(measurementFromJson(jsonParse(overflow.c_str()), sample));
    TEST_ASSERT_FALSE(validateMeasurement(sample, PositionConfig{}, 9, 6, 1000).accepted);
}

static void test_future_quality_and_duplicate_position_rejected() {
    PositionMeasurement sample;
    TEST_ASSERT_TRUE(measurementFromJson(jsonParse(packet), sample));
    TEST_ASSERT_FALSE(validateMeasurement(sample, PositionConfig{}, 9, 6, 999).accepted);
    sample.quality = 1.01f;
    TEST_ASSERT_FALSE(validateMeasurement(sample, PositionConfig{}, 9, 6, 1000).accepted);
    sample.quality = 0.9f;
    NavigationFsm fsm;
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MeasurementStatus::OK),
                          static_cast<int>(fsm.submitPosition(sample, 1000)));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MeasurementStatus::STALE_TIMESTAMP),
                          static_cast<int>(fsm.submitPosition(sample, 1100)));
    sample.timestamp_ms = 900;
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MeasurementStatus::STALE_TIMESTAMP),
                          static_cast<int>(fsm.submitPosition(sample, 1100)));
}

static void test_encoder_long_gap_cannot_become_false_short_motion() {
    WheelEncoderTracker encoder;
    TEST_ASSERT_TRUE(encoder.configure(WheelEncoderConfig{}));
    TEST_ASSERT_TRUE(encoder.update(100, 1000000));
    // 100 ms at 600 RPM could hide a complete revolution even at the same angle.
    TEST_ASSERT_FALSE(encoder.update(100, 1100000));
    TEST_ASSERT_FALSE(encoder.healthy(1100000));
    TEST_ASSERT_FALSE(encoder.update(110, 1110000));
    TEST_ASSERT_EQUAL_INT64(0, encoder.sample().unwrapped_counts);
    encoder.reset();
    TEST_ASSERT_TRUE(encoder.update(110, 1120000));
    TEST_ASSERT_TRUE(encoder.update(120, 1130000));
}

static void test_odometry_integrates_quarter_circle_exactly() {
    DifferentialOdometry odometry;
    TEST_ASSERT_TRUE(odometry.configure(OdometryConfig{0.05f, 0.30f}));
    odometry.reset(OdometryPose{}, 0, 0);
    // Left wheel stationary, right travels pi*track/2: radius is track/2.
    TEST_ASSERT_TRUE(odometry.update(0, 1.5f, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.15f, odometry.state().pose.x_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.15f, odometry.state().pose.y_m);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5707963268f, odometry.state().pose.heading_rad);
}

static void test_measured_heading_is_not_replaced_by_command_or_displacement() {
    PathFollower follower(NavigationConfig{});
    follower.setMeasuredHeading(1.0f);
    follower.updateHeading(Position2D{0, 0}, 1);
    follower.updateHeading(Position2D{2, 0}, 1);
    WaypointManager waypoints;
    const Waypoint points[] = {{1, 3, 0}};
    waypoints.loadRoute(points, 1, 1);
    follower.update(Position2D{2, 0}, waypoints, 0.05f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, follower.heading());
    follower.clearMeasuredHeading();
    follower.update(Position2D{2, 0}, waypoints, 0.05f);
    TEST_ASSERT_TRUE(std::fabs(follower.heading() - 1.0f) > 1e-4f);
}

static void test_halt_cannot_resume_old_ramp_after_estop_clear() {
    StepperAxis axis;
    axis.configure(StepperConfig{});
    axis.setTargetRateHz(1000);
    axis.advance(0.1f);
    TEST_ASSERT_TRUE(axis.currentRateHz() > 0);
    const auto pulses = axis.emittedSteps();
    axis.halt();
    TEST_ASSERT_EQUAL_UINT64(pulses, axis.emittedSteps());
    axis.setTargetRateHz(0);
    TEST_ASSERT_EQUAL_INT(0, axis.advance(0.01f));
    TEST_ASSERT_EQUAL_FLOAT(0, axis.currentRateHz());
}

static std::string remotePacket(uint64_t stamp, const char* x = "1", const char* y = "2") {
    return std::string(R"({"schema_version":1,"trolley_id":"TROLLEY_01","frame_id":"smart_market_map","timestamp_ms":)") +
        std::to_string(stamp) + R"(,"position":{"x_m":)" + x + R"(,"y_m":)" + y + R"(},"quality":0.9,"valid":true})";
}
static MeasurementStatus remoteStatus(RemotePositionProvider& provider, uint64_t stamp, uint64_t now) {
    PositionMeasurement sample;
    provider.feed(remotePacket(stamp).c_str());
    if (!provider.poll(sample, now)) return MeasurementStatus::INVALID_FLAG;
    return validateMeasurement(sample, PositionConfig{}, 9, 6, now).status;
}

// The server has been up for 18 days, the trolley for 5 seconds.
static constexpr uint64_t kServer = 1555200000ull;

static void test_server_uptime_is_translated_to_trolley_clock() {
    // Untranslated, the same stamp is "from the future" and always rejected.
    PositionMeasurement raw;
    TEST_ASSERT_TRUE(measurementFromJson(jsonParse(remotePacket(kServer).c_str()), raw));
    TEST_ASSERT_TRUE(validateMeasurement(raw, PositionConfig{}, 9, 6, 5000).status ==
                     MeasurementStatus::STALE_TIMESTAMP);
    RemotePositionProvider provider;
    for (int i = 0; i < 100; ++i)
        TEST_ASSERT_TRUE(remoteStatus(provider, kServer + i * 100u, 5000 + i * 100u + i % 7) ==
                         MeasurementStatus::OK);
}

static void test_delayed_backlog_is_still_stale() {
    RemotePositionProvider provider;
    TEST_ASSERT_TRUE(remoteStatus(provider, kServer, 5000) == MeasurementStatus::OK);
    // The link stalls for 3 s, then delivers what was queued.
    TEST_ASSERT_TRUE(remoteStatus(provider, kServer + 100, 8100) == MeasurementStatus::STALE_TIMESTAMP);
    TEST_ASSERT_TRUE(remoteStatus(provider, kServer + 3150, 8150) == MeasurementStatus::OK);
}

static void test_duplicate_and_server_restart() {
    RemotePositionProvider provider;
    PositionMeasurement sample;
    TEST_ASSERT_TRUE(remoteStatus(provider, kServer, 5000) == MeasurementStatus::OK);
    provider.feed(remotePacket(kServer).c_str());
    TEST_ASSERT_FALSE(provider.poll(sample, 5050));
    provider.feed(remotePacket(kServer - 100).c_str());
    TEST_ASSERT_FALSE(provider.poll(sample, 5060));
    TEST_ASSERT_EQUAL_UINT32(2, provider.outOfOrderCount());
    // Server rebooted: uptime restarts near zero, positions keep working.
    TEST_ASSERT_TRUE(remoteStatus(provider, 900, 65000) == MeasurementStatus::OK);
    TEST_ASSERT_TRUE(remoteStatus(provider, 1000, 65100) == MeasurementStatus::OK);
}

static void test_clock_drift_and_lasting_delay_recover() {
    RemotePositionProvider provider;
    // One hour with the trolley clock 200 ppm fast.
    for (uint64_t t = 0; t < 3600000u; t += 100)
        TEST_ASSERT_TRUE(remoteStatus(provider, kServer + t, 5000 + t + t / 5000) == MeasurementStatus::OK);
    // The route becomes 1.5 s slower for good: rejected first, accepted after
    // the two windows have passed.
    const uint64_t base = 3600000u;
    TEST_ASSERT_TRUE(remoteStatus(provider, kServer + base, 5000 + base + 720 + 1500) ==
                     MeasurementStatus::STALE_TIMESTAMP);
    MeasurementStatus last = MeasurementStatus::STALE_TIMESTAMP;
    for (uint64_t t = base + 100; t < base + 70000; t += 100)
        last = remoteStatus(provider, kServer + t, 5000 + t + 720 + 1500);
    TEST_ASSERT_TRUE(last == MeasurementStatus::OK);
}

static void test_frame_rotation_keeps_corners_inside_map() {
    // UWB room 6 x 9 m, navigation map 9 x 6 m.
    const struct { int deg; float x, y; } expected[] = {{0, 1, 8}, {90, 1, 1}, {180, 5, 1}, {270, 8, 5}};
    for (const auto& e : expected) {
        RemotePositionProvider provider;
        provider.setFrameTransform(FrameTransform{e.deg, 6.0f, 9.0f});
        PositionMeasurement sample;
        provider.feed(remotePacket(kServer, "1", "8").c_str());
        TEST_ASSERT_TRUE(provider.poll(sample, 5000));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, e.x, sample.position.x_m);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, e.y, sample.position.y_m);
    }
    RemotePositionProvider provider;
    provider.setFrameTransform(FrameTransform{45, 6.0f, 9.0f});
    PositionMeasurement sample;
    provider.feed(remotePacket(kServer).c_str());
    TEST_ASSERT_FALSE(provider.poll(sample, 5000));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_overflow_discards_entire_line_and_recovers);
    RUN_TEST(test_numeric_decoding_does_not_truncate_or_overflow);
    RUN_TEST(test_future_quality_and_duplicate_position_rejected);
    RUN_TEST(test_encoder_long_gap_cannot_become_false_short_motion);
    RUN_TEST(test_odometry_integrates_quarter_circle_exactly);
    RUN_TEST(test_measured_heading_is_not_replaced_by_command_or_displacement);
    RUN_TEST(test_halt_cannot_resume_old_ramp_after_estop_clear);
    RUN_TEST(test_server_uptime_is_translated_to_trolley_clock);
    RUN_TEST(test_delayed_backlog_is_still_stale);
    RUN_TEST(test_duplicate_and_server_restart);
    RUN_TEST(test_clock_drift_and_lasting_delay_recover);
    RUN_TEST(test_frame_rotation_keeps_corners_inside_map);
    return UNITY_END();
}
