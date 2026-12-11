#pragma once
#include <cstdint>
#include "navigation/differential_drive.hpp"
#include "navigation/obstacle.hpp"

namespace nav {
struct TrolleyGeometry {
    double overall_length_m{0.520}, overall_width_m{0.490}, overall_height_m{0.775};
    double drive_track_width_m{0.420}, effective_track_width_m{0.420};
    double caster_track_width_m{0.320}, wheelbase_m{0.410};
    double nominal_wheel_diameter_m{0.127};
    double left_effective_diameter_m{0.127}, right_effective_diameter_m{0.127};
    double front_overhang_m{0}, rear_overhang_m{0}, caster_trail_m{0};
    double uwb_offset_x_m{0}, uwb_offset_y_m{0};
    bool width_measured{false}, wheelbase_measured{false}, overhang_measured{false};
    bool caster_trail_measured{false}, uwb_offset_measured{false};
};
bool validGeometry(const TrolleyGeometry& g);
struct TurnPlan {
    double left_m{0}, right_m{0}, angle_rad{0};
    int64_t left_pulses{0}, right_pulses{0};
    double left_counts{0}, right_counts{0};
};
// Signed radius: zero is in-place, +/- track/2 is a pivot.
bool planTurn(const TrolleyGeometry&, double angle_rad, double radius_m,
              int pulses_per_rev, TurnPlan&);
struct MotionProfile {
    double peak_mps{0}, acceleration_s{0}, cruise_s{0}, deceleration_s{0}, duration_s{0};
};
bool motionProfile(double distance_m, double speed_mps, double accel, double decel, MotionProfile&);
bool calibratedDiameter(double externally_measured_m, double measured_revolutions, double& diameter);
bool calibratedTrack(double left_m, double right_m, double external_angle_rad, double& track);
double boundedCalibrationRpm(double target_rpm, double corrected_rpm, double diameter_m);
double footprintRadius(const TrolleyGeometry&, double margin_m);
bool footprintCollides(const TrolleyGeometry&, double x, double y, double heading,
                       const SceneObstacles&, double margin_m);
bool turningSweepCollides(const TrolleyGeometry&, double x, double y, double heading,
                          double rotation, const SceneObstacles&, double margin_m);
bool translationSweepCollides(const TrolleyGeometry&, const Position2D& from,
                             const Position2D& to, const SceneObstacles&, double margin_m);
int filterGraphForTrolley(const Graph&, const SceneObstacles&, const TrolleyGeometry&,
                          float margin_m, Graph& out);
// Input and output share the caller's map frame; offsets are body X forward/Y left.
Position2D tagToAxle(double x, double y, double heading, const TrolleyGeometry&);

enum class CalibrationState { DISARMED, ARMED, DRIVING, SETTLING, COMPLETE, FAULT, EMERGENCY_STOP };
struct CalibrationStatus {
    CalibrationState state{CalibrationState::DISARMED};
    double left_remaining_m{0}, right_remaining_m{0};
    double left_velocity_mps{0}, right_velocity_mps{0};
    const char* fault{"none"};
};
// Encoder-position bounded move; heartbeat and feedback are mandatory in every mode.
class CalibrationMotion {
public:
    bool arm(uint64_t now_ms, bool healthy);
    bool start(double left_m, double right_m, double speed, double acceleration,
               double deceleration, double left_position, double right_position, uint64_t now_ms);
    void heartbeat(uint64_t now_ms) { heartbeat_ms_ = now_ms; }
    void stop(bool emergency = false);
    CalibrationStatus update(double left_position, double right_position, double left_speed,
                             double right_speed, double dt, uint64_t now_ms, bool healthy);
    const CalibrationStatus& status() const { return status_; }
    bool active() const;
private:
    CalibrationStatus status_{};
    double left_goal_{0}, right_goal_{0}, speed_{0}, accel_{0}, decel_{0};
    double left_start_{0}, right_start_{0};
    double last_left_{0}, last_right_{0}, left_ratio_{1}, right_ratio_{1};
    uint64_t heartbeat_ms_{0}, started_ms_{0}, settling_ms_{0}, progress_ms_{0};
};
} // namespace nav
