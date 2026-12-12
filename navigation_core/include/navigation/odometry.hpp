// Differential-drive odometry from measured wheel revolutions.
#pragma once

#include "navigation/types.hpp"

namespace nav {

struct OdometryConfig {
    float wheel_radius_m{0.05f};
    float wheel_track_m{0.42f};
    float right_wheel_radius_m{0.0f}; // zero retains legacy equal-wheel configuration
};

struct OdometryPose {
    float x_m{0.0f};
    float y_m{0.0f};
    float heading_rad{0.0f};
};

struct OdometryState {
    OdometryPose pose{};
    float linear_velocity_mps{0.0f};
    float angular_velocity_radps{0.0f};
    float travelled_distance_m{0.0f};
    double continuous_heading_rad{0};
    double left_displacement_m{0}, right_displacement_m{0}, signed_displacement_m{0};
    double wheel_travel_m{0};
    bool valid{false};
};

class DifferentialOdometry {
public:
    bool configure(const OdometryConfig& config);
    void reset(const OdometryPose& initial_pose, float left_wheel_revolutions,
               float right_wheel_revolutions);
    bool update(float left_wheel_revolutions, float right_wheel_revolutions,
                float dt_s);

    const OdometryState& state() const { return state_; }
    bool correctPosition(const Position2D& position, float gain, float max_step_m);

private:
    OdometryConfig config_{};
    OdometryState state_{};
    float previous_left_revolutions_{0.0f};
    float previous_right_revolutions_{0.0f};
    bool initialized_{false};
};

}  // namespace nav
