#include "navigation/odometry.hpp"

#include <cmath>

#include "navigation/geometry.hpp"

namespace nav {

bool DifferentialOdometry::correctPosition(const Position2D& p, float gain, float max_step) {
    if (!state_.valid || !isFinite(p.x_m) || !isFinite(p.y_m) || !isFinite(gain) ||
        gain<0 || gain>1 || !isFinite(max_step) || max_step<=0) return false;
    const float dx=(p.x_m-state_.pose.x_m)*gain, dy=(p.y_m-state_.pose.y_m)*gain;
    const float length=std::hypot(dx,dy);
    const float scale=length>max_step ? max_step/length : 1;
    state_.pose.x_m+=dx*scale; state_.pose.y_m+=dy*scale;
    return true;
}

bool DifferentialOdometry::configure(const OdometryConfig& config) {
    if (!isFinite(config.wheel_radius_m) || config.wheel_radius_m <= 0.0f ||
        !isFinite(config.right_wheel_radius_m) || config.right_wheel_radius_m < 0.0f ||
        !isFinite(config.wheel_track_m) || config.wheel_track_m <= 0.0f) {
        return false;
    }
    config_ = config;
    return true;
}

void DifferentialOdometry::reset(const OdometryPose& initial_pose,
                                 float left_wheel_revolutions,
                                 float right_wheel_revolutions) {
    state_ = OdometryState{};
    state_.pose.x_m = isFinite(initial_pose.x_m) ? initial_pose.x_m : 0.0f;
    state_.pose.y_m = isFinite(initial_pose.y_m) ? initial_pose.y_m : 0.0f;
    state_.pose.heading_rad = normalizeAngle(initial_pose.heading_rad);
    state_.continuous_heading_rad = state_.pose.heading_rad;
    previous_left_revolutions_ = isFinite(left_wheel_revolutions) ? left_wheel_revolutions : 0.0f;
    previous_right_revolutions_ = isFinite(right_wheel_revolutions) ? right_wheel_revolutions : 0.0f;
    initialized_ = true;
    state_.valid = true;
}

bool DifferentialOdometry::update(float left_wheel_revolutions,
                                  float right_wheel_revolutions, float dt_s) {
    if (!initialized_ || !isFinite(left_wheel_revolutions) ||
        !isFinite(right_wheel_revolutions) || !isFinite(dt_s) || dt_s <= 0.0f) {
        state_.valid = false;
        return false;
    }

    const float circumference = kTwoPi * config_.wheel_radius_m;
    const float dl = (left_wheel_revolutions - previous_left_revolutions_) * circumference;
    const float dr = (right_wheel_revolutions - previous_right_revolutions_) *
        (config_.right_wheel_radius_m > 0 ? kTwoPi * config_.right_wheel_radius_m : circumference);
    previous_left_revolutions_ = left_wheel_revolutions;
    previous_right_revolutions_ = right_wheel_revolutions;

    const float ds = 0.5f * (dr + dl);
    const float dtheta = (dr - dl) / config_.wheel_track_m;
    const float midpoint_heading = state_.pose.heading_rad + 0.5f * dtheta;
    // Exact constant-curvature integration. The midpoint approximation alone
    // overestimates translation on turns, especially after a delayed sample.
    const float half_turn = 0.5f * dtheta;
    const float chord_scale = std::fabs(half_turn) < 1.0e-4f
        ? 1.0f - half_turn * half_turn / 6.0f : std::sin(half_turn) / half_turn;
    state_.pose.x_m += ds * chord_scale * std::cos(midpoint_heading);
    state_.pose.y_m += ds * chord_scale * std::sin(midpoint_heading);
    state_.pose.heading_rad = normalizeAngle(state_.pose.heading_rad + dtheta);
    state_.continuous_heading_rad += dtheta;
    state_.linear_velocity_mps = ds / dt_s;
    state_.angular_velocity_radps = dtheta / dt_s;
    state_.travelled_distance_m += std::fabs(ds);
    state_.left_displacement_m+=dl; state_.right_displacement_m+=dr;
    state_.signed_displacement_m+=ds;
    state_.wheel_travel_m+=std::fabs(dl)+std::fabs(dr);
    state_.valid = isFinite(state_.pose.x_m) && isFinite(state_.pose.y_m) &&
                   isFinite(state_.pose.heading_rad);
    return state_.valid;
}

}  // namespace nav
