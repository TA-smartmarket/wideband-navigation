#include "wheel_control.hpp"

#include <cmath>

#include "navigation/geometry.hpp"

namespace firmware {

namespace {
WheelControlSystem g_wheel_control;
}

float WheelControlSystem::clampCommand(float value) {
    if (!nav::isFinite(value))
        return 0.0f;
    return nav::clampf(value, -1.0f, 1.0f);
}

bool WheelControlSystem::begin(const nav::NavigationConfig& config, StepperMotorDriver* stepper) {
    config_ = config;
    stepper_ = stepper;
    if (!config.wheel_closed_loop_enabled || stepper == nullptr ||
        !encoders_.begin(config.encoder_left, config.encoder_right) ||
        !left_controller_.configure(config.wheel_pid_left) || !right_controller_.configure(config.wheel_pid_right) ||
        !odometry_.configure(config.odometry)) {
        enabled_ = false;
        return false;
    }
    odometry_.reset(config.initial_pose, 0.0f, 0.0f);
    left_reference_.configure(config.stepper_left);
    right_reference_.configure(config.stepper_right);
    emergency_stop_latched_ = false;
    fault_stop_latched_ = false;
    enabled_ = true;
    return true;
}

void WheelControlSystem::setNormalizedTarget(float left, float right) {
    portENTER_CRITICAL(&mux_);
    if (calibration_.active() || calibration_.status().state == nav::CalibrationState::ARMED)
        calibration_.stop();
    if (pending_geometry_ || emergency_stop_latched_ || fault_stop_latched_)
        left = right = 0;
    target_left_ = clampCommand(left);
    target_right_ = clampCommand(right);
    portEXIT_CRITICAL(&mux_);
}

void WheelControlSystem::stop() {
    setNormalizedTarget(0.0f, 0.0f);
}

void WheelControlSystem::emergencyStop() {
    portENTER_CRITICAL(&mux_);
    target_left_ = 0.0f;
    target_right_ = 0.0f;
    calibration_.stop(true);
    if (!emergency_stop_latched_ && !fault_stop_latched_) snapshot_.fault_reason = "external_estop";
    emergency_stop_latched_ = true;
    portEXIT_CRITICAL(&mux_);
    if (stepper_ != nullptr)
        stepper_->emergencyStop();
}

void WheelControlSystem::clearEmergencyStop() {
    portENTER_CRITICAL(&mux_);
    target_left_ = 0.0f;
    target_right_ = 0.0f;
    calibration_.stop();
    if (!fault_stop_latched_) snapshot_.fault_reason = "none";
    pending_reference_reset_ = true;
    emergency_stop_latched_ = false;
    portEXIT_CRITICAL(&mux_);
}

bool WheelControlSystem::emergencyStopActive() const {
    portENTER_CRITICAL(&mux_);
    const bool active = emergency_stop_latched_;
    portEXIT_CRITICAL(&mux_);
    return active;
}

void WheelControlSystem::stopForFault(const char* reason) {
    portENTER_CRITICAL(&mux_);
    target_left_ = target_right_ = 0;
    if (!fault_stop_latched_ && !emergency_stop_latched_) snapshot_.fault_reason = reason;
    fault_stop_latched_ = true;
    calibration_.stop();
    portEXIT_CRITICAL(&mux_);
    if (stepper_ != nullptr) stepper_->emergencyStop();
}

bool WheelControlSystem::faultStopActive() const {
    portENTER_CRITICAL(&mux_);
    const bool active = fault_stop_latched_;
    portEXIT_CRITICAL(&mux_);
    return active;
}

void WheelControlSystem::clearFault() {
    portENTER_CRITICAL(&mux_);
    if (fault_stop_latched_ && !emergency_stop_latched_ && snapshot_.encoder_healthy) {
        target_left_ = target_right_ = 0;
        fault_stop_latched_ = false;
        snapshot_.fault_reason = "none";
        pending_reference_reset_ = true;
        calibration_.stop();
    }
    portEXIT_CRITICAL(&mux_);
}

bool WheelControlSystem::requestPidUpdate(bool right_wheel, float kp, float ki, float kd) {
    if (!enabled_ || !nav::isFinite(kp) || !nav::isFinite(ki) || !nav::isFinite(kd) || kp < 0.0f || kp > 10.0f ||
        ki < 0.0f || ki > 10.0f || kd < 0.0f || kd > 10.0f) {
        return false;
    }
    portENTER_CRITICAL(&mux_);
    pending_pid_ = right_wheel ? config_.wheel_pid_right.pid : config_.wheel_pid_left.pid;
    pending_pid_.kp = kp;
    pending_pid_.ki = ki;
    pending_pid_.kd = kd;
    pending_pid_right_ = right_wheel;
    pending_pid_update_ = true;
    if (right_wheel)
        config_.wheel_pid_right.pid = pending_pid_;
    else
        config_.wheel_pid_left.pid = pending_pid_;
    portEXIT_CRITICAL(&mux_);
    return true;
}

bool WheelControlSystem::requestOdometryReset(const nav::OdometryPose& pose, bool zero_encoders) {
    if (!enabled_ || !nav::isFinite(pose.x_m) || !nav::isFinite(pose.y_m) || !nav::isFinite(pose.heading_rad)) {
        return false;
    }
    portENTER_CRITICAL(&mux_);
    // An explicit encoder zero under latched E-stop must work with stale velocity.
    const bool stopped_reset = zero_encoders && (emergency_stop_latched_ || fault_stop_latched_);
    if (target_left_ != 0 || target_right_ != 0 || calibration_.active() ||
        (!stopped_reset && (std::fabs(snapshot_.odometry.linear_velocity_mps)>config_.execution.settled_linear_mps ||
        std::fabs(snapshot_.odometry.angular_velocity_radps)>config_.execution.settled_angular_radps))) {
        portEXIT_CRITICAL(&mux_);
        return false;
    }
    pending_pose_ = pose;
    // An explicit new pose establishes a new baseline after lost samples.
    // Reusing rejected tracker timestamps would leave PREPARE permanently invalid.
    pending_zero_encoders_ = zero_encoders || !snapshot_.encoder_healthy;
    pending_odometry_reset_ = true;
    portEXIT_CRITICAL(&mux_);
    return true;
}

void WheelControlSystem::correctGlobalPosition(const nav::Position2D& position) {
    portENTER_CRITICAL(&mux_);
    global_correction_=position; pending_global_correction_=true;
    portEXIT_CRITICAL(&mux_);
}

bool WheelControlSystem::recordHeadingPid(float kp, float ki, float kd) {
    if (!nav::isFinite(kp) || !nav::isFinite(ki) || !nav::isFinite(kd) || kp < 0.0f || kp > 10.0f || ki < 0.0f ||
        ki > 10.0f || kd < 0.0f || kd > 10.0f)
        return false;
    portENTER_CRITICAL(&mux_);
    config_.heading_pid.kp = kp;
    config_.heading_pid.ki = ki;
    config_.heading_pid.kd = kd;
    config_.motion.heading_kp = kp;
    portEXIT_CRITICAL(&mux_);
    return true;
}

void WheelControlSystem::setPositionSource(nav::PositionSourceMode source) {
    portENTER_CRITICAL(&mux_);
    config_.position_source = source;
    portEXIT_CRITICAL(&mux_);
}

bool WheelControlSystem::calibrationBusy() const {
    portENTER_CRITICAL(&mux_);
    const bool busy = calibration_.active() || calibration_.status().state == nav::CalibrationState::ARMED;
    portEXIT_CRITICAL(&mux_);
    return busy;
}

bool WheelControlSystem::configureMotion(const nav::MotionConfig& motion,const nav::MotionExecutionConfig& execution) {
    portENTER_CRITICAL(&mux_);
    auto candidate=config_; candidate.motion=motion; candidate.execution=execution;
    const bool ok=execution.enabled && target_left_==0 && target_right_==0 && !calibration_.active() &&
        std::fabs(snapshot_.odometry.linear_velocity_mps)<=execution.settled_linear_mps &&
        std::fabs(snapshot_.odometry.angular_velocity_radps)<=execution.settled_angular_radps &&
        nav::validateConfig(candidate).valid;
    if(ok) {
        config_.motion=motion; config_.execution=execution;
        config_.heading_pid.kp=motion.heading_kp;
        config_.heading_pid.output_min=-motion.max_angular_speed_radps;
        config_.heading_pid.output_max=motion.max_angular_speed_radps;
    }
    portEXIT_CRITICAL(&mux_);
    return ok;
}

bool WheelControlSystem::calibrationCommand(const DashboardCommand& c, uint64_t now) {
    if (!enabled_ || !NAVIGATION_ENABLE_TASK_WATCHDOG)
        return false;
    portENTER_CRITICAL(&mux_);
    bool ok = false;
    const bool healthy =
        snapshot_.encoder_healthy && !emergency_stop_latched_ && !fault_stop_latched_ && now >= snapshot_.left_encoder.timestamp_us / 1000 &&
        now >= snapshot_.right_encoder.timestamp_us / 1000 && now - snapshot_.left_encoder.timestamp_us / 1000 < 100 &&
        now - snapshot_.right_encoder.timestamp_us / 1000 < 100;
    if (c.kind == DashboardCommandKind::GEOMETRY_SET || c.kind == DashboardCommandKind::GEOMETRY_REPLACE) {
        if (healthy && !pending_geometry_ && !calibration_.active() && target_left_ == 0 && target_right_ == 0 &&
            std::fabs(snapshot_.left.measured_rpm) < .5f && std::fabs(snapshot_.right.measured_rpm) < .5f) {
            requested_geometry_ = config_.geometry;
            requested_geometry_.left_effective_diameter_m = c.left_diameter_m;
            requested_geometry_.right_effective_diameter_m = c.right_diameter_m;
            requested_geometry_.effective_track_width_m = c.effective_track_m;
            if (c.kind == DashboardCommandKind::GEOMETRY_REPLACE)
                requested_geometry_ = c.geometry;
            auto candidate = config_;
            nav::applyGeometry(candidate, requested_geometry_);
            pending_geometry_ = nav::validateConfig(candidate).valid;
            ok = pending_geometry_;
            calibration_.stop();
        }
    } else if (c.kind == DashboardCommandKind::CALIBRATION_ARM && !pending_geometry_) {
        ok = target_left_ == 0 && target_right_ == 0 && std::fabs(snapshot_.left.measured_rpm) < .5f &&
             std::fabs(snapshot_.right.measured_rpm) < .5f && calibration_.arm(now, healthy);
    } else if (c.kind == DashboardCommandKind::CALIBRATION_HEARTBEAT) {
        calibration_.heartbeat(now);
        ok = true;
    } else if (healthy) {
        ok = calibration_.start(
            c.calibration_left_m, c.calibration_right_m, c.calibration_speed_mps, .3, .3,
            snapshot_.left_encoder.wheel_revolutions * nav::kTwoPi * config_.stepper_left.wheel_radius_m,
            snapshot_.right_encoder.wheel_revolutions * nav::kTwoPi * config_.stepper_right.wheel_radius_m, now);
    }
    portEXIT_CRITICAL(&mux_);
    return ok;
}

void WheelControlSystem::update(uint64_t now_us) {
    if (!enabled_ || stepper_ == nullptr)
        return;
    portENTER_CRITICAL(&mux_);
    const bool emergency_stop_latched = emergency_stop_latched_;
    const bool reset_reference = pending_reference_reset_;
    pending_reference_reset_ = false;
    portEXIT_CRITICAL(&mux_);
    if (reset_reference) {
        left_reference_.halt();
        right_reference_.halt();
        left_controller_.reset();
        right_controller_.reset();
    }
    if (emergency_stop_latched) {
        // The high-rate task must never re-enable the TB6600 after an E-stop.
        stepper_->emergencyStop();
        // Continue acquisition while stopped: pose and encoder health must not
        // freeze, and encoder.zero must remain available for recovery.
    }
    bool geometry_changed = false;
    portENTER_CRITICAL(&mux_);
    if (pending_geometry_) {
        nav::applyGeometry(config_, requested_geometry_);
        pending_geometry_ = false;
        geometry_changed = true;
    }
    portEXIT_CRITICAL(&mux_);
    if (geometry_changed) {
        stepper_->emergencyStop();
        stepper_->leftAxis().configure(config_.stepper_left);
        stepper_->rightAxis().configure(config_.stepper_right);
        left_reference_.configure(config_.stepper_left);
        right_reference_.configure(config_.stepper_right);
        odometry_.configure(config_.odometry);
        const auto previous_pose = odometry_.state().pose;
        odometry_.reset(previous_pose, encoders_.left().sample().wheel_revolutions,
                        encoders_.right().sample().wheel_revolutions);
        left_controller_.reset();
        right_controller_.reset();
    }
    nav::PIDConfig pending_pid;
    nav::WheelVelocityControlConfig pending_wheel_config;
    bool update_pid = false;
    bool update_right = false;
    bool reset_odometry = false;
    bool zero_encoders = false;
    bool correct_global = false;
    nav::Position2D correction;
    nav::OdometryPose reset_pose;
    portENTER_CRITICAL(&mux_);
    if (pending_pid_update_) {
        pending_pid = pending_pid_;
        update_right = pending_pid_right_;
        pending_wheel_config = update_right ? config_.wheel_pid_right : config_.wheel_pid_left;
        pending_pid_update_ = false;
        update_pid = true;
    }
    if (pending_odometry_reset_) {
        reset_pose = pending_pose_;
        zero_encoders = pending_zero_encoders_;
        pending_odometry_reset_ = false;
        reset_odometry = true;
    }
    if (pending_global_correction_) {
        correction=global_correction_; correct_global=!reset_odometry;
        pending_global_correction_=false;
    }
    portEXIT_CRITICAL(&mux_);
    if (correct_global) odometry_.correctPosition(correction,config_.execution.uwb_correction_gain,config_.execution.uwb_correction_step_m);
    if (update_pid) {
        nav::WheelVelocityControlConfig wheel_config = pending_wheel_config;
        wheel_config.pid = pending_pid;
        if (update_right) {
            right_controller_.configure(wheel_config);
            // config_ was updated atomically when the request was accepted.
        } else {
            left_controller_.configure(wheel_config);
            // config_ was updated atomically when the request was accepted.
        }
    }
    if (reset_odometry) {
        // A pose/encoder reset is also allowed during E-stop. It must never
        // energise the driver via setRpm(), even with a zero target.
        stepper_->emergencyStop();
        left_controller_.reset();
        right_controller_.reset();
        if (zero_encoders) {
            encoders_.resetTrackers();
            stepper_->leftAxis().zeroPosition();
            stepper_->rightAxis().zeroPosition();
            odometry_.reset(reset_pose, 0.0f, 0.0f);
        } else {
            odometry_.reset(reset_pose, encoders_.left().sample().wheel_revolutions,
                            encoders_.right().sample().wheel_revolutions);
        }
        portENTER_CRITICAL(&mux_);
        ++snapshot_.pose_reset_count;
        portEXIT_CRITICAL(&mux_);
    }
    const float nominal_dt = 1.0f / config_.control.wheel_rate_hz;
    float dt_s = previous_update_us_ == 0 ? nominal_dt : static_cast<float>(now_us - previous_update_us_) * 1.0e-6f;
    previous_update_us_ = now_us;
    bool deadline_missed = false;
    if (!nav::isFinite(dt_s) || dt_s <= 0.0f || dt_s > nominal_dt * 4.0f) {
        dt_s = nominal_dt;
        deadline_missed = true;
    }

    encoders_.sample(now_us);
    const bool healthy = encoders_.left().healthy(now_us) && encoders_.right().healthy(now_us);
    float left_target = 0.0f;
    float right_target = 0.0f;
    bool calibration_cycle = false;
    portENTER_CRITICAL(&mux_);
    left_target = target_left_;
    right_target = target_right_;
    if (calibration_.active() || calibration_.status().state == nav::CalibrationState::ARMED) {
        calibration_cycle = true;
        const double lc = nav::kTwoPi * config_.stepper_left.wheel_radius_m;
        const double rc = nav::kTwoPi * config_.stepper_right.wheel_radius_m;
        const auto cal = calibration_.update(
            encoders_.left().sample().wheel_revolutions * lc, encoders_.right().sample().wheel_revolutions * rc,
            encoders_.left().sample().filtered_wheel_rpm * lc / 60,
            encoders_.right().sample().filtered_wheel_rpm * rc / 60, dt_s, now_us / 1000, healthy && !deadline_missed);
        left_target = cal.left_velocity_mps / config_.drive.max_wheel_speed_mps;
        right_target = cal.right_velocity_mps / config_.drive.max_wheel_speed_mps;
        if (cal.state == nav::CalibrationState::FAULT) {
            snapshot_.fault_reason = "calibration_fault";
            fault_stop_latched_ = true;
        }
    }
    snapshot_.calibration = calibration_.status();
    if (emergency_stop_latched_ || fault_stop_latched_)
        left_target = right_target = 0.0f;
    portEXIT_CRITICAL(&mux_);

    const float wheel_rpm_at_full_command =
        config_.drive.max_wheel_speed_mps * 60.0f / (nav::kTwoPi * config_.stepper_left.wheel_radius_m);
    const bool motion_requested = left_target != 0.0f || right_target != 0.0f || !stepper_->idle();
    // PID/tracking must follow an attainable reference, including a stop before reversal.
    if (emergencyStopActive() || faultStopActive() || reset_odometry || !healthy || deadline_missed) {
        left_reference_.halt();
        right_reference_.halt();
        left_target = right_target = 0.0f;
    }
    left_reference_.setTargetRpm(left_target * wheel_rpm_at_full_command);
    right_reference_.setTargetRpm(
        right_target * config_.drive.max_wheel_speed_mps * 60.0f / (nav::kTwoPi * config_.stepper_right.wheel_radius_m));
    left_reference_.advance(dt_s);
    right_reference_.advance(dt_s);
    float commanded_left_rpm = nav::stepRateToRpm(left_reference_.currentRateHz(), config_.stepper_left);
    float commanded_right_rpm = nav::stepRateToRpm(right_reference_.currentRateHz(), config_.stepper_right);
    if (calibration_cycle) {
        // Calibration already profiles its reference and bounds stopping distance.
        left_reference_.halt();
        right_reference_.halt();
        commanded_left_rpm = left_target * wheel_rpm_at_full_command;
        commanded_right_rpm = right_target * config_.drive.max_wheel_speed_mps * 60.0f /
            (nav::kTwoPi * config_.stepper_right.wheel_radius_m);
    }
    const auto& left_sample = encoders_.left().sample();
    const auto& right_sample = encoders_.right().sample();
    float left_output =
        left_controller_.update(commanded_left_rpm, left_sample.filtered_wheel_rpm, dt_s, now_us / 1000u, healthy);
    float right_output =
        right_controller_.update(commanded_right_rpm, right_sample.filtered_wheel_rpm, dt_s, now_us / 1000u, healthy);

    if (calibration_cycle) {
        left_output =
            nav::boundedCalibrationRpm(commanded_left_rpm, left_output, config_.geometry.left_effective_diameter_m);
        right_output =
            nav::boundedCalibrationRpm(commanded_right_rpm, right_output, config_.geometry.right_effective_diameter_m);
    }
    if (emergencyStopActive() || faultStopActive())
        stepper_->emergencyStop();

    // Serialize the final hardware write with emergencyStop(). If E-stop wins
    // the lock, this cycle cannot re-enable the driver; if this cycle wins,
    // emergencyStop() runs immediately afterwards and leaves it disabled.
    portENTER_CRITICAL(&mux_);
    if (!emergency_stop_latched_ && !fault_stop_latched_) {
        if (!healthy || left_controller_.status().tracking_fault || right_controller_.status().tracking_fault ||
            deadline_missed) {
            if (motion_requested) {
                snapshot_.fault_reason = !healthy ? "encoder_feedback" : deadline_missed ? "wheel_deadline" :
                    left_controller_.status().tracking_fault ? "left_tracking" : "right_tracking";
                calibration_.stop();
                fault_stop_latched_ = true;
                target_left_ = target_right_ = 0.0f;
            }
            stepper_->emergencyStop();
        } else {
            stepper_->setRpm(left_output, right_output);
        }
    }
    portEXIT_CRITICAL(&mux_);

    // The wheel task owns both rate targets and acceleration profiling. Updating
    // a 100 Hz PID through a separate 20 Hz planner delayed actuator feedback.
    if (!emergencyStopActive() && !faultStopActive())
        stepper_->planPulseGenerator(dt_s);

    if (healthy) {
        odometry_.update(left_sample.wheel_revolutions, right_sample.wheel_revolutions, dt_s);
    }

    portENTER_CRITICAL(&mux_);
    snapshot_.left = left_controller_.status();
    snapshot_.right = right_controller_.status();
    snapshot_.left_encoder = left_sample;
    snapshot_.right_encoder = right_sample;
    snapshot_.left_acquisition = encoders_.leftAcquisition();
    snapshot_.right_acquisition = encoders_.rightAcquisition();
    snapshot_.odometry = odometry_.state();
    snapshot_.odometry.valid = healthy && snapshot_.odometry.valid;
    snapshot_.left_step_count = stepper_->leftHardwarePulses();
    snapshot_.right_step_count = stepper_->rightHardwarePulses();
    snapshot_.encoder_healthy = healthy;
    snapshot_.fault_stop = fault_stop_latched_;
    snapshot_.left_sensor_status = encoders_.leftStatus();
    snapshot_.right_sensor_status = encoders_.rightStatus();
    snapshot_.left_encoder_failures = encoders_.left().communicationFailures();
    snapshot_.right_encoder_failures = encoders_.right().communicationFailures();
    snapshot_.left_encoder_rejected = encoders_.left().rejectedSamples();
    snapshot_.right_encoder_rejected = encoders_.right().rejectedSamples();
    if (deadline_missed)
        ++snapshot_.deadline_misses;
    ++snapshot_.update_count;
    portEXIT_CRITICAL(&mux_);
}

WheelControlSnapshot WheelControlSystem::snapshot() const {
    portENTER_CRITICAL(&mux_);
    const WheelControlSnapshot copy = snapshot_;
    portEXIT_CRITICAL(&mux_);
    return copy;
}

nav::NavigationConfig WheelControlSystem::configSnapshot() const {
    portENTER_CRITICAL(&mux_);
    const nav::NavigationConfig copy = config_;
    portEXIT_CRITICAL(&mux_);
    return copy;
}

bool WheelControlSystem::odometryMeasurement(nav::PositionMeasurement& measurement, uint64_t now_ms) const {
    const WheelControlSnapshot current = snapshot();
    const nav::NavigationConfig active = configSnapshot();
    const uint64_t left_ms = current.left_encoder.timestamp_us / 1000u;
    const uint64_t right_ms = current.right_encoder.timestamp_us / 1000u;
    if (!current.encoder_healthy || !current.odometry.valid || left_ms == 0 || right_ms == 0 || now_ms < left_ms ||
        now_ms < right_ms || now_ms - left_ms > active.encoder_left.stale_timeout_ms ||
        now_ms - right_ms > active.encoder_right.stale_timeout_ms)
        return false;
    measurement.timestamp_ms = left_ms < right_ms ? left_ms : right_ms;
    measurement.position.x_m = current.odometry.pose.x_m;
    measurement.position.y_m = current.odometry.pose.y_m;
    measurement.heading_rad = current.odometry.pose.heading_rad;
    measurement.heading_valid = true;
    measurement.quality = 0.70f;  // explicitly estimated, not global confidence
    measurement.valid = true;
    return true;
}

WheelControlSystem& wheelControl() {
    return g_wheel_control;
}

}  // namespace firmware
