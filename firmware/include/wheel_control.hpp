#pragma once

#include <Arduino.h>

#include "as5600_encoder.hpp"
#include "serial_protocol.hpp"
#include "navigation/navigation_config.hpp"
#include "navigation/odometry.hpp"
#include "navigation/wheel_velocity_controller.hpp"
#include "stepper_driver.hpp"

namespace firmware {

struct WheelControlSnapshot {
    nav::WheelVelocityControlStatus left{};
    nav::WheelVelocityControlStatus right{};
    nav::WheelEncoderSample left_encoder{};
    nav::WheelEncoderSample right_encoder{};
    EncoderAcquisition left_acquisition{}, right_acquisition{};
    nav::OdometryState odometry{};
    uint64_t left_step_count{0};
    uint64_t right_step_count{0};
    uint32_t update_count{0};
    uint32_t pose_reset_count{0};
    uint32_t deadline_misses{0};
    nav::CalibrationStatus calibration{};
    bool encoder_healthy{false};
    bool fault_stop{false};
    const char* fault_reason{"none"};
    uint8_t left_sensor_status{0}, right_sensor_status{0};
    uint32_t left_encoder_failures{0}, right_encoder_failures{0};
    uint32_t left_encoder_rejected{0}, right_encoder_rejected{0};
};

class WheelControlSystem {
public:
    bool begin(const nav::NavigationConfig& config, StepperMotorDriver* stepper);
    void setNormalizedTarget(float left, float right);
    void stop();
    void emergencyStop();
    void clearEmergencyStop();
    bool emergencyStopActive() const;
    void stopForFault(const char* reason);
    bool faultStopActive() const;
    void clearFault();
    bool requestPidUpdate(bool right_wheel, float kp, float ki, float kd);
    bool recordHeadingPid(float kp, float ki, float kd);
    bool requestOdometryReset(const nav::OdometryPose& pose, bool zero_encoders);
    void correctGlobalPosition(const nav::Position2D& position);
    void setPositionSource(nav::PositionSourceMode source);
    void update(uint64_t now_us);
    WheelControlSnapshot snapshot() const;
    nav::NavigationConfig configSnapshot() const;
    bool odometryMeasurement(nav::PositionMeasurement& measurement, uint64_t now_ms) const;
    bool calibrationCommand(const DashboardCommand&, uint64_t now_ms);
    bool calibrationBusy() const;
    bool configureMotion(const nav::MotionConfig& motion, const nav::MotionExecutionConfig& execution);
    bool enabled() const { return enabled_; }

private:
    static float clampCommand(float value);

    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    bool pending_geometry_{false};
    nav::TrolleyGeometry requested_geometry_{};
    nav::CalibrationMotion calibration_{};
    nav::NavigationConfig config_{};
    StepperMotorDriver* stepper_{nullptr};
    DualAs5600 encoders_{};
    nav::WheelVelocityController left_controller_{};
    nav::WheelVelocityController right_controller_{};
    nav::StepperAxis left_reference_{};
    nav::StepperAxis right_reference_{};
    bool pending_reference_reset_{false};
    nav::DifferentialOdometry odometry_{};
    WheelControlSnapshot snapshot_{};
    float target_left_{0.0f};
    float target_right_{0.0f};
    uint64_t previous_update_us_{0};
    bool enabled_{false};
    nav::PIDConfig pending_pid_{};
    bool pending_pid_right_{false};
    bool pending_pid_update_{false};
    nav::OdometryPose pending_pose_{};
    bool pending_zero_encoders_{false};
    bool pending_odometry_reset_{false};
    bool pending_global_correction_{false};
    nav::Position2D global_correction_{};
    bool emergency_stop_latched_{false};
    bool fault_stop_latched_{false};
};

WheelControlSystem& wheelControl();

}  // namespace firmware
