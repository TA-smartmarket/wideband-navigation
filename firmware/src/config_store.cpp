#include "config_store.hpp"
#include "app_context.hpp"
#include "app_config.hpp"

#include <cstddef>
#include <ArduinoJson.h>
#include <cstring>

namespace firmware {

namespace {
constexpr uint32_t kSchemaVersion = 2;
constexpr const char* kNamespace = "trolley-cal-v2";
constexpr const char* kActiveKey = "active";
constexpr const char* kBackupKey = "last-good";
ConfigStore g_store;
uint32_t bytesCrc(const void* data,size_t length) {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1u) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}
}

uint32_t ConfigStore::calculateCrc(const PersistedData& data) {
    return bytesCrc(&data,offsetof(PersistedData,crc32));
}

void ConfigStore::loadMotion(nav::NavigationConfig& config,uint32_t revision) {
    for(const char* key:{"motion","motion_bak"}) {
        MotionData data;
        if(preferences_.getBytesLength(key)!=sizeof(data) ||
            preferences_.getBytes(key,&data,sizeof(data))!=sizeof(data) || data.revision!=revision ||
            data.crc32!=bytesCrc(&data,offsetof(MotionData,crc32))) continue;
        auto candidate=config; candidate.motion=data.motion; candidate.execution=data.execution;
        candidate.heading_pid.kp=data.motion.heading_kp;
        candidate.heading_pid.output_min=-data.motion.max_angular_speed_radps;
        candidate.heading_pid.output_max=data.motion.max_angular_speed_radps;
        if(nav::validateConfig(candidate).valid) { config=candidate; return; }
    }
}

bool ConfigStore::saveMotion(const nav::NavigationConfig& config,uint32_t revision) {
    MotionData previous;
    if(preferences_.getBytesLength("motion")==sizeof(previous) &&
        preferences_.getBytes("motion",&previous,sizeof(previous))==sizeof(previous) &&
        previous.crc32==bytesCrc(&previous,offsetof(MotionData,crc32))) {
        if(preferences_.putBytes("motion_bak",&previous,sizeof(previous))!=sizeof(previous)) return false;
    }
    MotionData data;
    data.revision=revision; data.motion=config.motion; data.execution=config.execution;
    data.crc32=bytesCrc(&data,offsetof(MotionData,crc32));
    if(preferences_.putBytes("motion",&data,sizeof(data))!=sizeof(data)) return false;
    MotionData verify;
    return preferences_.getBytes("motion",&verify,sizeof(verify))==sizeof(verify) &&
        std::memcmp(&data,&verify,sizeof(data))==0;
}

bool ConfigStore::valid(const PersistedData& data) {
    return data.schema_version == kSchemaVersion && data.crc32 == calculateCrc(data);
}

void ConfigStore::apply(const PersistedData& data, nav::NavigationConfig& config) {
    config.wheel_pid_left.pid.kp = data.left_kp;
    config.wheel_pid_left.pid.ki = data.left_ki;
    config.wheel_pid_left.pid.kd = data.left_kd;
    config.wheel_pid_right.pid.kp = data.right_kp;
    config.wheel_pid_right.pid.ki = data.right_ki;
    config.wheel_pid_right.pid.kd = data.right_kd;
    config.motion.heading_kp = data.heading_kp;
    config.heading_pid.kp = data.heading_kp;
    config.heading_pid.ki = data.heading_ki;
    config.heading_pid.kd = data.heading_kd;
    config.drive.wheel_radius_m = data.wheel_radius_m;
    config.drive.wheel_base_m = data.wheel_track_m;
    config.odometry.wheel_radius_m = data.wheel_radius_m;
    config.odometry.wheel_track_m = data.wheel_track_m;
    config.stepper_left.wheel_radius_m = data.wheel_radius_m;
    config.stepper_right.wheel_radius_m = data.wheel_radius_m;
    config.encoder_left.sensor_to_wheel_ratio = data.left_sensor_ratio;
    config.encoder_right.sensor_to_wheel_ratio = data.right_sensor_ratio;
    config.stepper_left.microsteps = data.microsteps;
    config.stepper_right.microsteps = data.microsteps;
    config.position_source = static_cast<nav::PositionSourceMode>(data.position_source);
    config.encoder_left.invert_direction = data.left_encoder_invert != 0;
    config.encoder_right.invert_direction = data.right_encoder_invert != 0;
    config.stepper_left.invert_direction = data.left_motor_invert != 0;
    config.stepper_right.invert_direction = data.right_motor_invert != 0;
    nav::applyGeometry(config,data.geometry);
}

ConfigStore::PersistedData ConfigStore::capture(const nav::NavigationConfig& config,
                                                uint32_t revision) {
    PersistedData data{};
    data.geometry = config.geometry;
    data.schema_version = kSchemaVersion;
    data.revision = revision;
    data.left_kp = config.wheel_pid_left.pid.kp;
    data.left_ki = config.wheel_pid_left.pid.ki;
    data.left_kd = config.wheel_pid_left.pid.kd;
    data.right_kp = config.wheel_pid_right.pid.kp;
    data.right_ki = config.wheel_pid_right.pid.ki;
    data.right_kd = config.wheel_pid_right.pid.kd;
    data.heading_kp = config.heading_pid.kp;
    data.heading_ki = config.heading_pid.ki;
    data.heading_kd = config.heading_pid.kd;
    data.wheel_radius_m = config.drive.wheel_radius_m;
    data.wheel_track_m = config.drive.wheel_base_m;
    data.left_sensor_ratio = config.encoder_left.sensor_to_wheel_ratio;
    data.right_sensor_ratio = config.encoder_right.sensor_to_wheel_ratio;
    data.microsteps = config.stepper_left.microsteps;
    data.position_source = static_cast<uint8_t>(config.position_source);
    data.left_encoder_invert = config.encoder_left.invert_direction;
    data.right_encoder_invert = config.encoder_right.invert_direction;
    data.left_motor_invert = config.stepper_left.invert_direction;
    data.right_motor_invert = config.stepper_right.invert_direction;
    data.crc32 = calculateCrc(data);
    return data;
}

bool ConfigStore::begin(nav::NavigationConfig& config) {
    open_ = preferences_.begin(kNamespace, false);
    if (!open_) return false;
    PersistedData data{};
    if (preferences_.getBytesLength(kActiveKey) == sizeof(data) &&
        preferences_.getBytes(kActiveKey, &data, sizeof(data)) == sizeof(data) && valid(data)) {
        nav::NavigationConfig candidate = config;
        apply(data, candidate);
        loadMotion(candidate,data.revision);
        if (nav::validateConfig(candidate).valid) {
            config = candidate;
            revision_ = data.revision;
            return true;
        }
    }
    if (preferences_.getBytesLength(kBackupKey) == sizeof(data) &&
        preferences_.getBytes(kBackupKey, &data, sizeof(data)) == sizeof(data) && valid(data)) {
        nav::NavigationConfig candidate = config;
        apply(data, candidate);
        loadMotion(candidate,data.revision);
        if (nav::validateConfig(candidate).valid) {
            config = candidate;
            revision_ = data.revision;
            return true;
        }
    }
    revision_ = 0;
    return false;
}

bool ConfigStore::save(const nav::NavigationConfig& config) {
    if (!open_ || !nav::validateConfig(config).valid) return false;
    PersistedData previous{};
    if (preferences_.getBytesLength(kActiveKey) == sizeof(previous) &&
        preferences_.getBytes(kActiveKey, &previous, sizeof(previous)) == sizeof(previous) &&
        valid(previous)) {
        if (preferences_.putBytes(kBackupKey, &previous, sizeof(previous)) != sizeof(previous)) return false;
    }
    const PersistedData candidate = capture(config, revision_ + 1u);
    if (!saveMotion(config,candidate.revision)) return false;
    if (preferences_.putBytes(kActiveKey, &candidate, sizeof(candidate)) != sizeof(candidate)) {
        return false;
    }
    PersistedData verify{};
    if (preferences_.getBytes(kActiveKey, &verify, sizeof(verify)) != sizeof(verify) ||
        !valid(verify) || std::memcmp(&verify,&candidate,sizeof(candidate)) != 0) return false;
    revision_ = candidate.revision;
    return true;
}

bool ConfigStore::restoreDefaults() {
    if (!open_) return false;
    const bool active_removed = preferences_.remove(kActiveKey) ||
                                preferences_.getBytesLength(kActiveKey) == 0;
    preferences_.remove(kBackupKey);
    preferences_.remove("motion"); preferences_.remove("motion_bak");
    revision_ = 0;
    return active_removed;
}

void ConfigStore::formatJson(const nav::NavigationConfig& config, char* output,
                             size_t output_size) const {
    if (output == nullptr || output_size == 0) return;
    JsonDocument doc;
    doc["type"]="config"; doc["protocol_version"]=1; doc["schema_version"]=2;
    doc["revision"]=revision_;
    doc["firmware_version"]=FIRMWARE_VERSION;
    doc["boot_id"]=context().boot_id;
    doc["map_signature"]=context().map_signature;
    doc["uptime_ms"]=millis();
    doc["encoder_feedback_enabled"]=config.wheel_closed_loop_enabled;
    doc["watchdog_enabled"]=static_cast<bool>(NAVIGATION_ENABLE_TASK_WATCHDOG);
    doc["nvs_enabled"]=static_cast<bool>(NAVIGATION_ENABLE_PERSISTED_CONFIG);
    doc["left"]["kp"]=config.wheel_pid_left.pid.kp;
    doc["left"]["ki"]=config.wheel_pid_left.pid.ki;
    doc["left"]["kd"]=config.wheel_pid_left.pid.kd;
    doc["right"]["kp"]=config.wheel_pid_right.pid.kp;
    doc["right"]["ki"]=config.wheel_pid_right.pid.ki;
    doc["right"]["kd"]=config.wheel_pid_right.pid.kd;
    doc["heading"]["kp"]=config.heading_pid.kp;
    doc["heading"]["ki"]=config.heading_pid.ki;
    doc["heading"]["kd"]=config.heading_pid.kd;
    doc["geometry"]["overall_length_m"]=config.geometry.overall_length_m;
    doc["geometry"]["overall_width_m"]=config.geometry.overall_width_m;
    doc["geometry"]["overall_height_m"]=config.geometry.overall_height_m;
    doc["geometry"]["drive_track_width_m"]=config.geometry.drive_track_width_m;
    doc["geometry"]["effective_track_width_m"]=config.geometry.effective_track_width_m;
    doc["geometry"]["caster_track_width_m"]=config.geometry.caster_track_width_m;
    doc["geometry"]["wheelbase_m"]=config.geometry.wheelbase_m;
    doc["geometry"]["nominal_wheel_diameter_m"]=config.geometry.nominal_wheel_diameter_m;
    doc["geometry"]["left_effective_diameter_m"]=config.geometry.left_effective_diameter_m;
    doc["geometry"]["right_effective_diameter_m"]=config.geometry.right_effective_diameter_m;
    doc["geometry"]["front_overhang_m"]=config.geometry.front_overhang_m;
    doc["geometry"]["rear_overhang_m"]=config.geometry.rear_overhang_m;
    doc["geometry"]["caster_trail_m"]=config.geometry.caster_trail_m;
    doc["geometry"]["uwb_offset_x_m"]=config.geometry.uwb_offset_x_m;
    doc["geometry"]["uwb_offset_y_m"]=config.geometry.uwb_offset_y_m;
    doc["geometry"]["width_measured"]=config.geometry.width_measured;
    doc["geometry"]["wheelbase_measured"]=config.geometry.wheelbase_measured;
    doc["geometry"]["overhang_measured"]=config.geometry.overhang_measured;
    doc["geometry"]["caster_trail_measured"]=config.geometry.caster_trail_measured;
    doc["geometry"]["uwb_offset_measured"]=config.geometry.uwb_offset_measured;
    doc["left_effective_diameter_m"]=config.geometry.left_effective_diameter_m;
    doc["right_effective_diameter_m"]=config.geometry.right_effective_diameter_m;
    doc["effective_track_width_m"]=config.geometry.effective_track_width_m;
    doc["wheel_radius_m"]=config.drive.wheel_radius_m;
    doc["wheel_track_m"]=config.drive.wheel_base_m;
    doc["position_source"]=static_cast<unsigned>(config.position_source);
    doc["microsteps"]=config.stepper_left.microsteps;
    doc["left_motor_invert"]=config.stepper_left.invert_direction;
    doc["right_motor_invert"]=config.stepper_right.invert_direction;
    doc["left_encoder_invert"]=config.encoder_left.invert_direction;
    doc["right_encoder_invert"]=config.encoder_right.invert_direction;
    doc["left_step_pin"]=kStepperPinsLeft.step;
    doc["right_step_pin"]=kStepperPinsRight.step;
    doc["left_encoder_sda"]=kLeftEncoderSda;
    doc["right_encoder_sda"]=kRightEncoderSda;
    const auto& e=config.execution;
    doc["execution"]["enabled"]=e.enabled;
    doc["execution"]["continuous_motion"]=e.continuous_motion;
    doc["execution"]["corner_blend_m"]=e.corner_blend_m;
    doc["execution"]["tracking_reserve_m"]=e.tracking_reserve_m;
    doc["execution"]["commissioning_speed_mps"]=e.commissioning_speed_mps;
    doc["execution"]["max_deceleration_mps2"]=e.max_deceleration_mps2;
    doc["execution"]["distance_kp"]=e.distance_kp;
    doc["execution"]["distance_tolerance_m"]=e.distance_tolerance_m;
    doc["execution"]["heading_tolerance_rad"]=e.heading_tolerance_rad;
    doc["execution"]["settled_linear_mps"]=e.settled_linear_mps;
    doc["execution"]["settled_angular_radps"]=e.settled_angular_radps;
    doc["execution"]["clearance_m"]=e.clearance_m;
    doc["execution"]["settling_ms"]=e.settling_ms;
    doc["execution"]["instruction_timeout_ms"]=e.instruction_timeout_ms;
    doc["execution"]["uwb_correction_gain"]=e.uwb_correction_gain;
    doc["execution"]["uwb_correction_step_m"]=e.uwb_correction_step_m;
    doc["execution"]["uwb_max_disagreement_m"]=e.uwb_max_disagreement_m;
    const auto& m=config.motion;
    doc["motion"]["max_linear_speed_mps"]=m.max_linear_speed_mps;
    doc["motion"]["min_linear_speed_mps"]=m.min_linear_speed_mps;
    doc["motion"]["max_angular_speed_radps"]=m.max_angular_speed_radps;
    doc["motion"]["rotate_in_place_threshold_deg"]=m.rotate_in_place_threshold_deg;
    doc["motion"]["heading_error_slow_deg"]=m.heading_error_slow_deg;
    doc["motion"]["heading_kp"]=m.heading_kp;
    doc["motion"]["max_linear_accel_mps2"]=m.max_linear_accel_mps2;
    doc["motion"]["max_angular_accel_radps2"]=m.max_angular_accel_radps2;
    doc["motion"]["heading_deadband_deg"]=m.heading_deadband_deg;
    doc["motion"]["max_motor_command_change_per_s"]=m.max_motor_command_change_per_s;
    if (measureJson(doc)+2 > output_size) { output[0]=0; return; }
    const size_t n=serializeJson(doc,output,output_size);
    output[n]='\n';output[n+1]=0;
}

ConfigStore& configStore() { return g_store; }

}  // namespace firmware
