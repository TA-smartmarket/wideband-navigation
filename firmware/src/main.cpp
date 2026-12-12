// ESP32-S3 Smart Trolley navigation firmware.
//
// Task layout (see docs/esp32_firmware.md):
//
//   TaskPosition    (core 0) - reads position JSON, validates, publishes the
//                              latest sample
//   TaskCommands    (core 0) - parses console commands and flags them for the
//                              navigation task
//   TaskTelemetry   (core 0) - formats and publishes telemetry at 2 Hz
//   TaskNavigation  (core 1) - runs the FSM / path follower at 20 Hz and drives
//                              the motors
//
// Safety invariants enforced here:
//   * motors are stopped before anything else runs and whenever the navigation
//     core reports a non-moving state;
//   * the emergency stop is latched in hardware-facing code, not only in the FSM;
//   * a stalled navigation loop trips the task watchdog instead of driving on.
#include <Arduino.h>

#include <cstring>
#include <ctime>
#include <cmath>
#include <algorithm>

#include "app_config.hpp"
#include "app_context.hpp"
#include "config_store.hpp"
#include "motor_driver.hpp"
#include "mqtt_telemetry.hpp"
#include "wifi_setup.hpp"
#include "navigation/config_loader.hpp"
#include "navigation/logging.hpp"
#include "navigation/position_validator.hpp"
#include "navigation/time_utils.hpp"
#include "network_position_provider.hpp"
#include "pin_config.hpp"
#include "position_provider.hpp"
#include "serial_protocol.hpp"
#include "serial_output.hpp"
#include "stepper_driver.hpp"
#include "telemetry.hpp"
#include "wheel_control.hpp"

#if CONFIG_FREERTOS_USE_TASK_WATCHDOG && NAVIGATION_ENABLE_TASK_WATCHDOG
#include <esp_task_wdt.h>
#endif

namespace {

using namespace firmware;

constexpr EventBits_t kStartupReadyBit = BIT0;
nav::SceneObstacles navigation_scene;

bool refreshSafeGraph(nav::Graph& graph,const nav::NavigationConfig& config) {
    static nav::Graph original;
    char error[160]{};
    const bool valid=nav::loadGraph(builtinGraphJson(),original,error,sizeof(error)) &&
        nav::loadSceneObstacles(builtinSceneJson(),navigation_scene,error,sizeof(error)) &&
        std::fabs(navigation_scene.room_width_m-config.map_width_m)<.001f &&
        std::fabs(navigation_scene.room_depth_m-config.map_height_m)<.001f &&
        nav::filterGraphForTrolley(original,navigation_scene,config.geometry,config.execution.clearance_m,graph)>=0;
    if(valid) context().map_signature=nav::motionMapSignature(original,navigation_scene);
    return valid;
}

void waitForStartup(FirmwareContext& ctx) {
    // A missing gate is treated as a fatal setup error, never as permission to
    // run with a partially initialised motor or telemetry pointer.
    if (ctx.startup_gate == nullptr) {
        vTaskSuspend(nullptr);
        return;
    }
    xEventGroupWaitBits(ctx.startup_gate, kStartupReadyBit, pdFALSE, pdTRUE,
                        portMAX_DELAY);
}

// --- logging ---------------------------------------------------------------

void serialLogSink(nav::LogLevel level, const char* tag, const char* message) {
    const char* name = "INFO";
    switch (level) {
        case nav::LogLevel::ERROR: name = "ERROR"; break;
        case nav::LogLevel::WARN: name = "WARN"; break;
        case nav::LogLevel::INFO: name = "INFO"; break;
        case nav::LogLevel::DEBUG: name = "DEBUG"; break;
        case nav::LogLevel::TRACE: name = "TRACE"; break;
    }
    char line[192];
    std::snprintf(line, sizeof(line), "[%s][%s] %s\n", name, tag, message);
    if (context().telemetry != nullptr) context().telemetry->enqueueMessage(line);
    else serialPrintLocked(line);
}

void stopForFault(FirmwareContext& ctx, const char* reason) {
    if (wheelControl().enabled()) wheelControl().stopForFault(reason);
    else if (StepperMotorDriver* stepper = stepperDriver()) stepper->emergencyStop();
    else motorDriver().stop();
    ctx.manual_active = false;
    ctx.command_manual_update = false;
    ctx.command_execution = 0;
    ctx.command_destination = -1;
    ctx.fsm.cancelNavigation();
    ctx.telemetry->publishEvent("FAULT", reason);
}

bool calibrationCommand(const DashboardCommand& command, FirmwareContext& ctx) {
    const auto state = ctx.fsm.status().state;
    if (ctx.manual_active || ctx.command_manual_update || ctx.command_destination != -1 ||
        ctx.command_estop || ctx.command_stop || ctx.fsm.emergencyStopActive() ||
        state == nav::NavState::NAVIGATING || state == nav::NavState::PLANNING || state == nav::NavState::REPLANNING) return false;
    return wheelControl().calibrationCommand(command, nav::monotonicMillis());
}

bool queueExecutionCommand(const DashboardCommand& c, FirmwareContext& ctx) {
    if (c.kind==DashboardCommandKind::NAVIGATION_ARM || c.kind==DashboardCommandKind::NAVIGATION_START ||
        c.kind==DashboardCommandKind::NAVIGATION_RESUME) {
        const uint64_t now=nav::monotonicMillis();
        if (c.boot_id!=ctx.boot_id || c.map_signature!=ctx.map_signature || c.command_id<=ctx.last_execution_command_id ||
            c.timestamp_ms>now || now-c.timestamp_ms>350) return true;
        ctx.last_execution_command_id=c.command_id;
        ctx.execution_valid_until_ms=c.timestamp_ms+350;
    }
    switch (c.kind) {
        case DashboardCommandKind::MOTION_CONFIGURE:
            portENTER_CRITICAL(&ctx.motion_config_mux);
            ctx.requested_motion=c.motion; ctx.requested_execution=c.execution;
            ctx.motion_config_pending=true;
            portEXIT_CRITICAL(&ctx.motion_config_mux);
            return true;
        case DashboardCommandKind::NAVIGATION_ARM: ctx.command_execution=1; return true;
        case DashboardCommandKind::NAVIGATION_START: ctx.command_execution=2; return true;
        case DashboardCommandKind::NAVIGATION_PAUSE: ctx.command_execution=3; return true;
        case DashboardCommandKind::NAVIGATION_RESUME: ctx.command_execution=4; return true;
        case DashboardCommandKind::NAVIGATION_CANCEL: ctx.command_cancel=true; return true;
        default: return false;
    }
}

#if NAVIGATION_ENABLE_MQTT_TELEMETRY && NAVIGATION_ENABLE_MQTT_CONTROL && NAVIGATION_ENABLE_MQTT_SERVICE
/// Apply the same bounded dashboard protocol over MQTT. The parser rejects
/// malformed/non-finite values before this function runs, and MQTT is compiled
/// in only for the protected local-LAN deployment profile.
void applyMqttDashboardCommand(const DashboardCommand& command, FirmwareContext& ctx) {
    if (queueExecutionCommand(command,ctx)) return;
    char response[4096]{};
    switch (command.kind) {
        case DashboardCommandKind::GEOMETRY_REPLACE:
        case DashboardCommandKind::GEOMETRY_SET:
        case DashboardCommandKind::CALIBRATION_ARM:
        case DashboardCommandKind::CALIBRATION_MOVE:
        case DashboardCommandKind::CALIBRATION_HEARTBEAT:
            std::snprintf(response,sizeof(response),"{\"type\":\"%s\",\"message\":\"calibration command\"}",calibrationCommand(command,ctx)?"ack":"error");
            break;
        case DashboardCommandKind::HELLO:
            std::snprintf(response, sizeof(response),
                          "{\"type\":\"ack\",\"protocol_version\":%u,\"config_revision\":%lu,\"message\":\"Smart Trolley firmware %s\"}",
                          kDashboardProtocolVersion,
                          static_cast<unsigned long>(configStore().revision()), FIRMWARE_VERSION);
            break;
        case DashboardCommandKind::MANUAL:
            ctx.manual_linear_mps = command.linear_mps;
            ctx.manual_angular_radps = command.angular_radps;
            ctx.manual_heartbeat_ms = static_cast<uint32_t>(nav::monotonicMillis());
            ctx.command_manual_update = true;
            return;  // Heartbeats deliberately do not flood the response topic.
        case DashboardCommandKind::ESTOP:
            ctx.command_estop = true;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"E-stop queued\"}");
            break;
        case DashboardCommandKind::RESET_ESTOP:
            ctx.command_clear_estop = true;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"E-stop reset queued\"}");
            break;
        case DashboardCommandKind::NAVIGATION_STOP:
            ctx.command_stop = true;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"navigation stop queued\"}");
            break;
        case DashboardCommandKind::NAVIGATION_DESTINATION:
            ctx.manual_active = false;
            ctx.command_destination = command.node_id;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"destination queued\"}");
            break;
        case DashboardCommandKind::CONFIG_GET:
        {
            nav::NavigationConfig active = wheelControl().enabled()
                ? wheelControl().configSnapshot() : motorDriverConfig();
            active.position_source = ctx.position_source;
            configStore().formatJson(active, response, sizeof(response));
            break;
        }
        case DashboardCommandKind::CONFIG_SAVE:
        {
            nav::NavigationConfig active = wheelControl().enabled()
                ? wheelControl().configSnapshot() : motorDriverConfig();
            active.position_source = ctx.position_source;
            const bool ok = configStore().save(active);
            std::snprintf(response, sizeof(response),
                          "{\"type\":\"%s\",\"protocol_version\":1,\"config_revision\":%lu,\"message\":\"%s\"}",
                          ok ? "ack" : "error", static_cast<unsigned long>(configStore().revision()),
                          ok ? "configuration persisted" : "configuration save failed");
            break;
        }
        case DashboardCommandKind::CONFIG_DEFAULTS:
        {
            ctx.manual_active = false;
            ctx.command_stop = true;
            const bool ok = configStore().restoreDefaults();
            std::snprintf(response, sizeof(response),
                          "{\"type\":\"%s\",\"protocol_version\":1,\"config_revision\":0,\"message\":\"%s\"}",
                          ok ? "ack" : "error",
                          ok ? "factory defaults selected; reboot required" : "failed to restore defaults");
            break;
        }
        case DashboardCommandKind::PID_SET:
        {
            bool ok = true;
            if (command.heading_pid) {
                ok = false;
                if (xSemaphoreTake(ctx.status_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                    ok = ctx.fsm.setHeadingPidGains(command.kp, command.ki, command.kd);
                    xSemaphoreGive(ctx.status_mutex);
                }
                ok = ok && wheelControl().recordHeadingPid(command.kp, command.ki, command.kd);
            } else {
                ok = wheelControl().requestPidUpdate(command.right_wheel, command.kp,
                                                     command.ki, command.kd);
            }
            std::snprintf(response, sizeof(response),
                          "{\"type\":\"%s\",\"protocol_version\":1,\"message\":\"%s PID %s\"}",
                          ok ? "ack" : "error",
                          command.heading_pid ? "heading" : command.right_wheel ? "right wheel" : "left wheel",
                          ok ? "applied (not yet persisted)" : "rejected");
            break;
        }
        case DashboardCommandKind::POSITION_SOURCE:
            ctx.command_position_source = command.position_source;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"position source change queued; navigation will stop\"}");
            break;
        case DashboardCommandKind::ENCODER_ZERO:
            ctx.command_encoder_zero = true;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"encoder zero queued; navigation will stop\"}");
            break;
        case DashboardCommandKind::ODOMETRY_SET_POSE:
            ctx.command_pose_x_m = command.pose_x_m;
            ctx.command_pose_y_m = command.pose_y_m;
            ctx.command_pose_heading_rad = command.pose_heading_rad;
            ctx.command_set_pose = true;
            std::snprintf(response, sizeof(response), "{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"initial pose queued; navigation will stop\"}");
            break;
        default:
            NAV_LOG_WARN("MQTT", "rejected command outside MQTT control allow-list");
            std::snprintf(response, sizeof(response), "{\"type\":\"error\",\"protocol_version\":1,\"message\":\"unsupported MQTT command\"}");
            break;
    }
    mqttTelemetry().queueResponse(response);
}
#endif

// --- tasks -----------------------------------------------------------------

/// Reads position lines and publishes the newest accepted sample.
void taskPosition(void*) {
    FirmwareContext& ctx = context();
    waitForStartup(ctx);

#if NAVIGATION_USE_MOCK_POSITION
    // Bench/web-control profile receives mock position data through the
    // console command task. Do not initialise UART1 on GPIO43/44: on this
    // DevKitC-1 those pins are also the USB-UART console path (COM9).
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        if (ctx.position_source == nav::PositionSourceMode::ENCODER_ODOMETRY) {
            nav::PositionMeasurement measurement;
            const uint64_t now_ms = nav::monotonicMillis();
            ctx.position_verified = wheelControl().odometryMeasurement(measurement, now_ms);
            if (ctx.position_verified) ctx.latest_position.publish(measurement, now_ms);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POSITION_PERIOD_MS));
    }
#else
#if NAVIGATION_POSITION_TRANSPORT == 1
    // HTTP pull from the positioning server (GET /api/v1/navigation/position).
    static firmware::HttpPositionProvider http_provider(NAVIGATION_SERVER_URL, TROLLEY_ID);
    nav::IPositionProvider& real_provider = http_provider;
    NAV_LOG_INFO("POS", "real position adapter: %s @ %s", real_provider.name(), NAVIGATION_SERVER_URL);
#elif NAVIGATION_POSITION_TRANSPORT == 2
    // MQTT push from the positioning server (topic <base>/navigation/position).
    static firmware::MqttPositionProvider mqtt_provider(
        NAVIGATION_MQTT_HOST, NAVIGATION_MQTT_PORT, NAVIGATION_MQTT_TOPIC, TROLLEY_ID);
    nav::IPositionProvider& real_provider = mqtt_provider;
    NAV_LOG_INFO("POS", "real position adapter: %s @ %s:%u topic '%s'",
                 real_provider.name(), NAVIGATION_MQTT_HOST, NAVIGATION_MQTT_PORT, NAVIGATION_MQTT_TOPIC);
#else
    // Integration mode: the real UWB/EKF subsystem on UART1, same JSON contract.
    static HardwareSerial uwb_serial(1);
    uwb_serial.begin(kUwbUartBaud, SERIAL_8N1, kUwbUartRxPin, kUwbUartTxPin);
    static RealPositionProvider uart_provider(uwb_serial, TROLLEY_ID);
    nav::IPositionProvider& real_provider = uart_provider;
    NAV_LOG_INFO("POS", "real position adapter: %s on UART1 rx=%d tx=%d @ %u baud",
                 real_provider.name(), kUwbUartRxPin, kUwbUartTxPin, kUwbUartBaud);
#endif

    TickType_t last_wake = xTaskGetTickCount();
    nav::PositionMeasurement last_uwb{};
    uint64_t last_uwb_received_ms = 0;
    nav::PositionSourceMode previous_source = ctx.position_source;
    for (;;) {
        nav::PositionMeasurement measurement;
        uint64_t now_ms = nav::monotonicMillis();
        if (ctx.position_source != previous_source) {
            last_uwb_received_ms = 0;
            ctx.uwb_received_ms = 0;
            ctx.uwb_fix_valid = false;
            previous_source = ctx.position_source;
        }
        bool has_measurement = false;
        if (ctx.position_source == nav::PositionSourceMode::ENCODER_ODOMETRY) {
            has_measurement = wheelControl().odometryMeasurement(measurement, now_ms);
            ctx.position_verified = has_measurement;
            ctx.uwb_fix_valid = false;
        } else if (ctx.position_source == nav::PositionSourceMode::REAL_UWB) {
            bool new_fix=false;
            nav::PositionMeasurement candidate;
            const bool received = real_provider.poll(candidate, now_ms);
            now_ms = nav::monotonicMillis();  // HTTP/network polling may have waited
            if (received) {
                const nav::NavigationConfig active = wheelControl().configSnapshot();
                if (nav::validateMeasurement(candidate, active.position,
                        active.map_width_m, active.map_height_m, now_ms).accepted &&
                    std::strcmp(candidate.trolley_id, TROLLEY_ID) == 0 &&
                    (last_uwb_received_ms == 0 || candidate.timestamp_ms > last_uwb.timestamp_ms)) {
                    last_uwb = candidate;
                    new_fix=true;
                    last_uwb_received_ms = candidate.timestamp_ms;
                    ctx.uwb_x_m = candidate.position.x_m;
                    ctx.uwb_y_m = candidate.position.y_m;
                    ctx.uwb_quality = candidate.quality;
                }
            }
            const nav::NavigationConfig active = wheelControl().configSnapshot();
            const bool fresh = last_uwb_received_ms != 0 &&
                now_ms - last_uwb_received_ms <= active.position.timeout_ms;
            ctx.uwb_fix_valid = fresh;
            ctx.uwb_received_ms = last_uwb_received_ms;
            const bool encoder_ready = wheelControl().odometryMeasurement(measurement, now_ms);
            if (fresh && encoder_ready) {
                const auto axle = active.geometry.uwb_offset_measured
                    ? nav::tagToAxle(last_uwb.position.x_m,last_uwb.position.y_m,measurement.heading_rad,active.geometry)
                    : last_uwb.position;
                const float dx = measurement.position.x_m - axle.x_m;
                const float dy = measurement.position.y_m - axle.y_m;
                ctx.uwb_disagreement_m = std::sqrt(dx * dx + dy * dy);
                if (new_fix && ctx.uwb_disagreement_m<=active.execution.uwb_max_disagreement_m)
                    wheelControl().correctGlobalPosition(axle);
            }
            has_measurement = fresh && encoder_ready &&
                ctx.uwb_disagreement_m <= active.execution.uwb_max_disagreement_m;
            ctx.position_verified = has_measurement;
        } else {
            ctx.position_verified = false;
            ctx.uwb_fix_valid = false;
        }
        if (has_measurement) {
            // The FSM performs full validation; the task only forwards the
            // sample together with the local monotonic receive time.
            ctx.latest_position.publish(measurement, now_ms);
            ++ctx.position_samples;
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POSITION_PERIOD_MS));
    }
#endif  // NAVIGATION_USE_MOCK_POSITION
}

/// Runs AS5600 acquisition, wheel velocity PID, odometry and STEP-rate output.
/// Navigation only publishes bounded wheel targets; this task owns feedback
/// control at 100 Hz and stops the actuator on any encoder fault.
void taskWheelControl(void*) {
    waitForStartup(context());
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        wheelControl().update(nav::monotonicNanos() / 1000ull);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(WHEEL_CONTROL_PERIOD_MS));
    }
}

/// Parses console commands and raises the corresponding flags.
void taskCommands(void*) {
    FirmwareContext& ctx = context();
    waitForStartup(ctx);
    char line[SERIAL_LINE_BUFFER];
    std::size_t length = 0;
    bool discarding_line = false;
    nav::SerialPositionProvider mock_line_parser(nullptr, TROLLEY_ID);

    for (;;) {
#if NAVIGATION_ENABLE_MQTT_TELEMETRY && NAVIGATION_ENABLE_MQTT_CONTROL
        char mqtt_line[SERIAL_LINE_BUFFER]{};
        if (mqttTelemetry().takeCommand(mqtt_line, sizeof(mqtt_line))) {
            DashboardCommand mqtt_command;
            char mqtt_error[96] = {};
            if (parseDashboardCommand(mqtt_line, mqtt_command, mqtt_error, sizeof(mqtt_error))) {
                applyMqttDashboardCommand(mqtt_command, ctx);
            } else {
                NAV_LOG_WARN("MQTT", "rejected invalid command: %s", mqtt_error);
                char response[192]{};
                std::snprintf(response, sizeof(response),
                              "{\"type\":\"error\",\"protocol_version\":1,\"message\":\"%s\"}",
                              mqtt_error);
                mqttTelemetry().queueResponse(response);
            }
        }
#endif
        while (Serial.available() > 0) {
            const char c = static_cast<char>(Serial.read());
            if (c == '\n' || c == '\r') {
                if (discarding_line) {
                    discarding_line = false;
                    length = 0;
                    continue;
                }
                if (length == 0) {
                    continue;
                }
                line[length] = '\0';
                if (std::strcmp(line, "WIFI:STATUS") == 0) {
                    serialPrintfLocked("WIFI: status=%d ip=%s clock=%ld\n",
                        static_cast<int>(WiFi.status()), WiFi.localIP().toString().c_str(),
                        static_cast<long>(std::time(nullptr)));
                    length = 0;
                    continue;
                }
                if (std::strcmp(line, "WIFI:RESET") == 0) {
                    // USB-only recovery: erase saved network, then restart into setup AP.
                    Preferences wifi_preferences;
                    const bool opened = wifi_preferences.begin("trolley-wifi", false);
                    const bool cleared = opened && wifi_preferences.clear() &&
                                         wifi_preferences.putBool("force", true) == 1;
                    if (opened) wifi_preferences.end();
                    serialPrintlnLocked(cleared ? "WIFI: credentials cleared; restarting" :
                                               "WIFI: unable to clear credentials");
                    if (cleared) { delay(100); ESP.restart(); }
                    length = 0;
                    continue;
                }
                nav::ParsedCommand command;
                const bool looks_like_position =
                    std::strncmp(line, "POS:", 4) == 0 ||
                    (line[0] == '{' && std::strstr(line, "\"schema_version\"") != nullptr &&
                     std::strstr(line, "\"position\"") != nullptr);
                if (ctx.position_source == nav::PositionSourceMode::EXTERNAL_MOCK_UWB &&
                    looks_like_position) {
                    nav::PositionMeasurement measurement;
                    if (mock_line_parser.parseLine(line, length, measurement) &&
                        std::strcmp(measurement.trolley_id, TROLLEY_ID) == 0) {
                        ctx.latest_position.publish(measurement, nav::monotonicMillis());
                        ++ctx.position_samples;
                    } else {
                        ++g_malformed_position_lines;
                        serialPrintlnLocked("{\"type\":\"error\",\"protocol_version\":1,\"message\":\"invalid mock position\"}");
                    }
                } else if (line[0] == '{' && std::strstr(line, "\"type\"") != nullptr) {
                    DashboardCommand dashboard_command;
                    char dashboard_error[96] = {};
                    if (parseDashboardCommand(line, dashboard_command, dashboard_error, sizeof(dashboard_error))) {
                        if (queueExecutionCommand(dashboard_command,ctx)) {
                            length = 0;
                            continue;
                        }
                        switch (dashboard_command.kind) {
                            case DashboardCommandKind::GEOMETRY_REPLACE:
                            case DashboardCommandKind::GEOMETRY_SET:
                            case DashboardCommandKind::CALIBRATION_ARM:
                            case DashboardCommandKind::CALIBRATION_MOVE:
                            case DashboardCommandKind::CALIBRATION_HEARTBEAT:
                                serialPrintfLocked("{\"type\":\"%s\",\"message\":\"calibration command\"}\n",calibrationCommand(dashboard_command,ctx)?"ack":"error");
                                break;
                            case DashboardCommandKind::HELLO:
                                serialPrintfLocked("{\"type\":\"ack\",\"protocol_version\":%u,\"config_revision\":%lu,\"message\":\"Smart Trolley firmware %s\"}\n",
                                              kDashboardProtocolVersion,
                                              static_cast<unsigned long>(configStore().revision()),
                                              FIRMWARE_VERSION);
                                break;
                            case DashboardCommandKind::MANUAL:
                                ctx.manual_linear_mps = dashboard_command.linear_mps;
                                ctx.manual_angular_radps = dashboard_command.angular_radps;
                                // The timeout consumer uses nav::monotonicMillis().
                                // Using millis() here can put the two samples on
                                // opposite sides of a tick and underflow the
                                // unsigned age calculation into an instant stop.
                                ctx.manual_heartbeat_ms =
                                    static_cast<uint32_t>(nav::monotonicMillis());
                                ctx.command_manual_update = true;
                                break;
                            case DashboardCommandKind::ESTOP: ctx.command_estop = true; break;
                            case DashboardCommandKind::RESET_ESTOP: ctx.command_clear_estop = true; break;
                            case DashboardCommandKind::NAVIGATION_STOP: ctx.command_stop = true; break;
                            case DashboardCommandKind::NAVIGATION_DESTINATION:
                                ctx.manual_active = false;
                                ctx.command_destination = dashboard_command.node_id;
                                break;
                            case DashboardCommandKind::CONFIG_GET:
                            {
                                char config_json[4096] = {};
                                nav::NavigationConfig active = wheelControl().enabled()
                                    ? wheelControl().configSnapshot() : motorDriverConfig();
                                active.position_source = ctx.position_source;
                                configStore().formatJson(active, config_json, sizeof(config_json));
                                serialPrintLocked(config_json);
                                break;
                            }
                            case DashboardCommandKind::CONFIG_SAVE:
                            {
                                nav::NavigationConfig active = wheelControl().enabled()
                                    ? wheelControl().configSnapshot() : motorDriverConfig();
                                active.position_source = ctx.position_source;
                                const bool ok = configStore().save(active);
                                serialPrintfLocked("{\"type\":\"%s\",\"protocol_version\":1,\"config_revision\":%lu,\"message\":\"%s\"}\n",
                                              ok ? "ack" : "error",
                                              static_cast<unsigned long>(configStore().revision()),
                                              ok ? "configuration persisted" : "configuration save failed");
                                break;
                            }
                            case DashboardCommandKind::CONFIG_DEFAULTS:
                            {
                                ctx.manual_active = false;
                                ctx.command_stop = true;
                                const bool ok = configStore().restoreDefaults();
                                serialPrintfLocked("{\"type\":\"%s\",\"protocol_version\":1,\"config_revision\":0,\"message\":\"%s\"}\n",
                                              ok ? "ack" : "error",
                                              ok ? "factory defaults selected; reboot required" : "failed to restore defaults");
                                break;
                            }
                            case DashboardCommandKind::PID_SET:
                            {
                                bool ok = true;
                                if (dashboard_command.heading_pid) {
                                    ok = false;
                                    if (xSemaphoreTake(ctx.status_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                                        ok = ctx.fsm.setHeadingPidGains(
                                            dashboard_command.kp, dashboard_command.ki,
                                            dashboard_command.kd);
                                        xSemaphoreGive(ctx.status_mutex);
                                    }
                                    ok = ok && wheelControl().recordHeadingPid(
                                        dashboard_command.kp, dashboard_command.ki,
                                        dashboard_command.kd);
                                } else {
                                    ok = wheelControl().requestPidUpdate(
                                        dashboard_command.right_wheel, dashboard_command.kp,
                                        dashboard_command.ki, dashboard_command.kd);
                                }
                                serialPrintfLocked("{\"type\":\"%s\",\"protocol_version\":1,\"message\":\"%s PID %s\"}\n",
                                              ok ? "ack" : "error",
                                              dashboard_command.heading_pid ? "heading" :
                                              dashboard_command.right_wheel ? "right wheel" : "left wheel",
                                              ok ? "applied (not yet persisted)" : "rejected");
                                break;
                            }
                            case DashboardCommandKind::POSITION_SOURCE:
                                ctx.command_position_source = dashboard_command.position_source;
                                serialPrintlnLocked("{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"position source change queued; navigation will stop\"}");
                                break;
                            case DashboardCommandKind::ENCODER_ZERO:
                                ctx.command_encoder_zero = true;
                                serialPrintlnLocked("{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"encoder zero queued; navigation will stop\"}");
                                break;
                            case DashboardCommandKind::ODOMETRY_SET_POSE:
                                ctx.command_pose_x_m = dashboard_command.pose_x_m;
                                ctx.command_pose_y_m = dashboard_command.pose_y_m;
                                ctx.command_pose_heading_rad = dashboard_command.pose_heading_rad;
                                ctx.command_set_pose = true;
                                serialPrintlnLocked("{\"type\":\"ack\",\"protocol_version\":1,\"message\":\"initial pose queued; navigation will stop\"}");
                                break;
                            default: break;
                        }
                    } else {
                        serialPrintfLocked("{\"type\":\"error\",\"protocol_version\":1,\"message\":\"%s\"}\n", dashboard_error);
                    }
                } else if (nav::parseCommand(line, command)) {
                    switch (command.kind) {
                        case nav::CommandKind::DESTINATION:
                            if (command.argument > 0) {
                                ctx.command_destination = command.argument;
                                serialPrintfLocked("CMD: destination queued -> node %d\n",
                                              command.argument);
                            } else {
                                serialPrintlnLocked("CMD: usage: destination <node_id>");
                            }
                            break;
                        case nav::CommandKind::START:
                            ctx.command_destination = -2;  // sentinel: "start"
                            break;
                        case nav::CommandKind::ARM:
                        case nav::CommandKind::RESUME:
                            ctx.execution_valid_until_ms=nav::monotonicMillis()+350;
                            ctx.command_execution=command.kind==nav::CommandKind::ARM?1:4;
                            break;
                        case nav::CommandKind::PAUSE: ctx.command_execution=3; break;
                        case nav::CommandKind::STOP:
                            ctx.command_stop = true;
                            break;
                        case nav::CommandKind::CANCEL:
                            ctx.command_cancel = true;
                            break;
                        case nav::CommandKind::ESTOP:
                            ctx.command_estop = true;
                            break;
                        case nav::CommandKind::CLEAR_ESTOP:
                            ctx.command_clear_estop = true;
                            break;
                        case nav::CommandKind::REPLAN:
                            ctx.command_replan = true;
                            break;
                        case nav::CommandKind::DEBUG_ON:
                            nav::setLogLevel(nav::LogLevel::DEBUG);
                            serialPrintlnLocked("CMD: debug logging on");
                            break;
                        case nav::CommandKind::DEBUG_OFF:
                            nav::setLogLevel(nav::LogLevel::INFO);
                            serialPrintlnLocked("CMD: debug logging off");
                            break;
                        case nav::CommandKind::HELP:
                            serialPrintLocked(nav::commandHelpText());
                            break;
                        case nav::CommandKind::STEPPER_STATUS:
                            if (StepperMotorDriver* stepper = stepperDriver()) {
                                const nav::StepperAxis& left = stepper->leftAxis();
                                const nav::StepperAxis& right = stepper->rightAxis();
                                serialPrintfLocked(
                                    "{\"type\":\"stepper_status\",\"left_steps\":%llu,"
                                    "\"right_steps\":%llu,\"left_gpio_pulses\":%lu,"
                                    "\"right_gpio_pulses\":%lu,\"left_rate_hz\":%.2f,"
                                    "\"right_rate_hz\":%.2f,\"left_dir\":%d,\"right_dir\":%d}\n",
                                    static_cast<unsigned long long>(left.emittedSteps()),
                                    static_cast<unsigned long long>(right.emittedSteps()),
                                    static_cast<unsigned long>(stepper->leftHardwarePulses()),
                                    static_cast<unsigned long>(stepper->rightHardwarePulses()),
                                    static_cast<double>(left.currentRateHz()),
                                    static_cast<double>(right.currentRateHz()),
                                    left.direction(), right.direction());
                            } else {
                                serialPrintlnLocked(
                                    "{\"type\":\"error\",\"message\":\"stepper driver unavailable\"}");
                            }
                            break;
                        default:
                            // status/graph/route/position are answered directly
                            // by the command task because they only read state.
                            break;
                    }
                    if (command.kind == nav::CommandKind::UNKNOWN) {
                        serialPrintfLocked("CMD: unknown command '%s' (try 'help')\n", command.raw);
                    }
                }
                length = 0;
                continue;
            }
            if (discarding_line) continue;
            if (length < SERIAL_LINE_BUFFER - 1) {
                line[length++] = c;
            } else {
                // Overflow: drop the line rather than corrupting the parser.
                length = 0;
                discarding_line = true;
                ++ctx.position_rejected;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

#if NAVIGATION_ENABLE_MQTT_TELEMETRY && NAVIGATION_ENABLE_MQTT_SERVICE
/// Owns all Wi-Fi socket traffic. It intentionally has no authority over the
/// motors: MQTT messages are copied to a bounded queue consumed by taskCommands.
void taskMqtt(void*) {
    NAV_LOG_INFO("MQTT", "network task started");
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        mqttTelemetry().service();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}
#endif

/// Publishes telemetry at the configured rate.
void taskTelemetry(void*) {
    FirmwareContext& ctx = context();
    waitForStartup(ctx);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        if (ctx.telemetry != nullptr && xSemaphoreTake(ctx.status_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            const nav::NavigationStatus status = ctx.fsm.status();
            xSemaphoreGive(ctx.status_mutex);
            ctx.telemetry->serviceMessages();
            ctx.telemetry->publishJson(status, nav::monotonicMillis());
#if NAVIGATION_ENABLE_MQTT_TELEMETRY
            // TaskCommands owns PubSubClient::loop()/network I/O. This task
            // only enqueues telemetry through the mirror sink.
#endif
            if (wheelControl().enabled()) {
                ctx.telemetry->publishWheelJson(wheelControl().snapshot(),
                                                nav::monotonicMillis());
            }
            const uint64_t now_ms = nav::monotonicMillis();
            ctx.telemetry->publishVerificationJson(
                static_cast<unsigned>(ctx.position_source),
                ctx.position_verified, ctx.uwb_fix_valid, ctx.uwb_x_m,
                ctx.uwb_y_m, ctx.uwb_quality, ctx.uwb_disagreement_m,
                ctx.uwb_received_ms == 0 ? UINT32_MAX :
                    static_cast<uint32_t>(now_ms - ctx.uwb_received_ms), now_ms);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

/// Runs the navigation control loop at 20 Hz and actuates the motors.
void taskNavigation(void*) {
    FirmwareContext& ctx = context();
    waitForStartup(ctx);
    IMotorDriver& motors = motorDriver();
    nav::LogLevel last_logged_state = nav::LogLevel::INFO;
    (void)last_logged_state;

    // Motors must be stopped before the first control cycle, whatever the FSM
    // believes its state to be.
    motors.stop();

#if CONFIG_FREERTOS_USE_TASK_WATCHDOG && NAVIGATION_ENABLE_TASK_WATCHDOG
    // Subscribe only this task: the watchdog exists to catch a stalled *control
    // loop*, not to police the I/O tasks.
    esp_task_wdt_add(nullptr);
#endif

    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_loop_us = static_cast<uint32_t>(nav::monotonicNanos() / 1000ull);
    uint32_t position_sequence = 0;
    bool wheel_fault_reported = false;

    for (;;) {
        nav::MotionConfig requested_motion;
        nav::MotionExecutionConfig requested_execution;
        portENTER_CRITICAL(&ctx.motion_config_mux);
        const bool configure_motion=ctx.motion_config_pending && !ctx.command_estop;
        if(configure_motion) {
            requested_motion=ctx.requested_motion; requested_execution=ctx.requested_execution;
            ctx.motion_config_pending=false;
        }
        portEXIT_CRITICAL(&ctx.motion_config_mux);
        if(configure_motion) {
            const bool idle=!ctx.manual_active && !ctx.command_manual_update && !ctx.fsm.emergencyStopActive() &&
                ctx.fsm.state()!=nav::NavState::NAVIGATING && !wheelControl().calibrationBusy();
            auto candidate=ctx.fsm.config(); candidate.motion=requested_motion; candidate.execution=requested_execution;
            bool ok=idle && nav::validateConfig(candidate).valid &&
                wheelControl().configureMotion(requested_motion,requested_execution);
            if(ok) ok=ctx.fsm.setMotionConfig(requested_motion,requested_execution) &&
                refreshSafeGraph(*const_cast<nav::Graph*>(ctx.fsm.graph()),candidate);
            if(!ok && idle) stopForFault(ctx, "motion_config");
            ctx.telemetry->publishEvent("CONFIG",ok?"motion limits applied; save to NVS explicitly":"motion limits rejected");
        }

        if (wheelControl().enabled()) {
            const auto active = wheelControl().configSnapshot();
            if (xSemaphoreTake(ctx.status_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                const auto& g=ctx.fsm.config().geometry;
                if (g.left_effective_diameter_m!=active.geometry.left_effective_diameter_m ||
                    g.right_effective_diameter_m!=active.geometry.right_effective_diameter_m ||
                    g.effective_track_width_m!=active.geometry.effective_track_width_m ||
                    g.overall_length_m!=active.geometry.overall_length_m || g.overall_width_m!=active.geometry.overall_width_m ||
                    g.front_overhang_m!=active.geometry.front_overhang_m || g.rear_overhang_m!=active.geometry.rear_overhang_m ||
                    g.caster_trail_m!=active.geometry.caster_trail_m || g.wheelbase_m!=active.geometry.wheelbase_m) {
                    ctx.fsm.stopNavigation();
                    if (!refreshSafeGraph(*const_cast<nav::Graph*>(ctx.fsm.graph()),active)) {
                        stopForFault(ctx, "geometry_config");
                    }
                    ctx.fsm.setGeometry(active.geometry);
                }
                xSemaphoreGive(ctx.status_mutex);
            }
        }

        // --- apply queued commands ---------------------------------------
        if (ctx.command_estop) {
            ctx.command_execution = 0;
            ctx.command_estop = false;
            ctx.command_clear_estop = false;
            ctx.command_manual_update = false;
            ctx.command_destination = -1;
            // Cut STEP generation/driver enable before the FSM state change.
            // A normal stop is ramped; E-stop must be immediate.
            if (StepperMotorDriver* stepper = stepperDriver()) {
                if (wheelControl().enabled()) wheelControl().emergencyStop();
                else stepper->emergencyStop();
            } else {
                motors.stop();
            }
            ctx.fsm.emergencyStop();
            ctx.manual_active = false;
            ctx.telemetry->publishEvent("ESTOP", "emergency stop engaged");
        }
        if (ctx.command_clear_estop) {
            ctx.command_clear_estop = false;
            ctx.manual_active = false;
            ctx.command_manual_update = false;
            ctx.fsm.clearEmergencyStop();
            if (wheelControl().enabled()) wheelControl().clearEmergencyStop(); else motors.stop();
            ctx.telemetry->publishEvent("ESTOP", "emergency stop cleared (start required)");
        }
        if (ctx.command_cancel) {
            wheelControl().clearFault();
            ctx.command_manual_update = false;
            ctx.command_execution = 0;
            ctx.command_cancel = false;
            ctx.fsm.cancelNavigation();
            ctx.manual_active = false;
            if (wheelControl().enabled()) wheelControl().stop(); else motors.stop();
        }
        if (ctx.command_stop) {
            wheelControl().clearFault();
            ctx.command_manual_update = false;
            ctx.command_execution = 0;
            ctx.command_stop = false;
            ctx.fsm.stopNavigation();
            ctx.manual_active = false;
            if (wheelControl().enabled()) wheelControl().stop(); else motors.stop();
        }
        if (ctx.command_replan) {
            ctx.command_replan = false;
            ctx.fsm.requestReplan();
        }
        if (ctx.command_manual_update) {
            ctx.command_manual_update = false;
            if (ctx.manual_linear_mps == 0 && ctx.manual_angular_radps == 0) wheelControl().clearFault();
            // Transfer actuator ownership only after autonomous motion stops.
            // A heartbeat timeout can therefore never resume the old route.
            if (!ctx.fsm.emergencyStopActive() && !wheelControl().emergencyStopActive() && !wheelControl().faultStopActive()) {
                if (!ctx.manual_active) ctx.fsm.stopNavigation();
                ctx.manual_active = true;
            } else {
                ctx.manual_active = false;
            }
        }
        if (ctx.command_position_source >= 0) {
            const int requested = ctx.command_position_source;
            ctx.command_position_source = -1;
            ctx.manual_active = false;
            ctx.fsm.stopNavigation();
            wheelControl().stop();
            ctx.latest_position.clear();
            ctx.fsm.notifyPositionStreamLost();
            ctx.position_verified = false;
            ctx.uwb_fix_valid = false;
            ctx.position_source = static_cast<nav::PositionSourceMode>(requested);
            if (wheelControl().enabled()) wheelControl().setPositionSource(ctx.position_source);
            ctx.telemetry->publishEvent("POSITION_SOURCE",
                requested == 0 ? "encoder odometry selected; explicit start required" :
                requested == 1 ? "external mock UWB selected; explicit start required" :
                                 "real UWB selected; explicit start required");
        }
        if (ctx.command_encoder_zero) {
            ctx.pose_initialized=false;
            ctx.pending_pose_reset_count=UINT32_MAX;
            ctx.command_encoder_zero = false;
            ctx.manual_active = false;
            ctx.fsm.stopNavigation();
            wheelControl().stop();
            const nav::OdometryPose pose = wheelControl().snapshot().odometry.pose;
            const bool ok = wheelControl().requestOdometryReset(pose, true);
            ctx.telemetry->publishEvent("ENCODER_ZERO",
                ok ? "encoders zeroed; explicit start required" : "encoder zero rejected");
        }
        if (ctx.command_set_pose) {
            ctx.command_set_pose = false;
            ctx.manual_active = false;
            ctx.fsm.stopNavigation();
            wheelControl().stop();
            nav::OdometryPose pose;
            pose.x_m = ctx.command_pose_x_m;
            pose.y_m = ctx.command_pose_y_m;
            pose.heading_rad = ctx.command_pose_heading_rad;
            ctx.pose_initialized=false;
            const uint32_t reset_count=wheelControl().snapshot().pose_reset_count;
            const bool ok = wheelControl().requestOdometryReset(pose, false);
            ctx.pending_pose_reset_count=ok?reset_count:UINT32_MAX;
            ctx.latest_position.clear();
            ctx.position_verified = false;
            ctx.fsm.notifyPositionStreamLost();
            ctx.telemetry->publishEvent("ODOMETRY_POSE",
                ok ? "initial pose applied; explicit start required" : "initial pose rejected");
        }
        if (ctx.command_destination != -1) {
            const int requested = ctx.command_destination;
            ctx.command_destination = -1;
            if (requested == -2) {
                // "start" command: resume the destination held across an E-stop.
                const bool ok = ctx.fsm.startNavigation();
                ctx.telemetry->publishEvent("NAV", ok ? "start accepted" : "start rejected");
            } else {
                const bool ok = ctx.fsm.requestDestination(requested);
                ctx.telemetry->publishEvent("NAV", ok ? "destination accepted" : "destination rejected");
            }
        }

        if (wheelControl().enabled()) {
            const auto wheels=wheelControl().snapshot();
            if(ctx.pending_pose_reset_count!=UINT32_MAX && wheels.pose_reset_count>ctx.pending_pose_reset_count) {
                ctx.pose_initialized=true; ctx.pending_pose_reset_count=UINT32_MAX;
            }
            const auto& g=ctx.fsm.config().geometry;
            nav::MotionFeedback feedback;
            feedback.left_m=wheels.left_encoder.wheel_revolutions*nav::kPi*g.left_effective_diameter_m;
            feedback.right_m=wheels.right_encoder.wheel_revolutions*nav::kPi*g.right_effective_diameter_m;
            feedback.position={wheels.odometry.pose.x_m,wheels.odometry.pose.y_m};
            feedback.heading_rad=wheels.odometry.pose.heading_rad;
            feedback.linear_mps=wheels.odometry.linear_velocity_mps;
            feedback.angular_radps=wheels.odometry.angular_velocity_radps;
            feedback.timestamp_ms=std::min(wheels.left_encoder.timestamp_us,wheels.right_encoder.timestamp_us)/1000;
            feedback.valid=wheels.encoder_healthy && wheels.odometry.valid;
            feedback.pose_initialized=ctx.pose_initialized;
            ctx.fsm.submitMotionFeedback(feedback);
        }
        if (ctx.command_execution) {
            const int action=ctx.command_execution;
            ctx.command_execution=0;
            const uint64_t now_ms = nav::monotonicMillis();
            bool ok=false;
            if (!ctx.manual_active && !wheelControl().calibrationBusy() &&
                (action==3 || (now_ms<=ctx.execution_valid_until_ms && NAVIGATION_ENABLE_TASK_WATCHDOG))) {
                if (action==1) {
                    wheelControl().clearFault();
                    ok=!wheelControl().faultStopActive() && ctx.fsm.armNavigation(now_ms);
                }
                if (action==2) ok=ctx.fsm.startNavigation();
                if (action==3) { ctx.fsm.pauseNavigation(); ok=true; }
                if (action==4) ok=ctx.fsm.resumeNavigation(now_ms);
            }
            ctx.telemetry->publishEvent("EXECUTION",ok?"command accepted":"command rejected");
        }

        // --- feed the newest position ------------------------------------
        if (!wheelControl().faultStopActive()) wheel_fault_reported = false;
        if (wheelControl().enabled() && wheelControl().faultStopActive() && !wheel_fault_reported) {
            stopForFault(ctx, wheelControl().snapshot().fault_reason);
            wheel_fault_reported = true;
        }
        nav::PositionMeasurement measurement;
        uint64_t received_at_ms = 0;
        const bool source_ready = ctx.position_source == nav::PositionSourceMode::EXTERNAL_MOCK_UWB ||
            (ctx.position_verified && ctx.latest_position.ageMs(nav::monotonicMillis()) <= ctx.fsm.config().position.timeout_ms);
        if (!source_ready && ctx.fsm.status().state == nav::NavState::NAVIGATING) {
            // A missing encoder or disagreeing/stale UWB fix must remove STEP
            // output immediately; this fault does not engage the operator's E-stop.
            stopForFault(ctx, "position_verification");
        }
        if (!source_ready) {
            ctx.fsm.notifyPositionStreamLost();
        }
        if (source_ready && ctx.latest_position.read(measurement, received_at_ms, position_sequence)) {
            const nav::MeasurementStatus status =
                ctx.fsm.submitPosition(measurement, nav::monotonicMillis());
            if (status != nav::MeasurementStatus::OK) {
                ++ctx.position_rejected;
            }
        }

        // --- one control cycle -------------------------------------------
        if (xSemaphoreTake(ctx.status_mutex, 0) == pdTRUE) {
            ctx.fsm.update(nav::monotonicMillis());
            xSemaphoreGive(ctx.status_mutex);
        }
        const nav::NavigationStatus& status = ctx.fsm.status();
        if (status.state==nav::NavState::ERROR && ctx.fsm.config().execution.enabled) {
            stopForFault(ctx, "navigation_error");
        }

        // Safety gate: the FSM is the single authority on whether motion is
        // allowed, but the motor layer re-checks the emergency stop so a latched
        // E-stop can never be overridden by a stale status field.
        // Read the heartbeat before the clock: it can advance during this cycle.
        const uint32_t manual_heartbeat_ms = ctx.manual_heartbeat_ms;
        const uint32_t manual_now_ms = static_cast<uint32_t>(nav::monotonicMillis());
        const bool manual_timed_out = ctx.manual_active &&
            static_cast<uint32_t>(manual_now_ms - manual_heartbeat_ms) > MANUAL_COMMAND_TIMEOUT_MS;
        if (manual_timed_out) {
            ctx.manual_active = false;
            if (wheelControl().enabled()) wheelControl().stop(); else motors.stop();
            ctx.telemetry->publishEvent("WATCHDOG", "manual command heartbeat timed out");
        }
        if (wheelControl().calibrationBusy() && !ctx.manual_active &&
            status.state != nav::NavState::NAVIGATING && !ctx.fsm.emergencyStopActive()) {
            // The 100 Hz wheel task exclusively owns the bounded calibration move.
        } else if (ctx.manual_active && !ctx.fsm.emergencyStopActive()) {
            const nav::Twist manual_twist{ctx.manual_linear_mps, ctx.manual_angular_radps};
            const nav::MotorCommand manual_motor =
                nav::twistToMotorCommand(manual_twist, ctx.fsm.config().drive);
            if (wheelControl().enabled()) {
                wheelControl().setNormalizedTarget(manual_motor.left, manual_motor.right);
            } else {
                motors.setBoth(manual_motor.left, manual_motor.right);
            }
        } else if (source_ready && status.state == nav::NavState::NAVIGATING && !ctx.fsm.emergencyStopActive()) {
            if (wheelControl().enabled()) {
                wheelControl().setNormalizedTarget(status.motor.left, status.motor.right);
            } else {
                motors.setBoth(status.motor.left, status.motor.right);
            }
        } else {
            if (wheelControl().enabled()) wheelControl().stop(); else motors.stop();
        }

        // The high-rate ISR only emits integer GPIO pulses. Advance the
        // float-based motion profile here, in normal task context.
        if (StepperMotorDriver* stepper = stepperDriver()) {
            if (!wheelControl().enabled())
                stepper->planPulseGenerator(static_cast<float>(NAVIGATION_PERIOD_MS) / 1000.0f);
        }

        // --- loop timing diagnostics -------------------------------------
        const uint32_t now_us = static_cast<uint32_t>(nav::monotonicNanos() / 1000ull);
        const uint32_t elapsed_us = now_us - last_loop_us;
        last_loop_us = now_us;
        if (elapsed_us > NAVIGATION_PERIOD_MS * 1000u * 2u) {
            ++ctx.loop_overruns;
            NAV_LOG_WARN("NAV", "control loop overrun: %lu us (target %lu us)",
                         static_cast<unsigned long>(elapsed_us),
                         static_cast<unsigned long>(NAVIGATION_PERIOD_MS * 1000u));
        }

#if CONFIG_FREERTOS_USE_TASK_WATCHDOG && NAVIGATION_ENABLE_TASK_WATCHDOG
        esp_task_wdt_reset();
#endif
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(NAVIGATION_PERIOD_MS));
    }
}

}  // namespace

void setup() {
    // 1. Serial first: the very first thing a developer needs is the log.
    Serial.begin(115200);
    initialiseSerialOutput();
    const uint32_t serial_start = millis();
    while (!Serial && (millis() - serial_start) < 1500) {
        delay(10);  // bounded wait: never block start-up indefinitely
    }
    delay(50);

    nav::setLogSink(serialLogSink);
#if NAV_LOG_LEVEL >= 3
    nav::setLogLevel(nav::LogLevel::DEBUG);
#else
    nav::setLogLevel(nav::LogLevel::INFO);
#endif

    Serial.println();
    NAV_LOG_INFO("BOOT", "Smart Trolley navigation firmware v%s (ESP32-S3)",
                 FIRMWARE_VERSION);

#if NAVIGATION_ENABLE_MQTT_TELEMETRY
    // WiFi.begin() is called from Arduino's setup task, matching the stable
    // diagnostic image. TaskMqtt subsequently owns only MQTT socket I/O.
    delay(1200);
    wifiSetup().begin();
    mqttTelemetry().begin();
#elif NAVIGATION_POSITION_TRANSPORT == 1 || NAVIGATION_POSITION_TRANSPORT == 2
    wifiSetup().begin();
#endif

    // 2. Load the configuration BEFORE building the actuator, because
    //    `drive_kind` selects which driver to instantiate.
    static nav::Graph graph;
    char error[192] = {};
    if (!nav::loadGraph(builtinGraphJson(), graph, error, sizeof(error))) {
        NAV_LOG_ERROR("BOOT", "graph load failed: %s", error);
        for (;;) {
            delay(1000);
        }
    }
    nav::NavigationConfig config;
    if (!nav::loadNavigationConfig(builtinNavigationJson(), config, error, sizeof(error))) {
        NAV_LOG_ERROR("BOOT", "navigation config load failed: %s", error);
        for (;;) {
            delay(1000);
        }
    }
    bool loaded_persisted_config = false;
#if NAVIGATION_ENABLE_PERSISTED_CONFIG
    loaded_persisted_config = configStore().begin(config);
#endif
    if (!nav::validateConfig(config).valid) {
        NAV_LOG_ERROR("BOOT", "persisted configuration invalid; halting safely");
        for (;;) delay(1000);
    }
    // Firmware always requires explicit ARM/START; legacy follower mode is simulator-only.
    config.execution.enabled=true;
    if (config.execution.enabled) {
        if (!refreshSafeGraph(graph,config)) {
            NAV_LOG_ERROR("BOOT","invalid navigation scene; halting safely");
            for (;;) delay(1000);
        }
    }
    NAV_LOG_INFO("CFG", "%s configuration revision %lu",
                 loaded_persisted_config ? "loaded persisted" : "using repository default",
                 static_cast<unsigned long>(configStore().revision()));
#if NAVIGATION_USE_MOCK_POSITION
    config.position_source = nav::PositionSourceMode::EXTERNAL_MOCK_UWB;
#endif
#if !NAVIGATION_ENABLE_WHEEL_CLOSED_LOOP
    // Local open-loop bench profile: do not start AS5600 I2C work when the
    // encoder hardware is unavailable or still being wired.
    config.wheel_closed_loop_enabled = false;
#endif
    setMotorDriverConfig(config);

    // 3. Safety: stop the motors before anything else can command them.
    initialiseMotorDriver();
    motorDriver().stop();
    if (config.drive_kind == nav::DriveKind::STEPPER_STEP_DIR &&
        config.wheel_closed_loop_enabled) {
        if (!wheelControl().begin(config, stepperDriver())) {
            NAV_LOG_ERROR("WHEEL", "closed-loop wheel control initialization failed; motors remain stopped");
            motorDriver().stop();
            for (;;) {
                delay(1000);
            }
        } else {
            NAV_LOG_INFO("WHEEL", "AS5600 buses + wheel PID configured at %.0f Hz; waiting for valid sensor feedback",
                         static_cast<double>(config.control.wheel_rate_hz));
        }
    }

    FirmwareContext& ctx = context();
    ctx.position_source = config.position_source;
    ctx.boot_id=esp_random();
    ctx.status_mutex = xSemaphoreCreateMutex();
    if (ctx.status_mutex == nullptr) {
        NAV_LOG_ERROR("BOOT", "cannot create status mutex; halting with motors stopped");
        motorDriver().stop();
        for (;;) {
            delay(1000);
        }
    }
    ctx.startup_gate = xEventGroupCreate();
    if (ctx.startup_gate == nullptr) {
        NAV_LOG_ERROR("BOOT", "cannot create startup gate; halting with motors stopped");
        motorDriver().stop();
        for (;;) {
            delay(1000);
        }
    }

    static SerialTelemetrySink serial_sink(Serial);
#if NAVIGATION_ENABLE_MQTT_TELEMETRY
    static MqttTelemetrySink& mqtt_sink = mqttTelemetry();
    static TelemetryPublisher telemetry(&serial_sink, &mqtt_sink);
#else
    static TelemetryPublisher telemetry(&serial_sink);
#endif
    ctx.telemetry = &telemetry;

    // 4. Initialise the navigation core with the same graph and configuration.
    const nav::ConfigValidation validation = ctx.fsm.begin(&graph, config);
    ctx.fsm.setMotionScene(config.execution.enabled?&navigation_scene:nullptr);
    if (!validation.valid) {
        NAV_LOG_ERROR("BOOT", "navigation init failed: %s", validation.message);
        motorDriver().stop();
        for (;;) {
            delay(1000);
        }
    }
    NAV_LOG_INFO("BOOT", "graph: %d nodes, %d edges", graph.nodeCount(), graph.edgeCount());
    NAV_LOG_INFO("BOOT", "control loop %lu Hz, telemetry %lu Hz",
                 static_cast<unsigned long>(1000u / NAVIGATION_PERIOD_MS),
                 static_cast<unsigned long>(1000u / TELEMETRY_PERIOD_MS));

    // 4. Initialise the watchdog before creating its subscribed task. The
    // navigation task can run immediately after xTaskCreatePinnedToCore(), so
    // initialising it later races esp_task_wdt_add() during boot.
#if CONFIG_FREERTOS_USE_TASK_WATCHDOG && NAVIGATION_ENABLE_TASK_WATCHDOG
    esp_task_wdt_init(NAVIGATION_WATCHDOG_TIMEOUT_S, true);
#endif

    // 5. Start the tasks.
    const BaseType_t navigation_ok = xTaskCreatePinnedToCore(
        taskNavigation, "TaskNavigation", NAVIGATION_TASK_STACK, nullptr,
        NAVIGATION_TASK_PRIORITY, nullptr, NAVIGATION_TASK_CORE);
    BaseType_t wheel_control_ok = pdPASS;
    if (wheelControl().enabled()) {
        wheel_control_ok = xTaskCreatePinnedToCore(
            taskWheelControl, "TaskWheelControl", WHEEL_CONTROL_TASK_STACK, nullptr,
            WHEEL_CONTROL_TASK_PRIORITY, nullptr, NAVIGATION_TASK_CORE);
    }
    const BaseType_t position_ok = xTaskCreatePinnedToCore(
        taskPosition, "TaskPosition", COMMUNICATION_TASK_STACK, nullptr,
        POSITION_TASK_PRIORITY, nullptr, COMMUNICATION_TASK_CORE);
    const BaseType_t command_ok = xTaskCreatePinnedToCore(
        taskCommands, "TaskCommands", COMMAND_TASK_STACK, nullptr,
        COMMAND_TASK_PRIORITY, nullptr, COMMUNICATION_TASK_CORE);
#if NAVIGATION_ENABLE_MQTT_TELEMETRY && NAVIGATION_ENABLE_MQTT_SERVICE
    const BaseType_t mqtt_ok = xTaskCreatePinnedToCore(
        taskMqtt, "TaskMqtt", MQTT_TASK_STACK, nullptr,
        MQTT_TASK_PRIORITY, nullptr, COMMUNICATION_TASK_CORE);
#endif
#if NAVIGATION_ENABLE_TELEMETRY
    const BaseType_t telemetry_ok = xTaskCreatePinnedToCore(
        taskTelemetry, "TaskTelemetry", TELEMETRY_TASK_STACK, nullptr,
        TELEMETRY_TASK_PRIORITY, nullptr, COMMUNICATION_TASK_CORE);
#endif

    if (navigation_ok != pdPASS || wheel_control_ok != pdPASS ||
        position_ok != pdPASS || command_ok != pdPASS
#if NAVIGATION_ENABLE_MQTT_TELEMETRY && NAVIGATION_ENABLE_MQTT_SERVICE
        || mqtt_ok != pdPASS
#endif
#if NAVIGATION_ENABLE_TELEMETRY
        || telemetry_ok != pdPASS
#endif
    ) {
        NAV_LOG_ERROR("BOOT", "task creation failed; motors remain stopped");
        motorDriver().stop();
        for (;;) {
            delay(1000);
        }
    }

    ctx.navigation_ready = true;
    NAV_LOG_INFO("BOOT", "ready: motors stopped, waiting for a destination and a valid position");
    Serial.println("Select destination, initialize known pose, then CMD:arm and CMD:start (no automatic movement).");
    Serial.println("Or:   {\"schema_version\":1,\"trolley_id\":\"TROLLEY_01\","
                   "\"frame_id\":\"smart_market_map\",\"timestamp_ms\":1000,"
                   "\"position\":{\"x_m\":0.8,\"y_m\":0.9},\"quality\":0.95,\"valid\":true}");
    xEventGroupSetBits(ctx.startup_gate, kStartupReadyBit);
}

void loop() {
    // All work happens in the pinned FreeRTOS tasks.  The Arduino loop task only
    // keeps the scheduler's default task alive and reports periodic health.
    static uint32_t last_report_ms = 0;
    const uint32_t now = millis();
    wifiSetup().service();
    if (now - last_report_ms >= 10000) {
        last_report_ms = now;
        FirmwareContext& ctx = context();
        NAV_LOG_DEBUG("SYS", "samples=%lu rejected=%lu overruns=%lu heap=%lu",
                      static_cast<unsigned long>(ctx.position_samples),
                      static_cast<unsigned long>(ctx.position_rejected),
                      static_cast<unsigned long>(ctx.loop_overruns),
                      static_cast<unsigned long>(ESP.getFreeHeap()));
    }
    delay(50);
}
