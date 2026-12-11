// Implementation of the flat C ABI declared in c_api.h.
//
// This file is the only place where the C++ core is wrapped for foreign
// callers; it contains no navigation logic of its own.
#include "navigation/c_api.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include <sstream>

#include "navigation/config_loader.hpp"
#include "navigation/dijkstra.hpp"
#include "navigation/navigation_fsm.hpp"
#include "navigation/obstacle.hpp"
#include "navigation/stepper.hpp"
#include "navigation/telemetry.hpp"
#include "navigation/time_utils.hpp"

namespace {

/// Session owned by one nav_handle.
struct NavSession {
    nav::Graph base_graph;
    nav::Graph graph;
    nav::NavigationConfig config;
    nav::NavigationFsm fsm;
    uint64_t last_accepted_ms{0};
    bool has_accepted{false};
    nav::WheelEncoderTracker left_encoder{}, right_encoder{};
    nav::DifferentialOdometry odometry{};
    uint64_t encoder_timestamp_us{0};
    nav::SceneObstacles scene{};
    bool has_scene{false};
};

char g_last_error[NAV_MAX_ERROR_LEN] = {};

void setLastError(const char* message) {
    nav::copyBounded(g_last_error, sizeof(g_last_error), message == nullptr ? "" : message);
}

NavSession* asSession(nav_handle handle) {
    return static_cast<NavSession*>(handle);
}

/// Parse graph JSON into `graph`.  Returns false and fills `error` on failure.
bool parseGraph(const char* graph_json, nav::Graph& graph, char* error, std::size_t error_size) {
    if (graph_json == nullptr) {
        std::snprintf(error, error_size, "graph JSON is required");
        return false;
    }
    return nav::loadGraph(graph_json, graph, error, error_size);
}

bool applyScene(const nav::Graph& base_graph, const char* scene_json, double clearance_m, float expected_width_m,
                float expected_depth_m, nav::Graph& graph, int& blocked_edges, char* error, std::size_t error_size) {
    if (scene_json == nullptr) {
        graph = base_graph;
        blocked_edges = 0;
        return true;
    }
    nav::SceneObstacles obstacles;
    if (!nav::loadSceneObstacles(scene_json, obstacles, error, error_size))
        return false;
    if ((expected_width_m > 0.0f && std::fabs(obstacles.room_width_m - expected_width_m) > 1.0e-3f) ||
        (expected_depth_m > 0.0f && std::fabs(obstacles.room_depth_m - expected_depth_m) > 1.0e-3f)) {
        std::snprintf(error, error_size, "scene: room dimensions do not match navigation map");
        return false;
    }
    blocked_edges = nav::filterGraphByObstacles(base_graph, obstacles, static_cast<float>(clearance_m), graph);
    if (blocked_edges < 0) {
        std::snprintf(error, error_size, "scene: clearance must be finite and >= 0");
        return false;
    }
    return true;
}

}  // namespace

extern "C" {

nav_handle nav_create(const char* graph_json, const char* config_json) {
    return nav_create_with_scene(graph_json, config_json, nullptr, 0.0);
}

nav_handle nav_create_with_scene(const char* graph_json, const char* config_json, const char* scene_json,
                                 double obstacle_clearance_m) {
    setLastError("");
    auto* session = new (std::nothrow) NavSession();
    if (session == nullptr) {
        setLastError("out of memory");
        return nullptr;
    }

    char error[NAV_MAX_ERROR_LEN] = {};
    if (!parseGraph(graph_json, session->base_graph, error, sizeof(error))) {
        setLastError(error);
        delete session;
        return nullptr;
    }
    nav::NavigationConfig config;
    if (config_json != nullptr && config_json[0] != '\0') {
        if (!nav::loadNavigationConfig(config_json, config, error, sizeof(error))) {
            setLastError(error);
            delete session;
            return nullptr;
        }
    }
    session->config = config;
    session->left_encoder.configure(config.encoder_left);
    session->right_encoder.configure(config.encoder_right);
    session->odometry.configure(config.odometry);
    session->odometry.reset(config.initial_pose,0,0);


    int blocked_edges = 0;
    if (!applyScene(session->base_graph, scene_json, obstacle_clearance_m, config.map_width_m, config.map_height_m,
                    session->graph, blocked_edges, error, sizeof(error))) {
        setLastError(error);
        delete session;
        return nullptr;
    }

    if (config.execution.enabled && scene_json) {
        session->has_scene=nav::loadSceneObstacles(scene_json,session->scene,error,sizeof(error));
        if (!session->has_scene || nav::filterGraphForTrolley(session->base_graph,session->scene,config.geometry,
                std::max(config.execution.clearance_m,static_cast<float>(obstacle_clearance_m)),session->graph)<0) {
            setLastError("invalid trolley footprint scene"); delete session; return nullptr;
        }
    }
    const nav::ConfigValidation validation = session->fsm.begin(&session->graph, config);
    session->fsm.setMotionScene(session->has_scene?&session->scene:nullptr);
    if (!validation.valid) {
        setLastError(validation.message);
        delete session;
        return nullptr;
    }
    return session;
}

void nav_destroy(nav_handle handle) {
    delete asSession(handle);
}

const char* nav_last_error(void) {
    return g_last_error;
}

int nav_request_destination(nav_handle handle, int node_id) {
    NavSession* session = asSession(handle);
    if (session == nullptr) {
        return 0;
    }
    return session->fsm.requestDestination(node_id) ? 1 : 0;
}

int nav_start(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session == nullptr) {
        return 0;
    }
    return session->fsm.startNavigation() ? 1 : 0;
}

int nav_arm(nav_handle h, uint64_t now) { return h && asSession(h)->fsm.armNavigation(now); }
int nav_submit_encoders(nav_handle h, int left, int right, uint64_t timestamp) {
    if (!h) return 0;
    auto& s=*asSession(h);
    const bool l=left>=0 && left<s.config.encoder_left.counts_per_revolution && s.left_encoder.update(left,timestamp);
    const bool r=right>=0 && right<s.config.encoder_right.counts_per_revolution && s.right_encoder.update(right,timestamp);
    bool valid=l && r;
    if (valid && s.encoder_timestamp_us)
        valid=s.odometry.update(s.left_encoder.sample().wheel_revolutions,s.right_encoder.sample().wheel_revolutions,
            static_cast<float>(timestamp-s.encoder_timestamp_us)*1e-6f);
    s.encoder_timestamp_us=timestamp;
    const auto& o=s.odometry.state();
    nav_submit_motion_feedback(h,
        s.left_encoder.sample().wheel_revolutions*nav::kPi*s.config.geometry.left_effective_diameter_m,
        s.right_encoder.sample().wheel_revolutions*nav::kPi*s.config.geometry.right_effective_diameter_m,
        o.pose.x_m,o.pose.y_m,o.pose.heading_rad,o.linear_velocity_mps,o.angular_velocity_radps,timestamp/1000,valid);
    return valid;
}
void nav_pause(nav_handle h) { if (h) asSession(h)->fsm.pauseNavigation(); }
int nav_resume(nav_handle h, uint64_t now) { return h && asSession(h)->fsm.resumeNavigation(now); }
void nav_submit_motion_feedback(nav_handle h, double left, double right, double x, double y,
    double heading, double v, double omega, uint64_t timestamp, int valid) {
    if (!h) return;
    nav::MotionFeedback f;
    f.left_m=left; f.right_m=right; f.position={static_cast<float>(x),static_cast<float>(y)};
    f.heading_rad=heading; f.linear_mps=v; f.angular_radps=omega;
    f.timestamp_ms=timestamp; f.valid=valid != 0;
    f.pose_initialized=true; // simulation's explicit initial pose is supplied in session config
    asSession(h)->fsm.submitMotionFeedback(f);
    nav::PositionMeasurement m;
    m.position=f.position; m.heading_rad=f.heading_rad; m.heading_valid=true;
    m.timestamp_ms=timestamp; m.quality=1; m.valid=f.valid;
    auto& session=*asSession(h);
    if(session.fsm.submitPosition(m,timestamp)==nav::MeasurementStatus::OK) {
        session.has_accepted=true; session.last_accepted_ms=timestamp;
    }
}

int nav_motion_plan(nav_handle h, int start, int destination, double heading, char* out, int size) {
    return nav_motion_plan_from_pose(h,start,destination,heading,NAN,NAN,out,size);
}

int nav_set_cruise_speed(nav_handle h,double speed) {
    if(!h || !std::isfinite(speed)) return 0;
    auto& session=*asSession(h);
    auto execution=session.config.execution;
    execution.commissioning_speed_mps=speed;
    if(!session.fsm.setMotionConfig(session.config.motion,execution)) return 0;
    session.config.execution=execution;
    return 1;
}

int nav_motion_plan_from_pose(nav_handle h, int start, int destination, double heading,
                              double x, double y, char* out, int size) {
    if (!h || !out || size<2 || !std::isfinite(heading)) return 0;
    out[0]=0;
    auto& session=*asSession(h);
    const auto path=nav::dijkstra(session.graph,start,destination);
    nav::MotionExecutor planner;
    nav::Position2D entry{static_cast<float>(x),static_cast<float>(y)};
    const bool has_entry=!(std::isnan(x) && std::isnan(y));
    if (!planner.plan(session.graph,path,heading,session.config,session.has_scene?&session.scene:nullptr,
                      has_entry?&entry:nullptr)) return 0;
    const auto& c=session.config;
    const double speed=std::min(c.motion.max_linear_speed_mps,c.execution.commissioning_speed_mps);
    const double angular_limit=std::min(static_cast<double>(c.motion.max_angular_speed_radps),
        2*speed/c.drive.wheel_base_m);
    double mission_s=0;
    std::ostringstream json;
    json.precision(9);
    json << "{\"start\":" << start << ",\"destination\":" << destination << ",\"nodes\":[";
    for (int i=0;i<path.node_count;++i) json << (i?",":"") << path.node_ids[i];
    json << "],\"distance_m\":" << planner.totalDistance() << ",\"estimated_translation_time_s\":"
         << planner.totalDistance()/speed << ",\"segments\":[";
    for (int i=0;i<planner.segmentCount();++i) {
        const auto& s=planner.segmentAt(i);
        nav::MotionProfile translation, rotation;
        nav::motionProfile(s.distance_m,speed,c.motion.max_linear_accel_mps2,c.execution.max_deceleration_mps2,translation);
        nav::motionProfile(std::fabs(s.rotation_rad),angular_limit,
            c.motion.max_angular_accel_radps2,c.motion.max_angular_accel_radps2,rotation);
        mission_s += translation.duration_s+rotation.duration_s+2*c.execution.settling_ms/1000.0;
        json << (i?",":"") << "{\"from\":" << s.from << ",\"to\":" << s.to
             << ",\"from_x_m\":" << s.origin.x_m << ",\"from_y_m\":" << s.origin.y_m
             << ",\"to_x_m\":" << s.target.x_m << ",\"to_y_m\":" << s.target.y_m
             << ",\"distance_m\":" << s.distance_m << ",\"cumulative_distance_m\":" << s.cumulative_m
             << ",\"heading_rad\":" << s.heading_rad << ",\"heading_deg\":" << s.heading_rad*180/nav::kPi
             << ",\"rotation_rad\":" << s.rotation_rad << "}";
    }
    json << "],\"estimated_mission_time_s\":" << mission_s
         << ",\"estimate_note\":\"profile estimate; PID settling and hardware slip may increase time\",\"instructions\":[";
    int id=0;
    for (int i=0;i<planner.segmentCount();++i) {
        const auto& s=planner.segmentAt(i);
        for (const char* type : {"ROTATE","MOVE_LINEAR","WAIT"}) {
            const bool rotating=std::strcmp(type,"ROTATE")==0;
            const bool moving=std::strcmp(type,"MOVE_LINEAR")==0;
            const double rotation=rotating?s.rotation_rad:0;
            json << (id?",":"") << "{\"id\":" << id << ",\"type\":\"" << type
                 << "\",\"from\":" << s.from << ",\"to\":" << s.to
                 << ",\"target_distance_m\":" << (moving?s.distance_m:0) << ",\"target_heading_rad\":" << s.heading_rad
                 << ",\"relative_rotation_rad\":" << rotation << ",\"max_velocity_mps\":" << speed
                 << ",\"target_left_m\":" << (rotating?-c.drive.wheel_base_m*rotation/2:moving?s.distance_m:0)
                 << ",\"target_right_m\":" << (rotating?c.drive.wheel_base_m*rotation/2:moving?s.distance_m:0)
                 << ",\"max_angular_velocity_radps\":" << angular_limit
                 << ",\"max_acceleration_mps2\":" << c.motion.max_linear_accel_mps2
                 << ",\"max_deceleration_mps2\":" << c.execution.max_deceleration_mps2
                 << ",\"position_tolerance_m\":" << c.execution.distance_tolerance_m
                 << ",\"heading_tolerance_rad\":" << c.execution.heading_tolerance_rad
                 << ",\"settling_ms\":" << c.execution.settling_ms
                 << ",\"timeout_ms\":" << c.execution.instruction_timeout_ms << "}";
            ++id;
        }
    }
    json << (id?",":"") << "{\"id\":" << id << ",\"type\":\"STOP\",\"from\":" << destination
         << ",\"to\":" << destination << ",\"target_distance_m\":0,\"max_velocity_mps\":0},{\"id\":" << id+1
         << ",\"type\":\"ARRIVED\",\"from\":" << destination << ",\"to\":" << destination << "}]}";
    const auto data=json.str();
    if (data.size()>=static_cast<std::size_t>(size)) return 0;
    std::memcpy(out,data.c_str(),data.size()+1);
    return data.size();
}

uint32_t nav_map_signature(const char* graph_json,const char* scene_json) {
    nav::Graph graph; nav::SceneObstacles scene; char error[160];
    if(!nav::loadGraph(graph_json,graph,error,sizeof(error)) || !nav::loadSceneObstacles(scene_json,scene,error,sizeof(error))) return 0;
    return nav::motionMapSignature(graph,scene);
}

void nav_cancel(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.cancelNavigation();
    }
}

void nav_stop(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.stopNavigation();
    }
}

void nav_emergency_stop(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.emergencyStop();
    }
}

void nav_clear_emergency_stop(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.clearEmergencyStop();
    }
}

void nav_request_replan(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.requestReplan();
    }
}

void nav_reset(nav_handle handle) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.reset();
        session->has_accepted = false;
        session->last_accepted_ms = 0;
        session->left_encoder.reset(); session->right_encoder.reset();
        session->encoder_timestamp_us=0;
        session->odometry.reset(session->config.initial_pose,0,0);
    }
}

int nav_apply_scene(nav_handle handle, const char* scene_json, double obstacle_clearance_m) {
    NavSession* session = asSession(handle);
    if (session == nullptr || scene_json == nullptr) {
        setLastError("scene JSON and session are required");
        return -1;
    }
    nav::Graph filtered;
    int blocked_edges = 0;
    char error[NAV_MAX_ERROR_LEN] = {};
    if (!applyScene(session->base_graph, scene_json, obstacle_clearance_m, session->config.map_width_m,
                    session->config.map_height_m, filtered, blocked_edges, error, sizeof(error))) {
        setLastError(error);
        return -1;
    }
    nav::SceneObstacles scene;
    if(session->config.execution.enabled && scene_json) {
        if(!nav::loadSceneObstacles(scene_json,scene,error,sizeof(error))) return -1;
        blocked_edges=nav::filterGraphForTrolley(session->base_graph,scene,session->config.geometry,
            std::max(session->config.execution.clearance_m,static_cast<float>(obstacle_clearance_m)),filtered);
        if(blocked_edges<0) return -1;
    }
    session->scene=scene;
    session->has_scene=session->config.execution.enabled && scene_json;
    session->graph = filtered;
    // Clear both the active and emergency-stop-held destination before rebinding
    // the graph. A route from the previous scene must never resume implicitly.
    session->fsm.cancelNavigation();
    session->fsm.begin(&session->graph, session->config);
    session->fsm.setMotionScene(session->has_scene?&session->scene:nullptr);
    session->left_encoder.reset(); session->right_encoder.reset(); session->encoder_timestamp_us=0;
    session->odometry.reset(session->config.initial_pose,0,0);
    session->has_accepted = false;
    session->last_accepted_ms = 0;
    setLastError("");
    return blocked_edges;
}

int nav_submit_position(nav_handle handle, double x_m, double y_m, double quality, uint64_t timestamp_ms, int valid) {
    NavSession* session = asSession(handle);
    if (session == nullptr) {
        return static_cast<int>(nav::MeasurementStatus::NO_DATA);
    }
    nav::PositionMeasurement measurement;
    measurement.schema_version = nav::kSchemaVersion;
    measurement.setTrolleyId(nav::kDefaultTrolleyId);
    measurement.setFrameId(nav::kFrameId);
    measurement.timestamp_ms = timestamp_ms;
    measurement.position.x_m = static_cast<float>(x_m);
    measurement.position.y_m = static_cast<float>(y_m);
    measurement.quality = static_cast<float>(quality);
    measurement.valid = valid != 0;

    const uint64_t now_ms = timestamp_ms;
    const nav::MeasurementStatus status = session->fsm.submitPosition(measurement, now_ms);
    if (status == nav::MeasurementStatus::OK) {
        session->last_accepted_ms = now_ms;
        session->has_accepted = true;
    }
    return static_cast<int>(status);
}

void nav_update(nav_handle handle, uint64_t now_ms) {
    NavSession* session = asSession(handle);
    if (session != nullptr) {
        session->fsm.update(now_ms);
    }
}

int nav_get_status(nav_handle handle, nav_status* out) {
    NavSession* session = asSession(handle);
    if (session == nullptr || out == nullptr) {
        return 0;
    }
    const nav::NavigationStatus& status = session->fsm.status();

    std::memset(out, 0, sizeof(nav_status));
    out->state = static_cast<int>(status.state);
    out->error = static_cast<int>(status.error);
    out->x_m = status.position.x_m;
    out->y_m = status.position.y_m;
    out->heading_rad = status.heading_rad;
    out->heading_valid = status.heading_valid ? 1 : 0;
    out->position_quality = status.position_quality;
    out->position_valid = status.position_valid ? 1 : 0;
    out->position_fresh = status.position_fresh ? 1 : 0;

    out->start_node = status.start_node;
    out->destination_node = status.destination_node;
    out->active_waypoint_node = status.active_waypoint_node;
    out->waypoint_index = status.waypoint_index;
    out->waypoint_count = status.waypoint_count;
    out->distance_to_waypoint_m = status.distance_to_waypoint_m;
    out->distance_to_destination_m = status.distance_to_destination_m;
    out->planned_distance_m = status.planned_distance_m;
    out->remaining_distance_m = status.remaining_distance_m;
    out->travelled_distance_m = status.travelled_distance_m;

    out->target_bearing_rad = status.target_bearing_rad;
    out->heading_error_rad = status.heading_error_rad;
    out->cross_track_error_m = status.cross_track_error_m;

    out->linear_velocity_mps = status.linear_velocity_mps;
    out->angular_velocity_radps = status.angular_velocity_radps;
    out->left_motor = status.motor.left;
    out->right_motor = status.motor.right;
    out->rotate_in_place = status.rotate_in_place ? 1 : 0;

    out->replan_count = status.replan_count;
    out->position_loss_events = status.position_loss_events;
    out->invalid_sample_count = status.invalid_sample_count;
    out->plan_time_us = status.plan_time_us;
    out->route_length = status.route_length;
    for (int i = 0; i < status.route_length && i < NAV_MAX_ROUTE_NODES; ++i) {
        out->route[i] = status.route[i];
    }

    // Position age is computed from the monotonic clock owned by the host.
    if (session->has_accepted) {
        const uint64_t now = nav::monotonicMillis();
        out->position_age_ms = now >= session->last_accepted_ms ? now - session->last_accepted_ms : 0;
    } else {
        out->position_age_ms = UINT64_MAX;
    }
    return 1;
}

int nav_get_telemetry_json(nav_handle handle, const char* trolley_id, uint64_t timestamp_ms, char* out, int out_size) {
    NavSession* session = asSession(handle);
    if (session == nullptr || out == nullptr || out_size <= 0) {
        return 0;
    }
    return nav::statusToJson(session->fsm.status(), trolley_id, timestamp_ms, out, static_cast<std::size_t>(out_size));
}

int nav_get_status_text(nav_handle handle, const char* trolley_id, char* out, int out_size) {
    NavSession* session = asSession(handle);
    if (session == nullptr || out == nullptr || out_size <= 0) {
        return 0;
    }
    return nav::statusToText(session->fsm.status(), trolley_id, out, static_cast<std::size_t>(out_size));
}

int nav_plan_route(const char* graph_json, int start_node, int destination_node, int* out_nodes, int max_nodes,
                   double* out_distance_m) {
    return nav_plan_route_with_scene(graph_json, nullptr, 0.0, start_node, destination_node, out_nodes, max_nodes,
                                     out_distance_m);
}

int nav_plan_route_with_scene(const char* graph_json, const char* scene_json, double obstacle_clearance_m,
                              int start_node, int destination_node, int* out_nodes, int max_nodes,
                              double* out_distance_m) {
    setLastError("");
    nav::Graph base_graph;
    nav::Graph graph;
    char error[NAV_MAX_ERROR_LEN] = {};
    if (!parseGraph(graph_json, base_graph, error, sizeof(error))) {
        setLastError(error);
        return 0;
    }
    int blocked_edges = 0;
    if (!applyScene(base_graph, scene_json, obstacle_clearance_m, 0.0f, 0.0f, graph, blocked_edges, error,
                    sizeof(error))) {
        setLastError(error);
        return 0;
    }
    const nav::PathResult result = nav::dijkstra(graph, start_node, destination_node);
    if (!result.success) {
        setLastError(nav::toString(result.error));
        return 0;
    }
    const int count = result.node_count < max_nodes ? result.node_count : max_nodes;
    for (int i = 0; i < count; ++i) {
        out_nodes[i] = result.node_ids[i];
    }
    if (out_distance_m != nullptr) {
        *out_distance_m = result.total_distance_m;
    }
    return count;
}

int nav_find_nearest_node(const char* graph_json, double x_m, double y_m, double max_distance_m) {
    nav::Graph graph;
    char error[NAV_MAX_ERROR_LEN] = {};
    if (!parseGraph(graph_json, graph, error, sizeof(error))) {
        setLastError(error);
        return -1;
    }
    nav::Position2D position;
    position.x_m = static_cast<float>(x_m);
    position.y_m = static_cast<float>(y_m);
    const nav::NearestNodeResult result = graph.findNearestNode(position, static_cast<float>(max_distance_m));
    return result.found ? result.node_id : -1;
}

int nav_graph_node_count(const char* graph_json) {
    nav::Graph graph;
    char error[NAV_MAX_ERROR_LEN] = {};
    if (!parseGraph(graph_json, graph, error, sizeof(error))) {
        setLastError(error);
        return 0;
    }
    return graph.nodeCount();
}

int nav_graph_edge_count(const char* graph_json) {
    nav::Graph graph;
    char error[NAV_MAX_ERROR_LEN] = {};
    if (!parseGraph(graph_json, graph, error, sizeof(error))) {
        setLastError(error);
        return 0;
    }
    return graph.edgeCount();
}

// ---------------------------------------------------------------------------
// Stepper API
// ---------------------------------------------------------------------------

namespace {
nav::StepperAxis* asAxis(nav_handle handle) {
    return static_cast<nav::StepperAxis*>(handle);
}

nav::StepperConfig makeStepperConfig(int steps_per_revolution, int microsteps, double wheel_radius_m,
                                     double max_step_rate_hz, double max_step_accel_hz_per_s, int invert_direction) {
    nav::StepperConfig config;
    config.steps_per_revolution = steps_per_revolution > 0 ? steps_per_revolution : 200;
    config.microsteps = microsteps >= 1 ? microsteps : 16;
    config.wheel_radius_m = static_cast<float>(wheel_radius_m > 0.0 ? wheel_radius_m : 0.05);
    config.max_step_rate_hz = static_cast<float>(max_step_rate_hz > 0.0 ? max_step_rate_hz : 20000.0);
    config.max_step_accel_hz_per_s =
        static_cast<float>(max_step_accel_hz_per_s > 0.0 ? max_step_accel_hz_per_s : config.max_step_rate_hz);
    config.invert_direction = invert_direction != 0;
    return config;
}
}  // namespace

nav_handle nav_stepper_create(int steps_per_revolution, int microsteps, double wheel_radius_m, double max_step_rate_hz,
                              double max_step_accel_hz_per_s, int invert_direction) {
    setLastError("");
    auto* axis = new (std::nothrow) nav::StepperAxis();
    if (axis == nullptr) {
        setLastError("out of memory");
        return nullptr;
    }
    const nav::StepperConfig config = makeStepperConfig(steps_per_revolution, microsteps, wheel_radius_m,
                                                        max_step_rate_hz, max_step_accel_hz_per_s, invert_direction);
    const nav::StepperValidation validation = nav::validateStepperConfig(config);
    if (!validation.valid) {
        setLastError(validation.message);
        delete axis;
        return nullptr;
    }
    axis->configure(config);
    return axis;
}

void nav_stepper_destroy(nav_handle handle) {
    delete asAxis(handle);
}

void nav_stepper_reset(nav_handle handle) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        axis->reset();
    }
}

void nav_stepper_zero_position(nav_handle handle) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        axis->zeroPosition();
    }
}

void nav_stepper_set_velocity(nav_handle handle, double velocity_mps) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        axis->setContinuousMode();
        axis->setTargetRateHz(nav::wheelVelocityToStepRate(static_cast<float>(velocity_mps), axis->config()));
    }
}

void nav_stepper_set_rpm(nav_handle handle, double rpm) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        axis->setContinuousMode();
        axis->setTargetRpm(static_cast<float>(rpm));
    }
}

void nav_stepper_move_to(nav_handle handle, long long target_steps) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        axis->setTargetPositionSteps(static_cast<int64_t>(target_steps));
    }
}

void nav_stepper_move_revolutions(nav_handle handle, double revolutions) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        axis->moveRevolutions(static_cast<float>(revolutions));
    }
}

int nav_stepper_advance(nav_handle handle, double dt_s) {
    if (nav::StepperAxis* axis = asAxis(handle)) {
        return axis->advance(static_cast<float>(dt_s));
    }
    return 0;
}

long long nav_stepper_position_steps(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0 : static_cast<long long>(axis->positionSteps());
}

long long nav_stepper_target_steps(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0 : static_cast<long long>(axis->targetPositionSteps());
}

double nav_stepper_distance_m(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0.0 : static_cast<double>(axis->distanceM());
}

double nav_stepper_revolutions(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0.0 : static_cast<double>(axis->revolutions());
}

double nav_stepper_current_rate_hz(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0.0 : static_cast<double>(axis->currentRateHz());
}

double nav_stepper_current_rpm(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0.0 : static_cast<double>(axis->currentRpm());
}

int nav_stepper_direction(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0 : axis->direction();
}

int nav_stepper_position_reached(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return (axis != nullptr && axis->positionReached()) ? 1 : 0;
}

unsigned long long nav_stepper_emitted_steps(nav_handle handle) {
    const nav::StepperAxis* axis = asAxis(handle);
    return axis == nullptr ? 0 : static_cast<unsigned long long>(axis->emittedSteps());
}

int nav_stepper_steps_per_revolution(int steps_per_revolution, int microsteps) {
    const nav::StepperConfig config = makeStepperConfig(steps_per_revolution, microsteps, 0.05, 20000.0, 20000.0, 0);
    return nav::stepsPerRevolution(config);
}

double nav_stepper_steps_per_meter(int steps_per_revolution, int microsteps, double wheel_radius_m) {
    const nav::StepperConfig config =
        makeStepperConfig(steps_per_revolution, microsteps, wheel_radius_m, 20000.0, 20000.0, 0);
    return static_cast<double>(nav::stepsPerMeter(config));
}

double nav_stepper_velocity_to_rate(double velocity_mps, int steps_per_revolution, int microsteps,
                                    double wheel_radius_m) {
    const nav::StepperConfig config =
        makeStepperConfig(steps_per_revolution, microsteps, wheel_radius_m, 20000.0, 20000.0, 0);
    return static_cast<double>(nav::wheelVelocityToStepRate(static_cast<float>(velocity_mps), config));
}

double nav_stepper_rate_to_rpm(double rate_hz, int steps_per_revolution, int microsteps) {
    const nav::StepperConfig config = makeStepperConfig(steps_per_revolution, microsteps, 0.05, 20000.0, 20000.0, 0);
    return static_cast<double>(nav::stepRateToRpm(static_cast<float>(rate_hz), config));
}

double nav_stepper_rpm_to_rate(double rpm, int steps_per_revolution, int microsteps) {
    const nav::StepperConfig config = makeStepperConfig(steps_per_revolution, microsteps, 0.05, 20000.0, 20000.0, 0);
    return static_cast<double>(nav::rpmToStepRate(static_cast<float>(rpm), config));
}

const char* nav_state_name(int state) {
    return nav::describeState(static_cast<nav::NavState>(state));
}

}  // extern "C"
