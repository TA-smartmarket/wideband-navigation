#include "navigation/motion_executor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include "navigation/geometry.hpp"

namespace nav {
uint32_t motionMapSignature(const Graph& graph,const SceneObstacles& scene) {
    uint32_t hash=2166136261u;
    auto integer=[&](uint32_t v) { hash=(hash^v)*16777619u; };
    auto number=[&](float v) { uint32_t bits; std::memcpy(&bits,&v,sizeof(bits)); integer(bits); };
    integer(graph.nodeCount()); integer(graph.edgeCount());
    for(int i=0;i<graph.nodeCount();++i) {
        const auto& n=graph.nodeAt(i); integer(n.id); number(n.x_m); number(n.y_m);
    }
    for(int i=0;i<graph.edgeCount();++i) {
        const auto& e=graph.edgeAt(i); integer(e.from); integer(e.to); integer(e.bidirectional); number(e.weight_m);
    }
    number(scene.room_width_m); number(scene.room_depth_m); integer(scene.count);
    for(int i=0;i<scene.count;++i) {
        const auto& o=scene.items[i]; number(o.x_m); number(o.y_m); number(o.size_x_m); number(o.size_y_m); number(o.rotation_rad);
    }
    return hash;
}
const char* toString(MotionState s) {
    switch (s) {
        case MotionState::IDLE: return "IDLE";
        case MotionState::INITIALIZING: return "INITIALIZING";
        case MotionState::READY: return "READY";
        case MotionState::ALIGNING: return "ALIGNING";
        case MotionState::ROTATING: return "ROTATING";
        case MotionState::MOVING: return "MOVING";
        case MotionState::DECELERATING: return "DECELERATING";
        case MotionState::WAYPOINT_REACHED: return "WAYPOINT_REACHED";
        case MotionState::PAUSED: return "PAUSED";
        case MotionState::ARRIVED: return "ARRIVED";
        case MotionState::FAULT: return "FAULT";
        case MotionState::EMERGENCY_STOP: return "EMERGENCY_STOP";
    }
    return "FAULT";
}

bool MotionExecutor::plan(const Graph& graph, const PathResult& path, float heading,
                          const NavigationConfig& config, const SceneObstacles* scene,
                          const Position2D* entry) {
    stop();
    count_ = index_ = 0;
    total_m_ = completed_m_ = segment_progress_m_ = 0;
    fault_ = "none";
    if (!path.success || path.node_count < 1 || path.node_count > kMaxRouteNodes ||
        !isFinite(heading) || !validateConfig(config).valid) return false;
    config_ = config;
    scene_ = scene;
    if(entry && (!isFinite(entry->x_m) || !isFinite(entry->y_m))) return false;
    for (int i = 0; i < path.node_count; ++i) {
        const auto* a = i ? graph.findNode(path.node_ids[i-1]) : nullptr;
        const auto* b = graph.findNode(path.node_ids[i]);
        if (!b || (i && !a)) return false;
        if (!i && (!entry || euclideanDistance(*entry,{b->x_m,b->y_m})<=config.execution.distance_tolerance_m)) continue;
        if (i) {
            bool connected = false;
            for (int j = 0; j < graph.edgeCount(); ++j) {
                const auto& edge = graph.edgeAt(j);
                if ((edge.from == a->id && edge.to == b->id) ||
                    (edge.bidirectional && edge.from == b->id && edge.to == a->id)) connected = true;
            }
            if (!connected) return false;
        }
        auto& s = segments_[count_++];
        s.from = a ? a->id : -1; s.to = b->id;
        s.origin = a ? Position2D{a->x_m,a->y_m} : *entry; s.target = {b->x_m, b->y_m};
        s.distance_m = euclideanDistance(s.origin, s.target);
        if (s.distance_m <= 0) return false;
        total_m_ += s.distance_m;
        s.cumulative_m = total_m_;
        s.heading_rad = calculateBearing(s.origin,s.target);
        s.rotation_rad = normalizeAngle(s.heading_rad-heading);
        if (scene && (translationSweepCollides(config.geometry,s.origin,s.target,*scene,config.execution.clearance_m) ||
            turningSweepCollides(config.geometry,s.origin.x_m,s.origin.y_m,heading,s.rotation_rad,
                                *scene,config.execution.clearance_m))) return false;
        heading = s.heading_rad;
    }
    if (!graph.findNode(path.node_ids[0])) return false;
    setHeadingPidGains(config.heading_pid.kp,config.heading_pid.ki,config.heading_pid.kd);
    PIDConfig distance;
    distance.kp = config.execution.distance_kp;
    distance.ki = distance.kd = 0;
    distance.output_min = 0;
    distance.output_max = std::min(config.motion.max_linear_speed_mps, config.execution.commissioning_speed_mps);
    distance_pid_.setConfig(distance);
    state_ = MotionState::READY;
    return true;
}

void MotionExecutor::setHeadingPidGains(float kp,float ki,float kd) {
    config_.heading_pid.kp=kp; config_.heading_pid.ki=ki; config_.heading_pid.kd=kd;
    auto pid=config_.heading_pid;
    pid.output_max=std::min(config_.motion.max_angular_speed_radps,
        2*config_.execution.commissioning_speed_mps/config_.drive.wheel_base_m);
    pid.output_min=-pid.output_max;
    heading_pid_.setConfig(pid); heading_pid_.reset();
}


void MotionExecutor::enter(MotionState state, const MotionFeedback& f, uint64_t now) {
    state_ = state;
    instruction_started_ms_ = now;
    settled_since_ms_ = 0;
    baseline_left_ = f.left_m; baseline_right_ = f.right_m;
    baseline_heading_ = previous_heading_ = f.heading_rad;
    if (state == MotionState::MOVING && index_ < count_) {
        const auto& s=segments_[index_];
        segment_progress_m_=(f.position.x_m-s.origin.x_m)*std::cos(s.heading_rad)+
                            (f.position.y_m-s.origin.y_m)*std::sin(s.heading_rad);
    }
    previous_linear_ = previous_angular_ = 0;
    heading_pid_.reset(); distance_pid_.reset();
}

bool MotionExecutor::start(const MotionFeedback& f, uint64_t now) {
    if (state_ != MotionState::READY || !f.valid || !isFinite(f.heading_rad) ||
        !std::isfinite(f.left_m) || !std::isfinite(f.right_m) ||
        !isFinite(f.position.x_m) || !isFinite(f.position.y_m) ||
        now < f.timestamp_ms || now-f.timestamp_ms > std::min(config_.encoder_left.stale_timeout_ms,config_.encoder_right.stale_timeout_ms) ||
        (count_ && euclideanDistance(f.position, segments_[0].origin) > config_.execution.distance_tolerance_m)) return false;
    started_ms_ = now;
    paused_total_ms_ = 0;
    last_feedback_ms_ = f.timestamp_ms;
    if (scene_ && count_ && turningSweepCollides(config_.geometry,f.position.x_m,f.position.y_m,
        f.heading_rad,normalizeAngle(segments_[0].heading_rad-f.heading_rad),*scene_,config_.execution.clearance_m)) return false;
    enter(count_ ? MotionState::ALIGNING : MotionState::ARRIVED, f, now);
    return true;
}

void MotionExecutor::fail(const char* reason) {
    fault_ = reason;
    state_ = MotionState::FAULT;
    previous_linear_ = previous_angular_ = 0;
}

bool MotionExecutor::settled(bool condition, uint64_t now) {
    if (!condition) { settled_since_ms_ = 0; return false; }
    if (!settled_since_ms_) settled_since_ms_ = now;
    return now-settled_since_ms_ >= config_.execution.settling_ms;
}

float MotionExecutor::remaining() const { return std::max(0.0f, total_m_-progress()); }

uint64_t MotionExecutor::elapsedMs(uint64_t now) const {
    const uint64_t end = state_ == MotionState::PAUSED ? paused_ms_ : now;
    return end >= started_ms_ + paused_total_ms_ ? end-started_ms_-paused_total_ms_ : 0;
}

Twist MotionExecutor::update(const MotionFeedback& f, uint64_t now, float dt) {
    Twist out;
    if (state_ == MotionState::IDLE || state_ == MotionState::READY || state_ == MotionState::PAUSED ||
        state_ == MotionState::FAULT || state_ == MotionState::EMERGENCY_STOP || state_ == MotionState::ARRIVED) return out;
    if (!f.valid || !std::isfinite(f.left_m) || !std::isfinite(f.right_m) ||
        !isFinite(f.heading_rad) || !isFinite(f.position.x_m) || !isFinite(f.position.y_m) ||
        !isFinite(f.linear_mps) || !isFinite(f.angular_radps) || !isFinite(dt) || dt <= 0 ||
        now < f.timestamp_ms || f.timestamp_ms < last_feedback_ms_ ||
        now-f.timestamp_ms > std::min(config_.encoder_left.stale_timeout_ms,config_.encoder_right.stale_timeout_ms)) {
        fail("invalid or stale encoder feedback"); return out;
    }
    if (now < instruction_started_ms_ || now-instruction_started_ms_ > config_.execution.instruction_timeout_ms) {
        fail("instruction timeout"); return out;
    }
    const auto& s = segments_[index_];
    const float error = normalizeAngle(s.heading_rad-f.heading_rad);
    cross_track_m_ = pointToSegmentDistance(f.position, s.origin, s.target);
    if (cross_track_m_ > config_.path.max_cross_track_error_m) { fail("route corridor exceeded"); return out; }
    if (scene_ && footprintCollides(config_.geometry,f.position.x_m,f.position.y_m,f.heading_rad,
                                   *scene_,config_.execution.clearance_m)) { fail("static footprint collision"); return out; }
    const bool stopped = std::fabs(f.linear_mps) <= config_.execution.settled_linear_mps &&
                         std::fabs(f.angular_radps) <= config_.execution.settled_angular_radps;
    if (state_ == MotionState::WAYPOINT_REACHED) {
        completed_m_ = s.cumulative_m;
        segment_progress_m_ = 0;
        if (++index_ == count_) { state_ = MotionState::ARRIVED; return out; }
        if (scene_ && turningSweepCollides(config_.geometry,f.position.x_m,f.position.y_m,f.heading_rad,
            normalizeAngle(segments_[index_].heading_rad-f.heading_rad),*scene_,config_.execution.clearance_m)) {
            fail("rotation sweep blocked"); return out;
        }
        enter(MotionState::ALIGNING, f, now);
        return out;
    }
    if (state_ == MotionState::ALIGNING || state_ == MotionState::ROTATING) {
        state_ = MotionState::ROTATING;
        // Encoder turn displacement must agree with heading, including after pause.
        const float wheel_turn = static_cast<float>((f.right_m-baseline_right_)-(f.left_m-baseline_left_)) /
                                 config_.drive.wheel_base_m;
        const float encoder_error = normalizeAngle(s.heading_rad-baseline_heading_-wheel_turn);
        const bool aligned = std::fabs(error) <= config_.execution.heading_tolerance_rad &&
                             std::fabs(encoder_error) <= config_.execution.heading_tolerance_rad;
        if (settled(aligned && stopped, now)) { enter(MotionState::MOVING, f, now); return out; }
        if (!aligned) {
            const float braking = std::sqrt(2*config_.motion.max_angular_accel_radps2*std::fabs(error));
            const float target = clampf(heading_pid_.update(s.heading_rad, f.heading_rad, dt), -braking, braking);
            out.angular_radps = previous_angular_ + clampf(target-previous_angular_,
                -config_.motion.max_angular_accel_radps2*dt, config_.motion.max_angular_accel_radps2*dt);
        } else out.angular_radps=previous_angular_+clampf(-previous_angular_,
            -config_.motion.max_angular_accel_radps2*dt,config_.motion.max_angular_accel_radps2*dt);
    } else {
        if (f.timestamp_ms > last_feedback_ms_) {
            const double ds = ((f.left_m-baseline_left_)+(f.right_m-baseline_right_))*0.5;
            // Signed projection rejects reverse motion and excludes in-place turns.
            segment_progress_m_ += static_cast<float>(ds)*std::cos(normalizeAngle(
                (previous_heading_ + normalizeAngle(f.heading_rad-previous_heading_)*0.5f)-s.heading_rad));
            baseline_left_ = f.left_m; baseline_right_ = f.right_m;
            previous_heading_ = f.heading_rad;
        }
        const float remaining = s.distance_m-segment_progress_m_;
        if (remaining < -config_.execution.distance_tolerance_m) { fail("segment overshoot"); return out; }
        const float endpoint_error = euclideanDistance(f.position, s.target);
        const bool reached = remaining <= config_.execution.distance_tolerance_m &&
                             endpoint_error <= config_.execution.distance_tolerance_m;
        if (settled(reached && stopped && std::fabs(error)<=config_.execution.heading_tolerance_rad, now)) {
            state_ = MotionState::WAYPOINT_REACHED;
            return out;
        }
        const float steering_heading = reached ? s.heading_rad : calculateBearing(f.position,s.target);
        if (!reached) {
            if (std::fabs(normalizeAngle(steering_heading-f.heading_rad)) > 0.35f) { fail("moving heading exceeded"); return out; }
            const float braking = std::sqrt(2*config_.execution.max_deceleration_mps2*std::max(0.0f, remaining));
            const float target = std::min(braking, distance_pid_.update(s.distance_m, segment_progress_m_, dt));
            out.linear_mps = previous_linear_ + clampf(target-previous_linear_,
                -config_.execution.max_deceleration_mps2*dt, config_.motion.max_linear_accel_mps2*dt);
            state_ = braking < config_.execution.commissioning_speed_mps || target < previous_linear_
                ? MotionState::DECELERATING : MotionState::MOVING;
        } else out.linear_mps=std::max(0.0f,previous_linear_-config_.execution.max_deceleration_mps2*dt);
        const float target_angular=heading_pid_.update(steering_heading, f.heading_rad, dt);
        out.angular_radps=previous_angular_+clampf(target_angular-previous_angular_,
            -config_.motion.max_angular_accel_radps2*dt,config_.motion.max_angular_accel_radps2*dt);
    }
    last_feedback_ms_ = f.timestamp_ms;
    if (scene_) {
        const float heading=f.heading_rad+out.angular_radps*dt*.5f;
        if (footprintCollides(config_.geometry,f.position.x_m+out.linear_mps*std::cos(heading)*dt,
            f.position.y_m+out.linear_mps*std::sin(heading)*dt,f.heading_rad+out.angular_radps*dt,
            *scene_,config_.execution.clearance_m)) { fail("predicted footprint collision"); return {}; }
    }
    previous_linear_ = out.linear_mps; previous_angular_ = out.angular_radps;
    return out;
}

void MotionExecutor::pause() {
    if (state_ == MotionState::ROTATING || state_ == MotionState::ALIGNING || state_ == MotionState::MOVING ||
        state_ == MotionState::DECELERATING || state_ == MotionState::WAYPOINT_REACHED) {
        paused_state_ = state_; paused_ms_ = last_feedback_ms_; state_ = MotionState::PAUSED;
        previous_linear_ = previous_angular_ = 0;
    }
}
bool MotionExecutor::resume(uint64_t now) {
    if (state_ != MotionState::PAUSED || now < paused_ms_) return false;
    instruction_started_ms_ += now-paused_ms_; paused_total_ms_ += now-paused_ms_;
    state_ = paused_state_; settled_since_ms_ = 0;
    heading_pid_.reset(); distance_pid_.reset();
    return true;
}
void MotionExecutor::stop(bool emergency) {
    state_ = emergency ? MotionState::EMERGENCY_STOP : MotionState::IDLE;
    previous_linear_ = previous_angular_ = 0;
}
} // namespace nav
