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
    trajectory_count_ = trajectory_index_ = 0;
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
        if (scene && !config.execution.continuous_motion && (translationSweepCollides(config.geometry,s.origin,s.target,*scene,config.execution.clearance_m) ||
            turningSweepCollides(config.geometry,s.origin.x_m,s.origin.y_m,heading,s.rotation_rad,
                                *scene,config.execution.clearance_m))) return false;
        heading = s.heading_rad;
    }
    if (!graph.findNode(path.node_ids[0])) return false;
    if (config.execution.continuous_motion && count_ && !buildTrajectory()) return false;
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
    if (config_.execution.continuous_motion &&
        state_ != MotionState::ALIGNING && state_ != MotionState::ROTATING)
        return updateContinuous(f, now, dt);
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

bool MotionExecutor::appendTrajectory(Position2D p, float heading, float curvature, int segment) {
    if (trajectory_count_ >= kMaxTrajectoryPoints) { fail("trajectory capacity exceeded"); return false; }
    // Inflate samples to cover the space between poses as well as tracking error.
    if (scene_ && footprintCollides(config_.geometry,p.x_m,p.y_m,heading,*scene_,
        config_.execution.clearance_m+config_.execution.tracking_reserve_m+.02f)) {
        fail("continuous route has insufficient footprint clearance"); return false;
    }
    auto& point=trajectory_[trajectory_count_];
    point.position=p; point.heading=heading; point.curvature=curvature; point.segment=segment;
    point.distance=trajectory_count_ ? trajectory_[trajectory_count_-1].distance+
        euclideanDistance(trajectory_[trajectory_count_-1].position,p) : 0;
    const float curve=std::fabs(curvature);
    point.speed=std::min(config_.execution.commissioning_speed_mps,config_.motion.max_linear_speed_mps);
    if(curve>1e-5f) {
        point.speed=std::min(point.speed,std::sqrt(config_.motion.max_linear_accel_mps2/curve));
        point.speed=std::min(point.speed,config_.motion.max_angular_speed_radps/curve);
    }
    point.speed=std::min(point.speed,config_.drive.max_wheel_speed_mps/(1+curve*config_.drive.wheel_base_m*.5f));
    ++trajectory_count_;
    return true;
}

bool MotionExecutor::buildTrajectory() {
    Position2D cursor=segments_[0].origin;
    auto line=[&](Position2D end,float heading,int segment) {
        const Position2D begin=cursor;
        const int steps=std::max(1,static_cast<int>(std::ceil(euclideanDistance(begin,end)/.02f)));
        for(int j=trajectory_count_?1:0;j<=steps;++j) {
            const float t=static_cast<float>(j)/steps;
            if(!appendTrajectory({begin.x_m+(end.x_m-begin.x_m)*t,
                begin.y_m+(end.y_m-begin.y_m)*t},heading,0,segment)) return false;
        }
        cursor=end; return true;
    };
    for(int i=0;i<count_;++i) {
        const auto& s=segments_[i];
        const float turn=i+1<count_?normalizeAngle(segments_[i+1].heading_rad-s.heading_rad):0;
        if(std::fabs(turn)<.01f) { if(!line(s.target,s.heading_rad,i)) return false; continue; }
        if(std::fabs(turn)>2.4f) { fail("continuous route requires a reversing turn"); return false; }
        const auto& next=segments_[i+1];
        const float trim=std::min(config_.execution.corner_blend_m,.4f*std::min(s.distance_m,next.distance_m));
        const Position2D a{s.target.x_m-trim*std::cos(s.heading_rad),s.target.y_m-trim*std::sin(s.heading_rad)};
        const Position2D b{s.target.x_m+trim*std::cos(next.heading_rad),s.target.y_m+trim*std::sin(next.heading_rad)};
        if(!line(a,s.heading_rad,i)) return false;
        const int steps=std::max(2,static_cast<int>(std::ceil((2*trim+
            2*std::fabs(turn)*footprintRadius(config_.geometry,0))/.02f)));
        for(int j=1;j<=steps;++j) {
            const float t=static_cast<float>(j)/steps,u=1-t;
            const Position2D p{u*u*a.x_m+2*u*t*s.target.x_m+t*t*b.x_m,
                               u*u*a.y_m+2*u*t*s.target.y_m+t*t*b.y_m};
            const float dx=2*(u*(s.target.x_m-a.x_m)+t*(b.x_m-s.target.x_m));
            const float dy=2*(u*(s.target.y_m-a.y_m)+t*(b.y_m-s.target.y_m));
            const float ddx=2*(b.x_m-2*s.target.x_m+a.x_m),ddy=2*(b.y_m-2*s.target.y_m+a.y_m);
            const float curvature=(dx*ddy-dy*ddx)/std::pow(dx*dx+dy*dy,1.5f);
            if(!appendTrajectory(p,std::atan2(dy,dx),curvature,t<.5f?i:i+1)) return false;
        }
        cursor=b;
    }
    // Brake before curves and the destination; intermediate nodes have no dwell.
    trajectory_[trajectory_count_-1].speed=0;
    for(int i=trajectory_count_-2;i>=0;--i) {
        const float ds=trajectory_[i+1].distance-trajectory_[i].distance;
        trajectory_[i].speed=std::min(trajectory_[i].speed,std::sqrt(
            trajectory_[i+1].speed*trajectory_[i+1].speed+2*config_.execution.max_deceleration_mps2*ds));
    }
    return true;
}

Twist MotionExecutor::updateContinuous(const MotionFeedback& f,uint64_t now,float dt) {
    Twist out;
    float nearest=euclideanDistance(f.position,trajectory_[trajectory_index_].position);
    // A local search prevents jumping to another leg where routes approach each other.
    const float search_end=trajectory_[trajectory_index_].distance+.5f;
    for(int j=trajectory_index_+1;j<trajectory_count_ && trajectory_[j].distance<=search_end;++j) {
        const float distance=euclideanDistance(f.position,trajectory_[j].position);
        if(distance<nearest) { nearest=distance; trajectory_index_=j; }
    }
    const auto& reference=trajectory_[trajectory_index_];
    index_=reference.segment;
    const auto& segment=segments_[index_];
    completed_m_=segment.cumulative_m-segment.distance_m;
    segment_progress_m_=clampf((f.position.x_m-segment.origin.x_m)*std::cos(segment.heading_rad)+
        (f.position.y_m-segment.origin.y_m)*std::sin(segment.heading_rad),0,segment.distance_m);
    cross_track_m_=nearest;
    if(nearest>config_.path.max_cross_track_error_m) { fail("route corridor exceeded"); return out; }
    if(scene_ && footprintCollides(config_.geometry,f.position.x_m,f.position.y_m,f.heading_rad,
        *scene_,config_.execution.clearance_m)) { fail("static footprint collision"); return out; }
    const auto& end=trajectory_[trajectory_count_-1];
    const float remaining=end.distance-reference.distance;
    const float endpoint=euclideanDistance(f.position,end.position);
    const bool reached=remaining<=config_.execution.distance_tolerance_m && endpoint<=config_.execution.distance_tolerance_m;
    if(settled(reached && std::fabs(f.linear_mps)<=config_.execution.settled_linear_mps &&
        std::fabs(f.angular_radps)<=config_.execution.settled_angular_radps,now)) {
        completed_m_=total_m_; segment_progress_m_=0; index_=count_;
        state_=MotionState::ARRIVED; return out;
    }
    if(remaining<=config_.execution.distance_tolerance_m && endpoint>.12f) {
        fail("destination overshoot"); return out;
    }
    // Frenet-frame tracking: e_y is signed metres left of the path and e_psi
    // is heading error in radians.  e_y' ~= v*e_psi, so the lateral term
    // -2*v*e_y/L^2 gives a damped, dimensionally consistent return to centre.
    // The previous atan2(2*e_y, speed) mixed metres and metres/second and
    // caused residual steering after the bend.
    const float cross=-(f.position.x_m-reference.position.x_m)*std::sin(reference.heading)+
                      (f.position.y_m-reference.position.y_m)*std::cos(reference.heading);
    const float heading_error=normalizeAngle(reference.heading-f.heading_rad);
    if(std::fabs(heading_error)>1.0f) { fail("moving heading exceeded"); return out; }
    float target=reached?0:std::min(reference.speed,config_.execution.distance_kp*std::max(remaining,endpoint));
    out.linear_mps=previous_linear_+clampf(target-previous_linear_,
        -config_.execution.max_deceleration_mps2*dt,config_.motion.max_linear_accel_mps2*dt);
    const float lookahead=.35f+.3f*out.linear_mps;
    const float lateral_correction=-2*out.linear_mps*cross/(lookahead*lookahead);
    float angular=reached?0:out.linear_mps*reference.curvature+
        heading_pid_.update(reference.heading,f.heading_rad,dt)+lateral_correction;
    const float angular_limit=std::min(config_.motion.max_angular_speed_radps,
        2*std::max(0.0f,config_.drive.max_wheel_speed_mps-out.linear_mps)/config_.drive.wheel_base_m);
    angular=clampf(angular,-angular_limit,angular_limit);
    out.angular_radps=previous_angular_+clampf(angular-previous_angular_,
        -config_.motion.max_angular_accel_radps2*dt,config_.motion.max_angular_accel_radps2*dt);
    state_=target<previous_linear_?MotionState::DECELERATING:MotionState::MOVING;
    if(scene_) {
        const float heading=f.heading_rad+out.angular_radps*dt*.5f;
        if(footprintCollides(config_.geometry,f.position.x_m+out.linear_mps*std::cos(heading)*dt,
            f.position.y_m+out.linear_mps*std::sin(heading)*dt,f.heading_rad+out.angular_radps*dt,
            *scene_,config_.execution.clearance_m)) { fail("predicted footprint collision"); return {}; }
    }
    last_feedback_ms_=f.timestamp_ms;
    previous_linear_=out.linear_mps; previous_angular_=out.angular_radps;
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
