#include "navigation/calibration.hpp"
#include <algorithm>
#include <cmath>

namespace nav {
namespace {
constexpr double pi = 3.14159265358979323846;
bool bounded(double v, double low, double high) { return std::isfinite(v) && v >= low && v <= high; }
}
bool validGeometry(const TrolleyGeometry& g) {
    return g.wheelbase_m <= g.overall_length_m && bounded(g.overall_length_m,.2,2) && bounded(g.overall_width_m,.2,2) &&
        bounded(g.overall_height_m,.2,2) && bounded(g.drive_track_width_m,.2,1) &&
        bounded(g.effective_track_width_m,.2,1) && bounded(g.caster_track_width_m,.1,1) &&
        bounded(g.wheelbase_m,.1,1) && bounded(g.nominal_wheel_diameter_m,.05,.3) &&
        bounded(g.left_effective_diameter_m,.05,.3) && bounded(g.right_effective_diameter_m,.05,.3) &&
        bounded(g.front_overhang_m,0,1) && bounded(g.rear_overhang_m,0,1) &&
        bounded(g.caster_trail_m,0,.3) && bounded(g.uwb_offset_x_m,-1,1) && bounded(g.uwb_offset_y_m,-1,1);
}
bool planTurn(const TrolleyGeometry& g, double angle, double radius, int pulses, TurnPlan& out) {
    out = {};
    if (!validGeometry(g) || !bounded(angle,-8*pi,8*pi) || !bounded(radius,-10,10) || pulses<200 || pulses>51200) return false;
    out.angle_rad = angle;
    out.left_m = (radius-g.effective_track_width_m/2)*angle;
    out.right_m = (radius+g.effective_track_width_m/2)*angle;
    out.left_pulses = std::llround(out.left_m/(pi*g.left_effective_diameter_m)*pulses);
    out.right_pulses = std::llround(out.right_m/(pi*g.right_effective_diameter_m)*pulses);
    out.left_counts = out.left_m/(pi*g.left_effective_diameter_m)*4096;
    out.right_counts = out.right_m/(pi*g.right_effective_diameter_m)*4096;
    return true;
}
bool motionProfile(double distance,double speed,double a,double d,MotionProfile& p) {
    p = {};
    if (!bounded(distance,-100,100)||!bounded(speed,.001,.5)||!bounded(a,.001,2)||!bounded(d,.001,2)) return false;
    distance=std::fabs(distance);
    p.peak_mps=std::min(speed,std::sqrt(2*distance*a*d/(a+d)));
    p.acceleration_s=p.peak_mps/a; p.deceleration_s=p.peak_mps/d;
    const double ramps=p.peak_mps*p.peak_mps*(1/a+1/d)/2;
    p.cruise_s=p.peak_mps>0 ? std::max(0.0,(distance-ramps)/p.peak_mps) : 0;
    p.duration_s=p.acceleration_s+p.cruise_s+p.deceleration_s;
    return true;
}
bool calibratedDiameter(double distance,double revolutions,double& result) {
    if (!bounded(distance,-20,20)||!bounded(revolutions,-100,100)||std::fabs(revolutions)<.1) return false;
    const double candidate=distance/(pi*revolutions);
    if (!bounded(candidate,.10,.16)) return false;
    result=candidate; return true;
}
bool calibratedTrack(double left,double right,double angle,double& result) {
    if (!bounded(left,-20,20)||!bounded(right,-20,20)||!bounded(angle,-8*pi,8*pi)||std::fabs(angle)<pi/36) return false;
    const double candidate=(right-left)/angle;
    if (!bounded(candidate,.30,.60)) return false;
    result=candidate; return true;
}
double boundedCalibrationRpm(double target,double corrected,double diameter) {
    if(!std::isfinite(target)||!std::isfinite(corrected)||!bounded(diameter,.05,.3)||target==0) return 0;
    const double limit=std::min(.15*60/(pi*diameter),std::fabs(target)+.02*60/(pi*diameter));
    // Correction may slow a wheel to zero, but cannot reverse the requested direction.
    return target>0?std::clamp(corrected,0.0,limit):std::clamp(corrected,-limit,0.0);
}
double footprintRadius(const TrolleyGeometry& g,double margin) {
    if (!validGeometry(g)||!bounded(margin,0,2)) return NAN;
    // shortcut: symmetric overhang estimate until both axle overhangs are measured.
    const double rear=g.overhang_measured?g.rear_overhang_m:(g.overall_length_m-g.wheelbase_m)/2;
    const double front=g.overhang_measured?g.wheelbase_m+g.front_overhang_m:g.overall_length_m-rear;
    return std::max(std::hypot(std::max(std::fabs(front),std::fabs(rear)),g.overall_width_m/2),
                    std::hypot(g.wheelbase_m,g.caster_track_width_m/2)+g.caster_trail_m+g.nominal_wheel_diameter_m/2)+margin;
}
Position2D tagToAxle(double x,double y,double h,const TrolleyGeometry& g) {
    return {static_cast<float>(x-g.uwb_offset_x_m*std::cos(h)+g.uwb_offset_y_m*std::sin(h)),
            static_cast<float>(y-g.uwb_offset_x_m*std::sin(h)-g.uwb_offset_y_m*std::cos(h))};
}
bool footprintCollides(const TrolleyGeometry& g,double x,double y,double heading,
                      const SceneObstacles& scene,double margin) {
    if(!validGeometry(g)||!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(heading)||
       !bounded(margin,0,2)||scene.count<0||scene.count>kMaxSceneObstacles||
       !bounded(scene.room_width_m,.1,1000)||!bounded(scene.room_depth_m,.1,1000)) return true;
    const double radius=g.nominal_wheel_diameter_m/2;
    const double rear=std::max(radius,g.overhang_measured?g.rear_overhang_m:(g.overall_length_m-g.wheelbase_m)/2);
    const double front=std::max(g.wheelbase_m+radius+g.caster_trail_m,
        g.overhang_measured?g.wheelbase_m+g.front_overhang_m:g.overall_length_m-rear);
    const double hx=(front+rear)/2+margin;
    const double hy=std::max(g.overall_width_m/2,g.caster_track_width_m/2+radius+g.caster_trail_m)+margin;
    const double c=std::cos(heading),s=std::sin(heading);
    const double cx=x+(front-rear)/2*c,cy=y+(front-rear)/2*s;
    const double extent_x=std::fabs(c)*hx+std::fabs(s)*hy,extent_y=std::fabs(s)*hx+std::fabs(c)*hy;
    if(cx-extent_x<0||cy-extent_y<0||cx+extent_x>scene.room_width_m||cy+extent_y>scene.room_depth_m) return true;
    for(int i=0;i<scene.count;++i) {
        const auto& o=scene.items[i];
        if(!std::isfinite(o.x_m)||!std::isfinite(o.y_m)||!std::isfinite(o.rotation_rad)||
           !bounded(o.size_x_m,.001,1000)||!bounded(o.size_y_m,.001,1000)) return true;
        const double oc=std::cos(o.rotation_rad),os=std::sin(o.rotation_rad);
        const double axes[4][2]={{c,s},{-s,c},{oc,os},{-os,oc}};
        bool separated=false;
        for(const auto& axis:axes) {
            const double trolley=hx*std::fabs(axis[0]*c+axis[1]*s)+hy*std::fabs(-axis[0]*s+axis[1]*c);
            const double obstacle=o.size_x_m/2*std::fabs(axis[0]*oc+axis[1]*os)+o.size_y_m/2*std::fabs(-axis[0]*os+axis[1]*oc);
            if(std::fabs((cx-o.x_m)*axis[0]+(cy-o.y_m)*axis[1])>trolley+obstacle) { separated=true;break; }
        }
        if(!separated) return true;
    }
    return false;
}
bool turningSweepCollides(const TrolleyGeometry& g,double x,double y,double heading,
                         double rotation,const SceneObstacles& scene,double margin) {
    if(!bounded(rotation,-8*pi,8*pi)||!validGeometry(g)) return true;
    const double radius=footprintRadius(g,margin);
    if(!std::isfinite(radius)) return true;
    const int steps=std::max(1,static_cast<int>(std::ceil(std::fabs(rotation)*radius/.005)));
    // Inflate each sampled pose by the maximum corner travel between samples.
    for(int i=0;i<=steps;++i)
        if(footprintCollides(g,x,y,heading+rotation*i/steps,scene,margin+.005)) return true;
    return false;
}
bool translationSweepCollides(const TrolleyGeometry& g,const Position2D& a,const Position2D& b,
                             const SceneObstacles& scene,double margin) {
    const double length=std::hypot(b.x_m-a.x_m,b.y_m-a.y_m);
    if (!std::isfinite(length) || length>100 || !bounded(margin,0,1)) return true;
    const double heading=std::atan2(b.y_m-a.y_m,b.x_m-a.x_m);
    const int steps=std::max(1,static_cast<int>(std::ceil(length/.01)));
    // The extra centimetre covers all poses between samples.
    for(int i=0;i<=steps;++i) {
        const double t=static_cast<double>(i)/steps;
        if(footprintCollides(g,a.x_m+(b.x_m-a.x_m)*t,a.y_m+(b.y_m-a.y_m)*t,
                            heading,scene,margin+.01)) return true;
    }
    return false;
}

int filterGraphForTrolley(const Graph& graph,const SceneObstacles& scene,const TrolleyGeometry& g,
                         float margin,Graph& out) {
    if (!graph.validate().valid || !validGeometry(g) || !std::isfinite(margin) || margin<0 || margin>1) return -1;
    out.clear();
    for(int i=0;i<graph.nodeCount();++i) {
        const auto& n=graph.nodeAt(i);
        if(out.addNode(n.id,n.x_m,n.y_m,n.type)<0) return -1;
    }
    int blocked=0;
    for(int i=0;i<graph.edgeCount();++i) {
        const auto& e=graph.edgeAt(i);
        const auto* a=graph.findNode(e.from); const auto* b=graph.findNode(e.to);
        const Position2D from{a->x_m,a->y_m},to{b->x_m,b->y_m};
        const bool forward=!translationSweepCollides(g,from,to,scene,margin);
        const bool reverse=e.bidirectional && !translationSweepCollides(g,to,from,scene,margin);
        if (!forward && !reverse) ++blocked;
        else if (out.addEdge(forward?e.from:e.to,forward?e.to:e.from,-1,forward&&reverse)<0) return -1;
    }
    return blocked;
}

bool CalibrationMotion::active() const { return status_.state==CalibrationState::DRIVING || status_.state==CalibrationState::SETTLING; }
bool CalibrationMotion::arm(uint64_t now,bool healthy) {
    if (!healthy || active() || status_.state==CalibrationState::EMERGENCY_STOP) return false;
    status_={}; status_.state=CalibrationState::ARMED; heartbeat_ms_=now; return true;
}
bool CalibrationMotion::start(double l,double r,double speed,double a,double d,double lp,double rp,uint64_t now) {
    if(status_.state!=CalibrationState::ARMED || now<heartbeat_ms_ || now-heartbeat_ms_>350 ||
       !bounded(l,-3,3)||!bounded(r,-3,3)||!bounded(speed,.005,.15)||!bounded(a,.01,.3)||!bounded(d,.01,.3)||
       !std::isfinite(lp)||!std::isfinite(rp)) return false;
    MotionProfile profile;
    if(!motionProfile(std::max(std::fabs(l),std::fabs(r)),speed,a,d,profile) || profile.duration_s>115) return false;
    left_start_=lp; right_start_=rp;
    left_goal_=lp+l; right_goal_=rp+r; speed_=speed; accel_=a; decel_=d;
    started_ms_=progress_ms_=now; settling_ms_=0; last_left_=lp; last_right_=rp;
    const double longest=std::max(std::fabs(l),std::fabs(r));
    left_ratio_=longest>0?std::fabs(l)/longest:0; right_ratio_=longest>0?std::fabs(r)/longest:0;
    status_.state=CalibrationState::DRIVING; return true;
}
void CalibrationMotion::stop(bool emergency) { status_={}; status_.state=emergency?CalibrationState::EMERGENCY_STOP:CalibrationState::DISARMED; }
CalibrationStatus CalibrationMotion::update(double lp,double rp,double lv,double rv,double dt,uint64_t now,bool healthy) {
    if(status_.state==CalibrationState::ARMED && (now<heartbeat_ms_ || now-heartbeat_ms_>350)) stop();
    if(!active()) return status_;
    auto fault=[&](const char* reason) { status_.state=CalibrationState::FAULT; status_.fault=reason; status_.left_velocity_mps=status_.right_velocity_mps=0; };
    if(!healthy||!std::isfinite(lp)||!std::isfinite(rp)||!std::isfinite(lv)||!std::isfinite(rv)||!bounded(dt,.0001,.1)) { fault("encoder or timing invalid"); return status_; }
    if(now<heartbeat_ms_||now-heartbeat_ms_>350||now-started_ms_>120000) { fault("heartbeat or movement timeout"); return status_; }
    auto outside=[&](double position,double start,double goal) {
        return position<std::min(start,goal)-.01 || position>std::max(start,goal)+.01;
    };
    if(outside(lp,left_start_,left_goal_)||outside(rp,right_start_,right_goal_)) {
        fault("encoder direction or travel bound"); return status_;
    }
    status_.left_remaining_m=left_goal_-lp; status_.right_remaining_m=right_goal_-rp;
    const double remaining=std::max(std::fabs(status_.left_remaining_m),std::fabs(status_.right_remaining_m));
    if(std::fabs(lp-last_left_)+std::fabs(rp-last_right_)>.001) { progress_ms_=now; last_left_=lp; last_right_=rp; }
    if(remaining>.002 && now-progress_ms_>1500) { fault("encoder stall"); return status_; }
    if(remaining<=.001 && std::fabs(lv)<.005 && std::fabs(rv)<.005) {
        if(!settling_ms_) settling_ms_=now;
        status_.state=CalibrationState::SETTLING;
        if(now-settling_ms_>=300) status_.state=CalibrationState::COMPLETE;
    } else { settling_ms_=0; status_.state=CalibrationState::DRIVING; }
    auto ramp=[&](double error,double previous,double ratio) {
        const double target=std::fabs(error)<=.001?0:std::copysign(std::min(speed_*ratio,std::sqrt(2*decel_*ratio*std::fabs(error))),error);
        const double limit=(std::fabs(target)<std::fabs(previous)?decel_:accel_)*ratio*dt;
        return previous+std::clamp(target-previous,-limit,limit);
    };
    status_.left_velocity_mps=ramp(status_.left_remaining_m,status_.left_velocity_mps,left_ratio_);
    status_.right_velocity_mps=ramp(status_.right_remaining_m,status_.right_velocity_mps,right_ratio_);
    if(status_.state==CalibrationState::COMPLETE) status_.left_velocity_mps=status_.right_velocity_mps=0;
    return status_;
}
} // namespace nav
