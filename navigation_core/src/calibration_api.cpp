#include "navigation/c_api.h"
#include "navigation/calibration.hpp"
#include "navigation/config_loader.hpp"
#include "navigation/json_parser.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>

extern "C" int nav_calibration_calculate(const char* config_json,const char* request_json,char* output,int size) {
    if(!output||size<2) return 0;
    output[0]=0;
    nav::NavigationConfig config;
    char error[160]{};
    if(!nav::loadNavigationConfig(config_json,config,error,sizeof(error))) return 0;
    const auto req=nav::jsonParse(request_json);
    if(!req.isObject()) return 0;
    auto number=[&](const char* key,double fallback) { auto v=req.member(key); return v.valid()?v.asFloat(NAN):fallback; };
    constexpr double pi=3.14159265358979323846;
    const double angle=number("angle_deg",90)*pi/180, radius=number("radius_m",0);
    const double speed=number("speed_mps",.05), accel=number("acceleration_mps2",.3), decel=number("deceleration_mps2",.3);
    nav::TurnPlan turn;
    if(!nav::planTurn(config.geometry,angle,radius,nav::stepsPerRevolution(config.stepper_left),turn)) return 0;
    char mode[20]{};
    req.member("test_type").asString(mode,sizeof(mode));
    if(std::strcmp(mode,"straight")==0) {
        const double distance=number("distance_m",.25);
        if(!std::isfinite(distance)||std::fabs(distance)>3) return 0;
        turn.left_m=turn.right_m=distance;
    } else if(std::strcmp(mode,"motor_left")==0 || std::strcmp(mode,"motor_right")==0) {
        const double rev=number("revolutions",1);
        if(!std::isfinite(rev)||std::fabs(rev)>2) return 0;
        turn.left_m=std::strcmp(mode,"motor_left")==0?rev*pi*config.geometry.left_effective_diameter_m:0;
        turn.right_m=std::strcmp(mode,"motor_right")==0?rev*pi*config.geometry.right_effective_diameter_m:0;
    }
    turn.left_counts=turn.left_m/(pi*config.geometry.left_effective_diameter_m)*4096;
    turn.right_counts=turn.right_m/(pi*config.geometry.right_effective_diameter_m)*4096;
    turn.left_pulses=std::llround(turn.left_counts/4096*nav::stepsPerRevolution(config.stepper_left));
    turn.right_pulses=std::llround(turn.right_counts/4096*nav::stepsPerRevolution(config.stepper_right));
    nav::MotionProfile profile;
    if(!nav::motionProfile(std::fmax(std::fabs(turn.left_m),std::fabs(turn.right_m)),speed,accel,decel,profile)) return 0;
    const double circumference=pi*config.geometry.nominal_wheel_diameter_m;
    double diameter=0,track=0;
    const bool diameter_valid=nav::calibratedDiameter(number("external_distance_m",NAN),number("wheel_revolutions",NAN),diameter);
    const bool track_valid=nav::calibratedTrack(number("measured_left_m",NAN),number("measured_right_m",NAN),number("external_angle_deg",NAN)*pi/180,track);
    const int n=std::snprintf(output,size,
        "{\"schema_version\":1,\"source\":\"theoretical_shared_core\",\"angle_rad\":%.9f,"
        "\"circumference_m\":%.9f,\"left_m\":%.9f,\"right_m\":%.9f,"
        "\"left_pulses\":%lld,\"right_pulses\":%lld,\"left_counts\":%.6f,\"right_counts\":%.6f,"
        "\"wheel_rpm\":%.6f,\"step_frequency_hz\":%.6f,\"peak_mps\":%.6f,"
        "\"acceleration_s\":%.6f,\"cruise_s\":%.6f,\"deceleration_s\":%.6f,\"duration_s\":%.6f,"
        "\"braking_distance_m\":%.6f,\"sweep_radius_m\":%.6f,\"footprint_verified\":%s,"
        "\"recommended_diameter_m\":%.9f,\"diameter_valid\":%s,\"recommended_track_m\":%.9f,\"track_valid\":%s}",
        angle,circumference,turn.left_m,turn.right_m,static_cast<long long>(turn.left_pulses),static_cast<long long>(turn.right_pulses),
        turn.left_counts,turn.right_counts,speed/circumference*60,speed/circumference*nav::stepsPerRevolution(config.stepper_left),
        profile.peak_mps,profile.acceleration_s,profile.cruise_s,profile.deceleration_s,profile.duration_s,speed*speed/(2*decel),
        nav::footprintRadius(config.geometry,.05),config.geometry.overhang_measured&&config.geometry.width_measured&&config.geometry.wheelbase_measured&&config.geometry.caster_trail_measured?"true":"false",
        diameter,diameter_valid?"true":"false",track,track_valid?"true":"false");
    return n>0&&n<size;
}

extern "C" int nav_calibration_simulate(double left,double right,double speed,char* output,int size) {
    if(!output||size<2) return 0;
    nav::CalibrationMotion motion;
    motion.arm(1,true);
    if(!motion.start(left,right,speed,.3,.3,0,0,1)) return 0;
    double lp=0,rp=0,lv=0,rv=0;
    std::ostringstream rows;
    rows << "{\"mode\":\"simulation\",\"model\":\"ideal wheel plant; no slip or caster friction\",\"samples\":[";
    bool first=true;
    for(uint64_t t=11;t<=120011;t+=10) {
        motion.heartbeat(t);
        auto s=motion.update(lp,rp,lv,rv,.01,t,true);
        lv=s.left_velocity_mps; rv=s.right_velocity_mps;
        lp+=lv*.01;rp+=rv*.01;
        if(t%100==11||!motion.active()) {
            if(!first) rows << ',';
            first=false;
            rows << '[' << (t-1)*.001 << ',' << lp << ',' << rp << ',' << lv << ',' << rv << ',' << static_cast<int>(s.state) << ']';
        }
        if(!motion.active()) break;
    }
    rows << "],\"state\":" << static_cast<int>(motion.status().state) << '}';
    const auto text=rows.str();
    if(text.size()>=static_cast<size_t>(size)) return 0;
    std::memcpy(output,text.c_str(),text.size()+1);
    return 1;
}
