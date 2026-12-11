#include "mex.h"
#include "navigation/config_loader.hpp"
#include "navigation/navigation_fsm.hpp"
#include "navigation/calibration.hpp"
#include "navigation/odometry.hpp"
#include <array>
#include <vector>
#include <string>
#include <cmath>

static std::string text(const mxArray* a) {
    if (!mxIsChar(a)) mexErrMsgIdAndTxt("trolley:input", "Expected character text.");
    char* p = mxArrayToString(a);
    if (!p) mexErrMsgIdAndTxt("trolley:input", "Cannot read text.");
    std::string s(p); mxFree(p); return s;
}

void mexFunction(int nlhs, mxArray* plhs[], int nrhs, const mxArray* prhs[]) {
    if (nrhs != 4 || nlhs != 2)
        mexErrMsgIdAndTxt("trolley:usage", "Use [samples,status] = trolley_core_mex(graphJson,configJson,mode,value).");
    const auto graphText=text(prhs[0]), configText=text(prhs[1]), mode=text(prhs[2]);
    if (!mxIsDouble(prhs[3]) || mxIsComplex(prhs[3]) || mxGetNumberOfElements(prhs[3])!=1)
        mexErrMsgIdAndTxt("trolley:input", "Value must be a real double scalar.");
    const double value=mxGetScalar(prhs[3]);
    if (!std::isfinite(value) || (mode!="navigation" && mode!="turn" && mode!="straight"))
        mexErrMsgIdAndTxt("trolley:input", "Invalid value or simulation mode.");
    nav::Graph graph; nav::NavigationConfig config; char error[256]{};
    if (!nav::loadGraph(graphText.c_str(),graph,error,sizeof(error)) ||
        !nav::loadNavigationConfig(configText.c_str(),config,error,sizeof(error)))
        mexErrMsgIdAndTxt("trolley:config", "%s",error);
    const bool navigation=mode=="navigation";
    if (navigation && (value!=std::floor(value) || value<0 || value>2147483647.0))
        mexErrMsgIdAndTxt("trolley:input", "Destination must be a node ID.");
    constexpr double pi=3.14159265358979323846, dt=.01;
    const auto& g=config.geometry;
    nav::DifferentialOdometry odom;
    nav::OdometryConfig oc;
    oc.wheel_radius_m=float(g.left_effective_diameter_m/2);
    oc.right_wheel_radius_m=float(g.right_effective_diameter_m/2);
    oc.wheel_track_m=float(g.effective_track_width_m);
    if (!odom.configure(oc)) mexErrMsgIdAndTxt("trolley:config","Invalid odometry geometry.");
    nav::OdometryPose initial{};
    if (navigation) { initial.x_m=graph.nodeAt(0).x_m; initial.y_m=graph.nodeAt(0).y_m; }
    odom.reset(initial,0,0);
    nav::NavigationFsm fsm;
    nav::CalibrationMotion motion;
    if (navigation) {
        if (!fsm.begin(&graph,config).valid || !fsm.requestDestination(int(value)))
            mexErrMsgIdAndTxt("trolley:destination","Invalid navigation configuration or destination.");
    } else {
        double left=value,right=value;
        if (mode=="turn") {
            nav::TurnPlan plan;
            if (!nav::planTurn(g,value*pi/180,0,1600,plan))
                mexErrMsgIdAndTxt("trolley:input","Invalid turn angle.");
            left=plan.left_m; right=plan.right_m;
        }
        if (!motion.arm(0,true) || !motion.start(left,right,.10,.10,.10,0,0,0))
            mexErrMsgIdAndTxt("trolley:input","Motion exceeds core calibration limits (wheel travel <= 3 m).");
    }
    std::vector<std::array<double,8>> rows;
    double left=0,right=0,lv=0,rv=0;
    std::string result="TIMEOUT";
    // shortcut: ideal velocity tracking and perfect position/heading; use the Python fault scenarios for sensor/plant faults.
    for (int step=0; step<=30000; ++step) {
        const uint64_t now=uint64_t(step)*10;
        bool done=false;
        if (navigation) {
            if (step%5==0) {
                const auto pose=odom.state().pose;
                nav::PositionMeasurement m;
                m.timestamp_ms=now; m.position={pose.x_m,pose.y_m};
                m.heading_rad=pose.heading_rad; m.heading_valid=true; m.quality=1; m.valid=true;
                fsm.submitPosition(m,now); fsm.update(now);
                lv=fsm.status().motor.left*config.drive.max_wheel_speed_mps;
                rv=fsm.status().motor.right*config.drive.max_wheel_speed_mps;
            }
            done=fsm.state()==nav::NavState::ARRIVED || fsm.state()==nav::NavState::ERROR;
            if (done) result=nav::toString(fsm.state());
        } else {
            motion.heartbeat(now);
            auto s=motion.update(left,right,lv,rv,dt,now,true);
            lv=s.left_velocity_mps; rv=s.right_velocity_mps;
            done=s.state==nav::CalibrationState::COMPLETE || s.state==nav::CalibrationState::FAULT;
            if (done) result=s.state==nav::CalibrationState::COMPLETE ? "COMPLETE" : s.fault;
        }
        const auto& s=odom.state();
        rows.push_back({step*dt,s.pose.x_m,s.pose.y_m,s.continuous_heading_rad,lv,rv,left,right});
        if (done) break;
        left+=lv*dt; right+=rv*dt;
        if (!odom.update(float(left/(pi*g.left_effective_diameter_m)),float(right/(pi*g.right_effective_diameter_m)),float(dt)))
            mexErrMsgIdAndTxt("trolley:plant","Odometry update failed.");
    }
    plhs[0]=mxCreateDoubleMatrix(rows.size(),8,mxREAL);
    double* out=mxGetPr(plhs[0]);
    for (size_t i=0;i<rows.size();++i) for (size_t j=0;j<8;++j) out[i+j*rows.size()]=rows[i][j];
    plhs[1]=mxCreateString(result.c_str());
}
