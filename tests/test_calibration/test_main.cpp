#include <unity.h>
#include <cmath>
#include <limits>
#include "navigation/calibration.hpp"
#include "navigation/odometry.hpp"
using namespace nav;
constexpr double M_PI = 3.14159265358979323846;
void setUp() {}
void tearDown() {}
void reference_turns() {
    TrolleyGeometry g; TurnPlan p;
    TEST_ASSERT_TRUE(planTurn(g, M_PI/2,0,3200,p));
    TEST_ASSERT_FLOAT_WITHIN(1e-6,.329867229,p.right_m);
    TEST_ASSERT_EQUAL_INT64(2646,p.right_pulses);
    TEST_ASSERT_EQUAL_INT64(-2646,p.left_pulses);
    TEST_ASSERT_FLOAT_WITHIN(1,3386,p.right_counts);
    TEST_ASSERT_TRUE(planTurn(g,M_PI,0,3200,p)); TEST_ASSERT_EQUAL_INT64(5291,p.right_pulses);
    TEST_ASSERT_TRUE(planTurn(g,2*M_PI,0,3200,p)); TEST_ASSERT_EQUAL_INT64(10583,p.right_pulses);
    TEST_ASSERT_TRUE(planTurn(g,-M_PI/2,.21,3200,p)); TEST_ASSERT_FLOAT_WITHIN(1e-6,0,p.left_m);
    TEST_ASSERT_TRUE(p.right_m<0);
    TEST_ASSERT_TRUE(planTurn(g,M_PI/2,.5,3200,p)); TEST_ASSERT_TRUE(p.right_m>p.left_m);
    TEST_ASSERT_FALSE(planTurn(g,NAN,0,3200,p));
}
void profiles_and_measurements() {
    MotionProfile p;
    TEST_ASSERT_TRUE(motionProfile(.329867229,.15,.3,.3,p));
    TEST_ASSERT_FLOAT_WITHIN(.00001,2.699115,p.duration_s);
    TEST_ASSERT_TRUE(motionProfile(.01,.15,.3,.3,p));
    TEST_ASSERT_FLOAT_WITHIN(1e-6,0,p.cruise_s);
    TEST_ASSERT_TRUE(motionProfile(0,.15,.3,.3,p)); TEST_ASSERT_EQUAL_FLOAT(0,p.duration_s);
    TEST_ASSERT_FALSE(motionProfile(1,0,.3,.3,p));
    double value=0;
    TEST_ASSERT_TRUE(calibratedDiameter(.98,1/(M_PI*.127),value));
    TEST_ASSERT_FLOAT_WITHIN(1e-6,.12446,value);
    TEST_ASSERT_TRUE(calibratedTrack(-.329867229,.329867229,87*M_PI/180,value));
    TEST_ASSERT_FLOAT_WITHIN(1e-6,.434482759,value);
    TEST_ASSERT_FALSE(calibratedTrack(-1,1,0,value));
    TEST_ASSERT_FALSE(calibratedDiameter(1,0,value));
}
void motion_safety() {
    TEST_ASSERT_FLOAT_WITHIN(.001,.15*60/(M_PI*.127),boundedCalibrationRpm(23,200,.127));
    TEST_ASSERT_EQUAL_FLOAT(0,boundedCalibrationRpm(10,-200,.127));
    TEST_ASSERT_EQUAL_FLOAT(0,boundedCalibrationRpm(0,200,.127));
    TEST_ASSERT_TRUE(boundedCalibrationRpm(-10,-200,.127)<0);
    CalibrationMotion m;
    TEST_ASSERT_FALSE(m.start(1,1,.05,.3,.3,0,0,1));
    TEST_ASSERT_FALSE(m.arm(1,false));
    TEST_ASSERT_TRUE(m.arm(1,true));
    TEST_ASSERT_TRUE(m.start(1,1,.05,.3,.3,0,0,1));
    auto s=m.update(0,0,0,0,.01,11,true); TEST_ASSERT_TRUE(s.left_velocity_mps>0);
    s=m.update(0,0,0,0,.01,400,true);
    TEST_ASSERT_TRUE(s.state==CalibrationState::FAULT); TEST_ASSERT_EQUAL_FLOAT(0,s.left_velocity_mps);
    m.stop(true); TEST_ASSERT_FALSE(m.arm(401,true));
    m.stop();TEST_ASSERT_TRUE(m.arm(450,true));
    TEST_ASSERT_TRUE(m.start(.1,.1,.05,.3,.3,0,0,450));
    TEST_ASSERT_TRUE(m.update(-.02,0,0,0,.01,460,true).state==CalibrationState::FAULT);
    m.stop(); TEST_ASSERT_TRUE(m.arm(500,true));
    TEST_ASSERT_TRUE(m.start(0,0,.05,.3,.3,0,0,500));
    m.update(0,0,0,0,.01,510,true);m.heartbeat(810);
    TEST_ASSERT_TRUE(m.update(0,0,0,0,.01,810,true).state==CalibrationState::COMPLETE);
}
void asymmetric_odometry_and_saturation() {
    DifferentialOdometry o; TEST_ASSERT_TRUE(o.configure({.0635f,.42f,.07f}));
    o.reset({},0,0); TEST_ASSERT_TRUE(o.update(1,1,.1));
    TEST_ASSERT_TRUE(o.state().continuous_heading_rad>0);
    o.reset({},0,0); TEST_ASSERT_TRUE(o.update(-4,4,.1));
    TEST_ASSERT_TRUE(o.state().continuous_heading_rad>6.28);
    DifferentialDriveConfig c; c.max_wheel_speed_mps=.5;
    const auto m=wheelVelocitiesToCommands({.5,1},c);
    TEST_ASSERT_FLOAT_WITHIN(.0001,.5,m.left); TEST_ASSERT_FLOAT_WITHIN(.0001,1,m.right);
}
void footprint_and_offset() {
    TrolleyGeometry g; SceneObstacles scene; scene.room_width_m=scene.room_depth_m=5;
    TEST_ASSERT_FALSE(footprintCollides(g,2,2,0,scene,.05));
    TEST_ASSERT_TRUE(footprintCollides(g,0,0,0,scene,.05));
    scene.count=1;scene.items[0]={2.4f,2,.1f,.1f,0};
    TEST_ASSERT_TRUE(footprintCollides(g,2,2,0,scene,0));
    TEST_ASSERT_FALSE(footprintCollides(g,2,2,M_PI/2,scene,0));
    TEST_ASSERT_TRUE(turningSweepCollides(g,2,2,M_PI/2,-M_PI/2,scene,0));
    g.uwb_offset_x_m=.1; const auto axle=tagToAxle(2,2,M_PI/2,g);
    TEST_ASSERT_FLOAT_WITHIN(.0001,2,axle.x_m);TEST_ASSERT_FLOAT_WITHIN(.0001,1.9,axle.y_m);
}
int main() { UNITY_BEGIN(); RUN_TEST(reference_turns); RUN_TEST(profiles_and_measurements); RUN_TEST(motion_safety); RUN_TEST(asymmetric_odometry_and_saturation); RUN_TEST(footprint_and_offset); return UNITY_END(); }
