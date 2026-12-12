#include <unity.h>
#include <cmath>
#include <fstream>
#include <sstream>
#include "navigation/motion_executor.hpp"
#include "navigation/config_loader.hpp"
#include "navigation/dijkstra.hpp"
#include "navigation/navigation_fsm.hpp"
#include "navigation/odometry.hpp"
#include "navigation/command_parser.hpp"

using namespace nav;
static Graph graph;
static NavigationConfig config;
static MotionExecutor executor;
static MotionFeedback feedback;
static uint64_t now;
static std::string read(const char* path) {
    std::ifstream file(path); std::ostringstream out; out<<file.rdbuf(); return out.str();
}
void setUp() {
    char error[160];
    TEST_ASSERT_TRUE(loadGraph(read("config/graph.json").c_str(),graph,error,sizeof(error)));
    TEST_ASSERT_TRUE(loadNavigationConfig(read("config/navigation.json").c_str(),config,error,sizeof(error)));
    const auto* start=graph.findNode(1);
    feedback={}; feedback.position={start->x_m,start->y_m}; feedback.valid=true;
    feedback.pose_initialized=true;
    now=feedback.timestamp_ms=1000;
    executor=MotionExecutor{};
}
void tearDown() {}
static void plan(int destination=11, float heading=0) {
    TEST_ASSERT_TRUE(executor.plan(graph,dijkstra(graph,1,destination),heading,config));
    feedback.heading_rad=heading;
    TEST_ASSERT_TRUE(executor.start(feedback,now));
}
static Twist tick() {
    now+=50; feedback.timestamp_ms=now;
    return executor.update(feedback,now,.05f);
}
static void route_math() {
    plan();
    float total=0,heading=0;
    for(int i=0;i<executor.segmentCount();++i) {
        const auto& s=executor.segmentAt(i);
        TEST_ASSERT_FLOAT_WITHIN(.0001f,euclideanDistance(s.origin,s.target),s.distance_m);
        TEST_ASSERT_FLOAT_WITHIN(.0001f,normalizeAngle(s.heading_rad-heading),s.rotation_rad);
        total+=s.distance_m; heading=s.heading_rad;
        TEST_ASSERT_FLOAT_WITHIN(.0001f,total,s.cumulative_m);
    }
    TEST_ASSERT_FLOAT_WITHIN(.0001f,total,executor.totalDistance());
}
static void whole_route_with_feedback() {
    plan(11,-kPi/2);
    DifferentialOdometry odometry;
    TEST_ASSERT_TRUE(odometry.configure(config.odometry));
    odometry.reset({feedback.position.x_m,feedback.position.y_m,feedback.heading_rad},0,0);
    const float lc=kPi*config.geometry.left_effective_diameter_m;
    const float rc=kPi*config.geometry.right_effective_diameter_m;
    bool rotated=false,braked=false,paused=false;
    float last_progress=0;
    for(int i=0;i<12000 && executor.state()!=MotionState::ARRIVED;++i) {
        const auto command=tick();
        if(executor.state()==MotionState::FAULT) std::printf("fault at %llu segment %d progress %.5f pose %.5f %.5f heading %.5f v %.5f w %.5f\n",
            static_cast<unsigned long long>(now),executor.segmentIndex(),executor.segmentProgress(),
            feedback.position.x_m,feedback.position.y_m,feedback.heading_rad,feedback.linear_mps,feedback.angular_radps);
        TEST_ASSERT_TRUE_MESSAGE(executor.state()!=MotionState::FAULT,executor.fault());
        if(executor.state()==MotionState::ROTATING) {
            rotated=true;
            TEST_ASSERT_FLOAT_WITHIN(.0001f,last_progress,executor.progress());
        }
        braked |= executor.state()==MotionState::DECELERATING;
        if(!paused && executor.progress()>.3f) {
            executor.pause();
            TEST_ASSERT_EQUAL_INT(static_cast<int>(MotionState::PAUSED),static_cast<int>(executor.state()));
            now+=2000;
            TEST_ASSERT_TRUE(executor.resume(now));
            paused=true;
        }
        last_progress=executor.progress();
        const double dl=(command.linear_mps-config.drive.wheel_base_m*command.angular_radps/2)*.05;
        const double dr=(command.linear_mps+config.drive.wheel_base_m*command.angular_radps/2)*.05;
        feedback.left_m+=dl; feedback.right_m+=dr;
        TEST_ASSERT_TRUE(odometry.update(feedback.left_m/lc,feedback.right_m/rc,.05f));
        const auto& state=odometry.state();
        feedback.position={state.pose.x_m,state.pose.y_m}; feedback.heading_rad=state.pose.heading_rad;
        feedback.linear_mps=state.linear_velocity_mps; feedback.angular_radps=state.angular_velocity_radps;
    }
    TEST_ASSERT_EQUAL_STRING("ARRIVED",toString(executor.state()));
    TEST_ASSERT_TRUE(rotated && braked && paused);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,executor.totalDistance(),executor.progress());
    TEST_ASSERT_LESS_THAN_FLOAT(config.execution.distance_tolerance_m+.001f,
        euclideanDistance(feedback.position,{graph.findNode(11)->x_m,graph.findNode(11)->y_m}));
}
static void stale_and_invalid_feedback_stop() {
    plan(); now+=config.position.timeout_ms+1;
    const auto cmd=executor.update(feedback,now,.05f);
    TEST_ASSERT_EQUAL_STRING("FAULT",toString(executor.state()));
    TEST_ASSERT_EQUAL_FLOAT(0,cmd.linear_mps);
    executor.stop(true);
    feedback.valid=false;
    TEST_ASSERT_EQUAL_FLOAT(0,tick().angular_radps);
    TEST_ASSERT_EQUAL_STRING("EMERGENCY_STOP",toString(executor.state()));
}
static void timeout_stops() {
    config.execution.instruction_timeout_ms=500;
    plan();
    for(int i=0;i<20;++i) tick();
    TEST_ASSERT_EQUAL_STRING("FAULT",toString(executor.state()));
}
static void reverse_does_not_complete_segment() {
    config.execution.continuous_motion=false;
    plan(2);
    for(int i=0;i<12;++i) tick();
    feedback.left_m=feedback.right_m=-.1;
    feedback.position.x_m-=.1f;
    tick();
    TEST_ASSERT_LESS_THAN_FLOAT(0,executor.progress());
    TEST_ASSERT_NOT_EQUAL(static_cast<int>(MotionState::ARRIVED),static_cast<int>(executor.state()));
}
static void invalid_route_and_start_rejected() {
    PathResult p; p.success=true; p.node_count=2; p.node_ids[0]=1; p.node_ids[1]=12;
    TEST_ASSERT_FALSE(executor.plan(graph,p,0,config));
    TEST_ASSERT_FALSE(executor.start(feedback,now));
    TEST_ASSERT_TRUE(executor.plan(graph,dijkstra(graph,1,2),0,config));
    feedback.position.x_m+=.5;
    TEST_ASSERT_FALSE(executor.start(feedback,now));
}
static void fsm_requires_arm_and_explicit_start() {
    NavigationFsm fsm;
    TEST_ASSERT_TRUE(fsm.begin(&graph,config).valid);
    PositionMeasurement m; m.valid=true; m.quality=1; m.heading_valid=true;
    m.position=feedback.position; m.timestamp_ms=now;
    fsm.submitPosition(m,now); fsm.submitMotionFeedback(feedback);
    TEST_ASSERT_TRUE(fsm.requestDestination(2)); fsm.update(now);
    TEST_ASSERT_FALSE(fsm.motionAllowed());
    TEST_ASSERT_FALSE(fsm.startNavigation());
    feedback.pose_initialized=false; fsm.submitMotionFeedback(feedback);
    TEST_ASSERT_FALSE(fsm.armNavigation(now));
    feedback.pose_initialized=true; fsm.submitMotionFeedback(feedback);
    TEST_ASSERT_TRUE(fsm.armNavigation(now));
    TEST_ASSERT_TRUE(fsm.startNavigation()); fsm.update(now);
    TEST_ASSERT_TRUE(fsm.motionAllowed());
    fsm.emergencyStop(); fsm.clearEmergencyStop();
    fsm.update(now);
    TEST_ASSERT_EQUAL_STRING("IDLE",fsm.status().execution_state);
    TEST_ASSERT_FALSE(fsm.startNavigation());
    fsm.stopNavigation(); fsm.update(now+50);
    TEST_ASSERT_FALSE(fsm.motionAllowed());
}
static void official_scene_and_swept_footprint() {
    SceneObstacles scene; char error[160];
    TEST_ASSERT_TRUE(loadSceneObstacles(read("config/navigation_scene.json").c_str(),scene,error,sizeof(error)));
    Graph safe;
    TEST_ASSERT_GREATER_OR_EQUAL_INT(0,filterGraphForTrolley(graph,scene,config.geometry,config.execution.clearance_m,safe));
    const auto path=dijkstra(safe,1,11);
    TEST_ASSERT_TRUE(path.success);
    TEST_ASSERT_TRUE(executor.plan(safe,path,0,config,&scene));
    scene.items[scene.count++]={.9f,1.2f,1,1,0};
    TEST_ASSERT_FALSE(executor.plan(safe,path,0,config,&scene));
}
static void proportional_controller_has_no_hidden_integral() {
    PIDConfig c; c.kp=10; c.ki=0;
    PIDController p; p.setConfig(c);
    TEST_ASSERT_EQUAL_FLOAT(1,p.update(1,0,.05f));
    TEST_ASSERT_FLOAT_WITHIN(.0001f,.5f,p.update(.05f,0,.05f));
    TEST_ASSERT_EQUAL_FLOAT(0,p.integralTerm());
}
static void correction_preserves_encoder_totals_and_heading() {
    DifferentialOdometry o; TEST_ASSERT_TRUE(o.configure(config.odometry));
    o.reset({1,1,.7f},0,0); TEST_ASSERT_TRUE(o.update(.1f,.1f,.1f));
    const auto before=o.state();
    TEST_ASSERT_TRUE(o.correctPosition({2,2},.1f,.005f));
    TEST_ASSERT_FLOAT_WITHIN(.00001f,.005f,euclideanDistance({before.pose.x_m,before.pose.y_m},{o.state().pose.x_m,o.state().pose.y_m}));
    TEST_ASSERT_EQUAL_FLOAT(before.pose.heading_rad,o.state().pose.heading_rad);
    TEST_ASSERT_TRUE(before.wheel_travel_m==o.state().wheel_travel_m);
    TEST_ASSERT_TRUE(before.signed_displacement_m==o.state().signed_displacement_m);
    TEST_ASSERT_FALSE(o.correctPosition({NAN,0},.1f,.005f));
}
static void enabled_edges_and_invalid_execution_config() {
    char error[160]; Graph g;
    TEST_ASSERT_TRUE(loadGraph(R"({"nodes":[{"id":1,"x_m":1,"y_m":1},{"id":2,"x_m":2,"y_m":1}],"edges":[{"from":1,"to":2,"enabled":false}]})",g,error,sizeof(error)));
    TEST_ASSERT_FALSE(dijkstra(g,1,2).success);
    NavigationConfig candidate;
    TEST_ASSERT_FALSE(loadNavigationConfig(R"({"execution":{"settling_ms":1.5}})",candidate,error,sizeof(error)));
    TEST_ASSERT_FALSE(loadNavigationConfig(R"({"execution":{"distance_kp":-1}})",candidate,error,sizeof(error)));
    TEST_ASSERT_FALSE(loadNavigationConfig(R"({"motion":{"max_linear_accel_mps2":"bad"}})",candidate,error,sizeof(error)));
    ParsedCommand command;
    TEST_ASSERT_TRUE(parseCommand("CMD:arm",command)); TEST_ASSERT_EQUAL_INT(static_cast<int>(CommandKind::ARM),static_cast<int>(command.kind));
    TEST_ASSERT_TRUE(parseCommand("CMD:pause",command)); TEST_ASSERT_EQUAL_INT(static_cast<int>(CommandKind::PAUSE),static_cast<int>(command.kind));
}
static void measured_start_adds_a_metric_entry_without_resetting_pose() {
    config.execution.continuous_motion=false;
    feedback.position={1.4f,1.2f}; feedback.heading_rad=kPi;
    const auto path=dijkstra(graph,1,2);
    TEST_ASSERT_TRUE(executor.plan(graph,path,kPi,config,nullptr,&feedback.position));
    TEST_ASSERT_EQUAL_INT(2,executor.segmentCount());
    TEST_ASSERT_EQUAL_INT(-1,executor.segmentAt(0).from);
    TEST_ASSERT_EQUAL_INT(1,executor.segmentAt(0).to);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,.5f,executor.segmentAt(0).distance_m);
    TEST_ASSERT_FLOAT_WITHIN(.0001f,2.9f,executor.totalDistance());
    TEST_ASSERT_TRUE(executor.start(feedback,now));
    TEST_ASSERT_FLOAT_WITHIN(.0001f,1.4f,feedback.position.x_m);
    Position2D invalid{NAN,0};
    TEST_ASSERT_FALSE(executor.plan(graph,path,0,config,nullptr,&invalid));
}
static void continuous_route_cruises_and_passes_nodes() {
    config.execution.continuous_motion=true;
    config.execution.commissioning_speed_mps=.5f;
    plan(12);
    bool cruise=false,turning=false;
    float last_v=0,last_w=0;
    int last_segment=0,transitions=0;
    for(int i=0;i<4000 && executor.state()!=MotionState::ARRIVED;++i) {
        const auto command=tick();
        TEST_ASSERT_TRUE_MESSAGE(executor.state()!=MotionState::FAULT,executor.fault());
        TEST_ASSERT_TRUE(std::fabs(command.linear_mps-last_v)<=.0176f);
        TEST_ASSERT_TRUE(std::fabs(command.angular_radps-last_w)<=.1251f);
        TEST_ASSERT_TRUE(command.linear_mps<=.5001f);
        if(executor.segmentIndex()!=last_segment && executor.state()!=MotionState::ARRIVED) {
            TEST_ASSERT_GREATER_THAN_FLOAT(.05f,command.linear_mps);
            ++transitions; last_segment=executor.segmentIndex();
        }
        cruise|=command.linear_mps>.499f;
        turning|=command.linear_mps>.05f && std::fabs(command.angular_radps)>.2f;
        const float dl=(command.linear_mps-config.drive.wheel_base_m*command.angular_radps/2)*.05f;
        const float dr=(command.linear_mps+config.drive.wheel_base_m*command.angular_radps/2)*.05f;
        feedback.left_m+=dl; feedback.right_m+=dr;
        const float dh=(dr-dl)/config.drive.wheel_base_m;
        feedback.position.x_m+=(dl+dr)*.5f*std::cos(feedback.heading_rad+dh*.5f);
        feedback.position.y_m+=(dl+dr)*.5f*std::sin(feedback.heading_rad+dh*.5f);
        feedback.heading_rad=normalizeAngle(feedback.heading_rad+dh);
        feedback.linear_mps=command.linear_mps; feedback.angular_radps=command.angular_radps;
        last_v=command.linear_mps; last_w=command.angular_radps;
    }
    TEST_ASSERT_EQUAL_STRING("ARRIVED",toString(executor.state()));
    TEST_ASSERT_TRUE(cruise && turning);
    TEST_ASSERT_EQUAL_INT(4,transitions);
    const auto* goal=graph.findNode(12);
    TEST_ASSERT_LESS_THAN_FLOAT(.04f,euclideanDistance(feedback.position,{goal->x_m,goal->y_m}));
}
static void narrow_scene_rejected_before_continuous_start() {
    SceneObstacles scene; char error[160];
    TEST_ASSERT_TRUE(loadSceneObstacles(read("config/navigation_scene.json").c_str(),scene,error,sizeof(error)));
    // Fixed historical scene: the operator may edit the active map later.
    scene.count=3;
    scene.items[0]={6.85f,3.0f,3.0f,1.0f,kPi/2};
    scene.items[1]={2.15f,3.1f,3.0f,1.0f,kPi/2};
    scene.items[2]={4.5f,3.0f,3.0f,1.0f,kPi/2};
    config.execution.continuous_motion=true;
    TEST_ASSERT_FALSE(executor.plan(graph,dijkstra(graph,1,12),0,config,&scene));
    TEST_ASSERT_EQUAL_STRING("continuous route has insufficient footprint clearance",executor.fault());
    TEST_ASSERT_FALSE(executor.start(feedback,now));
    TEST_ASSERT_EQUAL_FLOAT(0,tick().linear_mps);
}
static void reported_collision_is_reproducible() {
    SceneObstacles scene; char error[160];
    TEST_ASSERT_TRUE(loadSceneObstacles(read("config/navigation_scene.json").c_str(),scene,error,sizeof(error)));
    scene.count=1;
    scene.items[0]={4.5f,3.0f,3.0f,1.0f,kPi/2};
    TEST_ASSERT_FALSE(footprintCollides(config.geometry,3.7633,4.8,0,scene,.03));
    TEST_ASSERT_TRUE(footprintCollides(config.geometry,3.7633,4.7759,-.00418,scene,.03));
}
static void continuous_pause_stale_and_estop() {
    config.execution.continuous_motion=true;
    plan(2);
    for(int i=0;i<20;++i) tick();
    executor.pause();
    TEST_ASSERT_EQUAL_FLOAT(0,tick().linear_mps);
    TEST_ASSERT_TRUE(executor.resume(now));
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(.0176f,tick().linear_mps);
    now+=101;
    TEST_ASSERT_EQUAL_FLOAT(0,executor.update(feedback,now,.05f).linear_mps);
    TEST_ASSERT_EQUAL_STRING("FAULT",toString(executor.state()));
    executor.stop(true);
    TEST_ASSERT_FALSE(executor.resume(now));
    TEST_ASSERT_EQUAL_FLOAT(0,tick().linear_mps);
}
static void active_scene_continuous_route() {
    SceneObstacles scene; char error[160];
    TEST_ASSERT_TRUE(loadSceneObstacles(read("config/navigation_scene.json").c_str(),scene,error,sizeof(error)));
    config.execution.continuous_motion=true;
    config.execution.commissioning_speed_mps=.5f;
    const auto path=dijkstra(graph,1,12);
    const bool planned=executor.plan(graph,path,0,config,&scene);
    if(!planned) std::printf("active scene continuous route blocked: %s\n",executor.fault());
    TEST_ASSERT_TRUE(planned);
}
static void straightens_after_corner_disturbance() {
    config.execution.continuous_motion=true;
    config.execution.commissioning_speed_mps=.5f;
    plan(10);
    bool disturbed=false,recovered=false;
    for(int i=0;i<2500 && executor.state()!=MotionState::ARRIVED;++i) {
        const auto command=tick();
        TEST_ASSERT_TRUE_MESSAGE(executor.state()!=MotionState::FAULT,executor.fault());
        TEST_ASSERT_TRUE(command.linear_mps<=.5001f);
        const float dl=(command.linear_mps-config.drive.wheel_base_m*command.angular_radps/2)*.05f;
        const float dr=(command.linear_mps+config.drive.wheel_base_m*command.angular_radps/2)*.05f;
        feedback.left_m+=dl; feedback.right_m+=dr;
        const float dh=(dr-dl)/config.drive.wheel_base_m;
        feedback.position.x_m+=(dl+dr)*.5f*std::cos(feedback.heading_rad+dh*.5f);
        feedback.position.y_m+=(dl+dr)*.5f*std::sin(feedback.heading_rad+dh*.5f);
        feedback.heading_rad=normalizeAngle(feedback.heading_rad+dh);
        feedback.linear_mps=command.linear_mps; feedback.angular_radps=command.angular_radps;
        if(!disturbed && executor.segmentIndex()==1 && feedback.position.y_m>1.6f) {
            feedback.position.x_m+=.05f; disturbed=true;
        }
        if(disturbed && executor.segmentIndex()==1 && feedback.position.y_m>2.45f &&
           std::fabs(feedback.position.x_m-3.3f)<.025f &&
           std::fabs(normalizeAngle(feedback.heading_rad-kPi/2))<.08f) recovered=true;
    }
    TEST_ASSERT_TRUE(disturbed && recovered);
    TEST_ASSERT_EQUAL_STRING("ARRIVED",toString(executor.state()));
}
int main() {
    UNITY_BEGIN();
    RUN_TEST(route_math); RUN_TEST(whole_route_with_feedback);
    RUN_TEST(stale_and_invalid_feedback_stop); RUN_TEST(timeout_stops);
    RUN_TEST(reverse_does_not_complete_segment); RUN_TEST(invalid_route_and_start_rejected);
    RUN_TEST(fsm_requires_arm_and_explicit_start);
    RUN_TEST(official_scene_and_swept_footprint); RUN_TEST(proportional_controller_has_no_hidden_integral);
    RUN_TEST(correction_preserves_encoder_totals_and_heading); RUN_TEST(enabled_edges_and_invalid_execution_config);
    RUN_TEST(measured_start_adds_a_metric_entry_without_resetting_pose);
    RUN_TEST(continuous_route_cruises_and_passes_nodes);
    RUN_TEST(narrow_scene_rejected_before_continuous_start);
    RUN_TEST(reported_collision_is_reproducible);
    RUN_TEST(continuous_pause_stale_and_estop);
    RUN_TEST(active_scene_continuous_route);
    RUN_TEST(straightens_after_corner_disturbance);
    return UNITY_END();
}
