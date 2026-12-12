#pragma once

#include "navigation/navigation_config.hpp"
#include "navigation/graph.hpp"
#include "navigation/pid.hpp"

namespace nav {

enum class MotionState { IDLE, INITIALIZING, READY, ALIGNING, ROTATING, MOVING, DECELERATING,
                         WAYPOINT_REACHED, PAUSED, ARRIVED, FAULT, EMERGENCY_STOP };
const char* toString(MotionState state);
uint32_t motionMapSignature(const Graph& graph, const SceneObstacles& scene);

struct MotionSegment {
    int from{-1}, to{-1};
    Position2D origin{}, target{};
    float distance_m{0}, cumulative_m{0}, heading_rad{0}, rotation_rad{0};
};

// Cumulative measured wheel displacement; never reset these at a waypoint.
struct MotionFeedback {
    double left_m{0}, right_m{0};
    Position2D position{};
    float heading_rad{0}, linear_mps{0}, angular_radps{0};
    uint64_t timestamp_ms{0};
    bool valid{false};
    bool pose_initialized{false};
};

class MotionExecutor {
public:
    bool plan(const Graph& graph, const PathResult& path, float initial_heading,
              const NavigationConfig& config, const SceneObstacles* scene = nullptr,
              const Position2D* entry_position = nullptr);
    bool start(const MotionFeedback& feedback, uint64_t now_ms);
    Twist update(const MotionFeedback& feedback, uint64_t now_ms, float dt_s);
    void pause();
    bool resume(uint64_t now_ms);
    void stop(bool emergency = false);
    MotionState state() const { return state_; }
    const MotionSegment* segment() const { return index_ < count_ ? &segments_[index_] : nullptr; }
    const MotionSegment& segmentAt(int index) const { return segments_[index]; }
    int segmentCount() const { return count_; }
    int segmentIndex() const { return index_; }
    float totalDistance() const { return total_m_; }
    float progress() const { return completed_m_ + segment_progress_m_; }
    float segmentProgress() const { return segment_progress_m_; }
    float remaining() const;
    float crossTrack() const { return cross_track_m_; }
    uint64_t elapsedMs(uint64_t now) const;
    const char* fault() const { return fault_; }
    void setHeadingPidGains(float kp, float ki, float kd);
private:
    struct TrajectoryPoint {
        Position2D position{};
        float heading{0}, curvature{0}, distance{0}, speed{0};
        int segment{0};
    };
    static constexpr int kMaxTrajectoryPoints = 1024;
    TrajectoryPoint trajectory_[kMaxTrajectoryPoints]{};
    int trajectory_count_{0}, trajectory_index_{0};
    bool buildTrajectory();
    bool appendTrajectory(Position2D position, float heading, float curvature, int segment);
    Twist updateContinuous(const MotionFeedback& feedback, uint64_t now, float dt);
    void enter(MotionState state, const MotionFeedback& feedback, uint64_t now);
    void fail(const char* reason);
    bool settled(bool condition, uint64_t now);
    NavigationConfig config_{};
    MotionSegment segments_[kMaxRouteNodes]{};
    int count_{0}, index_{0};
    float total_m_{0}, completed_m_{0}, segment_progress_m_{0}, cross_track_m_{0};
    double baseline_left_{0}, baseline_right_{0};
    float baseline_heading_{0}, previous_heading_{0};
    float previous_linear_{0}, previous_angular_{0};
    uint64_t last_feedback_ms_{0}, instruction_started_ms_{0}, settled_since_ms_{0};
    uint64_t started_ms_{0}, paused_ms_{0}, paused_total_ms_{0};
    MotionState state_{MotionState::IDLE}, paused_state_{MotionState::IDLE};
    PIDController heading_pid_{}, distance_pid_{};
    const char* fault_{"none"};
    const SceneObstacles* scene_{nullptr};
};
} // namespace nav
