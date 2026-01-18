#ifndef _PERFORMANCE_LOGGER_H_
#define _PERFORMANCE_LOGGER_H_

#include <ros/ros.h>
#include <Eigen/Eigen>
#include <fstream>
#include <mutex>
#include <vector>
#include <string>
#include <chrono>

namespace ego_planner
{

/**
 * @brief Performance metrics logger for trajectory planning experiments.
 * 
 * Logs per-replan metrics to CSV files for post-experiment analysis.
 * Output files:
 *   - ego_XXX_details.csv: Per-replan metrics
 *   - ego_XXX_goals.csv: Per-goal aggregated metrics
 */
class PerformanceLogger
{
public:
    PerformanceLogger();
    ~PerformanceLogger();

    /**
     * @brief Initialize the logger and open output files.
     * @param nh ROS NodeHandle for reading parameters.
     */
    void init(ros::NodeHandle &nh);

    /**
     * @brief Log metrics for a single replan attempt.
     * @param planning_time_ms Planning time in milliseconds.
     * @param avg_jerk_ea Average absolute jerk (EA metric).
     * @param traj_duration Trajectory duration in seconds.
     * @param success Whether the planning succeeded.
     */
    void logReplan(double planning_time_ms, double avg_jerk_ea,
                   double traj_duration, bool success);

    /**
     * @brief Start tracking a new goal.
     * @param goal_id Unique identifier for the goal.
     * @param goal_pos 3D position of the goal.
     */
    void startNewGoal(int goal_id, const Eigen::Vector3d& goal_pos);

    /**
     * @brief Mark a goal as reached and log summary.
     * @param goal_id Goal ID that was reached.
     */
    void goalReached(int goal_id);

    /**
     * @brief Call when all goals are completed to print final summary.
     */
    void allGoalsCompleted();

private:
    // Goal metrics structure
    struct GoalMetrics
    {
        int goal_id = 0;
        Eigen::Vector3d goal_position = Eigen::Vector3d::Zero();
        double start_time = 0.0;
        double end_time = 0.0;
        int replan_count = 0;
        int success_count = 0;
        double sum_planning_time_ms = 0.0;
        double sum_avg_jerk_ea = 0.0;
    };

    // State
    bool initialized_;
    int global_replan_seq_;
    GoalMetrics current_goal_;
    std::vector<GoalMetrics> all_goals_;

    // Aggregate metrics
    int total_replans_;
    int total_successes_;
    double total_planning_time_ms_;
    double total_jerk_sum_;

    // File output
    std::string output_base_path_;
    std::ofstream details_file_;
    std::ofstream goals_file_;
    std::mutex file_mutex_;

    // Helper methods
    void writeDetailsHeader();
    void writeGoalsHeader();
    std::string getCurrentTimestamp();
    void writeGoalSummary(const GoalMetrics& goal);
    void printCurrentGoalSummary();
    void printFinalSummary();
};

} // namespace ego_planner

#endif // _PERFORMANCE_LOGGER_H_
