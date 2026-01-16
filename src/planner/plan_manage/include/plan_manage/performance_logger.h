#ifndef PERFORMANCE_LOGGER_H_
#define PERFORMANCE_LOGGER_H_

#include <fstream>
#include <string>
#include <mutex>
#include <vector>
#include <ros/ros.h>
#include <Eigen/Eigen>

namespace fapp_planner
{

struct GoalMetrics
{
    int goal_id;
    Eigen::Vector3d goal_position;
    int replan_count;
    int success_count;
    double sum_planning_time_ms;
    double sum_avg_jerk_ea;
    double start_time;
    double end_time;
    
    GoalMetrics() : goal_id(-1), goal_position(Eigen::Vector3d::Zero()),
                    replan_count(0), success_count(0),
                    sum_planning_time_ms(0), sum_avg_jerk_ea(0),
                    start_time(0), end_time(0) {}
};

class PerformanceLogger
{
public:
    PerformanceLogger();
    ~PerformanceLogger();
    
    void init(ros::NodeHandle &nh);
    
    // Per-replan logging
    void logReplan(double planning_time_ms, double avg_jerk_ea, 
                   double traj_duration, bool success);
    
    // Goal lifecycle management (called from FSM)
    void startNewGoal(int goal_id, const Eigen::Vector3d& goal_pos);
    void goalReached(int goal_id);
    void allGoalsCompleted();
    
    // Print summary to console
    void printCurrentGoalSummary();
    void printFinalSummary();
    
private:
    std::string output_base_path_;
    std::ofstream details_file_;  // Per-replan details
    std::ofstream goals_file_;    // Per-goal summaries
    std::mutex file_mutex_;
    bool initialized_;
    
    // Current goal tracking
    GoalMetrics current_goal_;
    int global_replan_seq_;
    
    // All goals statistics
    std::vector<GoalMetrics> all_goals_;
    int total_replans_;
    int total_successes_;
    double total_planning_time_ms_;
    double total_jerk_sum_;
    
    void writeDetailsHeader();
    void writeGoalsHeader();
    void writeGoalSummary(const GoalMetrics& goal);
    std::string getCurrentTimestamp();
};

} // namespace fapp_planner

#endif
