#include <plan_manage/performance_logger.h>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <sys/stat.h>

namespace fapp_planner
{

PerformanceLogger::PerformanceLogger()
    : initialized_(false), global_replan_seq_(0),
      total_replans_(0), total_successes_(0),
      total_planning_time_ms_(0), total_jerk_sum_(0)
{
}

PerformanceLogger::~PerformanceLogger()
{
    std::lock_guard<std::mutex> lock(file_mutex_);
    if (details_file_.is_open())
    {
        details_file_.close();
    }
    if (goals_file_.is_open())
    {
        goals_file_.close();
    }
}

void PerformanceLogger::init(ros::NodeHandle &nh)
{
    std::lock_guard<std::mutex> lock(file_mutex_);
    
    // Get output path from parameter, default to ~/traj_data
    std::string home_dir = getenv("HOME") ? getenv("HOME") : "/tmp";
    std::string default_path = home_dir + "/traj_data";
    nh.param<std::string>("performance/metrics_path", output_base_path_, default_path);
    
    // Create directory if it doesn't exist
    struct stat st;
    if (stat(output_base_path_.c_str(), &st) != 0)
    {
        mkdir(output_base_path_.c_str(), 0755);
    }
    
    // Ensure path ends with /
    if (!output_base_path_.empty() && output_base_path_.back() != '/')
    {
        output_base_path_ += "/";
    }
    
    // Find next available sequence number
    int seq_num = 1;
    std::string details_path, goals_path;
    while (true)
    {
        std::stringstream ss;
        ss << output_base_path_ << "fapp_" << std::setfill('0') << std::setw(3) << seq_num;
        details_path = ss.str() + "_details.csv";
        goals_path = ss.str() + "_goals.csv";
        
        // Check if file exists
        struct stat buffer;
        if (stat(details_path.c_str(), &buffer) != 0 && stat(goals_path.c_str(), &buffer) != 0)
        {
            break;  // Both files don't exist, use this sequence number
        }
        seq_num++;
        if (seq_num > 999)
        {
            ROS_WARN("Too many metric files, overwriting fapp_999");
            seq_num = 999;
            break;
        }
    }
    
    // Open details file
    details_file_.open(details_path, std::ios::out | std::ios::trunc);
    if (!details_file_.is_open())
    {
        ROS_ERROR("Failed to open performance metrics file: %s", details_path.c_str());
        return;
    }
    writeDetailsHeader();
    
    // Open goals file
    goals_file_.open(goals_path, std::ios::out | std::ios::trunc);
    if (!goals_file_.is_open())
    {
        ROS_ERROR("Failed to open goals metrics file: %s", goals_path.c_str());
        return;
    }
    writeGoalsHeader();
    
    initialized_ = true;
    ROS_INFO("Performance logger initialized (run #%d). Output files:", seq_num);
    ROS_INFO("  Details: %s", details_path.c_str());
    ROS_INFO("  Goals:   %s", goals_path.c_str());
}

void PerformanceLogger::writeDetailsHeader()
{
    details_file_ << "seq,goal_id,timestamp,planning_time_ms,avg_jerk_ea,traj_duration_s,success\n";
    details_file_.flush();
}

void PerformanceLogger::writeGoalsHeader()
{
    goals_file_ << "goal_id,goal_x,goal_y,goal_z,total_replans,success_replans,avg_planning_time_ms,avg_jerk_ea,flight_time_s\n";
    goals_file_.flush();
}

std::string PerformanceLogger::getCurrentTimestamp()
{
    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);
    auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;
    
    std::stringstream ss;
    ss << std::put_time(std::localtime(&now_time_t), "%Y-%m-%dT%H:%M:%S");
    ss << '.' << std::setfill('0') << std::setw(3) << now_ms.count();
    return ss.str();
}

void PerformanceLogger::logReplan(double planning_time_ms, double avg_jerk_ea,
                                   double traj_duration, bool success)
{
    if (!initialized_)
        return;
    
    std::lock_guard<std::mutex> lock(file_mutex_);
    
    global_replan_seq_++;
    
    // Update current goal metrics
    current_goal_.replan_count++;
    if (success)
    {
        current_goal_.success_count++;
        current_goal_.sum_planning_time_ms += planning_time_ms;
        current_goal_.sum_avg_jerk_ea += avg_jerk_ea;
    }
    
    // Update global totals
    total_replans_++;
    if (success)
    {
        total_successes_++;
        total_planning_time_ms_ += planning_time_ms;
        total_jerk_sum_ += avg_jerk_ea;
    }
    
    // Write to details file
    details_file_ << global_replan_seq_ << ","
                  << current_goal_.goal_id << ","
                  << getCurrentTimestamp() << ","
                  << std::fixed << std::setprecision(3) << planning_time_ms << ","
                  << std::fixed << std::setprecision(4) << avg_jerk_ea << ","
                  << std::fixed << std::setprecision(3) << traj_duration << ","
                  << (success ? 1 : 0) << "\n";
    details_file_.flush();
}

void PerformanceLogger::startNewGoal(int goal_id, const Eigen::Vector3d& goal_pos)
{
    std::lock_guard<std::mutex> lock(file_mutex_);
    
    current_goal_ = GoalMetrics();
    current_goal_.goal_id = goal_id;
    current_goal_.goal_position = goal_pos;
    current_goal_.start_time = ros::Time::now().toSec();
    
    ROS_INFO("[PerfLogger] Started tracking goal %d at (%.2f, %.2f, %.2f)",
             goal_id, goal_pos.x(), goal_pos.y(), goal_pos.z());
}

void PerformanceLogger::goalReached(int goal_id)
{
    if (!initialized_)
        return;
    
    std::lock_guard<std::mutex> lock(file_mutex_);
    
    if (current_goal_.goal_id != goal_id)
    {
        ROS_WARN("[PerfLogger] Goal ID mismatch: expected %d, got %d",
                 current_goal_.goal_id, goal_id);
        return;
    }
    
    current_goal_.end_time = ros::Time::now().toSec();
    
    // Store in history
    all_goals_.push_back(current_goal_);
    
    // Write to goals file
    writeGoalSummary(current_goal_);
    
    // Print summary
    printCurrentGoalSummary();
}

void PerformanceLogger::writeGoalSummary(const GoalMetrics& goal)
{
    double avg_planning_time = goal.success_count > 0 ? 
        goal.sum_planning_time_ms / goal.success_count : 0.0;
    double avg_jerk = goal.success_count > 0 ?
        goal.sum_avg_jerk_ea / goal.success_count : 0.0;
    double flight_time = goal.end_time - goal.start_time;
    
    goals_file_ << goal.goal_id << ","
                << std::fixed << std::setprecision(3) << goal.goal_position.x() << ","
                << std::fixed << std::setprecision(3) << goal.goal_position.y() << ","
                << std::fixed << std::setprecision(3) << goal.goal_position.z() << ","
                << goal.replan_count << ","
                << goal.success_count << ","
                << std::fixed << std::setprecision(3) << avg_planning_time << ","
                << std::fixed << std::setprecision(4) << avg_jerk << ","
                << std::fixed << std::setprecision(3) << flight_time << "\n";
    goals_file_.flush();
}

void PerformanceLogger::printCurrentGoalSummary()
{
    const GoalMetrics& goal = current_goal_;
    double avg_planning_time = goal.success_count > 0 ? 
        goal.sum_planning_time_ms / goal.success_count : 0.0;
    double avg_jerk = goal.success_count > 0 ?
        goal.sum_avg_jerk_ea / goal.success_count : 0.0;
    double flight_time = goal.end_time - goal.start_time;
    
    ROS_INFO("=== Goal %d Reached ===", goal.goal_id);
    ROS_INFO("  Position: (%.2f, %.2f, %.2f)", 
             goal.goal_position.x(), goal.goal_position.y(), goal.goal_position.z());
    ROS_INFO("  Replans: %d total, %d successful", goal.replan_count, goal.success_count);
    ROS_INFO("  Avg planning time: %.3f ms", avg_planning_time);
    ROS_INFO("  Avg jerk (EA): %.4f", avg_jerk);
    ROS_INFO("  Flight time: %.3f s", flight_time);
    ROS_INFO("======================");
}

void PerformanceLogger::allGoalsCompleted()
{
    if (!initialized_)
        return;
    
    printFinalSummary();
}

void PerformanceLogger::printFinalSummary()
{
    double overall_avg_planning_time = total_successes_ > 0 ?
        total_planning_time_ms_ / total_successes_ : 0.0;
    double overall_avg_jerk = total_successes_ > 0 ?
        total_jerk_sum_ / total_successes_ : 0.0;
    
    double total_flight_time = 0.0;
    for (const auto& goal : all_goals_)
    {
        total_flight_time += (goal.end_time - goal.start_time);
    }
    
    std::cout << "\n";
    std::cout << "=== PLANNER PERFORMANCE SUMMARY ===" << std::endl;
    std::cout << "Total goals: " << all_goals_.size() << std::endl;
    std::cout << "Total replans: " << total_replans_ << " (" << total_successes_ << " successful)" << std::endl;
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Overall avg planning time: " << overall_avg_planning_time << " ms" << std::endl;
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Overall avg jerk (EA): " << overall_avg_jerk << std::endl;
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Total flight time: " << total_flight_time << " s" << std::endl;
    std::cout << "===================================" << std::endl;
    std::cout << "\n";
    
    // Also write summary to goals file as a comment
    std::lock_guard<std::mutex> lock(file_mutex_);
    goals_file_ << "# SUMMARY: goals=" << all_goals_.size() 
                << ",replans=" << total_replans_
                << ",successes=" << total_successes_
                << ",avg_time_ms=" << overall_avg_planning_time
                << ",avg_ea=" << overall_avg_jerk
                << ",total_flight_s=" << total_flight_time << "\n";
    goals_file_.flush();
}

} // namespace fapp_planner
