#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Float64MultiArray.h>
#include <vector>
#include <cmath>
#include <limits>

class DBSCANPositionExtractor {
private:
    ros::NodeHandle nh_;
    ros::Subscriber dbscan_bboxes_sub_;
    
    ros::Publisher position_pub_;           // Publish as PointStamped
    ros::Publisher pose_pub_;               // Publish as PoseStamped
    ros::Publisher position_array_pub_;     // Publish as Float64MultiArray [x, y, z]
    
    // Parameters
    double min_size_;            // Minimum size of the moving object
    double max_size_;            // Maximum size of the moving object
    
public:
    DBSCANPositionExtractor() {
        // Initialize parameters - try both local and global namespace
        if (!nh_.getParam("min_size", min_size_)) {
            if (!nh_.getParam("/dbscan_position_extractor/min_size", min_size_)) {
                min_size_ = 0.05;
            }
        }
        
        if (!nh_.getParam("max_size", max_size_)) {
            if (!nh_.getParam("/dbscan_position_extractor/max_size", max_size_)) {
                max_size_ = 0.3;
            }
        }
        
        // Subscribe to DBSCAN bounding boxes
        dbscan_bboxes_sub_ = nh_.subscribe("/onboard_detector/dbscan_bboxes", 10, 
                                            &DBSCANPositionExtractor::dbscanBboxesCallback, this);
        
        // Publish position in multiple formats
        position_pub_ = nh_.advertise<geometry_msgs::PointStamped>("/dbscan_object_position", 10);
        pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/dbscan_object_pose", 10);
        position_array_pub_ = nh_.advertise<std_msgs::Float64MultiArray>("/dbscan_object_position_array", 10);
        
        ROS_INFO("DBSCAN Position Extractor initialized");
        ROS_INFO("Object size range: [%.4f, %.4f] m", min_size_, max_size_);
        ROS_INFO("Publishing to:");
        ROS_INFO("  - /dbscan_object_position (PointStamped)");
        ROS_INFO("  - /dbscan_object_pose (PoseStamped)");
        ROS_INFO("  - /dbscan_object_position_array (Float64MultiArray)");
    }
    
    void dbscanBboxesCallback(const visualization_msgs::MarkerArray::ConstPtr& msg) {
        if (msg->markers.empty()) {
            return;
        }
        
        ROS_DEBUG("Received %zu markers", msg->markers.size());
        
        // Find the moving object with non-zero velocity
        double best_velocity = 0.0;
        double best_size = std::numeric_limits<double>::max();
        geometry_msgs::PointStamped best_position;
        best_position.header.frame_id = "world";
        best_position.header.stamp = ros::Time::now();
        
        bool found = false;
        int valid_markers = 0;
        
        for (const auto& marker : msg->markers) {
            // Skip if marker is not a line list (bounding box representation)
            // LINE_LIST = 5 in visualization_msgs::Marker
            if (marker.type != 5) {  // visualization_msgs::Marker::LINE_LIST
                continue;
            }
            
            if (marker.points.size() < 2) {
                continue;
            }
            
            // Calculate bounding box from marker points
            double x_min = marker.points[0].x;
            double x_max = marker.points[0].x;
            double y_min = marker.points[0].y;
            double y_max = marker.points[0].y;
            double z_min = marker.points[0].z;
            double z_max = marker.points[0].z;
            
            for (const auto& pt : marker.points) {
                x_min = std::min(x_min, pt.x);
                x_max = std::max(x_max, pt.x);
                y_min = std::min(y_min, pt.y);
                y_max = std::max(y_max, pt.y);
                z_min = std::min(z_min, pt.z);
                z_max = std::max(z_max, pt.z);
            }
            
            double x_width = x_max - x_min;
            double y_width = y_max - y_min;
            double z_width = z_max - z_min;
            
            // Check if size is within expected range
            double avg_size = (x_width + y_width + z_width) / 3.0;
            
            if (avg_size < min_size_ || avg_size > max_size_) {
                continue;
            }
            
            // Extract velocity from marker text: " Vx X.XXX Vy Y.YYY"
            double velocity = extractVelocityFromText(marker.text);
            
            ROS_DEBUG("Marker %d: size=%.4f, velocity=%.4f", marker.id, avg_size, velocity);
            
            valid_markers++;
            
            // Prefer objects with higher velocity, then smaller size
            // This ensures we pick the moving object, not static ones
            if (velocity > best_velocity || 
                (velocity == best_velocity && avg_size < best_size)) {
                best_velocity = velocity;
                best_size = avg_size;
                best_position.point.x = (x_min + x_max) / 2.0;
                best_position.point.y = (y_min + y_max) / 2.0;
                best_position.point.z = (z_min + z_max) / 2.0;
                found = true;
                ROS_DEBUG("New best marker: %d with velocity %.4f, size %.4f", marker.id, velocity, avg_size);
            }
        }
        
        ROS_DEBUG("Found %d valid markers out of %zu total, best velocity: %.4f", 
                 valid_markers, msg->markers.size(), best_velocity);
        
        if (found && best_velocity > 0.01) {  // Only publish if there's meaningful velocity
            publishPosition(best_position);
        }
    }
    
private:
    double extractVelocityFromText(const std::string& text) {
        // Parse velocity from text like " Vx 0.5 Vy 0.3"
        double vx = 0.0, vy = 0.0;
        
        size_t vx_pos = text.find("Vx");
        if (vx_pos != std::string::npos) {
            try {
                vx = std::stod(text.substr(vx_pos + 2));
            } catch (...) {
                vx = 0.0;
            }
        }
        
        size_t vy_pos = text.find("Vy");
        if (vy_pos != std::string::npos) {
            try {
                vy = std::stod(text.substr(vy_pos + 2));
            } catch (...) {
                vy = 0.0;
            }
        }
        
        return std::sqrt(vx * vx + vy * vy);
    }
    
    void publishPosition(const geometry_msgs::PointStamped& position) {
        // Publish as PointStamped
        position_pub_.publish(position);
        
        // Publish as PoseStamped (with identity orientation)
        geometry_msgs::PoseStamped pose;
        pose.header = position.header;
        pose.pose.position = position.point;
        pose.pose.orientation.w = 1.0;  // Identity quaternion
        pose_pub_.publish(pose);
        
        // Publish as Float64MultiArray
        std_msgs::Float64MultiArray position_array;
        position_array.data.clear();
        position_array.data.push_back(position.point.x);
        position_array.data.push_back(position.point.y);
        position_array.data.push_back(position.point.z);
        position_array_pub_.publish(position_array);
        
        ROS_DEBUG("Published DBSCAN object position: [%.3f, %.3f, %.3f]",
                 position.point.x, position.point.y, position.point.z);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "dbscan_position_extractor");
    
    DBSCANPositionExtractor extractor;
    
    ros::spin();
    
    return 0;
}
