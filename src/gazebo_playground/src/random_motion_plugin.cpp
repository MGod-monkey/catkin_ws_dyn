#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ros/ros.h>
#include <geometry_msgs/Point.h>

namespace gazebo
{
  class RandomMotionPlugin : public ModelPlugin
  {
  public:
    void Load(physics::ModelPtr _parent, sdf::ElementPtr _sdf)
    {
      // Store the pointer to the model
      this->model = _parent;

      // Initialize ROS
      if (!ros::isInitialized())
      {
        ROS_FATAL_STREAM("A ROS node for Gazebo has not been initialized, unable to load plugin. "
                         << "Load the Gazebo system plugin 'libgazebo_ros_api_plugin.so' in the gazebo_ros package)");
        return;
      }

      this->nh.reset(new ros::NodeHandle("gazebo_client"));

      // Subscribe to the topic
      this->sub = this->nh->subscribe("/random_pose", 1000, &RandomMotionPlugin::OnRosMsg, this);

      ROS_INFO("RandomMotionPlugin loaded for model %s.", this->model->GetName().c_str());
    }

    void OnRosMsg(const geometry_msgs::PointConstPtr& _msg)
    {
      // Set the model's new position
      ignition::math::Pose3d new_pose = this->model->WorldPose();
      new_pose.Pos().X(_msg->x);
      new_pose.Pos().Y(_msg->y);
      new_pose.Pos().Z(_msg->z);
      this->model->SetWorldPose(new_pose);
    }

  private:
    physics::ModelPtr model;
    boost::shared_ptr<ros::NodeHandle> nh;
    ros::Subscriber sub;
  };

  // Register this plugin with the simulator
  GZ_REGISTER_MODEL_PLUGIN(RandomMotionPlugin)
} 