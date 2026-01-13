#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ignition/math/Vector3.hh>
#include <ros/ros.h>
#include <algorithm>
#include <cmath>

namespace gazebo
{
  class ParabolicMotionPlugin : public ModelPlugin
  {
  public:
    ParabolicMotionPlugin()
        : max_speed_(3.0), accel_(0.2), position_along_(0.0), velocity_(0.0),
          path_length_(0.0), forward_(true), first_update_(true), warmup_time_(0.0),
          warmup_elapsed_(0.0), warmed_up_(false), arc_height_(1.0), 
          arc_offset_x_(0.0), arc_offset_y_(0.0) {}

    void Load(physics::ModelPtr _parent, sdf::ElementPtr _sdf)
    {
      this->model_ = _parent;

      if (!ros::isInitialized())
      {
        ROS_FATAL_STREAM("ParabolicMotionPlugin: ROS is not initialised. "
                         << "Load libgazebo_ros_api_plugin.so first.");
        return;
      }

      if (_sdf->HasElement("start_point"))
      {
        start_point_ = _sdf->Get<ignition::math::Vector3d>("start_point");
      }
      if (_sdf->HasElement("end_point"))
      {
        end_point_ = _sdf->Get<ignition::math::Vector3d>("end_point");
      }
      else if (_sdf->HasElement("rel_target"))
      {
        auto rel = _sdf->Get<ignition::math::Vector3d>("rel_target");
        end_point_ = start_point_ + rel;
      }
      if (_sdf->HasElement("max_speed"))
      {
        max_speed_ = _sdf->Get<double>("max_speed");
      }
      if (_sdf->HasElement("acceleration"))
      {
        accel_ = std::abs(_sdf->Get<double>("acceleration"));
      }

      if (_sdf->HasElement("warmup_time"))
      {
        warmup_time_ = std::max(0.0, _sdf->Get<double>("warmup_time"));
      }

      if (_sdf->HasElement("arc_height"))
      {
        arc_height_ = _sdf->Get<double>("arc_height");
      }
      
      if (_sdf->HasElement("arc_offset_x"))
      {
        arc_offset_x_ = _sdf->Get<double>("arc_offset_x");
      }
      
      if (_sdf->HasElement("arc_offset_y"))
      {
        arc_offset_y_ = _sdf->Get<double>("arc_offset_y");
      }

      // Calculate horizontal direction (from start to end)
      horizontal_dir_ = end_point_ - start_point_;
      horizontal_distance_ = horizontal_dir_.Length();
      if (horizontal_distance_ <= 1e-6)
      {
        ROS_ERROR_STREAM("ParabolicMotionPlugin: start and end points coincide, no motion will be generated.");
        return;
      }
      horizontal_dir_.Normalize();

      // Calculate perpendicular direction for arc (upward by default)
      // If start and end have different Z, we adjust the arc direction
      ignition::math::Vector3d world_up(0, 0, 1);
      arc_direction_ = world_up;
      
      // Calculate approximate arc length considering all arc offsets
      // For multiple parabolic offsets, approximate total arc contribution
      double total_arc_height = std::sqrt(arc_offset_x_ * arc_offset_x_ + 
                                         arc_offset_y_ * arc_offset_y_ + 
                                         arc_height_ * arc_height_);
      double h_d_ratio = total_arc_height / horizontal_distance_;
      path_length_ = horizontal_distance_ * std::sqrt(1.0 + 4.0 * h_d_ratio * h_d_ratio);

      position_along_ = 0.0;
      velocity_ = 0.0;
      forward_ = true;
      first_update_ = true;

      // Place model at start position
      ignition::math::Pose3d initial_pose = this->model_->WorldPose();
      initial_pose.Pos() = start_point_;
      this->model_->SetWorldPose(initial_pose);
      this->model_->GetLink("link")->SetLinearVel(ignition::math::Vector3d::Zero);

      // Warn if path too short to reach desired max speed
      double min_distance_needed = (max_speed_ * max_speed_) / accel_;
      if (min_distance_needed > path_length_)
      {
        ROS_WARN_STREAM("ParabolicMotionPlugin: Path length (" << path_length_
                         << " m) too short to reach max speed " << max_speed_
                         << " m/s with acceleration " << accel_
                         << " m/s^2. Motion will remain acceleration-limited.");
      }

      update_connection_ = event::Events::ConnectWorldUpdateBegin(
          boost::bind(&ParabolicMotionPlugin::OnUpdate, this, _1));

      ROS_INFO_STREAM("ParabolicMotionPlugin loaded for model " << this->model_->GetName()
                      << " start=" << start_point_ << " end=" << end_point_
                      << " arc_offsets=[" << arc_offset_x_ << "," << arc_offset_y_ << "," << arc_height_ << "]"
                      << " path_length=" << path_length_
                      << " max_speed=" << max_speed_ << " accel=" << accel_
                      << " warmup=" << warmup_time_ << "s");
    }

    void OnUpdate(const common::UpdateInfo &_info)
    {
      if (!update_connection_)
      {
        return;
      }

      if (first_update_)
      {
        last_update_time_ = _info.simTime;
        first_update_ = false;
        warmup_elapsed_ = 0.0;
        ROS_INFO_STREAM_THROTTLE(1.0, "ParabolicMotionPlugin: warmup start for model "
                                        << model_->GetName() << " total=" << warmup_time_ << "s");
        return;
      }

      double dt = (_info.simTime - last_update_time_).Double();
      last_update_time_ = _info.simTime;
      if (dt <= 0.0)
      {
        return;
      }

      if (!warmed_up_)
      {
        warmup_elapsed_ += dt;
        if (warmup_elapsed_ < warmup_time_)
        {
          ignition::math::Pose3d pose = this->model_->WorldPose();
          pose.Pos() = start_point_;
          this->model_->SetWorldPose(pose);
          this->model_->GetLink("link")->SetLinearVel(ignition::math::Vector3d::Zero);
          return;
        }
        warmed_up_ = true;
        position_along_ = 0.0;
        velocity_ = 0.0;
        forward_ = true;
        ROS_INFO_STREAM("ParabolicMotionPlugin: warmup complete after " << warmup_elapsed_ << "s, motion starts.");
      }

      double speed = std::abs(velocity_);

      if (speed < max_speed_ - 1e-6)
      {
        double new_speed = speed + accel_ * dt;
        speed = std::min(new_speed, max_speed_);
        velocity_ = (forward_ ? 1.0 : -1.0) * speed;
      }

      double step = (forward_ ? 1.0 : -1.0) * speed * dt;
      position_along_ += step;

      while (position_along_ > path_length_ || position_along_ < 0.0)
      {
        if (position_along_ > path_length_)
        {
          double overshoot = position_along_ - path_length_;
          position_along_ = path_length_ - overshoot;
          forward_ = false;
          velocity_ = -speed;
        }
        else if (position_along_ < 0.0)
        {
          double overshoot = -position_along_;
          position_along_ = overshoot;
          forward_ = true;
          velocity_ = speed;
        }
      }

      // Calculate position on parabolic path
      // Use normalized parameter t ∈ [0, 1] along the path
      double t = position_along_ / path_length_;
      
      // Parabolic arc formula: 4*h*t*(1-t), reaching maximum h at t=0.5
      double parabola_factor = 4.0 * t * (1.0 - t);
      
      // Position = linear interpolation + arc offsets in multiple directions
      ignition::math::Vector3d linear_pos = start_point_ + horizontal_dir_ * (t * horizontal_distance_);
      
      // Add arc offsets in world coordinate system
      double offset_x = arc_offset_x_ * parabola_factor;
      double offset_y = arc_offset_y_ * parabola_factor;
      double offset_z = arc_height_ * parabola_factor;
      
      ignition::math::Vector3d new_pos = linear_pos + ignition::math::Vector3d(offset_x, offset_y, offset_z);
      
      ignition::math::Pose3d pose = this->model_->WorldPose();
      pose.Pos() = new_pos;
      this->model_->SetWorldPose(pose);

      // Calculate tangent direction for velocity
      // Tangent = derivative of position with respect to t
      // d/dt [linear_pos + offset] = horizontal_dir * horizontal_distance + d(offset)/dt
      // where d(4*h*t*(1-t))/dt = 4*h*(1-2*t)
      double parabola_derivative = 4.0 * (1.0 - 2.0 * t);
      
      ignition::math::Vector3d tangent = horizontal_dir_ * horizontal_distance_ 
                                       + ignition::math::Vector3d(
                                           arc_offset_x_ * parabola_derivative,
                                           arc_offset_y_ * parabola_derivative,
                                           arc_height_ * parabola_derivative);
      tangent.Normalize();
      
      ignition::math::Vector3d linear_vel = tangent * velocity_;
      this->model_->GetLink("link")->SetLinearVel(linear_vel);
    }

  private:
    physics::ModelPtr model_;
    event::ConnectionPtr update_connection_;
    ignition::math::Vector3d start_point_{2.0, 1.5, 2.0};
    ignition::math::Vector3d end_point_{0.5, -1.5, 0.5};
    ignition::math::Vector3d horizontal_dir_;      // Direction from start to end
    ignition::math::Vector3d arc_direction_;       // Direction perpendicular to path for arc
    double horizontal_distance_;                   // Straight-line distance from start to end
    double arc_height_;                            // Z-axis arc offset (parabolic height)
    double arc_offset_x_;                          // X-axis arc offset
    double arc_offset_y_;                          // Y-axis arc offset
    double max_speed_;
    double accel_;
    double position_along_;
    double velocity_;
    double path_length_;
    bool forward_;
    bool first_update_;
    common::Time last_update_time_;
    double warmup_time_;
    double warmup_elapsed_;
    bool warmed_up_;
  };

  GZ_REGISTER_MODEL_PLUGIN(ParabolicMotionPlugin)
}
