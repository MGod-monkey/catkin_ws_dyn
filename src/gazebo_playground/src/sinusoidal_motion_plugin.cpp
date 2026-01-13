#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ignition/math/Vector3.hh>
#include <ros/ros.h>
#include <algorithm>
#include <cmath>

namespace gazebo
{
  /**
   * @brief Plugin that makes a model follow a 3D sinusoidal trajectory with constant acceleration
   * 
   * The model moves along a parametric path where x, y, z coordinates follow sinusoidal patterns.
   * The speed along this path increases with constant acceleration until reaching max_speed.
   */
  class SinusoidalMotionPlugin : public ModelPlugin
  {
  public:
    SinusoidalMotionPlugin()
        : max_speed_(2.0), accel_(0.2), path_param_(0.0), velocity_(0.0),
          forward_(true), first_update_(true), warmup_time_(0.0),
          warmup_elapsed_(0.0), warmed_up_(false) {}

    void Load(physics::ModelPtr _parent, sdf::ElementPtr _sdf)
    {
      this->model_ = _parent;

      if (!ros::isInitialized())
      {
        ROS_FATAL_STREAM("SinusoidalMotionPlugin: ROS is not initialised. "
                         << "Load libgazebo_ros_api_plugin.so first.");
        return;
      }

      // Load parameters
      if (_sdf->HasElement("center_point"))
      {
        center_point_ = _sdf->Get<ignition::math::Vector3d>("center_point");
      }
      if (_sdf->HasElement("amplitude_x"))
      {
        amplitude_x_ = _sdf->Get<double>("amplitude_x");
      }
      if (_sdf->HasElement("amplitude_y"))
      {
        amplitude_y_ = _sdf->Get<double>("amplitude_y");
      }
      if (_sdf->HasElement("amplitude_z"))
      {
        amplitude_z_ = _sdf->Get<double>("amplitude_z");
      }
      if (_sdf->HasElement("frequency_x"))
      {
        frequency_x_ = _sdf->Get<double>("frequency_x");
      }
      if (_sdf->HasElement("frequency_y"))
      {
        frequency_y_ = _sdf->Get<double>("frequency_y");
      }
      if (_sdf->HasElement("frequency_z"))
      {
        frequency_z_ = _sdf->Get<double>("frequency_z");
      }
      if (_sdf->HasElement("phase_x"))
      {
        phase_x_ = _sdf->Get<double>("phase_x");
      }
      if (_sdf->HasElement("phase_y"))
      {
        phase_y_ = _sdf->Get<double>("phase_y");
      }
      if (_sdf->HasElement("phase_z"))
      {
        phase_z_ = _sdf->Get<double>("phase_z");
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
      if (_sdf->HasElement("max_param"))
      {
        max_param_ = _sdf->Get<double>("max_param");
      }

      path_param_ = 0.0;
      velocity_ = 0.0;
      forward_ = true;
      first_update_ = true;

      // Place model at initial position
      ignition::math::Vector3d initial_pos = ComputePosition(0.0);
      ignition::math::Pose3d initial_pose = this->model_->WorldPose();
      initial_pose.Pos() = initial_pos;
      this->model_->SetWorldPose(initial_pose);
      this->model_->GetLink("link")->SetLinearVel(ignition::math::Vector3d::Zero);

      update_connection_ = event::Events::ConnectWorldUpdateBegin(
          boost::bind(&SinusoidalMotionPlugin::OnUpdate, this, _1));

      ROS_INFO_STREAM("SinusoidalMotionPlugin loaded for model " << this->model_->GetName()
                      << " center=" << center_point_ 
                      << " amplitude=[" << amplitude_x_ << "," << amplitude_y_ << "," << amplitude_z_ << "]"
                      << " frequency=[" << frequency_x_ << "," << frequency_y_ << "," << frequency_z_ << "]"
                      << " max_speed=" << max_speed_ << " accel=" << accel_
                      << " warmup=" << warmup_time_ << "s"
                      << " max_param=" << max_param_);
    }

    /**
     * @brief Compute position on the sinusoidal path given parameter t
     */
    ignition::math::Vector3d ComputePosition(double t) const
    {
      double x = center_point_.X() + amplitude_x_ * std::sin(frequency_x_ * t + phase_x_);
      double y = center_point_.Y() + amplitude_y_ * std::sin(frequency_y_ * t + phase_y_);
      double z = center_point_.Z() + amplitude_z_ * std::sin(frequency_z_ * t + phase_z_);
      return ignition::math::Vector3d(x, y, z);
    }

    /**
     * @brief Compute velocity direction on the sinusoidal path (derivative of position)
     */
    ignition::math::Vector3d ComputeVelocityDirection(double t) const
    {
      double dx_dt = amplitude_x_ * frequency_x_ * std::cos(frequency_x_ * t + phase_x_);
      double dy_dt = amplitude_y_ * frequency_y_ * std::cos(frequency_y_ * t + phase_y_);
      double dz_dt = amplitude_z_ * frequency_z_ * std::cos(frequency_z_ * t + phase_z_);
      
      ignition::math::Vector3d vel_dir(dx_dt, dy_dt, dz_dt);
      double length = vel_dir.Length();
      
      // Normalize to get direction
      if (length > 1e-6)
      {
        vel_dir /= length;
      }
      return vel_dir;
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
        ROS_INFO_STREAM_THROTTLE(1.0, "SinusoidalMotionPlugin: warmup start for model "
                                        << model_->GetName() << " total=" << warmup_time_ << "s");
        return;
      }

      double dt = (_info.simTime - last_update_time_).Double();
      last_update_time_ = _info.simTime;
      if (dt <= 0.0)
      {
        return;
      }

      // Warmup period - keep model at start position
      if (!warmed_up_)
      {
        warmup_elapsed_ += dt;
        if (warmup_elapsed_ < warmup_time_)
        {
          ignition::math::Vector3d start_pos = ComputePosition(0.0);
          ignition::math::Pose3d pose = this->model_->WorldPose();
          pose.Pos() = start_pos;
          this->model_->SetWorldPose(pose);
          this->model_->GetLink("link")->SetLinearVel(ignition::math::Vector3d::Zero);
          return;
        }
        warmed_up_ = true;
        path_param_ = 0.0;
        velocity_ = 0.0;
        forward_ = true;
        ROS_INFO_STREAM("SinusoidalMotionPlugin: warmup complete after " << warmup_elapsed_ << "s, motion starts.");
      }

      // Update velocity with constant acceleration
      double speed = std::abs(velocity_);
      if (speed < max_speed_ - 1e-6)
      {
        double new_speed = speed + accel_ * dt;
        speed = std::min(new_speed, max_speed_);
        velocity_ = (forward_ ? 1.0 : -1.0) * speed;
      }

      // Update path parameter
      double step = (forward_ ? 1.0 : -1.0) * speed * dt;
      path_param_ += step;

      // Handle bouncing at boundaries
      while (path_param_ > max_param_ || path_param_ < 0.0)
      {
        if (path_param_ > max_param_)
        {
          double overshoot = path_param_ - max_param_;
          path_param_ = max_param_ - overshoot;
          forward_ = false;
          velocity_ = -speed;
        }
        else if (path_param_ < 0.0)
        {
          double overshoot = -path_param_;
          path_param_ = overshoot;
          forward_ = true;
          velocity_ = speed;
        }
      }

      // Compute new position on sinusoidal path
      ignition::math::Vector3d new_pos = ComputePosition(path_param_);
      ignition::math::Pose3d pose = this->model_->WorldPose();
      pose.Pos() = new_pos;
      this->model_->SetWorldPose(pose);

      // Compute and set velocity
      ignition::math::Vector3d vel_direction = ComputeVelocityDirection(path_param_);
      ignition::math::Vector3d linear_vel = vel_direction * velocity_;
      this->model_->GetLink("link")->SetLinearVel(linear_vel);
    }

  private:
    physics::ModelPtr model_;
    event::ConnectionPtr update_connection_;
    
    // Path parameters - center point and sinusoidal amplitudes
    ignition::math::Vector3d center_point_{2.5, 0.0, 1.5};
    double amplitude_x_{2.0};   // Amplitude in x direction
    double amplitude_y_{1.5};   // Amplitude in y direction
    double amplitude_z_{1.0};   // Amplitude in z direction
    
    // Frequencies for each axis (how many cycles per unit parameter)
    double frequency_x_{1.0};
    double frequency_y_{1.5};
    double frequency_z_{2.0};
    
    // Phase offsets for each axis
    double phase_x_{0.0};
    double phase_y_{M_PI / 4.0};
    double phase_z_{M_PI / 2.0};
    
    // Motion parameters
    double max_speed_;           // Maximum speed along the path
    double accel_;               // Acceleration along the path
    double path_param_;          // Current parameter position (0 to max_param_)
    double velocity_;            // Current velocity along path
    double max_param_{2.0 * M_PI};  // Maximum parameter value (default: one full cycle)
    bool forward_;               // Direction of motion
    
    // Timing
    bool first_update_;
    common::Time last_update_time_;
    double warmup_time_;
    double warmup_elapsed_;
    bool warmed_up_;
  };

  GZ_REGISTER_MODEL_PLUGIN(SinusoidalMotionPlugin)
}
