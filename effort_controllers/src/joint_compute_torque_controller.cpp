#include <effort_controllers/joint_compute_torque_controller.h>
#include <angles/angles.h>
#include <pluginlib/class_list_macros.hpp>

namespace effort_controllers {

  JointComputeTorqueController::JointComputeTorqueController()
    : loop_count_(0)
  {}

  JointComputeTorqueController::~JointComputeTorqueController()
  {
    pos_command_sub_.shutdown();
    all_command_sub_.shutdown();
    gains_sub_.shutdown();
  }

  bool JointComputeTorqueController::init(hardware_interface::EffortJointInterface *robot, ros::NodeHandle &n)
  {
    // Get joint name from parameter server
    std::string joint_name;
    if (!n.getParam("joint", joint_name))
      {
        ROS_ERROR("No joint given (namespace: %s)", n.getNamespace().c_str());
        return false;
      }

    // Load PID Controller using gains set on parameter server
    if (!pid_controller_.init(ros::NodeHandle(n, "pid")))
      return false;

    // Start realtime state publisher
    controller_state_publisher_.reset(new realtime_tools::RealtimePublisher<control_msgs::JointControllerState>(n, "state", 1));

    // Start command subscriber
    pos_command_sub_ = n.subscribe<std_msgs::Float64>("command", 1, &JointComputeTorqueController::setPosCommandCB, this);
    all_command_sub_ = n.subscribe<std_msgs::Float64MultiArray>("commands", 1, &JointComputeTorqueController::setAllCommandCB, this);
    gains_sub_ = n.subscribe<std_msgs::Float64MultiArray>("gains", 1, &JointComputeTorqueController::setGainsCB, this);

    // Get joint handle from hardware interface
    joint_ = robot->getHandle(joint_name);

    // Get URDF info about joint
    urdf::Model urdf;
    if (!urdf.initParamWithNodeHandle("robot_description", n))
      {
        ROS_ERROR("Failed to parse urdf file");
        return false;
      }
    joint_urdf_ = urdf.getJoint(joint_name);
    if (!joint_urdf_)
      {
        ROS_ERROR("Could not find joint '%s' in urdf", joint_name.c_str());
        return false;
      }

    return true;
  }

  void JointComputeTorqueController::setGains(const double &p, const double &i, const double &d, const double &i_max, const double &i_min, const bool &antiwindup)
  {
    pid_controller_.setGains(p,i,d,i_max,i_min,antiwindup);
  }

  void JointComputeTorqueController::getGains(double &p, double &i, double &d, double &i_max, double &i_min, bool &antiwindup)
  {
    pid_controller_.getGains(p,i,d,i_max,i_min,antiwindup);
  }

  void JointComputeTorqueController::getGains(double &p, double &i, double &d, double &i_max, double &i_min)
  {
    bool dummy;
    pid_controller_.getGains(p,i,d,i_max,i_min,dummy);
  }

  void JointComputeTorqueController::printDebug()
  {
    pid_controller_.printValues();
  }

  std::string JointComputeTorqueController::getJointName()
  {
    return joint_.getName();
  }

  double JointComputeTorqueController::getPosition()
  {
    return joint_.getPosition();
  }

  // Set the joint position command
  void JointComputeTorqueController::setCommand(double pos_command)
  {
    command_struct_.position_ = pos_command;
    command_struct_.ff_torque_ = 0.0;
    command_struct_.has_velocity_ = false; // Flag to ignore the velocity command since our setCommand method did not include it

    command_.writeFromNonRT(command_struct_);
  }

  void JointComputeTorqueController::setCommand(double pos_command, double vel_command, double ff_torque)
  {
    command_struct_.position_ = pos_command;
    command_struct_.velocity_ = vel_command;
    command_struct_.has_velocity_ = true;
    command_struct_.ff_torque_ = ff_torque;

    command_.writeFromNonRT(command_struct_);
  }

  void JointComputeTorqueController::starting(const ros::Time& time)
  {
    double pos_command = joint_.getPosition();

    // Make sure joint is within limits if applicable
    enforceJointPositionLimits(pos_command);

    command_struct_.position_ = pos_command;
    command_struct_.has_velocity_ = false;
    command_struct_.ff_torque_ = 0.0;

    command_.initRT(command_struct_);

    pid_controller_.reset();
  }

  void JointComputeTorqueController::update(const ros::Time& time, const ros::Duration& period)
  {
    command_struct_ = *(command_.readFromRT());
    double command_position = command_struct_.position_;
    double command_velocity = command_struct_.velocity_;
    bool has_velocity_ =  command_struct_.has_velocity_;
    double ff_torque = command_struct_.ff_torque_;

    double error, vel_error;
    double commanded_effort;

    double current_position = joint_.getPosition();

    // Make sure joint is within limits if applicable
    enforceJointPositionLimits(command_position);
    enforceJointVelocityLimits(command_velocity);

    // Compute position error
    if (joint_urdf_->type == urdf::Joint::REVOLUTE)
      {
        // angles::shortest_angular_distance_with_large_limits(
        //   current_position,
        //   command_position,
        //   joint_urdf_->limits->lower,
        //   joint_urdf_->limits->upper,
        //   error);
        error = command_position - current_position;
      }
    else if (joint_urdf_->type == urdf::Joint::CONTINUOUS)
      {
        error = angles::shortest_angular_distance(current_position, command_position);
      }
    else //prismatic
      {
        error = command_position - current_position;
      }

    // Decide which of the two PID computeCommand() methods to call
    if (has_velocity_)
      {
        // Compute velocity error if a non-zero velocity command was given
        vel_error = command_velocity - joint_.getVelocity();

        // Set the PID error and compute the PID command with nonuniform
        // time step size. This also allows the user to pass in a precomputed derivative error.
        commanded_effort = pid_controller_.computeCommand(error, vel_error, period) + ff_torque;
      }
    else
      {
        // Set the PID error and compute the PID command with nonuniform
        // time step size.
        commanded_effort = pid_controller_.computeCommand(error, period) + ff_torque;
      }

    joint_.setCommand(commanded_effort);

    // publish state
    if (loop_count_ % 10 == 0)
      {
        if(controller_state_publisher_ && controller_state_publisher_->trylock())
          {
            controller_state_publisher_->msg_.header.stamp = time;
            controller_state_publisher_->msg_.set_point = command_position;
            controller_state_publisher_->msg_.process_value = current_position;
            controller_state_publisher_->msg_.process_value_dot = joint_.getVelocity();
            controller_state_publisher_->msg_.error = error;
            controller_state_publisher_->msg_.time_step = period.toSec();
            controller_state_publisher_->msg_.command = commanded_effort;

            double dummy;
            bool antiwindup;
            getGains(controller_state_publisher_->msg_.p,
                     controller_state_publisher_->msg_.i,
                     controller_state_publisher_->msg_.d,
                     controller_state_publisher_->msg_.i_clamp,
                     dummy,
                     antiwindup);
            controller_state_publisher_->msg_.antiwindup = static_cast<char>(antiwindup);
            controller_state_publisher_->unlockAndPublish();
          }
      }
    loop_count_++;
  }

  void JointComputeTorqueController::setGainsCB(const std_msgs::Float64MultiArrayConstPtr& msg)
  {
    double p, i, d, i_max, i_min;
    bool antiwindup;
    getGains(p, i, d, i_max, i_min, antiwindup);

    if (msg->data.size() == 2)
    {
      // [p, d] only — keep current i, i_max, i_min
      setGains(msg->data[0], i, msg->data[1], i_max, i_min, antiwindup);
    }
    else if (msg->data.size() == 5)
    {
      // [p, i, d, i_max, i_min]
      setGains(msg->data[0], msg->data[1], msg->data[2], msg->data[3], msg->data[4], antiwindup);
    }
    else
    {
      ROS_WARN("[JointComputeTorqueController] pid/gains must have 2 ([p,d]) or 5 ([p,i,d,i_max,i_min]) elements");
    }
  }

  void JointComputeTorqueController::setPosCommandCB(const std_msgs::Float64ConstPtr& msg)
  {
    setCommand(msg->data);
  }

  void JointComputeTorqueController::setAllCommandCB(const std_msgs::Float64MultiArrayConstPtr& msg)
  {
    if(msg->data.size() == 1)
      {
        setCommand(msg->data.at(0));
      }
    else if(msg->data.size() == 3)
      {
        setCommand(msg->data.at(0), msg->data.at(1), msg->data.at(2));
      }
    else
      {
        ROS_WARN("[JointComputeTorqueController] command array size must be 1 or 3");
      }
  }

  // Note: we may want to remove this function once issue https://github.com/ros/angles/issues/2 is resolved
  void JointComputeTorqueController::enforceJointPositionLimits(double &command)
  {
    // Check that this joint has applicable limits
    if (joint_urdf_->type == urdf::Joint::REVOLUTE || joint_urdf_->type == urdf::Joint::PRISMATIC)
      {
        if( command > joint_urdf_->limits->upper ) // above upper limnit
          {
            command = joint_urdf_->limits->upper;
          }
        else if( command < joint_urdf_->limits->lower ) // below lower limit
          {
            command = joint_urdf_->limits->lower;
          }
      }
  }

  void JointComputeTorqueController::enforceJointVelocityLimits(double &command)
  {
    // Check that this joint has applicable limits
    if (joint_urdf_->type == urdf::Joint::REVOLUTE || joint_urdf_->type == urdf::Joint::PRISMATIC)
      {
        if( command > joint_urdf_->limits->velocity ) // above upper limnit
          {
            command = joint_urdf_->limits->velocity;
          }
        else if( command < -joint_urdf_->limits->velocity ) // below lower limit
          {
            command = -joint_urdf_->limits->velocity;
          }
      }
  }

} // namespace

PLUGINLIB_EXPORT_CLASS( effort_controllers::JointComputeTorqueController, controller_interface::ControllerBase)

