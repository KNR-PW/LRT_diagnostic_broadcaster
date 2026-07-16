#include "diagnostic_broadcaster/diagnostic_broadcaster.hpp"

#include <stddef.h>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <cmath>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/qos_event.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rcpputils/split.hpp"
#include "rcutils/logging_macros.h"
#include "std_msgs/msg/header.hpp"


namespace diagnostic_broadcaster
{

  DiagnosticBroadcaster::DiagnosticBroadcaster() {};

  controller_interface::CallbackReturn DiagnosticBroadcaster::on_init()
  {
    try
    {
      param_listener_ = std::make_shared<ParamListener>(get_node());
      params_ = param_listener_->get_params();
    }
    catch (const std::exception & e)
    {
      fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
      return CallbackReturn::ERROR;
    }

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration
  DiagnosticBroadcaster::command_interface_configuration() const
  {
    return controller_interface::InterfaceConfiguration{
        controller_interface::interface_configuration_type::NONE};
  }

  controller_interface::InterfaceConfiguration DiagnosticBroadcaster::state_interface_configuration() const
  {
    controller_interface::InterfaceConfiguration state_interfaces_config;

    if (params_.joint_names.empty())
    {
      state_interfaces_config.type = controller_interface::interface_configuration_type::ALL;
    }
    else
    {
      state_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
      for (size_t i = 0; i < params_.joint_names.size(); i++)
      {
        for (size_t j = 0; j < params_.interface_names.size(); j++)
        {
          state_interfaces_config.names.push_back(params_.joint_names[i] + "/" + params_.interface_names[j]);
        }
      }
    }

    return state_interfaces_config;
  }

  controller_interface::CallbackReturn DiagnosticBroadcaster::on_configure(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    try
    {
      diagnostic_publisher_ = get_node()->create_publisher<diagnostic_msgs::msg::Diagnostics>(
          diagnostic_broadcaster::DEFAULT_DIAGNOSTIC_TOPIC, rclcpp::SystemDefaultsQoS());
      realtime_publisher_ =
          std::make_unique<realtime_tools::RealtimePublisher<diagnostic_msgs::msg::Diagnostics>>(
              diagnostic_publisher_);
    }
    catch (const std::exception &ex)
    {
      RCLCPP_ERROR(
          get_node()->get_logger(), "Exception thrown during publisher creation at configure stage with message: %s\n",
          ex.what());
      return controller_interface::CallbackReturn::ERROR;
    }

    // Initialize diagnostic message
    realtime_publisher_->lock();
    realtime_publisher_->msg_.header.frame_id = "Diagnostics" /*params_.frame_id*/;
    realtime_publisher_->unlock();

    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn DiagnosticBroadcaster::on_activate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    if (!init_joint_data())
    {
      RCLCPP_ERROR(
          get_node()->get_logger(), "None of requested interfaces exist. Controller will not run.");
      return CallbackReturn::ERROR;
    }


    init_realtime_publisher_msg();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn DiagnosticBroadcaster::on_deactivate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    joint_names_.clear();
    release_interfaces();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  bool DiagnosticBroadcaster::has_a_key(const std::string &interface_name)
  {
    for (const auto & name : params_.interface_names)
    {
      if (interface_name == name)
        return true;
    }
    return false;
  }
  
  bool DiagnosticBroadcaster::init_joint_data()
  {
    if (state_interfaces_.empty())
    {
      return false;
    }

    if(joint_names_.empty())
    {
      for(const auto& interface: state_interfaces_)
      {
        if(has_a_key(interface.get_interface_name()) && 
          std::find(joint_names_.begin(), joint_names_.end(), 
          interface.get_prefix_name()) == joint_names_.end())
        {
          joint_names_.push_back(interface.get_prefix_name());
        }
      }
    }

    joint_num_ = joint_names_.size();
    joints_diags_.assign(joint_num_, JointDiagnosticInterfaces{});

    using DiagnosticFieldPtr = std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>> JointDiagnosticInterfaces::*;

    std::unordered_map<std::string, DiagnosticFieldPtr> mapping = {
      {"temperature", &JointDiagnosticInterfaces::temperature},
      {"fault", &JointDiagnosticInterfaces::fault},
      {"motor_effort", &JointDiagnosticInterfaces::motor_effort},
      {"motor_desired_effort", &JointDiagnosticInterfaces::motor_desired_effort},
      {"motor_position", &JointDiagnosticInterfaces::motor_position},
      {"motor_desired_position", &JointDiagnosticInterfaces::motor_desired_position},
      {"motor_position_error", &JointDiagnosticInterfaces::motor_position_error},
      {"motor_velocity", &JointDiagnosticInterfaces::motor_velocity},
      {"motor_desired_velocity", &JointDiagnosticInterfaces::motor_desired_velocity},
      {"motor_velocity_error", &JointDiagnosticInterfaces::motor_velocity_error},
      {"voltage", &JointDiagnosticInterfaces::voltage},
      {"current", &JointDiagnosticInterfaces::current},
      {"power", &JointDiagnosticInterfaces::power},
      {"desired_position", &JointDiagnosticInterfaces::desired_position},
      {"position_error", &JointDiagnosticInterfaces::position_error},
      {"desired_velocity", &JointDiagnosticInterfaces::desired_velocity},
      {"velocity_error", &JointDiagnosticInterfaces::velocity_error},
      {"desired_effort", &JointDiagnosticInterfaces::desired_effort},
      {"mode", &JointDiagnosticInterfaces::mode}
    };

    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      auto & diag = joints_diags_[i];
      
      for (auto & iface : state_interfaces_)
      {
        if (iface.get_prefix_name() == joint_names_[i])
        {
          auto it = mapping.find(iface.get_interface_name());
          if (it != mapping.end())
          {
            diag.*(it->second) = std::ref(iface);
          }
        }
      }
    }
    return true;
  }
  
  void DiagnosticBroadcaster::init_realtime_publisher_msg()
  {
    auto &realtime_publisher_msg = realtime_publisher_->msg_;
    
    realtime_publisher_msg.names = joint_names_;
    
    realtime_publisher_msg.temperature.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.fault.resize(joint_num_, -1);
    realtime_publisher_msg.motor_effort.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_position.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_desired_position.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_position_error.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_velocity.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_desired_velocity.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_velocity_error.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.motor_desired_effort.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.power.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.current.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.voltage.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.desired_position.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.position_error.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.desired_velocity.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.velocity_error.resize(joint_num_, k_uninitialized_value_);
    realtime_publisher_msg.desired_effort.resize(joint_num_, k_uninitialized_value_);


    realtime_publisher_msg.mode.resize(joint_num_, -1);
  }

  inline void DiagnosticBroadcaster::update_analog(
      const std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>& iface, 
      double & prev_val, 
      double & msg_val, 
      double threshold) const
  {

      if (!iface.has_value())
      {
          msg_val = std::numeric_limits<double>::quiet_NaN();
          return;
      }


      double current_val = iface->get().get_value();

      if (std::isnan(prev_val) || std::abs(current_val - prev_val) >= threshold)
      {
          prev_val = current_val;
      }


      msg_val = prev_val;
  }

  inline void DiagnosticBroadcaster::update_discrete(
    const std::optional<std::reference_wrapper<hardware_interface::LoanedStateInterface>>& iface, 
    int8_t & msg_val) const
  {

      if (!iface.has_value())
      {
          msg_val = -1; 
          return;
      }
    

      msg_val = static_cast<int8_t>(iface->get().get_value());
  }


  controller_interface::return_type DiagnosticBroadcaster::update(
      const rclcpp::Time &time, const rclcpp::Duration & /*period*/)
  {
    if (realtime_publisher_ && realtime_publisher_->trylock())
    {
      realtime_publisher_->msg_.header.stamp = time;

      realtime_publisher_->msg_.names = joint_names_;

      double temperature_threshold = params_.interface_params.interface_names_map["temperature"].update_threshold;
      double motor_effort_treshold = params_.interface_params.interface_names_map["motor_effort"].update_threshold;
      double motor_position_threshold = params_.interface_params.interface_names_map["motor_position"].update_threshold;
      double motor_desired_position_threshold = params_.interface_params.interface_names_map["motor_desired_position"].update_threshold;
      double motor_position_error_threshold = params_.interface_params.interface_names_map["motor_position_error"].update_threshold;
      double motor_velocity_threshold = params_.interface_params.interface_names_map["motor_velocity"].update_threshold;
      double motor_desired_velocity_threshold = params_.interface_params.interface_names_map["motor_desired_velocity"].update_threshold;
      double motor_velocity_error_threshold = params_.interface_params.interface_names_map["motor_velocity_error"].update_threshold;
      double motor_desired_effort_threshold = params_.interface_params.interface_names_map["motor_desired_effort"].update_threshold;
      double power_threshold = params_.interface_params.interface_names_map["power"].update_threshold;
      double current_threshold = params_.interface_params.interface_names_map["current"].update_threshold;
      double voltage_threshold = params_.interface_params.interface_names_map["voltage"].update_threshold;

      double desired_position_threshold = params_.interface_params.interface_names_map["desired_position"].update_threshold;
      double position_error_threshold = params_.interface_params.interface_names_map["position_error"].update_threshold;
      double desired_velocity_threshold = params_.interface_params.interface_names_map["desired_velocity"].update_threshold;
      double velocity_error_threshold = params_.interface_params.interface_names_map["velocity_error"].update_threshold;
      double desired_effort_threshold = params_.interface_params.interface_names_map["desired_effort"].update_threshold;


      for(int i = 0; i < joint_num_; i++)
      {
        auto & diag = joints_diags_[i];
        auto & msg = realtime_publisher_->msg_;


        update_analog(diag.temperature,             diag.prev_temperature_val,              msg.temperature[i],              temperature_threshold);
        update_analog(diag.motor_effort,            diag.prev_motor_effort_val,             msg.motor_effort[i],             motor_effort_treshold);
        update_analog(diag.motor_position,          diag.prev_motor_position_val,           msg.motor_position[i],           motor_position_threshold);
        update_analog(diag.motor_desired_position,  diag.prev_motor_desired_position_val,   msg.motor_desired_position[i],   motor_desired_position_threshold);
        update_analog(diag.motor_position_error,    diag.prev_motor_position_error_val,     msg.motor_position_error[i],     motor_position_error_threshold);
        update_analog(diag.motor_velocity,          diag.prev_motor_velocity_val,           msg.motor_velocity[i],           motor_velocity_threshold);
        update_analog(diag.motor_desired_velocity,  diag.prev_motor_desired_velocity_val,   msg.motor_desired_velocity[i],   motor_desired_velocity_threshold);
        update_analog(diag.motor_velocity_error,    diag.prev_motor_velocity_error_val,     msg.motor_velocity_error[i],     motor_velocity_error_threshold);
        update_analog(diag.motor_desired_effort,    diag.prev_motor_desired_effort_val,     msg.motor_desired_effort[i],     motor_desired_effort_threshold);
        update_analog(diag.power,                   diag.prev_power_val,                    msg.power[i],                    power_threshold);
        update_analog(diag.current,                 diag.prev_current_val,                  msg.current[i],                  current_threshold);
        update_analog(diag.voltage,                 diag.prev_voltage_val,                  msg.voltage[i],                  voltage_threshold);
        
        update_analog(diag.desired_position,        diag.prev_desired_position_val,         msg.desired_position[i],         desired_position_threshold);
        update_analog(diag.position_error,          diag.prev_position_error_val,           msg.position_error[i],           position_error_threshold);
        update_analog(diag.desired_velocity,        diag.prev_desired_velocity_val,         msg.desired_velocity[i],         desired_velocity_threshold);
        update_analog(diag.velocity_error,          diag.prev_velocity_error_val,           msg.velocity_error[i],           velocity_error_threshold);
        update_analog(diag.desired_effort,          diag.prev_desired_effort_val,           msg.desired_effort[i],           desired_effort_threshold);


        update_discrete(diag.fault, msg.fault[i]);
        update_discrete(diag.mode,  msg.mode[i]);
      }
      
      // Publish the message
      realtime_publisher_->unlockAndPublish();
    }

    return controller_interface::return_type::OK;
  }

} // namespace diagnostic_broadcaster

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(diagnostic_broadcaster::DiagnosticBroadcaster, controller_interface::ControllerInterface)
