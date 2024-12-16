#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include "cirtesu_msg/srv/predefined_position.hpp"

#include <map>
#include <string>
#include <vector>

struct PredefinedPose
{
  trajectory_msgs::msg::JointTrajectoryPoint point;
  std::vector<std::string> joint_names;
};

class PredefinedPositions : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJointTrajectory = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;

  PredefinedPositions()
      : Node("predefined_positions"),
        action_client_(rclcpp_action::create_client<FollowJointTrajectory>(
            this, "joint_trajectory_controller/follow_joint_trajectory"))
  {
    RCLCPP_INFO(this->get_logger(), "Waiting for action server to start...");
    action_client_->wait_for_action_server();
    RCLCPP_INFO(this->get_logger(), "Action server ready.");

    service_pp_ = this->create_service<cirtesu_msg::srv::PredefinedPosition>("goto",
                                                               std::bind(&PredefinedPositions::pp_callback, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(), "Ready to accept 'goto' requests!");
  }

private:
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr action_client_;
  rclcpp::Service<cirtesu_msg::srv::PredefinedPosition>::SharedPtr service_pp_;
  std::map<std::string, PredefinedPose> predefined_poses_;

  bool load_pose_from_params(const std::string &pose_name, PredefinedPose &pose)
  {
    if (!this->get_parameter("predefined_positions." + pose_name + ".joint_names", pose.joint_names) ||
        !this->get_parameter("predefined_positions." + pose_name + ".positions", pose.point.positions))
    {
      RCLCPP_WARN(this->get_logger(), "Predefined pose '%s' not found in parameter server.", pose_name.c_str());
      return false;
    }

    pose.point.time_from_start = rclcpp::Duration::from_seconds(10.0);
    return true;
  }

  void send_goal(const PredefinedPose &pose, std::shared_ptr<cirtesu_msg::srv::PredefinedPosition::Response> response)
  {
    auto goal_msg = FollowJointTrajectory::Goal();
    goal_msg.trajectory.joint_names = pose.joint_names;
    goal_msg.trajectory.points.push_back(pose.point);

    auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
    send_goal_options.result_callback =
        [this, response](const GoalHandleFollowJointTrajectory::WrappedResult &result) {
          switch (result.code)
          {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(this->get_logger(), "Action succeeded.");
            response->success = true;
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(this->get_logger(), "Action aborted.");
            response->success = false;
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(this->get_logger(), "Action canceled.");
            response->success = false;
            break;
          default:
            RCLCPP_ERROR(this->get_logger(), "Unknown result code.");
            response->success = false;
            break;
          }
        };

    action_client_->async_send_goal(goal_msg, send_goal_options);
  }

  void pp_callback(const std::shared_ptr<cirtesu_msg::srv::PredefinedPosition::Request> request,
                   std::shared_ptr<cirtesu_msg::srv::PredefinedPosition::Response> response)
  {
    std::string pose_name = request->position;

    auto it = predefined_poses_.find(pose_name);
    if (it == predefined_poses_.end())
    {
      PredefinedPose new_pose;
      if (!load_pose_from_params(pose_name, new_pose))
      {
        response->success = false;
        return;
      }
      predefined_poses_[pose_name] = new_pose;
    }

    send_goal(predefined_poses_[pose_name], response);
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PredefinedPositions>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
