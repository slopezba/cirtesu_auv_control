#include <cmath>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

class InverseKinematicsNode : public rclcpp::Node {
public:
    InverseKinematicsNode() 
        : Node("ik_alpha_moveit_planning") {  // Cambia el nombre aquí si lo deseas
        
        // Crea un nodo compartido para MoveGroupInterface
        auto moveit_node = std::make_shared<rclcpp::Node>("move_group");
        move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node, "alpha");

        subscription = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/alpha_ee/desired_position", 10,
            std::bind(&InverseKinematicsNode::pose_callback, this, std::placeholders::_1)
        );

        RCLCPP_INFO(this->get_logger(), "Inverse Kinematics Node Initialized");
    }

private:
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription;

    bool check_workspace(double X, double Y, double Z) {
        double a0 = 20, d0 = 46.2, a1 = 150.71, a2 = 20, d3 = -180;
        double R = std::sqrt(X * X + Y * Y);
        double outer_limit = std::pow(R - a0, 2) + std::pow(Z - d0, 2) <= std::pow(a1 + std::sqrt(d3 * d3 + a2 * a2), 2);
        double inner_limit_1 = std::pow(R - a0, 2) + std::pow(Z - d0, 2) >= std::pow(39.94 + a2, 2) + std::pow(145.3 + d3, 2);
        double inner_limit_2 = std::pow(R - a0, 2) + std::pow(Z - d0 + 145.3, 2) >= std::pow(-d3, 2);
        return outer_limit && inner_limit_1 && inner_limit_2;
    }

    std::vector<double> inverse_kinematics(double X, double Y, double Z, const std::string arm_solution) {
        if (!check_workspace(X, Y, Z)) {
            RCLCPP_ERROR(this->get_logger(), "Pose out of the workspace");
            return {};
        }
        double a0 = 20, d0 = 46.2, a1 = 150.71, a2 = 20, d3 = -180;
        double R = std::sqrt(X * X + Y * Y);
        double l2 = std::sqrt(a2 * a2 + d3 * d3);
        double l3, theta0, theta1, theta2;
        if (arm_solution == "underarm") {
            l3 = std::sqrt((R - a0) * (R - a0) + (Z - d0) * (Z - d0));
            theta2 = std::acos((a1 * a1 + l2 * l2 - l3 * l3) / (2 * a1 * l2)) - std::asin(2 * a2 / a1) - std::asin(a2 / l2);
            theta1 = (M_PI / 2) + std::atan2(Z - d0, R - a0) - std::acos((a1 * a1 + l3 * l3 - l2 * l2) / (2 * a1 * l3)) - std::asin(2 * a2 / a1);
            theta0 = std::atan2(Y, X) + M_PI;
        } else if (arm_solution == "overarm") {
            l3 = std::sqrt((R + a0) * (R + a0) + (Z - d0) * (Z - d0));
            theta2 = std::acos((a1 * a1 + l2 * l2 - l3 * l3) / (2 * a1 * l2)) - std::asin(2 * a2 / a1) - std::asin(a2 / l2);
            theta1 = (3 * M_PI / 2) - std::atan2(Z - d0, R + a0) - std::acos((a1 * a1 + l3 * l3 - l2 * l2) / (2 * a1 * l3)) - std::asin(2 * a2 / a1);
            theta0 = std::atan2(Y, X);
        }
        return {theta0, theta1, theta2};
    }

    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        double X = msg->pose.position.x;
        double Y = msg->pose.position.y;
        double Z = msg->pose.position.z;
        RCLCPP_INFO(this->get_logger(), "Requested pose: [%f, %f, %f]", X, Y, Z);
        std::vector<double> joint_angles(5);
        std::vector<double> ikjoint_angles = inverse_kinematics(X, Y, Z, "underarm");

        if (!ikjoint_angles.empty()) {
            joint_angles[0] = ikjoint_angles [0];
            joint_angles[1] = ikjoint_angles [1];
            joint_angles[2] = ikjoint_angles [2];
            // get the current joint angles
            // std::vector<double> current_joint_values = move_group->getCurrentJointValues();
            // joint_angles[3] = current_joint_values[3];
            // joint_angles[4] = current_joint_values[4];
            joint_angles[3] = 0.1;
            joint_angles[4] = 0.05;
            RCLCPP_INFO(this->get_logger(), "Ik result --> Joints: [%f, %f, %f, %f, %f]", 
                joint_angles[0], joint_angles[1], joint_angles[2],joint_angles[3], joint_angles[4]);
            move_group->setJointValueTarget(joint_angles);
            move_group->setMaxVelocityScalingFactor(0.8);
            moveit::planning_interface::MoveGroupInterface::Plan plan;
            if (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                RCLCPP_INFO(this->get_logger(), "Trayectory planed");
                move_group->execute(plan);
                RCLCPP_INFO(this->get_logger(), "Trayectory executed");
            } else {
                RCLCPP_ERROR(this->get_logger(), "Motion planning failed");
            }
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<InverseKinematicsNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
