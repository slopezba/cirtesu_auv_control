#include <cmath>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <thread>

class InverseKinematicsNode : public rclcpp::Node {
public:
    InverseKinematicsNode() 
        : Node("ik_alpha_moveit_planning") { 
        
        // Definir un parámetro dinámico con un valor por defecto
        this->declare_parameter("max_velocity_scaling_factor", 0.2);
        this->declare_parameter("arm_solution", "underarm");

        velocity_scaling_ = this->get_parameter("max_velocity_scaling_factor").as_double();
        arm_solution_ = this->get_parameter("arm_solution").as_string();
        
        // Crea un nodo separado para MoveIt!
        moveit_node_ = std::make_shared<rclcpp::Node>("move_group_interface");
        move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(moveit_node_, "peacetolero_alpha");

        // Crea un executor separado para manejar MoveIt!
        executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(moveit_node_);
        executor_thread_ = std::thread([this]() { executor_->spin(); });

        // Suscribirse al tópico de la pose deseada
        subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/alpha_ee/desired_position", 10,
            std::bind(&InverseKinematicsNode::pose_callback, this, std::placeholders::_1)
        );

        RCLCPP_INFO(this->get_logger(), "Inverse Kinematics Node Initialized");
    }

    ~InverseKinematicsNode() {
        executor_->cancel();
        executor_thread_.join();
    }

private:
    std::shared_ptr<rclcpp::Node> moveit_node_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread executor_thread_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
    double velocity_scaling_;
    std::string arm_solution_;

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
        RCLCPP_INFO(this->get_logger(), "\033[1;32mComputing the %s solution\033[0m", arm_solution_.c_str());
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
        bool solution = false;
        RCLCPP_INFO(this->get_logger(), "\033[1;34mRequested pose: [%f, %f, %f]\033[0m", X, Y, Z);
        std::vector<double> joint_angles(5);
        arm_solution_ = this->get_parameter("arm_solution").as_string();
        int attempts = 0;

        while (!solution && attempts < 2){
            attempts++;
            // calcular cinematica inversa
            std::vector<double> ikjoint_angles = inverse_kinematics(X, Y, Z, arm_solution_);
            // Obtener el modelo del grupo de articulaciones
            const moveit::core::JointModelGroup* joint_model_group = move_group_->getCurrentState()->getJointModelGroup(move_group_->getName());

            // Obtener nombres de articulaciones activas
            const std::vector<std::string>& joint_names = joint_model_group->getActiveJointModelNames();

            // Pose dentro del workspace
            if (!ikjoint_angles.empty()) {
                joint_angles[0] = ikjoint_angles [0];
                joint_angles[1] = ikjoint_angles [1];
                joint_angles[2] = ikjoint_angles [2];
                //  get the current joint angles
                std::vector<double> current_joint_values = move_group_->getCurrentJointValues();
                joint_angles[3] = current_joint_values[3];
                joint_angles[4] = current_joint_values[4];
                RCLCPP_INFO(this->get_logger(), "\033[1;32mIk result --> Joints: [%f, %f, %f, %f, %f]\033[0m", 
                    joint_angles[0], joint_angles[1], joint_angles[2],joint_angles[3], joint_angles[4]);
                bool retry = false;
                for (size_t i = 0; i < ikjoint_angles.size(); ++i) {
                    const moveit::core::JointModel* joint_model = move_group_->getRobotModel()->getJointModel(joint_names[i]);
                    const moveit::core::VariableBounds& bounds = joint_model->getVariableBounds(joint_names[i]);

                    // Verificar si el ángulo está fuera de los límites
                    if (ikjoint_angles[i] < bounds.min_position_ || ikjoint_angles[i] > bounds.max_position_) {
                        RCLCPP_ERROR(this->get_logger(), "\033[1;31mJoint %s out of limits! Value: %f, Min: %f, Max: %f\033[0m",
                                    joint_names[i].c_str(),
                                    ikjoint_angles[i], bounds.min_position_, bounds.max_position_);
                        if(arm_solution_ == "underarm"){arm_solution_ = "overarm";}
                        else if (arm_solution_ == "overarm"){arm_solution_ = "underarm";}
                        retry = true;
                        break; 
                    }
                }
                if (retry) {
                    continue; // Cancela la planificación si hay valores fuera de los límites
                }

                velocity_scaling_ = this->get_parameter("max_velocity_scaling_factor").as_double();
                move_group_->setJointValueTarget(joint_angles);
                move_group_->setMaxVelocityScalingFactor(velocity_scaling_);
                RCLCPP_INFO(this->get_logger(), "\033[1;33mmax_velocity_scaling_factor is: %f\033[0m",velocity_scaling_);
                moveit::planning_interface::MoveGroupInterface::Plan plan;
                if (move_group_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                    RCLCPP_INFO(this->get_logger(), "Trayectory planed");
                    solution= true;
                    move_group_->execute(plan);
                    RCLCPP_INFO(this->get_logger(), "Trayectory executed");
                } else {
                    RCLCPP_ERROR(this->get_logger(), "\033[1;31mMotion planning failed\033[0m");
                    if(arm_solution_ == "underarm"){arm_solution_ = "overarm";}
                    else if (arm_solution_ == "overarm"){arm_solution_ = "underarm";}
                    continue; // Cancela la planificación si hay valores fuera de los límites
                }
            }
            break; //out of the workspace
        }
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<InverseKinematicsNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
