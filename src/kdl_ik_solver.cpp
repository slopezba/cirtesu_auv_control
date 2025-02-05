#include <rclcpp/rclcpp.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/frames.hpp>

class KDL_IKSolver : public rclcpp::Node {
public:
    KDL_IKSolver() : Node("kdl_ik_solver") {
        this->declare_parameter("robot_description", "");
        this->get_parameter("robot_description", urdf_param_);

        if (!loadKDLTree()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load KDL tree from URDF.");
            rclcpp::shutdown();
        }
    }

    bool solveIK(const KDL::Frame &desired_pose) {
        // Definir valores mínimos y máximos de las articulaciones
        KDL::JntArray q_min(num_joints_), q_max(num_joints_);
        for (size_t i = 0; i < num_joints_; i++) {
            q_min(i) = -M_PI;  // Límites de articulación (cambiar según robot)
            q_max(i) = M_PI;
        }

        // Inicializar configuración de las articulaciones
        KDL::JntArray q_init(num_joints_);
        for (size_t i = 0; i < num_joints_; i++) {
            q_init(i) = 0.0;  // Estado inicial en 0
        }

        KDL::JntArray q_out(num_joints_);

        // Solvers de cinemática inversa
        KDL::ChainFkSolverPos_recursive fk_solver(chain_);
        KDL::ChainIkSolverPos_NR_JL ik_solver(chain_, q_min, q_max, fk_solver, 100, 1e-6);

        // Resolver la cinemática inversa
        if (ik_solver.CartToJnt(q_init, desired_pose, q_out) >= 0) {
            RCLCPP_INFO(this->get_logger(), "IK Solved!");
            for (size_t i = 0; i < num_joints_; i++) {
                RCLCPP_INFO(this->get_logger(), "q[%zu] = %f", i, q_out(i));
            }
            return true;
        } else {
            RCLCPP_ERROR(this->get_logger(), "IK Failed.");
            return false;
        }
    }

    void printJointPositions() {
        KDL::JntArray q_current(num_joints_);
        for (size_t i = 0; i < num_joints_; i++) {
            q_current(i) = 0.0; // Suponiendo posiciones iniciales en 0, cambiar si es necesario
        }
        RCLCPP_INFO(this->get_logger(), "Current Joint Positions:");
        for (size_t i = 0; i < num_joints_; i++) {
            RCLCPP_INFO(this->get_logger(), "Joint %zu: %f", i, q_current(i));
        }
    }

private:
    std::string urdf_param_;
    KDL::Tree tree_;
    KDL::Chain chain_;
    size_t num_joints_;

    bool loadKDLTree() {
        if (!kdl_parser::treeFromString(urdf_param_, tree_)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF into KDL tree.");
            return false;
        }

        if (!tree_.getChain("base_link", "ee_link", chain_)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to extract KDL chain from URDF.");
            return false;
        }

        num_joints_ = chain_.getNrOfJoints();
        RCLCPP_INFO(this->get_logger(), "Successfully loaded KDL chain with %zu joints.", num_joints_);
        return true;
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<KDL_IKSolver>();

    // Definir una posición cartesiana objetivo
    KDL::Frame target_pose(KDL::Vector(0.3, 0.2, 0.5));

    // Calcular IK
    node->solveIK(target_pose);

    // Imprimir posiciones de las articulaciones
    node->printJointPositions();

    rclcpp::shutdown();
    return 0;
}
