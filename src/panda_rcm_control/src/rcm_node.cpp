#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <Eigen/Dense>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>

using namespace Eigen;

class RcmNode : public rclcpp::Node
{
public:
    RcmNode() : Node("rcm_node")
    {
        // trocar 参数
        this->declare_parameter<double>("trocar_x", 0.3);
        this->declare_parameter<double>("trocar_y", 0.0);
        this->declare_parameter<double>("trocar_z", 0.5);
        double tx, ty, tz;
        this->get_parameter("trocar_x", tx);
        this->get_parameter("trocar_y", ty);
        this->get_parameter("trocar_z", tz);
        trocar_ << tx, ty, tz;

        auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
        marker_array_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/rcm_visualization", qos);

        urdf_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/robot_description", 10,
            std::bind(&RcmNode::urdfCallback, this, std::placeholders::_1));

        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&RcmNode::jointStateCallback, this, std::placeholders::_1));

        twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/servo_node/delta_twist_cmds", 10,
            std::bind(&RcmNode::twistCallback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(std::chrono::milliseconds(30),
            std::bind(&RcmNode::timerCallback, this));

        RCLCPP_INFO(get_logger(), "RCM node started, waiting for URDF and joint states");
    }

private:
    KDL::Chain chain_;
    std::shared_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
    std::shared_ptr<KDL::ChainJntToJacSolver> jac_solver_;
    size_t n_joint_{0};

    VectorXd q_;
    Vector3d trocar_;
    Vector3d tip_;
    VectorXd v_des_tip_;

    bool has_joint_state_{false};
    bool kdl_ready_{false};

    // RCM 调参
    const double damping_ = 1e-3;
    const double rcm_gain_ = 1.0;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr urdf_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void urdfCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(msg->data, tree))
        {
            RCLCPP_ERROR(get_logger(), "URDF parse fail");
            return;
        }
        if (!tree.getChain("panda_link0", "panda_link8", chain_))
        {
            RCLCPP_ERROR(get_logger(), "Cannot get chain panda_link0 -> panda_link8");
            return;
        }
        fk_solver_ = std::make_shared<KDL::ChainFkSolverPos_recursive>(chain_);
        jac_solver_ = std::make_shared<KDL::ChainJntToJacSolver>(chain_);
        n_joint_ = chain_.getNrOfJoints();
        q_.resize(n_joint_);
        v_des_tip_.resize(6);
        v_des_tip_.setZero();
        kdl_ready_ = true;
        RCLCPP_INFO(get_logger(), "KDL kinematics ready, n_joint = %zu", n_joint_);
    }

    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        if (!kdl_ready_) return;
        if (msg->position.size() >= n_joint_)
        {
            for (size_t i = 0; i < n_joint_; ++i)
                q_(i) = msg->position[i];
            has_joint_state_ = true;
        }
    }

    bool forwardKinematics(const VectorXd &q, Vector3d &tip)
    {
        if (!fk_solver_) return false;
        KDL::JntArray kdl_q(n_joint_);
        for (size_t i = 0; i < n_joint_; ++i)
            kdl_q(i) = q(i);
        KDL::Frame frame;
        int ret = fk_solver_->JntToCart(kdl_q, frame);
        if (ret < 0) return false;
        tip << frame.p.x(), frame.p.y(), frame.p.z();
        return true;
    }

    bool getJacobian(const VectorXd &q, MatrixXd &J)
    {
        if (!jac_solver_) return false;
        KDL::JntArray kdl_q(n_joint_);
        for (size_t i = 0; i < n_joint_; ++i)
            kdl_q(i) = q(i);
        KDL::Jacobian kdl_J(n_joint_);
        int ret = jac_solver_->JntToJac(kdl_q, kdl_J);
        if (ret < 0) return false;
        J.resize(6, n_joint_);
        for (int r = 0; r < 6; ++r)
            for (size_t c = 0; c < n_joint_; ++c)
                J(r, c) = kdl_J(r, c);
        return true;
    }

    void publishMarkers(const Vector3d &tip)
    {
        visualization_msgs::msg::MarkerArray ma;
        auto now = this->get_clock()->now();

        // 红色：trocar pivot
        visualization_msgs::msg::Marker sphere;
        sphere.header.frame_id = "panda_link0";
        sphere.header.stamp = now;
        sphere.ns = "rcm";
        sphere.id = 0;
        sphere.type = visualization_msgs::msg::Marker::SPHERE;
        sphere.action = visualization_msgs::msg::Marker::ADD;
        sphere.pose.position.x = trocar_.x();
        sphere.pose.position.y = trocar_.y();
        sphere.pose.position.z = trocar_.z();
        sphere.pose.orientation.w = 1.0;
        sphere.scale.x = 0.025;
        sphere.scale.y = 0.025;
        sphere.scale.z = 0.025;
        sphere.color.r = 1.0;
        sphere.color.g = 0.0;
        sphere.color.b = 0.0;
        sphere.color.a = 1.0;
        sphere.lifetime = rclcpp::Duration::from_seconds(0.0);
        ma.markers.push_back(sphere);

        // 青色：器械杆
        visualization_msgs::msg::Marker line;
        line.header.frame_id = "panda_link0";
        line.header.stamp = now;
        line.ns = "rcm";
        line.id = 1;
        line.type = visualization_msgs::msg::Marker::LINE_LIST;
        line.action = visualization_msgs::msg::Marker::ADD;
        line.scale.x = 0.005;
        line.color.r = 0.0;
        line.color.g = 1.0;
        line.color.b = 1.0;
        line.color.a = 1.0;
        line.lifetime = rclcpp::Duration::from_seconds(0.0);

        geometry_msgs::msg::Point p_tip, p_trocar;
        p_tip.x = tip.x();
        p_tip.y = tip.y();
        p_tip.z = tip.z();
        p_trocar.x = trocar_.x();
        p_trocar.y = trocar_.y();
        p_trocar.z = trocar_.z();
        line.points.push_back(p_tip);
        line.points.push_back(p_trocar);
        ma.markers.push_back(line);

        // 黄色：tip
        visualization_msgs::msg::Marker tip_mk;
        tip_mk.header.frame_id = "panda_link0";
        tip_mk.header.stamp = now;
        tip_mk.ns = "rcm";
        tip_mk.id = 2;
        tip_mk.type = visualization_msgs::msg::Marker::SPHERE;
        tip_mk.action = visualization_msgs::msg::Marker::ADD;
        tip_mk.pose.position.x = tip.x();
        tip_mk.pose.position.y = tip.y();
        tip_mk.pose.position.z = tip.z();
        tip_mk.pose.orientation.w = 1.0;
        tip_mk.scale.x = 0.015;
        tip_mk.scale.y = 0.015;
        tip_mk.scale.z = 0.015;
        tip_mk.color.r = 1.0;
        tip_mk.color.g = 1.0;
        tip_mk.color.b = 0.0;
        tip_mk.color.a = 1.0;
        tip_mk.lifetime = rclcpp::Duration::from_seconds(0.0);
        ma.markers.push_back(tip_mk);

        marker_array_pub_->publish(ma);
    }

    void twistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        v_des_tip_(0) = msg->twist.linear.x;
        v_des_tip_(1) = msg->twist.linear.y;
        v_des_tip_(2) = msg->twist.linear.z;
        v_des_tip_(3) = msg->twist.angular.x;
        v_des_tip_(4) = msg->twist.angular.y;
        v_des_tip_(5) = msg->twist.angular.z;
    }

    void timerCallback()
    {
        if (!kdl_ready_ || !has_joint_state_)
            return;

        Vector3d tip;
        if (!forwardKinematics(q_, tip))
            return;
        tip_ = tip;

        publishMarkers(tip_);

        MatrixXd J;
        if (!getJacobian(q_, J))
            return;

        // RCM constraint: trocar velocity perpendicular to shaft = 0
        Vector3d shaft = tip_ - trocar_;
        double len = shaft.norm();
        if (len < 1e-6)
            return;
        Vector3d u = shaft.normalized();

        Matrix3d P = Matrix3d::Identity() - u * u.transpose();
        MatrixXd Jlin = J.topRows(3);
        MatrixXd J_rcm = P * Jlin; // 3 × n

        // Damped pseudoinverse for primary tip task
        MatrixXd Jt = J.transpose();
        MatrixXd Jpinv = Jt * (J * Jt + damping_ * MatrixXd::Identity(6, 6)).inverse();
        VectorXd dq_task = Jpinv * v_des_tip_;

        // Null-space projector: N = I - Jpinv * J
        MatrixXd N = MatrixXd::Identity(n_joint_, n_joint_) - Jpinv * J;

        // RCM corrective velocity: pull trocar orthogonal velocity to zero
        VectorXd v_rcm_target = -rcm_gain_ * J_rcm * q_;
        MatrixXd Jrcm_t = J_rcm.transpose();
        MatrixXd Jrcm_pinv = Jrcm_t * (J_rcm * Jrcm_t + damping_ * MatrixXd::Identity(3, 3)).inverse();
        VectorXd dq_rcm = N * Jrcm_pinv * v_rcm_target;

        VectorXd dq = dq_task + dq_rcm;

        // dq is your joint velocity command here
        // TODO: clamp, publish to servo / joint velocity topic
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RcmNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
