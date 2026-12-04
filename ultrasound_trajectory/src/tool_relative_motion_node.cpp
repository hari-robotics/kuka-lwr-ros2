/*
 * tool_relative_motion_node.cpp
 *
 * Moves the KUKA LWR 4+ end-effector by translation/rotation deltas
 * expressed in the end-effector's OWN coordinate frame, following
 * KUKA_LWR4_Tool_Relative_Motion_Development_Guide.md. Builds a KDL
 * chain from robot_description, gates every waypoint sent to the
 * legacy lwr_controllers/OneTaskInverseKinematics controller through a
 * damped weighted least-squares joint-space safety check (guide
 * Section 5), and runs the guide's IDLE/PLANNING/EXECUTING/SETTLING/
 * HOLD/FAULT state machine (guide Section 3.2).
 *
 * Topic in  : ~move          (geometry_msgs/Twist)   tool-frame delta
 *             linear.xyz = dx,dy,dz [m], angular.xyz = droll,dpitch,dyaw [rad]
 * Topic in  : ~cancel        (std_msgs/Empty)
 * Topic in  : ~fault_reset   (std_msgs/Empty)
 * Topic in  : joint_state_topic (sensor_msgs/JointState), default /joint_states
 * Topic in  : cross_check_pose_topic (lwr_controllers/PoseRPYStamped), diagnostic only
 * Topic out : legacy_command_topic (lwr_controllers/PoseRPYStamped), id=0 always
 *             default /lwr/one_task_inverse_kinematics/command
 * Topic out : ~status        (std_msgs/String)
 *
 * monitor_only defaults to true: commands are computed and logged but
 * never published to the legacy topic until explicitly set false
 * (guide Section 9's staged commissioning).
 *
 * Guide's publisher-ownership rule: this node and
 * ee_incremental_motion.cpp / ultrasound_traj_node.cpp must never run
 * simultaneously -- both publish to the same legacy command topic.
 */

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <lwr_controllers/msg/pose_rpy_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include <kdl/chain.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

#include "ultrasound_trajectory/diagnostics.h"
#include "ultrasound_trajectory/ik_safety_gate.h"
#include "ultrasound_trajectory/joint_state_mapper.h"
#include "ultrasound_trajectory/legacy_pose_publisher.h"
#include "ultrasound_trajectory/motion_state_machine.h"
#include "ultrasound_trajectory/trm_types.h"

namespace {

// Sanity-check reference only (guide's own commissioning values are
// site-specific; this is just to WARN if the parsed URDF disagrees
// with the values confirmed for this workspace, not a source of
// truth -- joint_limits actually used come from urdf::Model below).
struct RefLimit {
    const char* name;
    double lower;
    double upper;
};
const RefLimit kReferenceLimits[] = {
    {"lwr_a1_joint", -2.96706, 2.96706}, {"lwr_a2_joint", -2.09440, 2.09440},
    {"lwr_e1_joint", -2.96706, 2.96706}, {"lwr_a3_joint", -2.09440, 2.09440},
    {"lwr_a4_joint", -2.96706, 2.96706}, {"lwr_a5_joint", -2.09440, 2.09440},
    {"lwr_a6_joint", -2.96706, 2.96706},
};

}  // namespace

class TrmNode {
public:
    TrmNode() : nh_(std::make_shared<rclcpp::Node>("tool_relative_motion_node")) {
        if (!loadParams()) return;
        if (!buildKinematics()) return;

        joint_mapper_.configure(ik_gate_.jointNames());
        // ROS 2: JointStateMapper stamps samples with the node (ROS) clock, as nh_->now()
        joint_mapper_.setClock(nh_->get_clock());

        pub_legacy_ = nh_->create_publisher<lwr_controllers::msg::PoseRPYStamped>(legacy_command_topic_, 1);
        pub_status_ = nh_->create_publisher<std_msgs::msg::String>("~/status", 1);

        pose_pub_.reset(new trm::LegacyPosePublisher(pub_legacy_, nh_->get_clock(), monitor_only_));
        diagnostics_.reset(new trm::Diagnostics(pub_status_));
        state_machine_.reset(new trm::MotionStateMachine(joint_mapper_, ik_gate_, *pose_pub_,
                                                           *diagnostics_, limits_));

        sub_joint_states_ =
            nh_->create_subscription<sensor_msgs::msg::JointState>(joint_state_topic_, 10, std::bind(&trm::JointStateMapper::update, &joint_mapper_, std::placeholders::_1));
        sub_move_ = nh_->create_subscription<geometry_msgs::msg::Twist>("~/move", 1, std::bind(&TrmNode::onMove, this, std::placeholders::_1));
        sub_cancel_ = nh_->create_subscription<std_msgs::msg::Empty>("~/cancel", 1, std::bind(&TrmNode::onCancel, this, std::placeholders::_1));
        sub_reset_ = nh_->create_subscription<std_msgs::msg::Empty>("~/fault_reset", 1, std::bind(&TrmNode::onFaultReset, this, std::placeholders::_1));
        if (enable_pose_crosscheck_) {
            sub_cross_check_ =
                nh_->create_subscription<lwr_controllers::msg::PoseRPYStamped>(cross_check_pose_topic_, 10, std::bind(&TrmNode::onCrossCheckPose, this, std::placeholders::_1));
        }

        // ROS 1 ros::Timer runs on ROS time: timers on the node clock
        timer_ = rclcpp::create_timer(nh_, nh_->get_clock(), rclcpp::Duration::from_seconds(1.0 / limits_.publish_rate), std::bind(&TrmNode::onTick, this));
        diag_timer_ = rclcpp::create_timer(nh_, nh_->get_clock(), rclcpp::Duration::from_seconds(1.0 / limits_.diagnostics_rate),
                                       std::bind(&TrmNode::onDiagTimer, this));

        RCLCPP_INFO_STREAM(nh_->get_logger(), "[tool_relative_motion_node] Ready. root_link=" << root_link_
                         << " tip_link=" << tip_link_ << " monitor_only=" << (monitor_only_ ? "true" : "false")
                         << " joints=" << ik_gate_.numJoints());
        ok_ = true;
    }

    bool ok() const { return ok_; }
    rclcpp::Node::SharedPtr node() const { return nh_; }  // ROS 2: node to spin in main()

private:
    bool loadParams() {
        root_link_ = nh_->declare_parameter<std::string>("root_link", "lwr_base_link");
        tip_link_ = nh_->declare_parameter<std::string>("tip_link", "lwr_7_link");
        joint_state_topic_ = nh_->declare_parameter<std::string>("joint_state_topic", "/joint_states");
        legacy_command_topic_ = nh_->declare_parameter<std::string>("legacy_command_topic", "/lwr/one_task_inverse_kinematics/command");
        cross_check_pose_topic_ = nh_->declare_parameter<std::string>("cross_check_pose_topic", "/cartesian_position/pose/end_effector");
        enable_pose_crosscheck_ = nh_->declare_parameter<bool>("enable_pose_crosscheck", true);
        monitor_only_ = nh_->declare_parameter<bool>("monitor_only", true);

        limits_.publish_rate = nh_->declare_parameter("publish_rate", limits_.publish_rate);
        limits_.diagnostics_rate = nh_->declare_parameter("diagnostics_rate", limits_.diagnostics_rate);
        limits_.t_min = nh_->declare_parameter("t_min", limits_.t_min);
        limits_.max_duration_stretch_factor = nh_->declare_parameter("max_duration_stretch_factor", limits_.max_duration_stretch_factor);

        limits_.request_translation_max = nh_->declare_parameter("request_translation_max", limits_.request_translation_max);
        limits_.request_rotation_max = nh_->declare_parameter("request_rotation_max", limits_.request_rotation_max);
        limits_.v_trans_max = nh_->declare_parameter("v_trans_max", limits_.v_trans_max);
        limits_.a_trans_max = nh_->declare_parameter("a_trans_max", limits_.a_trans_max);
        limits_.v_rot_max = nh_->declare_parameter("v_rot_max", limits_.v_rot_max);
        limits_.a_rot_max = nh_->declare_parameter("a_rot_max", limits_.a_rot_max);

        limits_.dq_waypoint_max = nh_->declare_parameter("dq_waypoint_max", limits_.dq_waypoint_max);
        limits_.qdot_pred_max = nh_->declare_parameter("qdot_pred_max", limits_.qdot_pred_max);
        limits_.qddot_pred_max = nh_->declare_parameter("qddot_pred_max", limits_.qddot_pred_max);
        limits_.joint_limit_margin = nh_->declare_parameter("joint_limit_margin", limits_.joint_limit_margin);

        limits_.feedback_timeout = nh_->declare_parameter("feedback_timeout", limits_.feedback_timeout);

        limits_.following_position_gate = nh_->declare_parameter("following_position_gate", limits_.following_position_gate);
        limits_.following_orientation_gate = nh_->declare_parameter("following_orientation_gate", limits_.following_orientation_gate);
        limits_.following_error_abort_position = nh_->declare_parameter("following_error_abort_position", limits_.following_error_abort_position);
        limits_.following_error_abort_orientation = nh_->declare_parameter("following_error_abort_orientation", limits_.following_error_abort_orientation);
        limits_.following_error_abort_duration = nh_->declare_parameter("following_error_abort_duration", limits_.following_error_abort_duration);

        limits_.settle_position_threshold = nh_->declare_parameter("settle_position_threshold", limits_.settle_position_threshold);
        limits_.settle_orientation_threshold = nh_->declare_parameter("settle_orientation_threshold", limits_.settle_orientation_threshold);
        limits_.settle_joint_speed_threshold = nh_->declare_parameter("settle_joint_speed_threshold", limits_.settle_joint_speed_threshold);
        limits_.settle_hold_duration = nh_->declare_parameter("settle_hold_duration", limits_.settle_hold_duration);
        limits_.settle_timeout = nh_->declare_parameter("settle_timeout", limits_.settle_timeout);

        limits_.ds_min = nh_->declare_parameter("ds_min", limits_.ds_min);
        limits_.sigma_threshold = nh_->declare_parameter("sigma_threshold", limits_.sigma_threshold);
        limits_.sigma_min_hard_stop = nh_->declare_parameter("sigma_min_hard_stop", limits_.sigma_min_hard_stop);
        limits_.ik_lambda_max = nh_->declare_parameter("ik_lambda_max", limits_.ik_lambda_max);
        limits_.joint_limit_weight_gain = nh_->declare_parameter("joint_limit_weight_gain", limits_.joint_limit_weight_gain);
        limits_.elbow_weight_gain = nh_->declare_parameter("elbow_weight_gain", limits_.elbow_weight_gain);
        limits_.null_space_gain = nh_->declare_parameter("null_space_gain", limits_.null_space_gain);
        limits_.continuity_jump_multiple = nh_->declare_parameter("continuity_jump_multiple", limits_.continuity_jump_multiple);

        return true;
    }

    bool buildKinematics() {
        // TODO(ros2-migration): ROS 1 read the global /robot_description; ROS 2 reads the
        // node parameter robot_description
        robot_description_ = nh_->declare_parameter<std::string>("robot_description", "");
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(robot_description_, tree)) {
            RCLCPP_FATAL(nh_->get_logger(), "[tool_relative_motion_node] Failed to parse robot_description into a KDL::Tree.");
            return false;
        }

        KDL::Chain chain;
        if (!tree.getChain(root_link_, tip_link_, chain)) {
            RCLCPP_FATAL_STREAM(nh_->get_logger(), "[tool_relative_motion_node] Could not extract KDL chain from "
                              << root_link_ << " to " << tip_link_);
            return false;
        }

        std::vector<std::string> joint_names;
        for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
            const KDL::Joint& joint = chain.getSegment(i).getJoint();
            if (joint.getType() != KDL::Joint::None) {
                joint_names.push_back(joint.getName());
            }
        }
        if (joint_names.empty()) {
            RCLCPP_FATAL(nh_->get_logger(), "[tool_relative_motion_node] KDL chain has no active joints.");
            return false;
        }

        urdf::Model model;
        if (!model.initString(robot_description_)) {
            RCLCPP_FATAL(nh_->get_logger(), "[tool_relative_motion_node] Failed to parse robot_description into a urdf::Model.");
            return false;
        }

        std::vector<trm::IkSafetyGate::JointLimit> joint_limits;
        joint_limits.reserve(joint_names.size());
        for (const auto& name : joint_names) {
            urdf::JointConstSharedPtr joint = model.getJoint(name);
            if (!joint || !joint->limits) {
                RCLCPP_FATAL_STREAM(nh_->get_logger(), 
                    "[tool_relative_motion_node] URDF joint '" << name << "' has no position/velocity limits.");
                return false;
            }
            trm::IkSafetyGate::JointLimit lim;
            lim.lower = joint->limits->lower;
            lim.upper = joint->limits->upper;
            lim.velocity = joint->limits->velocity;
            joint_limits.push_back(lim);

            for (const auto& ref : kReferenceLimits) {
                if (name == ref.name) {
                    if (std::fabs(lim.lower - ref.lower) > 1e-3 || std::fabs(lim.upper - ref.upper) > 1e-3) {
                        RCLCPP_WARN_STREAM(nh_->get_logger(), "[tool_relative_motion_node] URDF limits for "
                                        << name << " (" << lim.lower << ".." << lim.upper
                                        << ") differ from the reference values recorded for this "
                                           "workspace ("
                                        << ref.lower << ".." << ref.upper << ") -- confirm URDF/site match.");
                    }
                    break;
                }
            }
        }

        std::string error;
        if (!ik_gate_.configure(chain, joint_names, joint_limits, limits_, error)) {
            RCLCPP_FATAL_STREAM(nh_->get_logger(), "[tool_relative_motion_node] IkSafetyGate::configure failed: " << error);
            return false;
        }

        return true;
    }

    void onMove(const geometry_msgs::msg::Twist::ConstSharedPtr  msg) {
        trm::MoveRequest req;
        req.dx = msg->linear.x;
        req.dy = msg->linear.y;
        req.dz = msg->linear.z;
        req.droll = msg->angular.x;
        req.dpitch = msg->angular.y;
        req.dyaw = msg->angular.z;
        req.requested_duration = 0.0;  // planner chooses (guide 4.3)

        if (!state_machine_->submit(req)) {
            RCLCPP_WARN_STREAM(nh_->get_logger(), "[tool_relative_motion_node] ~move rejected: not IDLE (state="
                             << trm::toString(state_machine_->state()) << ")");
        }
    }

    void onCancel(const std_msgs::msg::Empty::ConstSharedPtr ) { state_machine_->cancel(); }
    void onFaultReset(const std_msgs::msg::Empty::ConstSharedPtr ) { state_machine_->reset(); }

    void onCrossCheckPose(const lwr_controllers::msg::PoseRPYStamped::ConstSharedPtr  msg) {
        last_cross_check_ = *msg;
        have_cross_check_ = true;
    }

    void onTick() {
        state_machine_->tick(nh_->now());
        crossCheckIfDue();
    }

    void onDiagTimer() { diagnostics_->publish(); }

    // Diagnostic-only comparison of our own FK against the separately
    // published /cartesian_position/pose/end_effector -- catches a
    // root/tip/URDF mismatch early. Never gates the safety path (guide
    // 3.1: the start pose comes from fk(q_measured), not this topic).
    void crossCheckIfDue() {
        if (!enable_pose_crosscheck_ || !have_cross_check_) return;

        KDL::JntArray q;
        rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
        if (!joint_mapper_.snapshot(q, stamp)) return;

        const KDL::Frame T_ours = ik_gate_.fk(q);
        const KDL::Vector p_theirs(last_cross_check_.pose.position.x, last_cross_check_.pose.position.y,
                                    last_cross_check_.pose.position.z);
        const double pos_diff = (T_ours.p - p_theirs).Norm();

        constexpr double kCrossCheckPosTolerance = 0.01;  // 1 cm, diagnostic only
        if (pos_diff > kCrossCheckPosTolerance) {
            RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 5000,
                               "[tool_relative_motion_node] FK cross-check mismatch vs %s: %.4f m "
                               "(check root_link/tip_link/URDF match the legacy controller's tip_name)",
                               cross_check_pose_topic_.c_str(), pos_diff);
        }
    }

    rclcpp::Node::SharedPtr nh_;
    std::string robot_description_;

    std::string root_link_, tip_link_;
    std::string joint_state_topic_, legacy_command_topic_, cross_check_pose_topic_;
    bool enable_pose_crosscheck_ = true;
    bool monitor_only_ = true;

    trm::TrmLimits limits_;
    trm::IkSafetyGate ik_gate_;
    trm::JointStateMapper joint_mapper_;

    std::unique_ptr<trm::LegacyPosePublisher> pose_pub_;
    std::unique_ptr<trm::Diagnostics> diagnostics_;
    std::unique_ptr<trm::MotionStateMachine> state_machine_;

    rclcpp::Publisher<lwr_controllers::msg::PoseRPYStamped>::SharedPtr pub_legacy_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::SubscriptionBase::SharedPtr sub_joint_states_, sub_move_, sub_cancel_, sub_reset_, sub_cross_check_;
    rclcpp::TimerBase::SharedPtr timer_, diag_timer_;

    lwr_controllers::msg::PoseRPYStamped last_cross_check_;
    bool have_cross_check_ = false;

    bool ok_ = false;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    TrmNode node;
    if (!node.ok()) {
        return 1;
    }
    // Deliberately ros::spin(), not a multi-threaded spinner: guide 8.4
    // "Use one owner thread for the motion state machine" is satisfied
    // for free this way, with zero extra locking in MotionStateMachine.
    rclcpp::spin(node.node());
    rclcpp::shutdown();
    return 0;
}
