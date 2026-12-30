# include "rclcpp/rclcpp.hpp"
# include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
# include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
# include <Eigen/Geometry>
# include <cmath>
#include "highlevel_interfaces/action/pose_command.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
using PoseCommand = highlevel_interfaces::action::PoseCommand;
using PoseCommandHandle = rclcpp_action::ServerGoalHandle<PoseCommand>;
using Node = rclcpp::Node;
using NodePtr = rclcpp::Node::SharedPtr;      // std::shared_ptr<rclcpp::Node>
using short_subscribe = geometry_msgs::msg::Pose;
using Subscriber = rclcpp::Subscription<short_subscribe>::SharedPtr;
using Publisher = rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr;
using Publisher2 = rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr;

Publisher pub;
Publisher2 pub2;

bool Recieved_feedback_pose = false; bool goal_received = false; 
double dt, Target_x,maximum_linear_velocity, Current_x,Target_y, Current_y, Target_z, 
Current_z, k_att_linear, Target_roll, Target_pitch, Target_yaw, ref_x=0.0, ref_y=0.0, 
ref_z=0.0;
int publish_rate;

std_msgs::msg::Float64MultiArray Vector;
geometry_msgs::msg::Twist twist_vector; geometry_msgs::msg::Pose pose_vector;
rclcpp_action::Server<PoseCommand>::SharedPtr action_server;
std::shared_ptr<PoseCommand::Result> result_msg;
std::shared_ptr<PoseCommand::Feedback> fbk_msg;
double k_att_ang = 5 ;
double sign ,dist;
Eigen::Quaterniond quat_diff ;
Eigen::AngleAxisd angle_axis ;
Eigen::Quaterniond Current_q, Target_q ;  
Eigen::Vector3d ang_vel;
NodePtr node; 

void calculate_angular_velocity_eigen(Eigen::Quaterniond& quat_fbk,
Eigen::Quaterniond& quat_tar, Eigen::Vector3d& ang_vel ) {
        /* put the declaration somewhere else */
        quat_diff = quat_tar * quat_fbk.conjugate();
        angle_axis = quat_diff ;
        if ( quat_tar.dot(quat_fbk) < 0 ) { sign = -1 ;
        } else { sign = 1 ;}
        ang_vel = sign * k_att_ang * angle_axis.angle() * angle_axis.axis() ;
}

void eulerToQuaternionFromScratch(double roll, double pitch, double yaw,
Eigen::Quaterniond& q) {
    double cy = std::cos(yaw * 0.5); double sy = std::sin(yaw * 0.5);
    double cp = std::cos(pitch * 0.5); double sp = std::sin(pitch * 0.5);
    double cr = std::cos(roll * 0.5); double sr = std::sin(roll * 0.5);
    q.w() = cy * cp * cr + sy * sp * sr; q.x() = cy * cp * sr - sy * sp * cr;
    q.y() = sy * cp * sr + cy * sp * cr; q.z() = sy * cp * cr - cy * sp * sr;
    q.normalized();
}

void potential_field_calculator();
rclcpp::Time tT;

