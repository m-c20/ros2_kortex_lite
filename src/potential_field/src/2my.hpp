# include "rclcpp/rclcpp.hpp"
# include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
# include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "highlevel_interfaces/srv/move3d.hpp"
//# include "highleve_interfaces/srv/set_kd.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
# include <cmath>
//#include "std_msgs/msg/math.hpp"
using Node = rclcpp::Node;
using NodePtr = rclcpp::Node::SharedPtr;      // std::shared_ptr<rclcpp::Node>
using short_subscribe = geometry_msgs::msg::Pose;
using Subscriber = rclcpp::Subscription<short_subscribe>::SharedPtr;
using Publisher = rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr;
using Publisher2 = rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr;
using MyService = highlevel_interfaces::srv::Move3d;
//using KDService = rclcpp::Service<highlevel_interface::src::SetKD>::SharedPtr;
Publisher pub;
Publisher2 pub2;
using Server = rclcpp::Service<MyService>::SharedPtr;
bool Recieved_feedback_pose = false; bool goal_received = false; 
double dt, Target_x,maximum_linear_velocity, Current_x,Target_y, Current_y, Target_z, Current_z, k_att_linear;
double ref_x=0.0, ref_y=0.0, ref_z=0.0;
int publish_rate;
std::vector<double> initial_target = {0.5,0.2,0.5};
std_msgs::msg::Float64MultiArray Vector;
geometry_msgs::msg::Twist twist_vector;
geometry_msgs::msg::Pose pose_vector;

