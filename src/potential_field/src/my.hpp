# include "rclcpp/rclcpp.hpp"
# include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
# include "std_msgs/msg/bool.hpp"
#include "highlevel_interfaces/srv/move2d.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
# include "std_srvs/srv/trigger.hpp"
# include "sensor_msgs/msg/joint_state.hpp"
# include <cmath>
# include <Eigen/Dense>
//#include "std_msgs/msg/math.hpp"
using Node = rclcpp::Node;
using NodePtr = rclcpp::Node::SharedPtr;      // std::shared_ptr<rclcpp::Node>
using short_subscribe = sensor_msgs::msg::JointState;
using Subscriber = rclcpp::Subscription<short_subscribe>::SharedPtr;
using Publisher = rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr;
//using PublisherTwist = rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr;
//PublisherTwist twist_pub;
Publisher pub;
using Publisher2 = rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr;
using MyService = std_srvs::srv::Trigger;
Publisher2 pub2;
Publisher2 pub3, pub4;
using Server = rclcpp::Service<MyService>::SharedPtr;
bool Recieved_feedback_pose = false;
bool first_service_request = false;
double Target_x;
double Current_x;
double Target_y;
double Current_y;
std_msgs::msg::Float64MultiArray Vector, Vector1;
std::vector<double> copy1;
std::vector<double> copy2;
Eigen::VectorXd q_dot, q_home, q_max, q_ref;
Eigen::VectorXd joint_positions;
Eigen::VectorXd joint_velocities;
double done_threshold;
double k_att;
int publish_rate;
double dt;
//Eigen::Vector v(7);
