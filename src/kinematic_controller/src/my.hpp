#ifndef MY_HPP
#define MY_HPP
#include <iostream>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
# include "rclcpp/rclcpp.hpp"
# include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
# include "std_msgs/msg/bool.hpp"
#include "highlevel_interfaces/srv/move2d.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
# include "std_srvs/srv/trigger.hpp"
# include "sensor_msgs/msg/joint_state.hpp"
# include <cmath>
# include <Eigen/Dense>
using MyService = std_srvs::srv::Trigger;
using Server = rclcpp::Service<MyService>::SharedPtr;

class KC: public rclcpp::Node {
public:
        KC();
        void potential_field_calculator();

private:
	void my_callback(const std::shared_ptr<MyService::Request> request, std::shared_ptr<MyService::Response> response);
	void end_effector_pose_calculator();
        void callback(const sensor_msgs::msg::JointState &msg);
	void callback2(const geometry_msgs::msg::Twist &msg);
	void callback3(const std_msgs::msg::Float64MultiArray &msg);
        //using Node = rclcpp::Node;
        //using NodePtr = rclcpp::Node::SharedPtr;      // std::shared_ptr<rclcpp::Node>
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr reference_sub;
	rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_sub;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub;
	rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr float64multiarray_pub;
        rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pub2;
	Eigen::VectorXd v;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service;
        bool Recieved_feedback_pose = false;
        bool first_service_request = false;
	bool with_redundancy;
        double Target_x;
        double Current_x;
        double Target_y;
        double Current_y;
	bool control_orientation;
        geometry_msgs::msg::Pose pose_vector;
	geometry_msgs::msg::Twist twist_vector;
	std_msgs::msg::Float64MultiArray Vector;
        std::vector<double> copy1;
        std::vector<double> copy2;
        Eigen::VectorXd q_home, q_max;
        Eigen::VectorXd joint_positions;
        Eigen::VectorXd joint_velocities;
	Eigen::VectorXd q_dot0;
	Eigen::MatrixXd I_nv;  
	Eigen::MatrixXd N;
        double done_threshold;
        double k_att;
	pinocchio::Model model;
	Eigen::Matrix3d R;
	Eigen::Quaterniond q;
	pinocchio::Data data;
	int HAND_ID;
	bool use_sim_time;
        std::string joint_topic, pose_topic, twist_topic;
	std::string urdf_name;
	Eigen::MatrixXd J,J_trans,J_pinv;
	Eigen::VectorXd v_des_or;	
	Eigen::Vector3d v_des;
	std_msgs::msg::Float64MultiArray msg_out;

};
# endif
