#include "a6.hpp"
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <control_msgs/action/parallel_gripper_command.hpp>

using PoseAction = PoseCommand;
using GripperAction = control_msgs::action::ParallelGripperCommand;

using PoseGoalHandle = rclcpp_action::ClientGoalHandle<PoseAction>;
using GripperGoalHandle = rclcpp_action::ClientGoalHandle<GripperAction>;


// Global node and clients
//rclcpp::Node::SharedPtr node;
rclcpp_action::Client<PoseAction>::SharedPtr pose_client;
rclcpp_action::Client<GripperAction>::SharedPtr gripper_client;


bool send_pose(const YAML::Node &step) {

	PoseAction::Goal goal;
	auto pos = step["position"];
	goal.x = pos[0].as<double>();
	goal.y = pos[1].as<double>();
	goal.z = pos[2].as<double>();

// RCLCPP_INFO(node->get_logger(), "Sending pose goal:");
  //  RCLCPP_INFO(node->get_logger(), "  Position: [%.3f, %.3f, %.3f]", 
      //          goal.x, goal.y, goal.z);
    //RCLCPP_INFO(node->get_logger(), "  Orientation (rpy): [%.3f, %.3f, %.3f]", 
        //        goal.roll, goal.pitch, goal.yaw);
    //RCLCPP_INFO(node->get_logger(), "  Goal struct size: %lu bytes", sizeof(goal));
	auto goal_future = pose_client->async_send_goal(goal);

	if (rclcpp::spin_until_future_complete(node, goal_future) !=
		rclcpp::FutureReturnCode::SUCCESS) {
		RCLCPP_ERROR(node->get_logger(), "Failed to send pose goal");
		return false;
	}
	auto goal_handle = goal_future.get();
	if (!goal_handle) {
		RCLCPP_ERROR(node->get_logger(), "Pose goal rejected");
		return false;
	}
	RCLCPP_INFO(node->get_logger(), "Pose goal accepted");


	auto result_future = pose_client->async_get_result(goal_handle);
	if (rclcpp::spin_until_future_complete(node, result_future) !=
		rclcpp::FutureReturnCode::SUCCESS) {
		RCLCPP_ERROR(node->get_logger(), "Failed to get pose result");
		return false;
	}
	auto result = result_future.get();

	if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
		RCLCPP_ERROR(node->get_logger(), "Pose execution failed");
		return false;
	}

	RCLCPP_INFO(node->get_logger(), "Pose completed");
	return true;
}

bool send_gripper(const YAML::Node &step) {
     GripperAction::Goal goal;
    goal.command.position = { step["position"].as<double>() };
    auto goal_future = gripper_client->async_send_goal(goal);

    if (rclcpp::spin_until_future_complete(node, goal_future) !=
            rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(node->get_logger(), "Failed to send gripper goal");
        return false;
    }
    auto goal_handle = goal_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(node->get_logger(), "Gripper goal rejected");
        return false;
    }
    
    RCLCPP_INFO(node->get_logger(), "Gripper goal accepted");
    return true;
}




int main(int argc, char **argv) {
	bool use_sim_time;
	rclcpp::init(argc, argv);
	node = rclcpp::Node::make_shared("final_client");
	node->declare_parameter<std::string>("yaml_file", "");
	std::string yaml_path;
	node->get_parameter("use_sim_time",use_sim_time);
	node->get_parameter("yaml_file", yaml_path);
//	YAML::Node config = YAML::LoadFile(yaml_path);
	if (yaml_path.empty()) {
		RCLCPP_ERROR(node->get_logger(), "yaml_file not provided");
		return 1;
	}
	YAML::Node config = YAML::LoadFile(yaml_path);
	pose_client = rclcpp_action::create_client<PoseAction>(
	node, "/planner/move_pose");

	gripper_client = rclcpp_action::create_client<GripperAction>(
	node, "/gripper_controller/gripper_cmd");

	RCLCPP_INFO(node->get_logger(), "Waiting for action servers...");
	pose_client->wait_for_action_server();
	gripper_client->wait_for_action_server();
	for (const auto &step : config["sequence"]) {
		std::string type = step["type"].as<std::string>();
		bool success = false;
		if (type == "pose") {
			success = send_pose(step);
		}
		else if (type == "gripper") {
			success = send_gripper(step);
	//		    double wait_duration = 6.0;
		}
		if (!success) {
			RCLCPP_ERROR(node->get_logger(), "Step failed, stopping sequence");
			break;
		}
		rclcpp::sleep_for(std::chrono::milliseconds(2500));
	}
	RCLCPP_INFO(node->get_logger(), "Sequence completed");

	rclcpp::shutdown();
	return 0;
}
