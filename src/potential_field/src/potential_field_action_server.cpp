#include "a6.hpp"

rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
	[[maybe_unused]] std::shared_ptr<const PoseCommand::Goal> goal) {
	RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server"),
	"Received goal: x=%.3f y=%.3f z=%.3f roll=%.3f pitch=%.3f yaw=%.3f",
	goal->x, goal->y, goal->z, goal->roll, goal->pitch, goal->yaw);
	RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server")
	, "Received goal request for a timed rotation action");
	(void)uuid;
	if (goal->x < -0.8 || goal->x > 0.8 || goal->y < -0.8 || goal->y > 0.8 || 
	goal->z < 0.01 || goal->z > 0.8 || goal->roll < -3.14 || goal->roll > 3.14 
	|| goal->pitch < -3.14 || goal->pitch > 3.14 || goal->yaw < -3.14 || 
	goal->yaw > 3.14) {
	RCLCPP_WARN(rclcpp::get_logger("potential_field_action_server")
	, "Rejecting goal: Negative target value detected.");
	RCLCPP_WARN(rclcpp::get_logger("potential_field_action_server"),
	"Goal out of bounds -> x:%.3f y:%.3f z:%.3f rpy:(%.3f %.3f %.3f)",
	goal->x, goal->y, goal->z,
	goal->roll, goal->pitch, goal->yaw);
		return rclcpp_action::GoalResponse::REJECT;
	}
	    if (goal->roll == 0.0 && goal->pitch == 0.0 && goal->yaw == 0.0) {
        RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server"),
            "Orientation is ZERO as expected");
    } else {
        RCLCPP_WARN(rclcpp::get_logger("potential_field_action_server"),
            "Orientation is NOT zero! roll=%.6f pitch=%.6f yaw=%.6f",
            goal->roll, goal->pitch, goal->yaw);
    }

	return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void execute_action(const std::shared_ptr<PoseCommandHandle> goal_handle) {
	RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server"),
	"Starting execution thread");
	goal_received = true;
	Target_x = goal_handle->get_goal()->x;
	Target_y = goal_handle->get_goal()->y;
	Target_z = goal_handle->get_goal()->z;
	Target_roll = goal_handle->get_goal()->roll;
	Target_pitch = goal_handle->get_goal()->pitch;
	Target_yaw = goal_handle->get_goal()->yaw;
	RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server"),
	"Target set -> pos:(%.3f %.3f %.3f) rpy:(%.3f %.3f %.3f)",
	Target_x, Target_y, Target_z, Target_roll, Target_pitch, Target_yaw);
	eulerToQuaternionFromScratch(Target_roll, Target_pitch, Target_yaw, Target_q);
	rclcpp::Time duration = node->now();
	rclcpp::Rate loop_rate(publish_rate);
	while (rclcpp::ok()) { 
		double dist_trans = std::sqrt(
		std::pow(Current_x - Target_x, 2) + 
		std::pow(Current_y - Target_y, 2) +
		std::pow(Current_z - Target_z, 2));	
		fbk_msg->distance_translation = dist_trans;
		
		// some error calculations
		quat_diff = Target_q * Current_q.conjugate();
		double dist_or = quat_diff.angularDistance(Eigen::Quaterniond::Identity()); 
		fbk_msg->distance_orientation = dist_or;
		
		double time_elapsed = (node->now() - duration).seconds();
		fbk_msg->time_elapsed = time_elapsed;
		goal_handle->publish_feedback(fbk_msg);

		RCLCPP_INFO_THROTTLE(rclcpp::get_logger("potential_field_action_server"),
		*node->get_clock(), 1000,"dist_trans=%.3f dist_or=%.3f time=%.2f",
		dist_trans, dist_or, time_elapsed);	

		if (dist_trans < 0.05 && dist_or < 0.1) {
			RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server"),
			"Goal reached successfully");
			result_msg->success = true;
			result_msg->message = "Good job.";
			goal_handle->succeed(result_msg);
			break;
		}
		if (time_elapsed > 15.0) {
			RCLCPP_WARN(rclcpp::get_logger("potential_field_action_server"),
			"Execution timeout after %.2f seconds", time_elapsed);
			result_msg->success = false;
			result_msg->message = "Timeout.";
			goal_handle->abort(result_msg);
			break;
		}
		if (goal_handle->is_canceling()) {
    			RCLCPP_WARN(rclcpp::get_logger("potential_field_action_server"),
			"Goal canceled during execution");
			result_msg->success = false;
    			result_msg->message = "Goal canceled";
    			goal_handle->canceled(result_msg);
    			return; }
		//potential_field_calculator();
		//loop_rate.sleep();
	}
	//goal_received = false;
}

	
void handle_accepted(const std::shared_ptr<PoseCommandHandle> goal_handle) {
	RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server") ,"handle_accepted");
	std::thread{execute_action, goal_handle}.detach();
}

rclcpp_action::CancelResponse handle_cancel(
const std::shared_ptr<PoseCommandHandle> goal_handle) {
	
	RCLCPP_INFO(rclcpp::get_logger("potential_field_action_server"),
	"Received cancel request.");
	(void)goal_handle;
	return rclcpp_action::CancelResponse::ACCEPT;
}

void callback(const geometry_msgs::msg::Pose &msg){
	Current_x = msg.position.x;
	Current_y = msg.position.y;
	Current_z = msg.position.z;
	Current_q.x() = msg.orientation.x;
	Current_q.y() = msg.orientation.y;
	Current_q.z() = msg.orientation.z;
	Current_q.w() = msg.orientation.w;
	Recieved_feedback_pose = true;		
}	

void potential_field_calculator() {
	if (!Recieved_feedback_pose) { return; 	
	RCLCPP_WARN_THROTTLE(rclcpp::get_logger("potential_field_task"),
	*node->get_clock(), 3000,
	"No feedback pose received yet");
	}	
	if (!goal_received) { 
	RCLCPP_INFO_THROTTLE(rclcpp::get_logger("potential_field_task"),
	*node->get_clock(), 3000,
	"No goal active -> using default target");
	Target_x = 0.5; Target_y = 0.0; Target_z = 0.5; 
	Target_roll = 0.0; Target_pitch = 0.0; Target_yaw = 0.0;
	eulerToQuaternionFromScratch(Target_roll, Target_pitch, Target_yaw, Target_q);
	}
	calculate_angular_velocity_eigen(Current_q, Target_q, ang_vel);
	if (ang_vel.norm() > 1.0) {
		ang_vel = (ang_vel / ang_vel.norm()) * 1.0;
	}
	twist_vector.angular.x = ang_vel(0);
	twist_vector.angular.y = ang_vel(1);
	twist_vector.angular.z = ang_vel(2);
		
	double k_att = k_att_linear; double x_derv1_max = maximum_linear_velocity;	
	double v_x = k_att*(Target_x - Current_x);
	double v_y = k_att*(Target_y - Current_y);
	double v_z = k_att*(Target_z - Current_z);
	double mag = std::sqrt(v_x*v_x + v_y*v_y + v_z*v_z);
	
	//double distance = mag / k_att;	
	if (mag > x_derv1_max) { v_x = (v_x / mag) * x_derv1_max; 
	v_y = (v_y / mag) * x_derv1_max; v_z = (v_z / mag) * x_derv1_max; }
	
	twist_vector.linear.x = v_x; twist_vector.linear.y = v_y;	
	twist_vector.linear.z = v_z; pub2->publish(twist_vector);
	
	dt = 1.0/publish_rate;
	
	pose_vector.position.x = Current_x + twist_vector.linear.x * dt;
	pose_vector.position.y = Current_y + twist_vector.linear.y * dt;
	pose_vector.position.z = Current_z + twist_vector.linear.z * dt;	
	rclcpp::Time now2 = node->now();
	double d = (now2 - tT).seconds();
	RCLCPP_INFO_THROTTLE(rclcpp::get_logger("potential_field_task"),
	*node->get_clock(), 1000,
	"time: %.3f, x_ref: %.3f %.3f %.3f | target: %.3f %.3f %.3f | v_x, v_y, v_z: %.3f, %.3f, %.3f | ang_x, ang_y, ang_z: %.3f, %.3f %.3f",
	d, pose_vector.position.x,pose_vector.position.y,pose_vector.position.z,Target_x,
	Target_y,Target_z,v_x,v_y,v_z,ang_vel(0),ang_vel(1),ang_vel(2));
	
	pub->publish(pose_vector);
} 
	
int main(int argc, char **argv) {
	rclcpp::init(argc, argv);
	Current_q = Eigen::Quaterniond::Identity();  
	Target_q = Eigen::Quaterniond::Identity();   
	node = std::make_shared<Node>("potential_field_action_server");
	node->declare_parameter("maximum_linear_velocity",1.0);    
	node->declare_parameter("k_att_linear",5.0);
	node->declare_parameter("publish_rate",500);
	node->get_parameter("k_att_linear",k_att_linear);
	node->get_parameter("publish_rate",publish_rate);
	node->get_parameter("maximum_linear_velocity",maximum_linear_velocity);
	bool use_sim_time = true;
	node->get_parameter("use_sim_time",use_sim_time);		
	Subscriber sub = node->create_subscription<short_subscribe>(
	"/gen3/feedback/pose", 1, callback);
	action_server = rclcpp_action::create_server<PoseCommand>(node,
	"/planner/move_pose",handle_goal,handle_cancel,handle_accepted);
	fbk_msg = std::make_shared<PoseCommand::Feedback>();
	result_msg = std::make_shared<PoseCommand::Result>();
	pub2 = node->create_publisher<geometry_msgs::msg::Twist>("/gen3/reference/twist",1);
	pub = node->create_publisher<geometry_msgs::msg::Pose>("/gen3/reference/pose",1);
	rclcpp::Rate loop_rate(publish_rate);
	tT = node->now();
	while (rclcpp::ok()){
		potential_field_calculator();
		rclcpp::spin_some(node);
		loop_rate.sleep();
	}
	rclcpp::shutdown();
	return 0;
}



