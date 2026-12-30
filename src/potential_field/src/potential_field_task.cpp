#include "2my.hpp"
bool reference_initialized = false;


void callback(const geometry_msgs::msg::Pose &msg){
	Current_x = msg.position.x;
	Current_y = msg.position.y;
	Current_z = msg.position.z;

	Recieved_feedback_pose = true;		
	RCLCPP_DEBUG(rclcpp::get_logger("potential_field_task"),"This is a debug message: recevied_feedback_pose True");
}

void my_callback(const std::shared_ptr<MyService::Request> request, std::shared_ptr<MyService::Response> response) {
	Target_x = request->x;		
	Target_y = request->y;
	Target_z = request->z;
	goal_received = true;
	if (Recieved_feedback_pose) {
		response->success = true;
		goal_received = true;
	} else {
		//return false;
		response->success = false;
	}
}
void potential_field_calculator() {
	
	//Vector.data[0] = 0.0; Vector.data[1] = 0.0; Vector.data[2] = 0.0;     
	if (!Recieved_feedback_pose) {
		//pub2->publish(twist_vector);
			//pub->publish(pose_vector);    
		return;
	}		
	if (!goal_received) {
		Target_x = 0.5;
		Target_y = 0.2;
		Target_z = 0.5;
	}
	
	double k_att = k_att_linear;
	double x_derv1_max = maximum_linear_velocity;	
	double v_x = k_att*(Target_x - Current_x);
	double v_y = k_att*(Target_y - Current_y);
	double v_z = k_att*(Target_z - Current_z);
	double mag = std::sqrt(v_x*v_x + v_y*v_y + v_z*v_z);
	//double distance = mag / k_att;	
	if (mag > x_derv1_max) {
		v_x = (v_x / mag) * x_derv1_max; 
		v_y = (v_y / mag) * x_derv1_max;
		v_z = (v_z / mag) * x_derv1_max; 
	}
	twist_vector.linear.x = v_x; 
	twist_vector.linear.y = v_y;	
	twist_vector.linear.z = v_z;
	pub2->publish(twist_vector);
	dt = 1.0/publish_rate;
	pose_vector.position.x = Current_x + twist_vector.linear.x * dt;
	pose_vector.position.y = Current_y + twist_vector.linear.y * dt;
	pose_vector.position.z = Current_z + twist_vector.linear.z * dt;
	
	
	
	//RCLCPP_INFO(rclcpp::get_logger("potential_field_task"),"x_ref: %.3f %.3f %.3f | target: %.3f %.3f %.3f | v_x, v_y, v_z: %.3f, %.3f, %.3f",pose_vector.position.x,pose_vector.position.y,pose_vector.position.z,Target_x,Target_y,Target_z,v_x,v_y,v_z);
	pub->publish(pose_vector);
} 

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
   	
    NodePtr node = std::make_shared<Node>("potential_field_task");
    node->declare_parameter("maximum_linear_velocity",1.0);    
    node->declare_parameter("k_att_linear",5.0);
    node->declare_parameter("publish_rate",500);
    node->get_parameter("k_att_linear",k_att_linear);
    node->get_parameter("publish_rate",publish_rate);
    node->get_parameter("maximum_linear_velocity",maximum_linear_velocity);
    bool use_sim_time;
    node->get_parameter("use_sim_time",use_sim_time);		
    Subscriber sub = node->create_subscription<short_subscribe>("/gen3/feedback/pose", 1, callback);
    Server service = node->create_service<MyService>("/planner/move_to",&my_callback);
    pub2 = node->create_publisher<geometry_msgs::msg::Twist>("/gen3/reference/twist",1); 
    pub = node->create_publisher<geometry_msgs::msg::Pose>("/gen3/reference/pose",1);
    rclcpp::Rate loop_rate(publish_rate);
    while (rclcpp::ok()){
        potential_field_calculator();
	rclcpp::spin_some(node);
        loop_rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
