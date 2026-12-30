#include "my.hpp"

void callback(const sensor_msgs::msg::JointState &msg){
	size_t n = 7;
	//const size_t n = msg.position.size();
	//joint_positions.resize(n);
	//joint_velocities.resize(n);
	joint_positions = Eigen::Map<const Eigen::VectorXd>(msg.position.data(), 7);
	joint_velocities = Eigen::Map<const Eigen::VectorXd>(msg.velocity.data(), 7);
	for (size_t i = 0; i < n; i++) {
		joint_positions(i) = msg.position[i];
		joint_velocities(i) = msg.velocity[i];
	}
	Recieved_feedback_pose = true;		
}
void my_callback(const std::shared_ptr<MyService::Request> request, std::shared_ptr<MyService::Response> response) {
	(void)request;
	first_service_request = true;
	if (Recieved_feedback_pose) {
		response->success = true;
		//return true;
	} else {
		//return false;
		response->success = false;
	}
}
void potential_field_calculator() {
	std_msgs::msg::Bool done;
	dt = publish_rate/10000;
	Vector.data = {0.0,0.0,0.0,0.0,0.0,0.0,0.0};
	if (!Recieved_feedback_pose ) {
		done.data = true;
                //pub->publish(done);
		//pub2->publish(Vector);
		return;
	}	
	q_dot = k_att * (q_home - joint_positions);
	size_t n = q_dot.size(); 
	for (size_t i = 0; i<n;i++) {
		q_dot[i] = std::max(std::min(q_dot[i], q_max[i]), -q_max[i]);
	}

	Vector.data.resize(n);
	for (size_t i = 0; i<n; i++) {
		Vector.data[i] = q_dot[i];
	}
	q_ref = joint_positions + q_dot * dt;
	pub3->publish(Vector);
	Vector1.data.resize(n);
        for (size_t i = 0; i<n; i++) {
                Vector1.data[i] = q_ref[i];
        }
	pub4->publish(Vector1);
	bool all_done = true;
	for (size_t i=0; i<n; i++) {
		double dist = std::abs(q_home[i] - joint_positions[i]);
		if (! (dist < done_threshold) ) {
			all_done = false;
			break;	
		}
	}
	done.data = all_done;
	pub->publish(done);
} 

int main(int argc, char **argv) {
    // initialize ROS 2
    rclcpp::init(argc, argv);
	
    // create a node
    NodePtr node = std::make_shared<Node>("potential_field_joint");
    node->declare_parameter<double>("k_att",5.0);
    node->get_parameter("k_att",k_att);

    node->declare_parameter<std::vector<double>>("default_joint_position",{0.0,0.6,0.0,0.6,0.0,0.6,0.0});
    node->get_parameter("default_joint_position", copy1);
    q_home = Eigen::Map<Eigen::VectorXd>(copy1.data(),7);	

    node->declare_parameter<std::vector<double>>("maximum_joint_velocity",{1.0,1.0,1.0,1.0,1.0,1.0,1.0});
    node->get_parameter("maximum_joint_velocity",copy2);
    q_max = Eigen::Map<Eigen::VectorXd>(copy2.data(),7);

    node->declare_parameter<double>("done_threshold",0.05);
    node->declare_parameter<int>("publish_rate", 500);
    node->get_parameter("publish_rate", publish_rate);
    node->get_parameter("done_threshold",done_threshold);
	

	    
    Subscriber sub = node->create_subscription<short_subscribe>("/joint_states", 1, callback); 
    Server service = node->create_service<MyService>("planner/homing",&my_callback);
    pub = node->create_publisher<std_msgs::msg::Bool>("/planner/done",1);	
    pub2 = node->create_publisher<std_msgs::msg::Float64MultiArray>("/planner/joint_velocity",1); 
    pub3 = node->create_publisher<std_msgs::msg::Float64MultiArray>("/gen3/reference/velocity",1);        
	
    pub4 = node->create_publisher<std_msgs::msg::Float64MultiArray>("/gen3/reference/position",1);    
    
    rclcpp::Rate loop_rate(publish_rate);

    while (rclcpp::ok()){
        potential_field_calculator();
	rclcpp::spin_some(node);
        loop_rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
