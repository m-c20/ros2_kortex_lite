# include "rclcpp/rclcpp.hpp"
# include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
# include "std_msgs/msg/bool.hpp"
#include "highlevel_interfaces/srv/move2d.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
# include <cmath>
//#include "std_msgs/msg/math.hpp"
using Node = rclcpp::Node;
using NodePtr = rclcpp::Node::SharedPtr;      // std::shared_ptr<rclcpp::Node>
using short_subscribe = geometry_msgs::msg::PoseArray;
using Subscriber = rclcpp::Subscription<short_subscribe>::SharedPtr;
using Publisher = rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr;
Publisher pub;
using Publisher2 = rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr;
using MyService = highlevel_interfaces::srv::Move2d;
Publisher2 pub2;
using Server = rclcpp::Service<MyService>::SharedPtr;
bool Recieved_feedback_pose = false;
double Target_x;
double Current_x;
double Target_y;
double Current_y;
std_msgs::msg::Float64MultiArray Vector;

void callback(const geometry_msgs::msg::PoseArray &msg){
    	//RCLCPP_INFO(rclcpp::get_logger("keyboard_controller_node"), "kcn subscriber: '%s'", msg.data.c_str());
	Current_x = msg.poses[5].position.x;
	Current_y = msg.poses[5].position.y;
	Recieved_feedback_pose = true;		
}
void my_callback(const std::shared_ptr<MyService::Request> request, std::shared_ptr<MyService::Response> response) {
	Target_x = request->x;		
	Target_y = request->y;
	if (Recieved_feedback_pose) {
		response->success = true;
		//return true;
	} else {
		//return false;
		response->success = false;
	}
}
void potential_field_calculator() {
	double k_att = 5.0;
	double x_derv1_max = 1.0;
		
	// here we will include the forumla to calculate potential field.
	// using xs, and ys.
	double v_x = k_att*(Target_x - Current_x);
	double v_y = k_att*(Target_y - Current_y);
	double mag = std::sqrt(v_x*v_x + v_y*v_y);
	double distance = mag/k_att;	
	if (mag > x_derv1_max) {
		v_x = v_x / mag;
		v_y = v_y / mag;
	}

	Vector.data[0] = v_x;
	Vector.data[1] = v_y;	
	pub2->publish(Vector);
	
	std_msgs::msg::Bool done;
	if (distance < 0.1) {
		done.data = true;
		pub->publish(done);
	} else {
		done.data = false;
		pub->publish(done);
	}
} 

int main(int argc, char **argv) {
    // initialize ROS 2
    rclcpp::init(argc, argv);
	
    // create a node
    NodePtr node = std::make_shared<Node>("potential_field_2d");
    
    // subscriber
    Subscriber sub = node->create_subscription<short_subscribe>("/husky/platform/pose", 1, callback);
    Server service = node->create_service<MyService>("planner/move_to",&my_callback);
    pub = node->create_publisher<std_msgs::msg::Bool>("/planner/done",1);	
    pub2 = node->create_publisher<std_msgs::msg::Float64MultiArray>("/planner/velocity",1); 
    // specify the frequency to 500Hz
    rclcpp::Rate loop_rate(500);
    Vector.data.push_back(0.0);
    Vector.data.push_back(0.0);

    while (rclcpp::ok()){
        potential_field_calculator();
	rclcpp::spin_some(node);
        loop_rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
