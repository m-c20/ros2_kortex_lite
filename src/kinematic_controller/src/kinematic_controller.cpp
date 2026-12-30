#include "my.hpp"

int main(int argc, char **argv) {

    rclcpp::init(argc, argv);
    auto kc_node = std::make_shared<KC>();
    rclcpp::Rate loop_rate(500);


    while (rclcpp::ok()){
//        kc_node->end_effector_pose_calculator();
	rclcpp::spin_some(kc_node);
        loop_rate.sleep();
    }




    rclcpp::shutdown();
    return 0;
}
