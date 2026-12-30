# include "my.hpp"
	
KC::KC(): Node("kinematic_controller") {

	// parameters
	declare_parameter("with_redundancy", true);
	declare_parameter("joint_topic_name", "/joint_states");
        declare_parameter("pose_topic_name", "/gen3/feedback/pose");
	declare_parameter("control_orientation", false);
        declare_parameter("twist_topic_name", "/gen3/feedback/twist");
        declare_parameter("k_att", 5.0);
	//declare_parameter("use_sim_time",true);
        declare_parameter<std::vector<double>>(
		"maximum_joint_velocity",{1.0,1.0,1.0,1.0,1.0,1.0,1.0});
	declare_parameter<std::vector<double>>(
		"default_joint_position",{0.0,1.54,0.0,1.54,0.0,1.54,0.0});
	declare_parameter("done_threshold", 0.05); 
	declare_parameter("urdf_file_name","");
	v = Eigen::VectorXd::Zero(6);
	get_parameter("with_redundancy",with_redundancy);
	get_parameter("use_sim_time",use_sim_time);
	get_parameter("twist_topic_name", twist_topic);
	get_parameter("pose_topic_name", pose_topic);
    	get_parameter("joint_topic_name", joint_topic);
	get_parameter("done_threshold",done_threshold);
	get_parameter("k_att",k_att);
	get_parameter("control_orientation",control_orientation);
	get_parameter("maximum_joint_velocity",copy2);
	get_parameter("default_joint_position", copy1);	
	get_parameter("urdf_file_name", urdf_name);
	q_home = Eigen::Map<Eigen::VectorXd>(copy1.data(),7);
	
	q_max = Eigen::Map<Eigen::VectorXd>(copy2.data(),7);
	std::cout << "URDF path: " << urdf_name << std::endl;	
	pinocchio::urdf::buildModel(urdf_name,model,false);
	data = pinocchio::Data(model);
	//HAND_ID = model.getFrameId("end_effector_link");
	HAND_ID= model.getJointId("end_effector_link")-1;
	J_trans = Eigen::MatrixXd::Zero(3, model.nv);
	Eigen::VectorXd::Zero(model.nv);
	v_des = Eigen::Vector3d::Zero();
	v_des_or = Eigen::VectorXd::Zero(6);
	q = Eigen::Quaterniond::Identity();
	R = Eigen::Matrix3d::Identity();
	I_nv = Eigen::MatrixXd::Identity(model.nv, model.nv);
	N = Eigen::MatrixXd::Zero(model.nv, model.nv);
	J_pinv = Eigen::MatrixXd::Zero(model.nv, 3);
	J = Eigen::MatrixXd::Zero(6,model.nv);
	pub = create_publisher<geometry_msgs::msg::Twist>(twist_topic,1);
	sub = create_subscription<sensor_msgs::msg::JointState>(
		joint_topic, 1, std::bind(&KC::callback,this,std::placeholders::_1));
	reference_sub = create_subscription<geometry_msgs::msg::Twist>("/gen3/reference/twist", 1, std::bind(&KC::callback2,this,std::placeholders::_1));
	float64multiarray_pub = create_publisher<std_msgs::msg::Float64MultiArray>("/gen3/command/joint_velocity",1);

	velocity_sub = create_subscription<std_msgs::msg::Float64MultiArray>("/gen3/reference/velocity", 1, std::bind(&KC::callback3,this,std::placeholders::_1));

	pub2 = create_publisher<geometry_msgs::msg::Pose>(
		pose_topic,1);
	geometry_msgs::msg::Pose pose_msg;
	
	service = create_service<MyService>("planner/homing",std::bind(&KC::my_callback, this, std::placeholders::_1, std::placeholders::_2));

}

void KC::callback(const sensor_msgs::msg::JointState &msg){
	
        //const int n = msg.position.size();
        const int n = 7;
	if (joint_positions.size() != n) {
		joint_positions.resize(n);
        	joint_velocities.resize(n);
	}
        for (int i = 0; i < n; i++) {
                joint_positions(i) = msg.position[i];
                joint_velocities(i) = msg.velocity[i];
        }
        Recieved_feedback_pose = true;
	end_effector_pose_calculator();
}


void KC::end_effector_pose_calculator() {
	
        if (!Recieved_feedback_pose) {
                return;
        }
	//pinocchio::computeAllTerms(model, data, joint_positions, joint_velocities);
	pinocchio::computeAllTerms(model,data,joint_positions,joint_velocities);
	const pinocchio::SE3 fbk_pose = data.oMi[HAND_ID];
	pose_vector.position.x= fbk_pose.translation()(0);
	pose_vector.position.y= fbk_pose.translation()(1);
	pose_vector.position.z= fbk_pose.translation()(2);

	R = fbk_pose.rotation();
	pinocchio::quaternion::assignQuaternion(q, R);
	pose_vector.orientation.x = q.x();
	pose_vector.orientation.y = q.y();
	pose_vector.orientation.z = q.z();
	pose_vector.orientation.w = q.w();
	pub2->publish(pose_vector);
	pinocchio::getJointJacobian(model,data,HAND_ID,
	pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J);
	v = J * joint_velocities;
	twist_vector.linear.x = v(0);
	twist_vector.linear.y = v(1);
	twist_vector.linear.z = v(2);
	twist_vector.angular.x = v(3);
	twist_vector.angular.y = v(4);
	twist_vector.angular.z = v(5);
	pub->publish(twist_vector);	
}




void KC::my_callback(const std::shared_ptr<MyService::Request> request, std::shared_ptr<MyService::Response> response) {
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
void KC::callback3(const std_msgs::msg::Float64MultiArray &msg){
	
	if (msg.data.empty()) {
		return;
	}
	q_dot0 = Eigen::Map<const Eigen::VectorXd>(msg.data.data(), msg.data.size());
}

void KC::callback2(const geometry_msgs::msg::Twist &msg){


    if(!Recieved_feedback_pose) return;
    pinocchio::computeAllTerms(model, data, joint_positions, joint_velocities);
    pinocchio::getJointJacobian(model, data, HAND_ID, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J);

    if (control_orientation) {
	J_trans = J.topRows(6);
	v_des_or  << msg.linear.x,msg.linear.y,msg.linear.z,
	msg.angular.x, msg.angular.y, msg.angular.z;
    	J_pinv = J_trans.completeOrthogonalDecomposition().pseudoInverse();
	joint_velocities = J_pinv * v_des_or;	
    } else {
	v_des = Eigen::Vector3d(msg.linear.x,msg.linear.y,msg.linear.z);	
	J_trans = J.topRows(3); // 3x7
    	J_pinv = J_trans.completeOrthogonalDecomposition().pseudoInverse();
    	joint_velocities = J_pinv * v_des;
    }
     

    if(with_redundancy && q_dot0.size() == joint_velocities.size()) {
	N = I_nv - J_pinv * J_trans;
	joint_velocities = joint_velocities + N * q_dot0;
    }

    // Clamp to maximum joint velocity
    for(int i=0;i<joint_velocities.size();i++){
        joint_velocities(i) = std::max(std::min(joint_velocities(i), q_max[i]), -q_max[i]);
    }
    msg_out.data.resize(joint_velocities.size());
    for (int i = 0; i < joint_velocities.size(); i++)
        msg_out.data[i] = joint_velocities(i);

    float64multiarray_pub->publish(msg_out);    
}







