#ifndef ROS_DQ_OPERATIONS_H
#define ROS_DQ_OPERATIONS_H

#define _USE_MATH_DEFINES

#include <dq_operations/dq.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <complex>
#include <cmath>
#include <vector>
#include <cstddef>
#include <chrono>
#include <memory>
#include <string>
#include <iostream>
#include <math.h>
#include <stdexcept>

/**
 * @brief This class defines DQ operations related to ROS
 * 
 */
class ROSDQoperations 
{

public:
	/**
	 * @brief converts Eigen Matrix<double,8,1> UDQ to geometry_msgs::pose
	 * 
	 * @param pose_now 
	 * @return geometry_msgs::Pose
	 */
	static geometry_msgs::msg::Pose DQToGeometryMsgsPose(Eigen::Matrix<double,8,1> pose_now);

	/**
	 * @brief converts Eigen RowvectorXd to geometry_msgs::Twist
	 * 
	 * @param vel Eigen RowvectorXd 
	 * @return geometry_msgs::Twist
	 */
	static geometry_msgs::msg::Twist RowvectorToGeometryMsgsTwist(Eigen::RowVectorXd vel);

	/**
	 * @brief gets Eigen Matrix4d htm from geometry_msgs::Pose
	 * 
	 * @param pose geometry_msgs::Pose
	 * @return Matrix4d htm
	 */
	static Eigen::Matrix4d htmFromGeometryMsgPose(geometry_msgs::msg::Pose pose);
	
	/**
	 * @brief gets Eigen Matrix_8x1 from geometry_msgs::Pose
	 * 
	 * @param pose geometry_msgs::Pose
	 * @return Matrix<double,8,1>
	 */
	static Eigen::Matrix<double,8,1>  dqFromGeometryMsgPose(geometry_msgs::msg::Pose pose);

	/**
	 * @brief gets Eigen Matrix4d htm from tf::StampedTransform
	 * 
	 * @param transform tf::StampedTransform 
	 * @return Matrix4d htm
	 */
	static Eigen::Matrix4d getHTMfromTFTransform(const geometry_msgs::msg::TransformStamped &transform);
	/**
	 * @brief get dq transform between two frames if it exists in TF	 * 
	 * @param fromFrame 
	 * @param toFrame 
	 * 
	 * @return relative transformation
	 */
	static Eigen::Matrix<double,8,1> getDQTransformFromTF(const std::string &fromFrame, const std::string &toFrame, std::shared_ptr<tf2_ros::Buffer> tf_buffer, std::shared_ptr<rclcpp::Node> node);
	/**
	 * @brief converts eigen dq pose to tf::Transform object
	 * 
	 * @param pose 
	 * @return tf::Transform 
	 */
	static tf2::Transform fromDQtoTF(Eigen::Matrix<double,8,1> pose);	
	ROSDQoperations();
	~ROSDQoperations();
};
#endif
