#include <ros_dq_operations/ros_dq_operations.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <memory>
#include <string>

ROSDQoperations::ROSDQoperations(){}
ROSDQoperations::~ROSDQoperations(){}

tf2::Transform ROSDQoperations::fromDQtoTF(Eigen::Matrix<double,8,1> pose){
  tf2::Transform transform;
  Eigen::Matrix4d htm;
  htm = DQ::dqToHTM(pose);
  transform.setOrigin( tf2::Vector3(htm(0,3), htm(1,3), htm(2,3)));
  transform.setRotation(tf2::Quaternion(pose(1,0), pose(2,0), pose(3,0), pose(0,0)));
  return transform;
}

Eigen::Matrix<double,8,1> ROSDQoperations::getDQTransformFromTF(const std::string &fromFrame, const std::string &toFrame, std::shared_ptr<tf2_ros::Buffer> tf_buffer, std::shared_ptr<rclcpp::Node> node)
{
  geometry_msgs::msg::TransformStamped transform;
  bool grasp_pose_recvd = false;
  while (!grasp_pose_recvd)
  {
    try
    {
      transform = tf_buffer->lookupTransform(fromFrame, toFrame, tf2::TimePointZero, std::chrono::seconds(2));
      grasp_pose_recvd = true;
    }
    catch (const tf2::TransformException &ex)
    {
      RCLCPP_ERROR(node->get_logger(), "%s", ex.what());
      rclcpp::sleep_for(std::chrono::milliseconds(200));
      return Eigen::Matrix<double,8,1>::Zero(8,1);
    }
  }
  Eigen::Matrix4d htm_grasp_pose;
  htm_grasp_pose = ROSDQoperations::getHTMfromTFTransform(transform);
  return DQ::htmToDQ(htm_grasp_pose);
}

Eigen::Matrix4d ROSDQoperations::htmFromGeometryMsgPose(geometry_msgs::msg::Pose pose)
{
  Eigen::Matrix4d htm;
  Eigen::Quaterniond q;
  q.x()=-pose.orientation.x;
  q.y()=-pose.orientation.y;
  q.z()=-pose.orientation.z;
  q.w()=-pose.orientation.w;
  Eigen::Matrix3d rot = q.normalized().toRotationMatrix();
  Eigen::RowVector4d translation;
  translation << pose.position.x, pose.position.y, pose.position.z, 1;
  htm.setIdentity();
  htm.block<3,3>(0,0) = rot;
  htm.rightCols<1>() =translation;
  return htm;
}

Eigen::Matrix<double,8,1>  ROSDQoperations::dqFromGeometryMsgPose(geometry_msgs::msg::Pose pose)
{
  Eigen::Matrix<double,8,1> dq;
  Eigen::Matrix4d htm = ROSDQoperations::htmFromGeometryMsgPose(pose);
  dq = DQ::htmToDQ(htm);
  return dq;
}

geometry_msgs::msg::Twist ROSDQoperations::RowvectorToGeometryMsgsTwist(Eigen::RowVectorXd vel)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = vel(0);
  twist.linear.y = vel(1);
  twist.linear.z = vel(2);
  twist.angular.x = vel(3);
  twist.angular.y = vel(4);
  twist.angular.z = vel(5);
  return twist;
}

geometry_msgs::msg::Pose ROSDQoperations::DQToGeometryMsgsPose(Eigen::Matrix<double,8,1> pose_now)
{
  geometry_msgs::msg::Pose pose;
  pose.orientation.w=pose_now(0); 
  pose.orientation.x=pose_now(1); 
  pose.orientation.y=pose_now(2); 
  pose.orientation.z=pose_now(3);
  Eigen::Matrix4d pose_now_htm= DQ::dqToHTM(pose_now);
  pose.position.x=pose_now_htm(0,3);  
  pose.position.y=pose_now_htm(1,3);  
  pose.position.z=pose_now_htm(2,3);
  return pose;  
}

Eigen::Matrix4d ROSDQoperations::getHTMfromTFTransform(const geometry_msgs::msg::TransformStamped &transform)
{
  Eigen::Matrix4d htm;
  Eigen::Quaterniond q;
  q.x()=-transform.transform.rotation.x;
  q.y()=-transform.transform.rotation.y;
  q.z()=-transform.transform.rotation.z;
  q.w()=-transform.transform.rotation.w;
  Eigen::Matrix3d rot = q.normalized().toRotationMatrix();
  Eigen::RowVector4d translation;
  translation << transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z, 1;
  htm.setIdentity();
  htm.block<3,3>(0,0) = rot;
  htm.rightCols<1>() =translation ;
  return htm;
}