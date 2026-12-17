// Copyright 2016 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"

using namespace std::chrono_literals;

class SpdSubscriber : public rclcpp::Node
{
public:
  SpdSubscriber()
  : Node("pmsm_diff_drive_node")
  {
    last_time_ = this->now();
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    auto topic_callback =
      [this](geometry_msgs::msg::Twist::UniquePtr msg) -> void {
        //RCLCPP_INFO(this->get_logger(), "I received a command"/*'%s'", msg->data.c_str()*/);

        this->v_L = msg->linear.x - (msg->angular.z*this->int_wheel_dist_/2.0);
        this->v_R = msg->linear.x + (msg->angular.z*this->int_wheel_dist_/2.0);

        this->wheel_ang_spd_L_ = this->v_L/this->R;
        this->wheel_ang_spd_R_ = this->v_R/this->R;
        this->motor_spd_set_L_ = (60.0 / (2.0 * 3.14))*(this->wheel_ang_spd_L_ * this->G);
        this->motor_spd_set_R_ = (60.0 / (2.0 * 3.14))*(this->wheel_ang_spd_R_ * this->G);
      };
    subscription_ =
      this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, topic_callback);

    odomPublisher_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);

    auto timer_callback = 
        [this]() -> void {
            //auto msg = std_msgs::msg::String();
            auto odom_msg = nav_msgs::msg::Odometry();
            rclcpp::Time current_time = this->now();
            double dt = (current_time - last_time_).seconds();
            last_time_ = current_time;

            this->x_val_ += v_meas(this->v_L, this->v_R) * std::cos(this->theta_val_) * dt;
            this->y_val_ += v_meas(this->v_L, this->v_R) * std::sin(this->theta_val_) * dt;
            this->theta_val_ += w_meas(this->v_L, this->v_R) * dt;
            //msg.data = "PMSM spd set point: L: " + std::to_string(this->motor_spd_set_L_) + ",R: " + std::to_string(this->motor_spd_set_R_);
            //RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", msg.data.c_str());

            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, this->theta_val_);

            // Broadcast TF (odom -> base_link)
            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = current_time;
            tf_msg.header.frame_id = "odom";
            tf_msg.child_frame_id = "base_link";
            tf_msg.transform.translation.x = this->x_val_;
            tf_msg.transform.translation.y = this->y_val_;
            tf_msg.transform.translation.z = 0.0;
            tf_msg.transform.rotation.x = q.x();
            tf_msg.transform.rotation.y = q.y();
            tf_msg.transform.rotation.z = q.z();
            tf_msg.transform.rotation.w = q.w();
            tf_broadcaster_->sendTransform(tf_msg);
            
            odom_msg.pose.pose.position.x = this->x_val_;
            odom_msg.pose.pose.position.y = this->y_val_;
            odom_msg.pose.pose.position.z = 0.0;
            odom_msg.pose.pose.orientation.x = q.x();
            odom_msg.pose.pose.orientation.y = q.y();
            odom_msg.pose.pose.orientation.z = q.z();
            odom_msg.pose.pose.orientation.w = q.w();

            odom_msg.header.stamp = current_time;
            odom_msg.header.frame_id = "odom";
            odom_msg.child_frame_id = "base_link";

            this->odomPublisher_->publish(odom_msg);
        };

    timer_ = this->create_wall_timer(20ms, timer_callback);
    //timer_ = this->create_wall_timer(20, timer_callback);
  }

  
private:

  double v_meas(double v_L, double v_R) {
    return (v_L + v_R)/2;
  }

  double w_meas(double v_L, double v_R) {
    return (v_R - v_L)/int_wheel_dist_;
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPublisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  
  double wheel_ang_spd_L_; //rad/s
  double motor_spd_set_L_; //rpm
  double wheel_ang_spd_R_; //rad/s
  double motor_spd_set_R_; //rpm
  double v_L; // m/s
  double v_R; // m/s
  double x_val_; // meter
  double y_val_; // meter
  double theta_val_;
  
  rclcpp::Time last_time_;
  const double int_wheel_dist_ = 3.0; // meter
  const double G = 4.0; //no unit
  const double R = 1.2; //meter
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpdSubscriber>());
  rclcpp::shutdown();
  return 0;
}