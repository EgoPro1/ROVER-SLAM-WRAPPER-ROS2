#ifndef ROVER_SLAM_NODE_HPP_
#define ROVER_SLAM_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <mutex>
#include <queue>

#include "System.h"
#include "ImuTypes.h"

class RoverSlamNode : public rclcpp::Node
{
public:
    RoverSlamNode();
    ~RoverSlamNode();

private:
    void setupSubscriptions();
    
    // Callback para recibir IMU y almacenarla en la cola
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    
    // Callback para recibir imagen y procesar con los datos guardados
    void monoCallback(const sensor_msgs::msg::Image::SharedPtr msg);

    std::string slam_mode_;
    std::string vocab_path_;
    std::string settings_path_;
    std::unique_ptr<ORB_SLAM3::System> slam_system_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
    
    // Suscriptores independientes
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_mono_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;

    // Recursos para sincronización
    std::queue<sensor_msgs::msg::Imu::SharedPtr> imu_buf;
    std::mutex mtx_imu;
    double imu_time_offset_ = 0.105;
};

#endif