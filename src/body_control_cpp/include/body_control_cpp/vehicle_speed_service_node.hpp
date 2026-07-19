#ifndef VEHICLE_SPEED_SERVICE_NODE_HPP_
#define VEHICLE_SPEED_SERVICE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <can_msgs/msg/frame.hpp>
#include <std_msgs/msg/float32.hpp>
#include <body_control_interfaces/srv/get_speed.hpp>
#include <body_control_interfaces/srv/register_service.hpp>
#include <body_control_interfaces/srv/heartbeat.hpp>

/**
 * 车速提供服务节点
 * 
 * 功能：
 *   - 订阅 /can_rx 话题，解析车速报文（ID=0x100, data[0]）
 *   - 发布 /vehicle_speed 话题
 *   - 提供 get_speed 服务
 */
class VehicleSpeedServiceNode : public rclcpp::Node
{
public:
    VehicleSpeedServiceNode();
    ~VehicleSpeedServiceNode() = default;

private:
    void can_callback(const can_msgs::msg::Frame::SharedPtr msg);
    void handle_get_speed(
        const std::shared_ptr<body_control_interfaces::srv::GetSpeed::Request> req,
        std::shared_ptr<body_control_interfaces::srv::GetSpeed::Response> res);

    float current_speed_ = 0.0;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr speed_pub_;
    rclcpp::Service<body_control_interfaces::srv::GetSpeed>::SharedPtr speed_srv_;

    // 动态注册相关
    rclcpp::Client<body_control_interfaces::srv::RegisterService>::SharedPtr register_client_;
    rclcpp::Client<body_control_interfaces::srv::Heartbeat>::SharedPtr heartbeat_client_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

#endif  // VEHICLE_SPEED_SERVICE_NODE_HPP_