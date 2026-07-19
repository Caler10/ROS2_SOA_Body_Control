#ifndef HEADLIGHT_SERVICE_NODE_HPP_
#define HEADLIGHT_SERVICE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <body_control_interfaces/srv/set_headlight_mode.hpp>
#include <body_control_interfaces/msg/light_status.hpp>
#include <body_control_interfaces/msg/led_control.hpp>
#include <body_control_interfaces/srv/register_service.hpp>
#include <body_control_interfaces/srv/heartbeat.hpp>

/**
 * 前大灯灯光服务节点
 * 
 * 功能：
 *   - 提供 set_headlight_mode 服务，控制 LED2 和 LED3 实现近光、双闪、诊断模式
 *   - 发布 /headlight_status 话题
 *   - 内部通过发布 /led_control 话题控制 LED
 */
class HeadlightServiceNode : public rclcpp::Node
{
public:
    HeadlightServiceNode();
    ~HeadlightServiceNode() = default;

private:
    void handle_set_mode(
        const std::shared_ptr<body_control_interfaces::srv::SetHeadlightMode::Request> req,
        std::shared_ptr<body_control_interfaces::srv::SetHeadlightMode::Response> res);
    void start_hazard();
    void start_diagnostic();
    void stop_flashing();
    void set_leds(bool red, bool green, bool blue);
    void publish_status();

    uint8_t current_mode_ = 0;
    rclcpp::Service<body_control_interfaces::srv::SetHeadlightMode>::SharedPtr srv_;
    rclcpp::Publisher<body_control_interfaces::msg::LightStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::LEDControl>::SharedPtr led_pub_;
    rclcpp::TimerBase::SharedPtr hazard_timer_;
    rclcpp::TimerBase::SharedPtr diag_timer_;
    bool hazard_state_ = false;
    bool diag_state_ = false;

    // 动态注册相关
    rclcpp::Client<body_control_interfaces::srv::RegisterService>::SharedPtr register_client_;
    rclcpp::Client<body_control_interfaces::srv::Heartbeat>::SharedPtr heartbeat_client_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

#endif  // HEADLIGHT_SERVICE_NODE_HPP_