#ifndef BUSINESS_LOGIC_NODE_HPP_
#define BUSINESS_LOGIC_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <body_control_interfaces/msg/button_event.hpp>
#include <body_control_interfaces/msg/door_status.hpp>
#include <body_control_interfaces/srv/lock_door.hpp>
#include <body_control_interfaces/srv/unlock_door.hpp>
#include <body_control_interfaces/srv/set_headlight_mode.hpp>
#include <body_control_interfaces/srv/start_diagnostic.hpp>
#include <body_control_interfaces/srv/get_speed.hpp>
#include <body_control_interfaces/msg/light_status.hpp>

/**
 * 业务逻辑节点
 * 
 * 功能：
 *   - 订阅按键事件、车速、车门状态
 *   - 实现六大场景，调用对应的原子服务
 */
class BusinessLogicNode : public rclcpp::Node
{
public:
    BusinessLogicNode();
    ~BusinessLogicNode() = default;

private:
    void button1_short_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr msg);
    void button1_long_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr msg);
    void button2_short_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr msg);
    void button2_double_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr msg);
    void button2_long_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr msg);
    void speed_callback(const std_msgs::msg::Float32::SharedPtr msg);
    void door_callback(const body_control_interfaces::msg::DoorStatus::SharedPtr msg);
    void check_speed_warning();

    // 场景实现
    void welcome_mode();
    void safety_mode();
    void night_mode();
    void hazard_mode();
    void diagnostic_mode();

    // 辅助
    void set_door_alert(bool active);

    rclcpp::Subscription<body_control_interfaces::msg::ButtonEvent>::SharedPtr btn1_short_sub_;
    rclcpp::Subscription<body_control_interfaces::msg::ButtonEvent>::SharedPtr btn1_long_sub_;
    rclcpp::Subscription<body_control_interfaces::msg::ButtonEvent>::SharedPtr btn2_short_sub_;
    rclcpp::Subscription<body_control_interfaces::msg::ButtonEvent>::SharedPtr btn2_double_sub_;
    rclcpp::Subscription<body_control_interfaces::msg::ButtonEvent>::SharedPtr btn2_long_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
    rclcpp::Subscription<body_control_interfaces::msg::DoorStatus>::SharedPtr door_sub_;

    // 维护当前灯光模式（由车灯服务发布的 LightStatus 消息更新）
    uint8_t current_headlight_mode_ = 0;  // 0=关闭, 1=近光, 2=双闪, 3=诊断
    rclcpp::Subscription<body_control_interfaces::msg::LightStatus>::SharedPtr light_status_sub_;
    void light_status_callback(const body_control_interfaces::msg::LightStatus::SharedPtr msg);

    rclcpp::Client<body_control_interfaces::srv::LockDoor>::SharedPtr lock_client_;
    rclcpp::Client<body_control_interfaces::srv::UnlockDoor>::SharedPtr unlock_client_;
    rclcpp::Client<body_control_interfaces::srv::SetHeadlightMode>::SharedPtr light_client_;
    rclcpp::Client<body_control_interfaces::srv::StartDiagnostic>::SharedPtr diag_client_;
    rclcpp::Client<body_control_interfaces::srv::GetSpeed>::SharedPtr speed_client_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr door_alert_pub_;

    float current_speed_ = 0.0;
    body_control_interfaces::msg::DoorStatus door_status_;
    bool warning_active_ = false;
    rclcpp::TimerBase::SharedPtr warning_timer_;
};

#endif  // BUSINESS_LOGIC_NODE_HPP_