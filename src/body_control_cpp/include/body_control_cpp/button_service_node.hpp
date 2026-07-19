#ifndef BUTTON_SERVICE_NODE_HPP_
#define BUTTON_SERVICE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <body_control_interfaces/msg/button_event.hpp>
#include <body_control_interfaces/srv/register_service.hpp>
#include <body_control_interfaces/srv/heartbeat.hpp>
#include <chrono>

/**
 * 按键服务节点
 * 
 * 功能：
 *   - 订阅 /button1_raw 和 /button2_raw 原始电平
 *   - 检测短按（<1s）、长按（≥1s）、双击（两次短按间隔<0.5s）
 *   - 发布对应事件话题：/button1_short, /button1_long, /button1_double 等
 */
class ButtonServiceNode : public rclcpp::Node
{
public:
    ButtonServiceNode();
    ~ButtonServiceNode() = default;

private:
    void button1_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void button2_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void process_buttons();

    // 状态机变量
    rclcpp::Time button1_press_start_;
    rclcpp::Time button2_press_start_;
    int button1_click_count_ = 0;
    int button2_click_count_ = 0;
    rclcpp::Time last_button1_click_time_;
    rclcpp::Time last_button2_click_time_;
    bool button1_long_triggered_ = false;
    bool button2_long_triggered_ = false;
    bool last_button1_state_ = false;
    bool last_button2_state_ = false;

    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr button1_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr button2_sub_;
    rclcpp::Publisher<body_control_interfaces::msg::ButtonEvent>::SharedPtr button1_short_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::ButtonEvent>::SharedPtr button1_long_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::ButtonEvent>::SharedPtr button1_double_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::ButtonEvent>::SharedPtr button2_short_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::ButtonEvent>::SharedPtr button2_long_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::ButtonEvent>::SharedPtr button2_double_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 动态注册相关
    rclcpp::Client<body_control_interfaces::srv::RegisterService>::SharedPtr register_client_;
    rclcpp::Client<body_control_interfaces::srv::Heartbeat>::SharedPtr heartbeat_client_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

#endif  // BUTTON_SERVICE_NODE_HPP_