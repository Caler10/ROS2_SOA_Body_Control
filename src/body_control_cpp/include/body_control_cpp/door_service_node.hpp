#ifndef DOOR_SERVICE_NODE_HPP_
#define DOOR_SERVICE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <body_control_interfaces/msg/door_status.hpp>
#include <body_control_interfaces/srv/lock_door.hpp>
#include <body_control_interfaces/srv/unlock_door.hpp>
#include <body_control_interfaces/msg/led_control.hpp>
#include <body_control_interfaces/srv/register_service.hpp>
#include <body_control_interfaces/srv/heartbeat.hpp>
#include <can_msgs/msg/frame.hpp>

/**
 * 车门服务节点
 * 
 * 功能：
 *   - 软件模拟四门+后备箱锁止状态
 *   - 提供 lock_door / unlock_door 服务
 *   - 根据全锁状态发布 /led_control 控制 LED1 颜色（绿色=全锁，蓝色=未锁）
 *   - 订阅 /door_alert 话题，当收到 true 时使 LED1 红色闪烁（覆盖原有颜色），收到 false 恢复
 *   - 发布 /door_status 话题
 *   - 发送车门状态 CAN 帧（可选）
 */
class DoorServiceNode : public rclcpp::Node
{
public:
    DoorServiceNode();
    ~DoorServiceNode() = default;

private:
    void init_status();
    void update_led_color();
    bool set_lock_state(uint8_t position, bool locked);
    void handle_lock(const std::shared_ptr<body_control_interfaces::srv::LockDoor::Request> req,
                     std::shared_ptr<body_control_interfaces::srv::LockDoor::Response> res);
    void handle_unlock(const std::shared_ptr<body_control_interfaces::srv::UnlockDoor::Request> req,
                       std::shared_ptr<body_control_interfaces::srv::UnlockDoor::Response> res);
    void publish_status();
    void door_alert_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void start_alert_flash();
    void stop_alert_flash();

    body_control_interfaces::msg::DoorStatus status_;
    rclcpp::Service<body_control_interfaces::srv::LockDoor>::SharedPtr lock_srv_;
    rclcpp::Service<body_control_interfaces::srv::UnlockDoor>::SharedPtr unlock_srv_;
    rclcpp::Publisher<body_control_interfaces::msg::DoorStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::LEDControl>::SharedPtr led_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr door_alert_sub_;
    rclcpp::TimerBase::SharedPtr alert_timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    bool alert_active_ = false;
    bool alert_state_ = false;
    bool all_locked_ = true;

    // 动态注册相关
    rclcpp::Client<body_control_interfaces::srv::RegisterService>::SharedPtr register_client_;
    rclcpp::Client<body_control_interfaces::srv::Heartbeat>::SharedPtr heartbeat_client_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

#endif  // DOOR_SERVICE_NODE_HPP_