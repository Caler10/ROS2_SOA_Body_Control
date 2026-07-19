#include "body_control_cpp/door_service_node.hpp"

#include <functional>
#include <memory>
#include <chrono>

DoorServiceNode::DoorServiceNode() : Node("door_service_node")
{
    // Declare QoS parameters for configurable communication quality
    this->declare_parameter("qos_reliability", "reliable");
    this->declare_parameter("qos_history_depth", 10);

    auto qos_reliability_str = this->get_parameter("qos_reliability").as_string();
    auto qos_depth = static_cast<size_t>(this->get_parameter("qos_history_depth").as_int());

    rclcpp::QoS qos(qos_depth);
    if (qos_reliability_str == "best_effort") {
        qos.best_effort();
    } else {
        qos.reliable();
    }

    init_status();

    lock_srv_ = this->create_service<body_control_interfaces::srv::LockDoor>(
        "lock_door", std::bind(&DoorServiceNode::handle_lock, this, std::placeholders::_1, std::placeholders::_2));
    unlock_srv_ = this->create_service<body_control_interfaces::srv::UnlockDoor>(
        "unlock_door", std::bind(&DoorServiceNode::handle_unlock, this, std::placeholders::_1, std::placeholders::_2));

    status_pub_ = this->create_publisher<body_control_interfaces::msg::DoorStatus>("/door_status", qos);
    led_pub_ = this->create_publisher<body_control_interfaces::msg::LEDControl>("/led_control", qos);
    door_alert_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/door_alert", qos, std::bind(&DoorServiceNode::door_alert_callback, this, std::placeholders::_1));

    // 定时发布状态（100ms）
    status_timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                            std::bind(&DoorServiceNode::publish_status, this));

    update_led_color();

    // ========== 动态服务注册 ==========
    // 1. 创建注册服务客户端
    register_client_ = this->create_client<body_control_interfaces::srv::RegisterService>("register_service");

    // 2. 构建注册请求
    auto reg_req = std::make_shared<body_control_interfaces::srv::RegisterService::Request>();
    reg_req->service_name = "door_service";
    reg_req->service_type = "DoorService";

    // 3. 异步发送注册请求（可等待服务可用）
    while (!register_client_->wait_for_service(std::chrono::seconds(1))) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for register_service");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Waiting for register_service...");
    }
    register_client_->async_send_request(reg_req,
        [this](rclcpp::Client<body_control_interfaces::srv::RegisterService>::SharedFuture future) {
            auto res = future.get();
            if (res->success) {
                RCLCPP_INFO(this->get_logger(), "Registered with service registry");
            } else {
                RCLCPP_WARN(this->get_logger(), "Failed to register: %s", res->message.c_str());
            }
        });

    // 4. 创建心跳客户端
    heartbeat_client_ = this->create_client<body_control_interfaces::srv::Heartbeat>("heartbeat");

    // 5. 启动心跳定时器（周期 2 秒）
    heartbeat_timer_ = this->create_wall_timer(std::chrono::seconds(2),
        [this]() {
            // 非阻塞检查心跳服务是否就绪
            if (!heartbeat_client_->service_is_ready()) {
                RCLCPP_DEBUG(this->get_logger(), "Heartbeat service not ready, skipping");
                return;
            }
            auto req = std::make_shared<body_control_interfaces::srv::Heartbeat::Request>();
            req->service_name = "door_service";
            heartbeat_client_->async_send_request(req);
        });
    
    RCLCPP_INFO(this->get_logger(), "Door Service Node started");
}

void DoorServiceNode::init_status()
{
    status_.front_left_locked = true;
    status_.front_right_locked = true;
    status_.rear_left_locked = true;
    status_.rear_right_locked = true;
    status_.trunk_locked = true;
    status_.front_left_open = false;
    status_.front_right_open = false;
    status_.rear_left_open = false;
    status_.rear_right_open = false;
    status_.trunk_open = false;
    all_locked_ = true;
}

bool DoorServiceNode::set_lock_state(uint8_t position, bool locked)
{
    switch (position) {
        case 0:
            status_.front_left_locked = locked;
            status_.front_right_locked = locked;
            status_.rear_left_locked = locked;
            status_.rear_right_locked = locked;
            status_.trunk_locked = locked;
            break;
        case 1: status_.front_left_locked = locked; break;
        case 2: status_.front_right_locked = locked; break;
        case 3: status_.rear_left_locked = locked; break;
        case 4: status_.rear_right_locked = locked; break;
        case 5: status_.trunk_locked = locked; break;
        default: return false;
    }
    all_locked_ = status_.front_left_locked && status_.front_right_locked &&
                  status_.rear_left_locked && status_.rear_right_locked &&
                  status_.trunk_locked;
    return true;
}

void DoorServiceNode::update_led_color()
{
    if (alert_active_) return; // 告警闪烁时不允许覆盖
    auto msg = body_control_interfaces::msg::LEDControl();
    msg.led_id = 3;
    if (all_locked_) {
        msg.red = false; msg.green = true; msg.blue = false; // 绿色
    } else {
        msg.red = false; msg.green = false; msg.blue = true; // 蓝色
    }
    led_pub_->publish(msg);
}

void DoorServiceNode::handle_lock(
    const std::shared_ptr<body_control_interfaces::srv::LockDoor::Request> req,
    std::shared_ptr<body_control_interfaces::srv::LockDoor::Response> res)
{
    bool success = set_lock_state(req->position, true);
    if (success) {
        update_led_color();
        publish_status();
    }
    res->success = success;
    res->message = success ? "Locked" : "Invalid position";
}

void DoorServiceNode::handle_unlock(
    const std::shared_ptr<body_control_interfaces::srv::UnlockDoor::Request> req,
    std::shared_ptr<body_control_interfaces::srv::UnlockDoor::Response> res)
{
    bool success = set_lock_state(req->position, false);
    if (success) {
        update_led_color();
        publish_status();
    }
    res->success = success;
    res->message = success ? "Unlocked" : "Invalid position";
}

void DoorServiceNode::publish_status()
{
    status_pub_->publish(status_);
}

void DoorServiceNode::door_alert_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    if (msg->data) {
        if (!alert_active_) {
            alert_active_ = true;
            start_alert_flash();
        }
    } else {
        if (alert_active_) {
            alert_active_ = false;
            stop_alert_flash();
            update_led_color(); // 恢复颜色
        }
    }
}

void DoorServiceNode::start_alert_flash()
{
    if (alert_timer_) alert_timer_->cancel();
    alert_state_ = true;
    alert_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
        [this]() {
            alert_state_ = !alert_state_;
            auto msg = body_control_interfaces::msg::LEDControl();
            msg.led_id = 3;
            msg.red = alert_state_;
            msg.green = false;
            msg.blue = false;
            led_pub_->publish(msg);
        });
}

void DoorServiceNode::stop_alert_flash()
{
    if (alert_timer_) {
        alert_timer_->cancel();
        alert_timer_.reset();
    }
    // 关闭LED1（待 update_led_color 恢复）
    auto msg = body_control_interfaces::msg::LEDControl();
    msg.led_id = 3;
    msg.red = false; msg.green = false; msg.blue = false;
    led_pub_->publish(msg);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DoorServiceNode>());
    rclcpp::shutdown();
    return 0;
}