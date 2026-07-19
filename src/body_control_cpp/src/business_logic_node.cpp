#include "body_control_cpp/business_logic_node.hpp"

#include <functional>
#include <memory>
#include <chrono>

BusinessLogicNode::BusinessLogicNode() : Node("business_logic_node")
{
    // 订阅按键事件
    btn1_short_sub_ = this->create_subscription<body_control_interfaces::msg::ButtonEvent>(
        "/button1_short", 10, std::bind(&BusinessLogicNode::button1_short_callback, this, std::placeholders::_1));
    btn1_long_sub_ = this->create_subscription<body_control_interfaces::msg::ButtonEvent>(
        "/button1_long", 10, std::bind(&BusinessLogicNode::button1_long_callback, this, std::placeholders::_1));
    btn2_short_sub_ = this->create_subscription<body_control_interfaces::msg::ButtonEvent>(
        "/button2_short", 10, std::bind(&BusinessLogicNode::button2_short_callback, this, std::placeholders::_1));
    btn2_double_sub_ = this->create_subscription<body_control_interfaces::msg::ButtonEvent>(
        "/button2_double", 10, std::bind(&BusinessLogicNode::button2_double_callback, this, std::placeholders::_1));
    btn2_long_sub_ = this->create_subscription<body_control_interfaces::msg::ButtonEvent>(
        "/button2_long", 10, std::bind(&BusinessLogicNode::button2_long_callback, this, std::placeholders::_1));

    // 订阅灯光状态（用于场景判断和状态维护）
    light_status_sub_ = this->create_subscription<body_control_interfaces::msg::LightStatus>(
    "/headlight_status", 10,
    std::bind(&BusinessLogicNode::light_status_callback, this, std::placeholders::_1));

    // 订阅车速和车门状态
    speed_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/vehicle_speed", 10, std::bind(&BusinessLogicNode::speed_callback, this, std::placeholders::_1));
    door_sub_ = this->create_subscription<body_control_interfaces::msg::DoorStatus>(
        "/door_status", 10, std::bind(&BusinessLogicNode::door_callback, this, std::placeholders::_1));

    // 创建服务客户端
    lock_client_ = this->create_client<body_control_interfaces::srv::LockDoor>("lock_door");
    unlock_client_ = this->create_client<body_control_interfaces::srv::UnlockDoor>("unlock_door");
    light_client_ = this->create_client<body_control_interfaces::srv::SetHeadlightMode>("set_headlight_mode");
    diag_client_ = this->create_client<body_control_interfaces::srv::StartDiagnostic>("start_diagnostic");
    speed_client_ = this->create_client<body_control_interfaces::srv::GetSpeed>("get_speed");

    // 发布者：用于触发车门告警
    door_alert_pub_ = this->create_publisher<std_msgs::msg::Bool>("/door_alert", 10);

    RCLCPP_INFO(this->get_logger(), "Business Logic Node started");
}

// ---------- 场景实现 ----------
void BusinessLogicNode::welcome_mode()
{
    auto req = std::make_shared<body_control_interfaces::srv::UnlockDoor::Request>();
    req->position = 0; // 全部车门
    unlock_client_->async_send_request(req);
    RCLCPP_INFO(this->get_logger(), "Welcome mode: all doors unlocked");
    // 注意：LED3 颜色由车门服务自动更新，无需额外操作
}

void BusinessLogicNode::safety_mode()
{
    auto req = std::make_shared<body_control_interfaces::srv::LockDoor::Request>();
    req->position = 0;
    lock_client_->async_send_request(req);
    RCLCPP_INFO(this->get_logger(), "Safety mode: all doors locked");
}

void BusinessLogicNode::night_mode()
{
    uint8_t target_mode;
    if (current_headlight_mode_ != 0) {
        target_mode = 0;   // 当前是近光，关闭
        RCLCPP_INFO(this->get_logger(), "Night mode: turning off low beam");
    } else {
        target_mode = 1;   // 当前不是近光，开启近光
        RCLCPP_INFO(this->get_logger(), "Night mode: low beam on");
    }
    auto req = std::make_shared<body_control_interfaces::srv::SetHeadlightMode::Request>();
    req->mode = target_mode;
    light_client_->async_send_request(req);
}

void BusinessLogicNode::hazard_mode()
{
    auto req = std::make_shared<body_control_interfaces::srv::SetHeadlightMode::Request>();
    req->mode = 2; // 双闪
    light_client_->async_send_request(req);
    RCLCPP_INFO(this->get_logger(), "Hazard mode: hazard lights on");
}

void BusinessLogicNode::diagnostic_mode()
{
    auto req = std::make_shared<body_control_interfaces::srv::StartDiagnostic::Request>();
    diag_client_->async_send_request(req);
    RCLCPP_INFO(this->get_logger(), "Diagnostic mode requested");
}

// ---------- 按键回调 ----------
void BusinessLogicNode::button1_short_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr)
{
    welcome_mode();
}
void BusinessLogicNode::button1_long_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr)
{
    safety_mode();
}
void BusinessLogicNode::button2_short_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr)
{
    night_mode();
}
void BusinessLogicNode::button2_double_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr)
{
    hazard_mode();
}
void BusinessLogicNode::button2_long_callback(const body_control_interfaces::msg::ButtonEvent::SharedPtr)
{
    diagnostic_mode();
}

// ---------- 灯光状态更新回调 ----------
void BusinessLogicNode::light_status_callback(
    const body_control_interfaces::msg::LightStatus::SharedPtr msg)
{
    current_headlight_mode_ = msg->mode;
}

// ---------- 车速告警 ----------
void BusinessLogicNode::speed_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
    current_speed_ = msg->data;
    check_speed_warning();
}
void BusinessLogicNode::door_callback(const body_control_interfaces::msg::DoorStatus::SharedPtr msg)
{
    door_status_ = *msg;
    check_speed_warning();
}
void BusinessLogicNode::check_speed_warning()
{
    bool any_unlocked = !(door_status_.front_left_locked && door_status_.front_right_locked &&
                          door_status_.rear_left_locked && door_status_.rear_right_locked &&
                          door_status_.trunk_locked);
    bool speed_high = (current_speed_ > 5.0);
    if (speed_high && any_unlocked) {
        if (!warning_active_) {
            warning_active_ = true;
            set_door_alert(true);
            RCLCPP_WARN(this->get_logger(), "Speed warning triggered at %.1f km/h", current_speed_);
        }
    } else {
        if (warning_active_) {
            warning_active_ = false;
            set_door_alert(false);
        }
    }
}
void BusinessLogicNode::set_door_alert(bool active)
{
    auto msg = std_msgs::msg::Bool();
    msg.data = active;
    door_alert_pub_->publish(msg);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BusinessLogicNode>());
    rclcpp::shutdown();
    return 0;
}