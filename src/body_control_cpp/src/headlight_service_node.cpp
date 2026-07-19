#include "body_control_cpp/headlight_service_node.hpp"

#include <functional>
#include <memory>
#include <chrono>

HeadlightServiceNode::HeadlightServiceNode() : Node("headlight_service_node")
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

    srv_ = this->create_service<body_control_interfaces::srv::SetHeadlightMode>(
        "set_headlight_mode",
        std::bind(&HeadlightServiceNode::handle_set_mode, this, std::placeholders::_1, std::placeholders::_2));

    status_pub_ = this->create_publisher<body_control_interfaces::msg::LightStatus>("/headlight_status", qos);
    led_pub_ = this->create_publisher<body_control_interfaces::msg::LEDControl>("/led_control", qos);

    // 初始关闭
    set_leds(false, false, false);
    publish_status();

    // ========== 动态服务注册 ==========
    // 1. 创建注册服务客户端
    register_client_ = this->create_client<body_control_interfaces::srv::RegisterService>("register_service");

    // 2. 构建注册请求
    auto reg_req = std::make_shared<body_control_interfaces::srv::RegisterService::Request>();
    reg_req->service_name = "light_service";
    reg_req->service_type = "LightService";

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
            req->service_name = "light_service";
            heartbeat_client_->async_send_request(req);
        });
    
    RCLCPP_INFO(this->get_logger(), "Headlight Service Node started");
}

void HeadlightServiceNode::handle_set_mode(
    const std::shared_ptr<body_control_interfaces::srv::SetHeadlightMode::Request> req,
    std::shared_ptr<body_control_interfaces::srv::SetHeadlightMode::Response> res)
{
    current_mode_ = req->mode;
    stop_flashing();

    switch (current_mode_) {
        case 0: // 关闭
            set_leds(false, false, false);
            break;
        case 1: // 近光（白色常亮）
            set_leds(true, true, true);
            break;
        case 2: // 双闪
            start_hazard();
            break;
        case 3: // 诊断闪烁（红色）
            start_diagnostic();
            break;
        default:
            res->success = false;
            res->message = "Invalid mode";
            return;
    }
    publish_status();
    res->success = true;
    res->message = "OK";
}

void HeadlightServiceNode::set_leds(bool red, bool green, bool blue)
{
    auto msg = body_control_interfaces::msg::LEDControl();
    // LED1 和 LED2 同时控制
    for (int id : {1, 2}) {
        msg.led_id = id;
        msg.red = red;
        msg.green = green;
        msg.blue = blue;
        led_pub_->publish(msg);
    }
}

void HeadlightServiceNode::start_hazard()
{
    hazard_state_ = true;
    set_leds(true, true, true);
    hazard_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
        [this]() {
            hazard_state_ = !hazard_state_;
            set_leds(hazard_state_, hazard_state_, hazard_state_);
        });
}

void HeadlightServiceNode::start_diagnostic()
{
    diag_state_ = true;
    set_leds(true, false, false);
    diag_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(200),
        [this]() {
            diag_state_ = !diag_state_;
            set_leds(diag_state_, false, false);
        });
}

void HeadlightServiceNode::stop_flashing()
{
    if (hazard_timer_) hazard_timer_->cancel();
    if (diag_timer_) diag_timer_->cancel();
    hazard_timer_.reset();
    diag_timer_.reset();
}

void HeadlightServiceNode::publish_status()
{
    auto msg = body_control_interfaces::msg::LightStatus();
    msg.mode = current_mode_;
    msg.timestamp = this->now();
    status_pub_->publish(msg);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HeadlightServiceNode>());
    rclcpp::shutdown();
    return 0;
}