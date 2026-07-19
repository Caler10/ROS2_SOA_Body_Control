#include "body_control_cpp/button_service_node.hpp"

#include <functional>

ButtonServiceNode::ButtonServiceNode() : Node("button_service_node")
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

    // 订阅原始按键
    button1_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/button1_raw", qos, std::bind(&ButtonServiceNode::button1_callback, this, std::placeholders::_1));
    button2_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/button2_raw", qos, std::bind(&ButtonServiceNode::button2_callback, this, std::placeholders::_1));

    // 创建事件发布者（使用 ButtonEvent.msg 作为标记）
    button1_short_pub_ = this->create_publisher<body_control_interfaces::msg::ButtonEvent>("/button1_short", qos);
    button1_long_pub_ = this->create_publisher<body_control_interfaces::msg::ButtonEvent>("/button1_long", qos);
    button1_double_pub_ = this->create_publisher<body_control_interfaces::msg::ButtonEvent>("/button1_double", qos);
    button2_short_pub_ = this->create_publisher<body_control_interfaces::msg::ButtonEvent>("/button2_short", qos);
    button2_long_pub_ = this->create_publisher<body_control_interfaces::msg::ButtonEvent>("/button2_long", qos);
    button2_double_pub_ = this->create_publisher<body_control_interfaces::msg::ButtonEvent>("/button2_double", qos);

    // 启动定时器处理双击和长按（每 50ms 检查）
    timer_ = this->create_wall_timer(std::chrono::milliseconds(50),
                                     std::bind(&ButtonServiceNode::process_buttons, this));

    // ========== 动态服务注册 ==========
    // 1. 创建注册服务客户端
    register_client_ = this->create_client<body_control_interfaces::srv::RegisterService>("register_service");

    // 2. 构建注册请求
    auto reg_req = std::make_shared<body_control_interfaces::srv::RegisterService::Request>();
    reg_req->service_name = "button_service";
    reg_req->service_type = "ButtonService";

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
            req->service_name = "button_service";
            heartbeat_client_->async_send_request(req);
        });

    RCLCPP_INFO(this->get_logger(), "Button Service Node started");
}

void ButtonServiceNode::button1_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    bool pressed = msg->data;
    if (pressed && !last_button1_state_) {
        button1_press_start_ = this->now();
        button1_long_triggered_ = false;
    } else if (!pressed && last_button1_state_) {
        auto press_duration = (this->now() - button1_press_start_).seconds();
        if (press_duration < 0.05) return; // 消抖
        if (press_duration >= 1.0) {
            button1_long_triggered_ = true; // 长按将在定时器中处理
        } else {
            button1_click_count_++;
            last_button1_click_time_ = this->now();
        }
    }
    last_button1_state_ = pressed;
}

void ButtonServiceNode::button2_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    bool pressed = msg->data;
    if (pressed && !last_button2_state_) {
        button2_press_start_ = this->now();
        button2_long_triggered_ = false;
    } else if (!pressed && last_button2_state_) {
        auto press_duration = (this->now() - button2_press_start_).seconds();
        if (press_duration < 0.05) return;
        if (press_duration >= 1.0) {
            button2_long_triggered_ = true;
        } else {
            button2_click_count_++;
            last_button2_click_time_ = this->now();
        }
    }
    last_button2_state_ = pressed;
}

void ButtonServiceNode::process_buttons()
{
    auto now = this->now();

    // 按键1长按（实时检测）
    if (last_button1_state_) {
        auto press_duration = (now - button1_press_start_).seconds();
        if (press_duration >= 1.0 && !button1_long_triggered_) {
            button1_long_pub_->publish(body_control_interfaces::msg::ButtonEvent());
            button1_long_triggered_ = true;
        }
    }

    // 按键2长按
    if (last_button2_state_) {
        auto press_duration = (now - button2_press_start_).seconds();
        if (press_duration >= 1.0 && !button2_long_triggered_) {
            button2_long_pub_->publish(body_control_interfaces::msg::ButtonEvent());
            button2_long_triggered_ = true;
        }
    }

    // 按键1短按/双击（基于松开后的计数）
    if (button1_click_count_ > 0 && (now - last_button1_click_time_).seconds() > 0.5) {
        if (button1_click_count_ == 1 && !button1_long_triggered_) {
            button1_short_pub_->publish(body_control_interfaces::msg::ButtonEvent());
        } else if (button1_click_count_ >= 2 && !button1_long_triggered_) {
            button1_double_pub_->publish(body_control_interfaces::msg::ButtonEvent());
        }
        button1_click_count_ = 0;
    }

    // 按键2短按/双击
    if (button2_click_count_ > 0 && (now - last_button2_click_time_).seconds() > 0.5) {
        if (button2_click_count_ == 1 && !button2_long_triggered_) {
            button2_short_pub_->publish(body_control_interfaces::msg::ButtonEvent());
        } else if (button2_click_count_ >= 2 && !button2_long_triggered_) {
            button2_double_pub_->publish(body_control_interfaces::msg::ButtonEvent());
        }
        button2_click_count_ = 0;
    }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ButtonServiceNode>());
    rclcpp::shutdown();
    return 0;
}