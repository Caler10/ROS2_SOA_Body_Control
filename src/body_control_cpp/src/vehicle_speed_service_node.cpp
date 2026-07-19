#include "body_control_cpp/vehicle_speed_service_node.hpp"

#include <functional>

VehicleSpeedServiceNode::VehicleSpeedServiceNode() : Node("vehicle_speed_service_node")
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

    can_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "/can_rx", qos, std::bind(&VehicleSpeedServiceNode::can_callback, this, std::placeholders::_1));
    speed_pub_ = this->create_publisher<std_msgs::msg::Float32>("/vehicle_speed", qos);
    speed_srv_ = this->create_service<body_control_interfaces::srv::GetSpeed>(
        "get_speed", std::bind(&VehicleSpeedServiceNode::handle_get_speed, this, std::placeholders::_1, std::placeholders::_2));

    // ========== 动态服务注册 ==========
    // 1. 创建注册服务客户端
    register_client_ = this->create_client<body_control_interfaces::srv::RegisterService>("register_service");

    // 2. 构建注册请求
    auto reg_req = std::make_shared<body_control_interfaces::srv::RegisterService::Request>();
    reg_req->service_name = "vehicle_speed_service";
    reg_req->service_type = "VehicleSpeedService";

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
            req->service_name = "vehicle_speed_service";
            heartbeat_client_->async_send_request(req);
        });

    RCLCPP_INFO(this->get_logger(), "Vehicle Speed Service Node started");
}

void VehicleSpeedServiceNode::can_callback(const can_msgs::msg::Frame::SharedPtr msg)
{
    if (msg->id == 0x100 && msg->dlc >= 1) {
        current_speed_ = static_cast<float>(msg->data[0]);
        auto speed_msg = std_msgs::msg::Float32();
        speed_msg.data = current_speed_;
        speed_pub_->publish(speed_msg);
        RCLCPP_DEBUG(this->get_logger(), "Speed: %.1f km/h", current_speed_);
    }
}

void VehicleSpeedServiceNode::handle_get_speed(
    const std::shared_ptr<body_control_interfaces::srv::GetSpeed::Request> req,
    std::shared_ptr<body_control_interfaces::srv::GetSpeed::Response> res)
{
    res->speed = current_speed_;
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VehicleSpeedServiceNode>());
    rclcpp::shutdown();
    return 0;
}