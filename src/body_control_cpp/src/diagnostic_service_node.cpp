#include "body_control_cpp/diagnostic_service_node.hpp"

#include <functional>
#include <memory>

DiagnosticServiceNode::DiagnosticServiceNode() : Node("diagnostic_service_node")
{
    // 使用 callback group 以支持嵌套服务调用
    // 服务回调和客户端回调分属不同组，允许并发执行
    service_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    client_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    light_client_ = this->create_client<body_control_interfaces::srv::SetHeadlightMode>(
        "set_headlight_mode",
        rmw_qos_profile_services_default,
        client_cb_group_);
    can_tx_pub_ = this->create_publisher<can_msgs::msg::Frame>("/can_tx", 10);
    diag_srv_ = this->create_service<body_control_interfaces::srv::StartDiagnostic>(
        "start_diagnostic",
        std::bind(&DiagnosticServiceNode::handle_start_diagnostic,
                  this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_cb_group_);

    // ========== 动态服务注册 ==========
    register_client_ = this->create_client<body_control_interfaces::srv::RegisterService>(
        "register_service", rmw_qos_profile_services_default, client_cb_group_);

    auto reg_req = std::make_shared<body_control_interfaces::srv::RegisterService::Request>();
    reg_req->service_name = "diagnostic_service";
    reg_req->service_type = "DiagnosticService";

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

    // 心跳客户端 + 定时器
    heartbeat_client_ = this->create_client<body_control_interfaces::srv::Heartbeat>(
        "heartbeat", rmw_qos_profile_services_default, client_cb_group_);
    heartbeat_timer_ = this->create_wall_timer(std::chrono::seconds(2),
        [this]() {
            if (!heartbeat_client_->service_is_ready()) {
                return;  // 非阻塞检查
            }
            auto req = std::make_shared<body_control_interfaces::srv::Heartbeat::Request>();
            req->service_name = "diagnostic_service";
            heartbeat_client_->async_send_request(req);
        });

    RCLCPP_INFO(this->get_logger(), "Diagnostic Service Node started");
}

void DiagnosticServiceNode::handle_start_diagnostic(
    const std::shared_ptr<body_control_interfaces::srv::StartDiagnostic::Request> req,
    std::shared_ptr<body_control_interfaces::srv::StartDiagnostic::Response> res)
{
    (void)req;

    // 1. 调用灯光服务设置诊断模式（嵌套服务调用）
    if (!light_client_->service_is_ready()) {
        res->success = false;
        res->message = "Light service not available";
        return;
    }

    auto light_req = std::make_shared<body_control_interfaces::srv::SetHeadlightMode::Request>();
    light_req->mode = 3; // 诊断闪烁
    auto light_future = light_client_->async_send_request(light_req);

    // 在 MultiThreadedExecutor 下，此 wait_for 不会死锁
    if (light_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
        res->success = false;
        res->message = "Light service timeout";
        return;
    }
    auto light_res = light_future.get();
    if (!light_res->success) {
        res->success = false;
        res->message = "Light service failed: " + light_res->message;
        return;
    }

    // 2. 发送诊断请求帧 (UDS)
    auto frame = can_msgs::msg::Frame();
    frame.id = 0x7DF;
    frame.dlc = 8;
    frame.data = {0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    can_tx_pub_->publish(frame);

    res->success = true;
    res->message = "Diagnostic started";
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DiagnosticServiceNode>();
    // 使用多线程执行器，允许嵌套服务调用
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
