#ifndef DIAGNOSTIC_SERVICE_NODE_HPP_
#define DIAGNOSTIC_SERVICE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <body_control_interfaces/srv/start_diagnostic.hpp>
#include <body_control_interfaces/srv/set_headlight_mode.hpp>
#include <body_control_interfaces/srv/register_service.hpp>
#include <body_control_interfaces/srv/heartbeat.hpp>
#include <can_msgs/msg/frame.hpp>

/**
 * 诊断服务节点
 *
 * 功能：
 *   - 提供 start_diagnostic 服务，触发诊断模式
 *   - 内部调用灯光服务设置诊断闪烁，并发送 UDS 诊断请求帧
 *
 * 架构要点：
 *   - 使用 MultiThreadedExecutor + CallbackGroup 解决嵌套服务调用死锁
 *   - 服务回调与客户端回调分属不同 callback group
 */
class DiagnosticServiceNode : public rclcpp::Node
{
public:
    DiagnosticServiceNode();
    ~DiagnosticServiceNode() = default;

private:
    void handle_start_diagnostic(
        const std::shared_ptr<body_control_interfaces::srv::StartDiagnostic::Request> req,
        std::shared_ptr<body_control_interfaces::srv::StartDiagnostic::Response> res);

    // Callback groups for concurrent execution
    rclcpp::CallbackGroup::SharedPtr service_cb_group_;
    rclcpp::CallbackGroup::SharedPtr client_cb_group_;

    rclcpp::Client<body_control_interfaces::srv::SetHeadlightMode>::SharedPtr light_client_;
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_tx_pub_;
    rclcpp::Service<body_control_interfaces::srv::StartDiagnostic>::SharedPtr diag_srv_;

    // 动态注册相关
    rclcpp::Client<body_control_interfaces::srv::RegisterService>::SharedPtr register_client_;
    rclcpp::Client<body_control_interfaces::srv::Heartbeat>::SharedPtr heartbeat_client_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

#endif  // DIAGNOSTIC_SERVICE_NODE_HPP_
