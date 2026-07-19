#include "body_control_cpp/latency_echo_node.hpp"

LatencyEchoNode::LatencyEchoNode() : Node("latency_echo_node")
{
    // Declare QoS parameters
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

    // Create subscriber and publisher with matching QoS
    pong_pub_ = this->create_publisher<body_control_interfaces::msg::LatencyTest>(
        "/latency_pong", qos);

    ping_sub_ = this->create_subscription<body_control_interfaces::msg::LatencyTest>(
        "/latency_ping", qos,
        std::bind(&LatencyEchoNode::ping_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Latency Echo Node started (QoS: %s, depth: %zu)",
                qos_reliability_str.c_str(), qos_depth);
}

void LatencyEchoNode::ping_callback(
    const body_control_interfaces::msg::LatencyTest::SharedPtr msg)
{
    // Immediately republish without modifying send_time
    // This minimizes echo delay for accurate RTT measurement
    pong_pub_->publish(*msg);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LatencyEchoNode>());
    rclcpp::shutdown();
    return 0;
}
