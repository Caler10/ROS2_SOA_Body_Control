#ifndef LATENCY_ECHO_NODE_HPP_
#define LATENCY_ECHO_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <body_control_interfaces/msg/latency_test.hpp>

/**
 * Latency Echo Node (延迟回弹节点)
 *
 * Purpose: High-precision echo node for ping-pong latency measurement.
 * Subscribes to /latency_ping, immediately republishes to /latency_pong
 * without modifying send_time, enabling round-trip latency calculation.
 *
 * Implemented in C++ for minimal echo delay.
 * Supports configurable QoS via ROS2 parameters.
 */
class LatencyEchoNode : public rclcpp::Node
{
public:
    LatencyEchoNode();
    ~LatencyEchoNode() = default;

private:
    void ping_callback(const body_control_interfaces::msg::LatencyTest::SharedPtr msg);

    rclcpp::Subscription<body_control_interfaces::msg::LatencyTest>::SharedPtr ping_sub_;
    rclcpp::Publisher<body_control_interfaces::msg::LatencyTest>::SharedPtr pong_pub_;
};

#endif  // LATENCY_ECHO_NODE_HPP_
