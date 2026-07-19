#ifndef CAN_DRIVER_NODE_HPP_
#define CAN_DRIVER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <can_msgs/msg/frame.hpp>
#include <string>
#include <thread>
#include <atomic>

/**
 * CAN驱动节点
 * 
 * 功能：
 *   - 接收 CAN 帧并发布到 /can_rx 话题
 *   - 订阅 /can_tx 话题，发送 CAN 帧
 */
class CanDriverNode : public rclcpp::Node
{
public:
    CanDriverNode();
    ~CanDriverNode();

private:
    void init_socket();
    void rx_loop();
    void tx_callback(const can_msgs::msg::Frame::SharedPtr msg);

    int sock_;
    std::string interface_;
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr can_rx_pub_;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr can_tx_sub_;
    std::thread rx_thread_;
    std::atomic<bool> running_{true};
};

#endif  // CAN_DRIVER_NODE_HPP_