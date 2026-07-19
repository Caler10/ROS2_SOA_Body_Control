#include "body_control_cpp/can_driver_node.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>
#include <memory>

CanDriverNode::CanDriverNode() : Node("can_driver_node")
{
    interface_ = this->declare_parameter<std::string>("interface", "can0");
    try {
        init_socket();
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize CAN: %s", e.what());
        rclcpp::shutdown();
        return;
    }

    can_rx_pub_ = this->create_publisher<can_msgs::msg::Frame>("/can_rx", 10);
    can_tx_sub_ = this->create_subscription<can_msgs::msg::Frame>(
        "/can_tx", 10, std::bind(&CanDriverNode::tx_callback, this, std::placeholders::_1));

    rx_thread_ = std::thread(&CanDriverNode::rx_loop, this);
    RCLCPP_INFO(this->get_logger(), "CAN Driver Node started on %s", interface_.c_str());
}

CanDriverNode::~CanDriverNode()
{
    running_ = false;
    if (rx_thread_.joinable()) rx_thread_.join();
    if (sock_ >= 0) close(sock_);
}

void CanDriverNode::init_socket()
{
    sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_ < 0) throw std::runtime_error("Failed to create CAN socket");

    struct ifreq ifr;
    std::strcpy(ifr.ifr_name, interface_.c_str());
    if (ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
        close(sock_);
        throw std::runtime_error("Failed to get interface index for " + interface_);
    }

    struct sockaddr_can addr;
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sock_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        close(sock_);
        throw std::runtime_error("Failed to bind to " + interface_);
    }
}

void CanDriverNode::rx_loop()
{
    struct can_frame frame;
    while (running_) {
        ssize_t nbytes = read(sock_, &frame, sizeof(frame));
        if (nbytes < 0) {
            if (errno == EINTR && !running_) break;
            RCLCPP_ERROR(this->get_logger(), "CAN read error: %s", strerror(errno));
            break;
        }
        if (nbytes < static_cast<ssize_t>(sizeof(frame))) continue;

        auto msg = can_msgs::msg::Frame();
        msg.id = frame.can_id & 0x1FFFFFFF;
        msg.dlc = frame.can_dlc;
        std::memcpy(msg.data.data(), frame.data, msg.dlc);
        can_rx_pub_->publish(msg);
    }
}

void CanDriverNode::tx_callback(const can_msgs::msg::Frame::SharedPtr msg)
{
    struct can_frame frame;
    frame.can_id = msg->id;
    frame.can_dlc = msg->dlc;
    std::memcpy(frame.data, msg->data.data(), msg->dlc);
    ssize_t nbytes = write(sock_, &frame, sizeof(frame));
    if (nbytes != sizeof(frame)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to send CAN frame");
    }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CanDriverNode>());
    rclcpp::shutdown();
    return 0;
}