#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <ros2_can_interface/srv/can_send.hpp>
#include <ros2_can_interface/msg/can_frame.hpp>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>
#include <thread>
#include <atomic>

class CanNode : public rclcpp::Node
{
public:
    CanNode() : Node("can_node")
    {
        // 声明参数：CAN接口名称（默认can0）
        this->declare_parameter<std::string>("can_interface", "can0");
        std::string can_interface = this->get_parameter("can_interface").as_string();

        // 初始化SocketCAN
        if (!initSocketCan(can_interface)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize SocketCAN. Exiting.");
            rclcpp::shutdown();
            return;
        }

        // 创建发送服务
        srv_ = this->create_service<ros2_can_interface::srv::CanSend>(
            "can_send",
            std::bind(&CanNode::handle_send, this, std::placeholders::_1, std::placeholders::_2));

        // 创建接收话题发布者
        rx_pub_ = this->create_publisher<ros2_can_interface::msg::CanFrame>("can_rx", 10);

        // 启动接收线程
        rx_thread_ = std::thread(&CanNode::receiveLoop, this);

        RCLCPP_INFO(this->get_logger(), "CAN node started on interface %s", can_interface.c_str());
    }

    ~CanNode()
    {
        running_ = false;
        if (rx_thread_.joinable()) {
            rx_thread_.join();
        }
        if (socket_ >= 0) {
            close(socket_);
        }
    }

private:
    int socket_ = -1;
    std::atomic<bool> running_{true};
    std::thread rx_thread_;
    rclcpp::Service<ros2_can_interface::srv::CanSend>::SharedPtr srv_;
    rclcpp::Publisher<ros2_can_interface::msg::CanFrame>::SharedPtr rx_pub_;

    bool initSocketCan(const std::string& interface)
    {
        // 创建socket
        socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (socket_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Socket creation failed: %s", strerror(errno));
            return false;
        }

        // 指定can设备
        struct ifreq ifr;
        std::strcpy(ifr.ifr_name, interface.c_str());
        if (ioctl(socket_, SIOCGIFINDEX, &ifr) < 0) {
            RCLCPP_ERROR(this->get_logger(), "ioctl SIOCGIFINDEX failed: %s", strerror(errno));
            close(socket_);
            return false;
        }

        // 绑定socket
        struct sockaddr_can addr;
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(socket_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Bind failed: %s", strerror(errno));
            close(socket_);
            return false;
        }

        return true;
    }

    void handle_send(const std::shared_ptr<ros2_can_interface::srv::CanSend::Request> req,
                     std::shared_ptr<ros2_can_interface::srv::CanSend::Response> res)
    {
        struct can_frame frame;
        std::memset(&frame, 0, sizeof(frame));

        // 设置CAN ID（考虑扩展帧和远程帧标志）
        if (req->is_extended) {
            frame.can_id = req->id | CAN_EFF_FLAG;
        } else {
            frame.can_id = req->id & CAN_SFF_MASK;
        }
        if (req->is_remote) {
            frame.can_id |= CAN_RTR_FLAG;
        }

        // 设置数据长度和数据
        frame.can_dlc = req->dlc > 8 ? 8 : req->dlc;
        std::memcpy(frame.data, req->data.data(), frame.can_dlc);

        // 发送
        int nbytes = write(socket_, &frame, sizeof(frame));
        if (nbytes != sizeof(frame)) {
            res->success = false;
            res->message = "Send failed: " + std::string(strerror(errno));
            RCLCPP_ERROR(this->get_logger(), "Send error: %s", strerror(errno));
        } else {
            res->success = true;
            res->message = "Frame sent successfully";
            RCLCPP_DEBUG(this->get_logger(), "Sent CAN frame ID: 0x%X", req->id);
        }
    }

    void receiveLoop()
    {
        struct can_frame frame;
        while (running_ && rclcpp::ok()) {
            int nbytes = read(socket_, &frame, sizeof(frame));
            if (nbytes < 0) {
                if (errno == EINTR) continue; // 被信号中断，继续
                RCLCPP_ERROR(this->get_logger(), "Read error: %s", strerror(errno));
                break;
            }
            if (nbytes < sizeof(struct can_frame)) {
                RCLCPP_WARN(this->get_logger(), "Incomplete CAN frame received");
                continue;
            }

            // 转换为ROS消息并发布
            ros2_can_interface::msg::CanFrame msg;
            msg.id = frame.can_id & CAN_EFF_MASK; // 提取ID，忽略标志位
            msg.dlc = frame.can_dlc;
            std::memcpy(msg.data.data(), frame.data, msg.dlc);
            msg.is_extended = (frame.can_id & CAN_EFF_FLAG) != 0;
            msg.is_remote = (frame.can_id & CAN_RTR_FLAG) != 0;

            rx_pub_->publish(msg);
            RCLCPP_DEBUG(this->get_logger(), "Received CAN frame ID: 0x%X", msg.id);
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CanNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}