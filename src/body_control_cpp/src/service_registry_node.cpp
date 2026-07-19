#include "body_control_cpp/service_registry_node.hpp"

#include <functional>

ServiceRegistryNode::ServiceRegistryNode() : Node("service_registry_node")
{
    // 创建服务
    // 使用 std::placeholders::_1 和 std::placeholders::_2
    register_srv_ = this->create_service<body_control_interfaces::srv::RegisterService>(
        "register_service",
        std::bind(&ServiceRegistryNode::handle_register, this,
                  std::placeholders::_1, std::placeholders::_2));
    heartbeat_srv_ = this->create_service<body_control_interfaces::srv::Heartbeat>(
        "heartbeat",
        std::bind(&ServiceRegistryNode::handle_heartbeat, this,
                  std::placeholders::_1, std::placeholders::_2));
    discover_srv_ = this->create_service<body_control_interfaces::srv::DiscoverService>(
        "discover_service",
        std::bind(&ServiceRegistryNode::handle_discover, this,
                  std::placeholders::_1, std::placeholders::_2));

    // 创建状态发布者
    status_pub_ = this->create_publisher<body_control_interfaces::msg::ServiceStatus>("/service_status", 10);

    // 启动定时器：每秒发布一次状态，每2秒检查超时
    status_timer_ = this->create_wall_timer(std::chrono::seconds(1),
                                            std::bind(&ServiceRegistryNode::publish_status, this));
    cleanup_timer_ = this->create_wall_timer(std::chrono::seconds(2),
                                             std::bind(&ServiceRegistryNode::cleanup_timeout, this));

    RCLCPP_INFO(this->get_logger(), "Dynamic Service Registry Node started");
}

void ServiceRegistryNode::handle_register(
    const std::shared_ptr<body_control_interfaces::srv::RegisterService::Request> req,
    std::shared_ptr<body_control_interfaces::srv::RegisterService::Response> res)
{
    auto it = services_.find(req->service_name);
    if (it != services_.end()) {
        // 如果已存在，更新信息（视为重新注册）
        it->second.service_type = req->service_type;
        it->second.last_heartbeat = this->now();
        it->second.available = true;
        res->success = true;
        res->message = "Service re-registered";
        RCLCPP_INFO(this->get_logger(), "Service re-registered: %s (%s)", 
                    req->service_name.c_str(), req->service_type.c_str());
    } else {
        // 新服务
        services_[req->service_name] = {
            req->service_type,
            this->now(),
            true
        };
        res->success = true;
        res->message = "Registered";
        RCLCPP_INFO(this->get_logger(), "Service registered: %s (%s)", 
                    req->service_name.c_str(), req->service_type.c_str());
    }
}

void ServiceRegistryNode::handle_heartbeat(
    const std::shared_ptr<body_control_interfaces::srv::Heartbeat::Request> req,
    std::shared_ptr<body_control_interfaces::srv::Heartbeat::Response> res)
{
    auto it = services_.find(req->service_name);
    if (it == services_.end()) {
        res->success = false;
        return;
    }
    it->second.last_heartbeat = this->now();
    it->second.available = true;
    res->success = true;
}

void ServiceRegistryNode::handle_discover(
    const std::shared_ptr<body_control_interfaces::srv::DiscoverService::Request> req,
    std::shared_ptr<body_control_interfaces::srv::DiscoverService::Response> res)
{
    auto it = services_.find(req->service_name);
    if (it != services_.end() && it->second.available) {
        res->available = true;
        res->service_info = it->second.service_type + ":available";
    } else {
        res->available = false;
        res->service_info = "";
    }
}

void ServiceRegistryNode::cleanup_timeout()
{
    auto now = this->now();
    for (auto& [name, record] : services_) {
        if ((now - record.last_heartbeat).seconds() > 10.0) {
            if (record.available) {
                record.available = false;
                RCLCPP_WARN(this->get_logger(), "Service %s timeout, marked unavailable", name.c_str());
            }
        }
    }
}

void ServiceRegistryNode::publish_status()
{
    auto now = this->now();
    for (const auto& [name, record] : services_) {
        auto msg = body_control_interfaces::msg::ServiceStatus();
        msg.service_name = name;
        msg.service_type = record.service_type;
        msg.available = record.available;
        // 转换 rclcpp::Time 到 builtin_interfaces::msg::Time
        auto ns = record.last_heartbeat.nanoseconds();
        msg.last_heartbeat.sec = static_cast<int32_t>(ns / 1000000000ull);
        msg.last_heartbeat.nanosec = static_cast<uint32_t>(ns % 1000000000ull);
        status_pub_->publish(msg);
    }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ServiceRegistryNode>());
    rclcpp::shutdown();
    return 0;
}