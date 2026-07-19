#ifndef SERVICE_REGISTRY_NODE_HPP_
#define SERVICE_REGISTRY_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <body_control_interfaces/srv/register_service.hpp>
#include <body_control_interfaces/srv/heartbeat.hpp>
#include <body_control_interfaces/srv/discover_service.hpp>
#include <body_control_interfaces/msg/service_status.hpp>

#include <map>
#include <string>

/**
 * 动态服务注册中心节点
 * 
 * 功能：
 *   - 维护服务注册表，记录服务名称、类型、最后心跳时间、可用性
 *   - 提供 register_service 服务供服务节点注册
 *   - 提供 heartbeat 服务供服务节点上报存活状态
 *   - 提供 discover_service 服务供消费者查询服务
 *   - 定期发布 /service_status 话题，广播服务状态
 *   - 定期检查心跳超时，自动标记失效服务
 */
class ServiceRegistryNode : public rclcpp::Node
{
public:
    ServiceRegistryNode();
    ~ServiceRegistryNode() = default;

private:
    struct ServiceRecord {
        std::string service_type;
        rclcpp::Time last_heartbeat;
        bool available;
    };

    // 服务处理函数
    void handle_register(
        const std::shared_ptr<body_control_interfaces::srv::RegisterService::Request> req,
        std::shared_ptr<body_control_interfaces::srv::RegisterService::Response> res);
    void handle_heartbeat(
        const std::shared_ptr<body_control_interfaces::srv::Heartbeat::Request> req,
        std::shared_ptr<body_control_interfaces::srv::Heartbeat::Response> res);
    void handle_discover(
        const std::shared_ptr<body_control_interfaces::srv::DiscoverService::Request> req,
        std::shared_ptr<body_control_interfaces::srv::DiscoverService::Response> res);

    // 定时任务
    void cleanup_timeout();
    void publish_status();

    // 服务注册表
    std::map<std::string, ServiceRecord> services_;

    // ROS 服务端
    rclcpp::Service<body_control_interfaces::srv::RegisterService>::SharedPtr register_srv_;
    rclcpp::Service<body_control_interfaces::srv::Heartbeat>::SharedPtr heartbeat_srv_;
    rclcpp::Service<body_control_interfaces::srv::DiscoverService>::SharedPtr discover_srv_;

    // 发布者
    rclcpp::Publisher<body_control_interfaces::msg::ServiceStatus>::SharedPtr status_pub_;

    // 定时器
    rclcpp::TimerBase::SharedPtr cleanup_timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;
};

#endif  // SERVICE_REGISTRY_NODE_HPP_