#ifndef GPIO_DRIVER_NODE_HPP_
#define GPIO_DRIVER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <body_control_interfaces/msg/led_control.hpp>
#include <gpiod.h>
#include <unordered_map>
#include <atomic>
#include <thread>
#include <string>

/**
 * GPIO驱动节点
 * 
 * 功能：
 *   - 读取两个按键的原始电平，发布 /button1_raw 和 /button2_raw 话题
 *   - 订阅 /led_control 话题，控制三个RGB LED的颜色
 * 
 * 支持模拟模式（simulate=true）：
 *   - 不初始化真实GPIO硬件
 *   - 按键输入通过订阅 /sim_button1_inject 和 /sim_button2_inject 话题注入
 *   - LED控制仅记录日志和发布 /led_state_feedback 话题（供测试验证）
 *   - 适用于无物理硬件的开发容器和CI环境
 * 
 * 引脚配置已在代码中硬编码（根据鲁班猫4硬件映射）
 */
class GpioDriverNode : public rclcpp::Node
{
public:
    GpioDriverNode();
    ~GpioDriverNode();

private:
    // 初始化芯片和引脚
    struct gpiod_chip* open_chip(const std::string& chip_path);
    void init_input_line(const std::string& chip_path, unsigned int offset,
                         const std::string& consumer);
    void init_output_line(const std::string& chip_path, unsigned int offset,
                          const std::string& consumer);
    void set_line_value(const std::string& chip_path, unsigned int offset, int value);

    // 轮询线程（真实模式）
    void polling_loop();

    // 话题回调
    void led_control_callback(const body_control_interfaces::msg::LEDControl::SharedPtr msg);

    // 模拟模式：按键注入回调
    void sim_button1_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void sim_button2_callback(const std_msgs::msg::Bool::SharedPtr msg);

    // 硬件常量
    static const std::string BUTTON1_CHIP;
    static const unsigned int BUTTON1_LINE;
    static const std::string BUTTON2_CHIP;
    static const unsigned int BUTTON2_LINE;

    static const std::string LED1_R_CHIP;
    static const unsigned int LED1_R_LINE;
    static const std::string LED1_G_CHIP;
    static const unsigned int LED1_G_LINE;
    static const std::string LED1_B_CHIP;
    static const unsigned int LED1_B_LINE;

    static const std::string LED2_R_CHIP;
    static const unsigned int LED2_R_LINE;
    static const std::string LED2_G_CHIP;
    static const unsigned int LED2_G_LINE;
    static const std::string LED2_B_CHIP;
    static const unsigned int LED2_B_LINE;

    static const std::string LED3_R_CHIP;
    static const unsigned int LED3_R_LINE;
    static const std::string LED3_G_CHIP;
    static const unsigned int LED3_G_LINE;
    static const std::string LED3_B_CHIP;
    static const unsigned int LED3_B_LINE;

    // 成员
    bool simulate_ = false;  // 模拟模式标志
    std::unordered_map<std::string, struct gpiod_chip*> chips_;
    struct gpiod_line* button1_line_ = nullptr;
    struct gpiod_line* button2_line_ = nullptr;

    struct LineInfo {
        struct gpiod_line* line;
        std::string chip_path;
        unsigned int offset;
    };
    std::unordered_map<std::string, LineInfo> lines_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr button1_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr button2_pub_;
    rclcpp::Publisher<body_control_interfaces::msg::LEDControl>::SharedPtr led_state_pub_;  // 模拟模式LED状态反馈
    rclcpp::Subscription<body_control_interfaces::msg::LEDControl>::SharedPtr led_control_sub_;

    // 模拟模式：按键注入订阅
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_button1_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_button2_sub_;

    std::thread polling_thread_;
    std::atomic<bool> running_{true};
};

#endif  // GPIO_DRIVER_NODE_HPP_
