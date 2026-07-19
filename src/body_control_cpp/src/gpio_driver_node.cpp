#include "body_control_cpp/gpio_driver_node.hpp"

#include <cstring>
#include <chrono>
#include <thread>

// ========== 硬件引脚常量（真实模式使用） ==========
const std::string GpioDriverNode::BUTTON1_CHIP = "/dev/gpiochip3";
const unsigned int GpioDriverNode::BUTTON1_LINE = 26;   // GPIO3_D2
const std::string GpioDriverNode::BUTTON2_CHIP = "/dev/gpiochip3";
const unsigned int GpioDriverNode::BUTTON2_LINE = 28;   // GPIO3_D4

const std::string GpioDriverNode::LED1_R_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED1_R_LINE = 8;     // GPIO1_B0
const std::string GpioDriverNode::LED1_G_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED1_G_LINE = 7;     // GPIO1_A7
const std::string GpioDriverNode::LED1_B_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED1_B_LINE = 30;    // GPIO1_D6

const std::string GpioDriverNode::LED2_R_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED2_R_LINE = 31;    // GPIO1_D7
const std::string GpioDriverNode::LED2_G_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED2_G_LINE = 13;    // GPIO1_B5
const std::string GpioDriverNode::LED2_B_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED2_B_LINE = 12;    // GPIO1_B4

const std::string GpioDriverNode::LED3_R_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED3_R_LINE = 11;    // GPIO1_B3
const std::string GpioDriverNode::LED3_G_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED3_G_LINE = 9;     // GPIO1_B1
const std::string GpioDriverNode::LED3_B_CHIP = "/dev/gpiochip1";
const unsigned int GpioDriverNode::LED3_B_LINE = 10;    // GPIO1_B2

// ========== 节点实现 ==========

GpioDriverNode::GpioDriverNode() : Node("gpio_driver_node")
{
    // 声明并获取 simulate 参数
    this->declare_parameter("simulate", false);
    simulate_ = this->get_parameter("simulate").as_bool();

    // 创建发布者
    button1_pub_ = this->create_publisher<std_msgs::msg::Bool>("/button1_raw", 10);
    button2_pub_ = this->create_publisher<std_msgs::msg::Bool>("/button2_raw", 10);

    // 创建订阅者（LED控制）
    led_control_sub_ = this->create_subscription<body_control_interfaces::msg::LEDControl>(
        "/led_control", 10,
        std::bind(&GpioDriverNode::led_control_callback, this, std::placeholders::_1));

    if (simulate_) {
        // ===== 模拟模式 =====
        RCLCPP_INFO(this->get_logger(), "GPIO Driver Node starting in SIMULATE mode");

        // LED状态反馈话题（供测试脚本验证LED控制是否正确）
        led_state_pub_ = this->create_publisher<body_control_interfaces::msg::LEDControl>(
            "/led_state_feedback", 10);

        // 按键注入订阅：测试脚本通过这些话题注入模拟按键信号
        sim_button1_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/sim_button1_inject", 10,
            std::bind(&GpioDriverNode::sim_button1_callback, this, std::placeholders::_1));
        sim_button2_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/sim_button2_inject", 10,
            std::bind(&GpioDriverNode::sim_button2_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "GPIO Driver Node started (simulate mode)");
    } else {
        // ===== 真实硬件模式 =====
        RCLCPP_INFO(this->get_logger(), "GPIO Driver Node starting in REAL hardware mode");

        // 初始化按键（输入）
        init_input_line(BUTTON1_CHIP, BUTTON1_LINE, "button1");
        init_input_line(BUTTON2_CHIP, BUTTON2_LINE, "button2");

        // 初始化 LED 引脚（输出）
        init_output_line(LED1_R_CHIP, LED1_R_LINE, "led1_r");
        init_output_line(LED1_G_CHIP, LED1_G_LINE, "led1_g");
        init_output_line(LED1_B_CHIP, LED1_B_LINE, "led1_b");
        init_output_line(LED2_R_CHIP, LED2_R_LINE, "led2_r");
        init_output_line(LED2_G_CHIP, LED2_G_LINE, "led2_g");
        init_output_line(LED2_B_CHIP, LED2_B_LINE, "led2_b");
        init_output_line(LED3_R_CHIP, LED3_R_LINE, "led3_r");
        init_output_line(LED3_G_CHIP, LED3_G_LINE, "led3_g");
        init_output_line(LED3_B_CHIP, LED3_B_LINE, "led3_b");

        // 启动轮询线程
        polling_thread_ = std::thread(&GpioDriverNode::polling_loop, this);

        RCLCPP_INFO(this->get_logger(), "GPIO Driver Node started (real hardware mode)");
    }
}

GpioDriverNode::~GpioDriverNode()
{
    running_ = false;
    if (polling_thread_.joinable()) polling_thread_.join();

    // 释放资源（仅真实模式下有分配）
    for (auto& pair : lines_) {
        if (pair.second.line) gpiod_line_release(pair.second.line);
    }
    for (auto& pair : chips_) {
        gpiod_chip_close(pair.second);
    }
}

// ---------- 模拟模式：按键注入回调 ----------
void GpioDriverNode::sim_button1_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    // 将注入信号直接转发为 /button1_raw
    button1_pub_->publish(*msg);
}

void GpioDriverNode::sim_button2_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    // 将注入信号直接转发为 /button2_raw
    button2_pub_->publish(*msg);
}

// ---------- 辅助函数 ----------
struct gpiod_chip* GpioDriverNode::open_chip(const std::string& chip_path)
{
    auto it = chips_.find(chip_path);
    if (it != chips_.end()) return it->second;

    struct gpiod_chip* chip = gpiod_chip_open(chip_path.c_str());
    if (!chip) {
        throw std::runtime_error("Failed to open chip: " + chip_path);
    }
    chips_[chip_path] = chip;
    return chip;
}

void GpioDriverNode::init_input_line(const std::string& chip_path,
                                     unsigned int offset,
                                     const std::string& consumer)
{
    struct gpiod_chip* chip = open_chip(chip_path);
    struct gpiod_line* line = gpiod_chip_get_line(chip, offset);
    if (!line) {
        throw std::runtime_error("Failed to get line " + std::to_string(offset) +
                                 " from " + chip_path);
    }
    int ret = gpiod_line_request_input(line, consumer.c_str());
    if (ret < 0) {
        throw std::runtime_error("Failed to request input for line " +
                                 std::to_string(offset));
    }
    std::string key = chip_path + ":" + std::to_string(offset);
    lines_[key] = {line, chip_path, offset};
    // 存储到成员变量（方便后续读取）
    if (chip_path == BUTTON1_CHIP && offset == BUTTON1_LINE) button1_line_ = line;
    if (chip_path == BUTTON2_CHIP && offset == BUTTON2_LINE) button2_line_ = line;
}

void GpioDriverNode::init_output_line(const std::string& chip_path,
                                      unsigned int offset,
                                      const std::string& consumer)
{
    struct gpiod_chip* chip = open_chip(chip_path);
    struct gpiod_line* line = gpiod_chip_get_line(chip, offset);
    if (!line) {
        RCLCPP_ERROR(this->get_logger(), "Failed to get line %s:%d", chip_path.c_str(), offset);
        return;
    }
    int ret = gpiod_line_request_output(line, consumer.c_str(), 0);
    if (ret < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to request output for line %s:%d",
                     chip_path.c_str(), offset);
        return;
    }
    std::string key = chip_path + ":" + std::to_string(offset);
    lines_[key] = {line, chip_path, offset};
}

void GpioDriverNode::set_line_value(const std::string& chip_path,
                                    unsigned int offset,
                                    int value)
{
    std::string key = chip_path + ":" + std::to_string(offset);
    auto it = lines_.find(key);
    if (it == lines_.end()) {
        RCLCPP_WARN(this->get_logger(), "Line %s not found", key.c_str());
        return;
    }
    gpiod_line_set_value(it->second.line, value);
}

// ---------- 轮询线程（仅真实模式使用） ----------
void GpioDriverNode::polling_loop()
{
    int last_val1 = -1, last_val2 = -1;
    while (running_) {
        int val1 = gpiod_line_get_value(button1_line_);
        int val2 = gpiod_line_get_value(button2_line_);
        if (val1 != last_val1) {
            auto msg = std_msgs::msg::Bool();
            msg.data = (val1 == 1);
            button1_pub_->publish(msg);
            last_val1 = val1;
        }
        if (val2 != last_val2) {
            auto msg = std_msgs::msg::Bool();
            msg.data = (val2 == 1);
            button2_pub_->publish(msg);
            last_val2 = val2;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

// ---------- LED控制回调 ----------
void GpioDriverNode::led_control_callback(
    const body_control_interfaces::msg::LEDControl::SharedPtr msg)
{
    if (simulate_) {
        // 模拟模式：不操作GPIO，发布LED状态反馈供测试验证
        RCLCPP_DEBUG(this->get_logger(), "LED%d: R=%d G=%d B=%d (simulated)",
                     msg->led_id, msg->red, msg->green, msg->blue);
        if (led_state_pub_) {
            led_state_pub_->publish(*msg);
        }
        return;
    }

    // 真实模式：操作GPIO引脚
    try {
        switch (msg->led_id) {
            case 1:
                set_line_value(LED1_R_CHIP, LED1_R_LINE, msg->red ? 1 : 0);
                set_line_value(LED1_G_CHIP, LED1_G_LINE, msg->green ? 1 : 0);
                set_line_value(LED1_B_CHIP, LED1_B_LINE, msg->blue ? 1 : 0);
                break;
            case 2:
                set_line_value(LED2_R_CHIP, LED2_R_LINE, msg->red ? 1 : 0);
                set_line_value(LED2_G_CHIP, LED2_G_LINE, msg->green ? 1 : 0);
                set_line_value(LED2_B_CHIP, LED2_B_LINE, msg->blue ? 1 : 0);
                break;
            case 3:
                set_line_value(LED3_R_CHIP, LED3_R_LINE, msg->red ? 1 : 0);
                set_line_value(LED3_G_CHIP, LED3_G_LINE, msg->green ? 1 : 0);
                set_line_value(LED3_B_CHIP, LED3_B_LINE, msg->blue ? 1 : 0);
                break;
            default:
                RCLCPP_WARN(this->get_logger(), "Invalid LED ID: %d", msg->led_id);
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set LED: %s", e.what());
    }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GpioDriverNode>());
    rclcpp::shutdown();
    return 0;
}
