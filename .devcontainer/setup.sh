#!/bin/bash
set -e

export DEBIAN_FRONTEND=noninteractive

# 1. 基础系统工具
apt-get update
apt-get install -y curl gnupg lsb-release sudo git vim kmod iproute2 python3-pip

# 2. 添加 ROS2 源
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null

apt-get update

# 3. 安装 ROS2 基础和 C++ 开发工具
apt-get install -y ros-humble-ros-base \
                   ros-humble-rmw-cyclonedds-cpp\
                   python3-colcon-common-extensions \
                   python3-rosdep \
                   build-essential \
                   cmake \
                   python3-pip

# 4. 安装项目特定依赖
#    a) GPIO 相关: 开发库 + 命令行工具
apt-get install -y libgpiod-dev gpiod
#    b) SocketCAN 相关: 系统库 + 工具 + ROS2 官方包
apt-get install -y libsocketcan-dev can-utils ros-humble-ros2-socketcan
#    c) 如果你需要使用 marti_can_msgs (另一种 CAN 消息格式，可选)
# apt-get install -y ros-humble-marti-can-msgs

# 5. 清理缓存
rm -rf /var/lib/apt/lists/*

# 6. 初始化 rosdep
rosdep init
rosdep update

# 7. 设置环境变量
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
# 设置 ROS 域名，便于跨主机通信（可自定义）
echo "export ROS_DOMAIN_ID=24" >> ~/.bashrc
# 明确指定使用 Cyclone DDS
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc

# # 8. 创建虚拟硬件环境（需要特权模式）
# #    a) 加载虚拟 GPIO 驱动（创建一个 16 引脚的芯片）
# modprobe gpio-mockup gpio_mockup_ranges=-1,16 || echo "警告：无法加载 gpio-mockup，请检查容器是否以特权模式运行。"
# #    b) 加载虚拟 CAN 驱动（创建一个虚拟接口 vcan0）
# modprobe vcan || echo "警告：无法加载 vcan 模块。"
# ip link add dev vcan0 type vcan 2>/dev/null || echo "虚拟接口 vcan0 已存在或创建失败。"
# ip link set up vcan0

echo "========================================="
echo "开发容器初始化完成！"
echo "虚拟硬件状态："
gpiodetect || echo "gpiodetect 失败，请检查 GPIO 模块。"
ip addr show vcan0 || echo "vcan0 接口未就绪。"
echo "========================================="