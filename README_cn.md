# JetAcker - Jetson Orin NX

[English](README.md) | 中文

## 产品概述

JetAcker是一个完全开源、基于ROS系统的阿克曼转向机器人，专为自动驾驶研究、SLAM导航和AI应用而设计。采用阿克曼转向机构——与真实汽车相同的原理——提供真实的自动驾驶开发体验。

**Jetson Orin NX版本**搭载高性能NVIDIA Jetson Orin NX（8GB/16GB），预装ROS2 Humble环境，在JetAcker系列中提供最强大的AI计算能力，适合高要求的机器人和AI研究应用。

### 硬件亮点

- **阿克曼转向机构**：真实的汽车式转向，适合自动驾驶研究
- **激光雷达选项**：支持A1、A2、G4、S2L、LD14P雷达
- **3D深度相机**：AstraPro/AstraProPlus用于3D视觉应用
- **麦克风阵列**：6路麦克风阵列用于语音交互
- **7寸触摸显示屏**：直接交互和可视化
- **大容量电池**：11.1V 6000mAh锂电池

### 软件特性

- ROS2 Humble环境
- SLAM建图（Gmapping、Cartographer、Hector）
- 基于Nav2的自主导航
- AI框架：YOLO、MediaPipe
- 大语言模型集成（v2025）
- 语音交互和自然语言处理

## 官方资源

### 幻尔科技官方

- **官方网站**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **产品页面**: [https://www.hiwonder.com/products/jetacker](https://www.hiwonder.com/products/jetacker)
- **官方文档**: [https://docs.hiwonder.com/projects/JetAcker/en/latest/](https://docs.hiwonder.com/projects/JetAcker/en/latest/)
- **技术支持**: support@hiwonder.com

## 仓库结构

```
JetAcker-JetsonOrinNX/
├── v2024/                           # 2024版本
│   ├── ROS2/
│   │   └── src/
│   │       ├── app/                 # 手机APP功能
│   │       ├── driver/              # 硬件驱动
│   │       ├── slam/                # SLAM建图
│   │       ├── navigation/          # 导航功能
│   │       ├── peripherals/         # 外设
│   │       ├── example/             # 示例代码
│   │       ├── calibration/         # 校准工具
│   │       ├── interfaces/          # ROS接口
│   │       ├── bringup/             # 系统启动
│   │       ├── simulations/         # Gazebo仿真
│   │       ├── xf_mic_asr_offline/  # 语音交互
│   │       └── xf_mic_asr_offline_msgs/
│   └── STM32/
│       └── RosRobotControllerMini/  # STM32固件
└── v2025/                           # 2025版本
    └── src/
        ├── app/                     # 手机APP功能
        ├── driver/                  # 硬件驱动
        ├── slam/                    # SLAM建图
        ├── navigation/              # 导航功能
        ├── peripherals/             # 外设
        ├── example/                 # 示例代码
        ├── calibration/             # 校准工具
        ├── interfaces/              # ROS接口
        ├── bringup/                 # 系统启动
        ├── simulations/             # Gazebo仿真
        ├── large_models/            # 大语言模型
        └── large_models_examples/   # 大模型示例代码
```

## 快速开始

### 安装

请参考[官方文档](https://docs.hiwonder.com/)获取详细安装说明。

### 快速入门

1. **连接机器人**：连接以"HW"开头的Wi-Fi热点（密码：hiwonder）
2. **访问系统**：使用NoMachine进行图形化远程访问或SSH命令行访问
3. **探索功能**：使用手机APP"WonderAi"或直接运行ROS2节点

## 社区与支持

- **GitHub Issues**: 报告问题和请求功能
- **邮件支持**: support@hiwonder.com

## 许可证

本项目开源，可用于教育和研究目的。

---

**幻尔科技** - 赋能机器人教育创新
