# JetAcker - Jetson Orin NX

English | [中文](README_cn.md)

## Product Overview

JetAcker is a fully open-source, ROS-based Ackermann steering robot designed for autonomous driving research, SLAM navigation, and AI applications. Built with an Ackermann steering mechanism — the same principle used in real automobiles — it provides an authentic autonomous driving development experience.

**Jetson Orin NX Edition** features the high-performance NVIDIA Jetson Orin NX (8GB/16GB) with ROS2 Humble pre-installed, delivering the most powerful AI computing capabilities in the JetAcker lineup for demanding robotics and AI research applications.

### Hardware Highlights

- **Ackermann Steering Mechanism**: Authentic car-like steering for autonomous driving research
- **Lidar Options**: Support for A1, A2, G4, S2L, LD14P lidars
- **3D Depth Camera**: AstraPro/AstraProPlus for 3D vision applications
- **Microphone Array**: 6-microphone array for voice interaction
- **7-inch Touch Display**: Direct interaction and visualization
- **High-capacity Battery**: 11.1V 6000mAh lithium battery

### Software Features

- ROS2 Humble environment
- SLAM mapping (Gmapping, Cartographer, Hector)
- Autonomous navigation with Nav2
- AI frameworks: YOLO, MediaPipe
- Large Language Model integration (v2025)
- Voice interaction and natural language processing

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Product Page**: [https://www.hiwonder.com/products/jetacker](https://www.hiwonder.com/products/jetacker)
- **Official Documentation**: [https://docs.hiwonder.com/projects/JetAcker/en/latest/](https://docs.hiwonder.com/projects/JetAcker/en/latest/)
- **Technical Support**: support@hiwonder.com

## Repository Structure

```
JetAcker-JetsonOrinNX/
├── v2024/                           # 2024 Version
│   ├── ROS2/
│   │   └── src/
│   │       ├── app/                 # Mobile app features
│   │       ├── driver/              # Hardware drivers
│   │       ├── slam/                # SLAM mapping
│   │       ├── navigation/          # Navigation
│   │       ├── peripherals/         # Peripherals
│   │       ├── example/             # Example code
│   │       ├── calibration/         # Calibration tools
│   │       ├── interfaces/          # ROS interfaces
│   │       ├── bringup/             # System bringup
│   │       ├── simulations/         # Gazebo simulation
│   │       ├── xf_mic_asr_offline/  # Voice interaction
│   │       └── xf_mic_asr_offline_msgs/
│   └── STM32/
│       └── RosRobotControllerMini/  # STM32 firmware
└── v2025/                           # 2025 Version
    └── src/
        ├── app/                     # Mobile app features
        ├── driver/                  # Hardware drivers
        ├── slam/                    # SLAM mapping
        ├── navigation/              # Navigation
        ├── peripherals/             # Peripherals
        ├── example/                 # Example code
        ├── calibration/             # Calibration tools
        ├── interfaces/              # ROS interfaces
        ├── bringup/                 # System bringup
        ├── simulations/             # Gazebo simulation
        ├── large_models/            # Large language models
        └── large_models_examples/   # LLM example code
```

## Getting Started

### Installation

Refer to the [official documentation](https://docs.hiwonder.com/) for detailed installation instructions.

### Quick Start

1. **Connect to the Robot**: Connect to Wi-Fi hotspot starting with "HW" (password: hiwonder)
2. **Access the System**: Use NoMachine for graphical remote access or SSH for command-line
3. **Explore Features**: Use mobile app "WonderAi" or run ROS2 nodes directly

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education
