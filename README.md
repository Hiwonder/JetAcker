# JetAcker - Jetson Nano

English | [中文](README_cn.md)

## Product Overview

JetAcker is a fully open-source, ROS-based Ackermann steering robot designed for autonomous driving research, SLAM navigation, and AI applications. Built with an Ackermann steering mechanism — the same principle used in real automobiles — it provides an authentic autonomous driving development experience.

**Jetson Nano Edition** supports both ROS1 Melodic and ROS2 Humble environments, making it ideal for robotics education and development.

### Hardware Highlights

- **Ackermann Steering Mechanism**: Authentic car-like steering for autonomous driving research
- **Lidar Options**: Support for A1, A2, G4, S2L, LD14P lidars
- **3D Depth Camera**: AstraPro/AstraProPlus for 3D vision applications
- **Microphone Array**: 6-microphone array for voice interaction
- **7-inch Touch Display**: Direct interaction and visualization
- **High-capacity Battery**: 11.1V 6000mAh lithium battery

### Software Features

- ROS1 Melodic and ROS2 Humble support
- SLAM mapping (Gmapping, Cartographer, Hector)
- Autonomous navigation with path planning
- AI frameworks: YOLO, MediaPipe
- Voice interaction and natural language processing

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Product Page**: [https://www.hiwonder.com/products/jetacker](https://www.hiwonder.com/products/jetacker)
- **Official Documentation**: [https://docs.hiwonder.com/projects/JetAcker/en/latest/](https://docs.hiwonder.com/projects/JetAcker/en/latest/)
- **Technical Support**: support@hiwonder.com

## Repository Structure

```
JetAcker-JetsonNano/
├── ROS1/                    # ROS1 Melodic Source Code
│   └── src/
│       ├── hiwonder_app/           # Mobile app features
│       ├── hiwonder_driver/        # Hardware drivers
│       ├── hiwonder_slam/          # SLAM mapping
│       ├── hiwonder_navigation/    # Navigation
│       ├── hiwonder_peripherals/   # Peripherals
│       └── third_party/            # Third-party packages
├── ROS2/                    # ROS2 Humble Source Code
│   └── src/
│       ├── app/                    # Mobile app features
│       ├── driver/                 # Hardware drivers
│       ├── slam/                   # SLAM mapping
│       ├── navigation/             # Navigation
│       ├── peripherals/            # Peripherals
│       └── example/                # Example code
└── JetAcker/                # Configuration Files
```

## Getting Started

### Installation

Refer to the [official documentation](https://docs.hiwonder.com/) for detailed installation instructions.

### Quick Start

1. **Connect to the Robot**: Connect to Wi-Fi hotspot starting with "HW" (password: hiwonder)
2. **Access the System**: Use NoMachine for graphical remote access or SSH for command-line
3. **Explore Features**: Use mobile app "WonderAi" or run ROS nodes directly

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education
