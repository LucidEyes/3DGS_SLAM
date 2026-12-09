# 部署目录导航

本地 Ubuntu 24.04 使用 ROS 2 Jazzy + Gazebo Harmonic + TurtleBot4 Simulator；服务器 Ubuntu 22.04 使用 RoboStack Humble + MonoGS + UniDepth。详细步骤见 [双端在线 SLAM 部署操作手册](../docs/双端在线SLAM部署操作手册.md)。

目录先按运行端划分，再按用途划分：

```text
deployment/
├── local/                     # 本地 Jazzy
│   ├── env/activate.sh        # 每个本地 ROS 终端激活
│   ├── install/               # 可选的旧 Humble 环境清单
│   ├── run/                   # TurtleBot4 仿真、相机发布
│   ├── test/                  # 本机 Jazzy/Humble 跨版本联通检查
│   └── config/                # 本机 Zenoh、MonoGS RViz 配置
├── server/                    # 服务器 Humble
│   ├── env/activate.sh        # 每个服务器 ROS 终端激活
│   ├── install/               # 安装入口、依赖锁定、模型及运行时下载
│   ├── run/                   # SLAM、桥接、基准测试和 GPU 空闲监控
│   ├── test/                  # 环境检查、SLAM 冒烟和 CPU 回归测试
│   └── config/                # 服务器 Zenoh 配置
└── shared/                    # 两端共用
    ├── install/               # 固定版本 Zenoh 桥接器安装
    ├── test/                  # 隔离 DDS 域的桥接检查
    └── config/                # CycloneDDS 回环单播配置
```

`test/` 用于验证安装及回归检查；正式性能测量和后台监控放在 `server/run/`。所有命令示例都从项目根目录执行。环境脚本用 `source`，其他 Shell 入口用 `bash`。

## 常用入口

| 操作 | 入口 |
|---|---|
| 本机激活 Jazzy | `source deployment/local/env/activate.sh` |
| 安装两端 Zenoh | `python3 deployment/shared/install/install_bridge.py` |
| 本机启动仿真（默认 `maze`） | `bash deployment/local/run/turtlebot4.sh sim rviz:=true` |
| 本机 MonoGS RViz | `bash deployment/local/run/turtlebot4.sh rviz` |
| 本机发布 USB 相机 | `python3 deployment/local/run/camera.py --device 0` |
| 本机桥接器 | `.deployment/bin/zenoh-bridge-ros2dds -c deployment/local/config/zenoh.json5` |
| 服务器安装 | `bash deployment/server/install/install.sh` |
| 服务器激活 Humble | `source deployment/server/env/activate.sh` |
| 服务器桥接器 | `bash deployment/server/run/start.sh bridge` |
| 服务器 SLAM | `bash deployment/server/run/start.sh slam` |
| 服务器依赖检查 | `python deployment/server/test/check_environment.py` |
| 服务器 SLAM 冒烟 | `python deployment/server/test/check_slam.py` |
| 隔离域 Zenoh 检查 | `python deployment/shared/test/check_bridge.py` |
| 本机跨版本 Zenoh 检查 | `python3 deployment/local/test/check_cross_distro_bridge.py` |
| 服务器性能测量 | `bash deployment/server/run/run_benchmark.sh --gpu-uuid GPU-实际UUID` |
| GPU 空闲监控 | `python3 deployment/server/run/watch_blackwell.py --status` |

运行 ROS 节点或桥接器前，先 source 对应端的环境脚本。服务器 SLAM 和性能测量前选择已分配给自己的 GPU；图形程序只在本地图形桌面运行。跨版本测试需要本机已有旧 Humble Conda 环境，日常 Jazzy 仿真不需要它。

## 迁移说明

旧的 `deployment/activate.sh` 改为 `deployment/server/env/activate.sh`，`deployment/activate_jazzy.sh` 改为 `deployment/local/env/activate.sh`。旧平铺入口已移到上述目录，不提供旧路径包装脚本。SSH 隧道命令不变；同步服务器时应同步整个 `deployment/`，并更新自己的终端命令或调度任务路径。

源码在 `deployment/`，运行产物继续写入项目根目录的 `.deployment/`；Conda 环境继续位于 `.envs/gs-humble`。本次重构不移动已有模型、日志、地图或基准报告。
