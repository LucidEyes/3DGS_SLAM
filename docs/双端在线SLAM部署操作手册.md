# 双端协同在线 SLAM 部署操作手册

适用项目：本仓库的 MonoGS + UniDepthV2 + ROS 2。服务器 Ubuntu 22.04，无显示器；本地 Ubuntu 24.04；两端可通过 SSH 连接。服务器使用项目内 RoboStack Humble，无需 sudo；本地原生安装 ROS 2 Jazzy + Gazebo Harmonic + TurtleBot4 Simulator，安装系统软件包需要 sudo。本地与服务器分别激活环境，不混用 ROS 发行版或 Conda 路径。

## 1. 目标与任务分配

本地运行 TurtleBot4 仿真（默认输入源）或相机采集、ROS 发布和 RViz；服务器运行深度估计、跟踪、3DGS 建图与优化，保存地图及轨迹。项目的跟踪前端也依赖 CUDA，因此整个 SLAM 算法运行在服务器。

```text
本地 TurtleBot4 / 相机 → Jazzy Image/CameraInfo/[Depth]
                  ↓ DDS（只使用本机回环接口）
             本地 Zenoh 桥接器
                  ⇅ TCP，经 SSH 隧道
             服务器 Zenoh 桥接器
                  ⇅ DDS（只使用本机回环接口）
             UniDepth + MonoGS
                  ↓ PointCloud2 / Path
             本地 RViz（经过同一条隧道返回）
```

RViz 显示点云与轨迹，不提供原版 Gaussian GUI 的全部渲染功能。SSH 隧道是双向的，只需要已有 SSH 端口；不需要开放公网 DDS/UDP 或 7447 端口。

## 2. 本部署使用的版本及目录

脚本按运行端分为 `deployment/local`、`deployment/server`、`deployment/shared`，再按 `env`、`install`、`run`、`test`、`config` 分类。入口索引见 [部署目录导航](../deployment/README.md)。

| 组件 | 配置 |
|---|---|
| 本地 ROS / 仿真 | 原生 ROS 2 Jazzy + Gazebo Harmonic + TurtleBot4 Simulator，Ubuntu 24.04 |
| 服务器 ROS | RoboStack Humble，Ubuntu 22.04 |
| 服务器 Python / NumPy | Python 3.12 / NumPy 1.26.4；本地使用系统 Jazzy 配套 Python |
| PyTorch / torchvision | 2.7.1+cu128 / 0.22.1+cu128，仅服务器 |
| CUDA 编译工具 | 服务器已有 `/usr/local/cuda-12.8` |
| GPU 编译架构 | Ada 8.9、Blackwell 12.0 |
| Zenoh ROS 2 bridge | 官方 1.4.0 GNU 构建，两端一致 |
| DDS | CycloneDDS，XML 指定回环接口及单播发现 |
| 默认 ROS_DOMAIN_ID | 42 |
| SSH 本地转发 | `127.0.0.1:17447` → 服务器 `127.0.0.1:7447` |

表中的服务器 Python 3.12 是本次实际求解的 RoboStack 环境版本。不要套用系统 apt 版 Humble 必须使用 Python 3.10 的限制，也不要把系统 ROS 环境 source 到此环境中。旧 `install.sh`、根目录旧 `environment.yml` 不用于本次部署。

服务器项目根目录是 `/nvme/cch/3DGS_SLAM`。下文服务器命令均使用此路径。本地示例目录是 `$HOME/3DGS_SLAM`，可自行替换。

| 路径（相对项目根目录） | 用途 |
|---|---|
| `.envs/gs-humble` | 服务器项目的独立 Conda 环境，本地原生仿真不需要 |
| `.deployment/bin` | 用户目录中的 Zenoh 二进制 |
| `.deployment/models` | 固定版本 UniDepth 权重 |
| `.deployment/unidepth-runtime` | 与权重架构匹配的官方 UniDepth V2 源码 |
| `.deployment/logs` | 安装和验收日志 |
| `.deployment/results` | 正式运行的地图、轨迹和配置 |
| `deployment/server/env/activate.sh` | 每个服务器 ROS 终端 source 的 Humble 环境脚本 |
| `deployment/local/env/activate.sh` | 每个本地 ROS 终端 source 的 Jazzy 环境脚本 |
| `deployment/local/run/turtlebot4.sh` | 本地原生仿真及 MonoGS RViz 入口 |

`.envs` 和 `.deployment` 已加入 Git 忽略列表。不要把服务器 Conda 环境复制到本地；本地只需系统 Jazzy 和用户目录内的 Zenoh 桥接器。

## 3. 服务器安装（不需要 sudo）

### 3.1 检查前提

```bash
cd /nvme/cch/3DGS_SLAM
source /nvme/cch/miniconda3/etc/profile.d/conda.sh
conda --version
nvidia-smi
/usr/local/cuda-12.8/bin/nvcc --version
df -h .
```

需要可用的用户 Conda、NVIDIA 驱动，以及 CUDA 12.8 编译工具。驱动已由服务器提供；项目安装不会重装驱动。环境、临时下载和模型预留至少 25 GB，安装完成后的实际占用以 `du -sh .envs .deployment` 为准。

### 3.2 安装环境和依赖

MonoGS 子模块使用项目 fork `https://github.com/Schrungry/MonoGS.git`，无窗口运行修改保存在 `codex/headless-slam-runtime` 分支，主仓库固定到相应提交。嵌套的 simple-knn 使用官方 `main`（`86710c2`），不需要本地补丁；Git 仍会按 MonoGS 记录的提交检出，保证部署版本一致。

首次检出或拉取本分支后，先同步子模块地址和版本：

```bash
git submodule sync --recursive
git submodule update --init --recursive
```

```bash
cd /nvme/cch/3DGS_SLAM
bash deployment/server/install/install.sh
```

安装脚本依次创建 RoboStack 环境、安装 PyTorch 和推理依赖、编译 CUDA 扩展、安装桥接器、下载模型，最后检查依赖并导出版本清单。已有项目环境不会被删除。脚本可重新执行，但重新编译会耗时。

若 Hugging Face 原站不可达，可以使用镜像传输相同的固定版本文件：

```bash
HF_ENDPOINT=https://hf-mirror.com bash deployment/server/install/install.sh
```

模型版本固定在 `deployment/server/install/download_model.py` 中；权重下载后按照仓库 LFS SHA256 校验，并生成 `download-manifest.json`。模型目录不包含 `.part` 文件且存在 `config.json`、`model.safetensors` 才表示下载完成。

项目内的 UniDepth 子模块来自 2024 年，与模型仓库当前公开的 V2 权重架构不匹配。本部署通过 `PYTHONPATH` 使用隔离下载的官方 V2 发布版源码（提交 `cd8b90de1f5ffac697a6d18f9cc21503c8278325`），保留原子模块不变，并严格加载匹配权重。安装脚本和源码清单记录在 `deployment/server/install/install_unidepth_runtime.py` 及运行目录的 `source-manifest.json`。

隔离运行时关闭了 V1 模型、旧 Nyström 层和三维评估模块的自动导入，避免为 V2 推理安装无关扩展。DINO attention 使用 PyTorch 自带实现。日志中的 `xFormers not available` 和缺少训练用 `extract_patches` 扩展的提示可以结合 `--depth` 推理检查判断。

未设置 `resolution_level` 时，UniDepth 按模型配置的默认像素范围缩放输入。部署补丁移除了该路径上每帧打印的 `self.resolution_level not set, using default bounds` 提示。已有部署可在项目根目录运行 `python3 deployment/server/install/install_unidepth_runtime.py` 更新运行时源码。

不要额外执行 `pip install -e UniDepth`：旧源码及其完整依赖约束不用于本部署。实际推理依赖由 `deployment/server/install/requirements-runtime.txt` 提供。

### 3.3 每个服务器终端激活环境

```bash
cd /nvme/cch/3DGS_SLAM
source deployment/server/env/activate.sh
which python
which ros2
which zenoh-bridge-ros2dds
```

`deployment/server/env/activate.sh` 会加载项目环境、源码路径、回环 DDS 配置和模型缓存目录，不修改 `.bashrc`。RoboStack 激活脚本读取部分未定义变量，不要在 source 前启用 `set -u`。

若以后使用其他用户安装的 CUDA 12.8，可在激活前设置 `CUDA_HOME`。CUDA 编译器、PyTorch CUDA 版本和 GPU 架构必须匹配。`nvidia-smi` 中的 CUDA 版本是驱动支持上限，不能替代 `nvcc --version`。

### 3.4 检查服务器安装

先查看 GPU，选择已分配给自己的卡。不要停止其他任务。

```bash
nvidia-smi --query-gpu=index,uuid,name,memory.free,utilization.gpu --format=csv
```

推荐以 GPU UUID 指定设备；也可用编号，环境脚本已设置 `CUDA_DEVICE_ORDER=PCI_BUS_ID`。以下 `GPU-替换成实际UUID` 必须替换，不能原样执行：

```bash
export CUDA_VISIBLE_DEVICES=GPU-替换成实际UUID
python deployment/server/test/check_environment.py
python deployment/server/test/check_environment.py --depth
python deployment/server/test/test_ros_conversions.py
python deployment/shared/test/check_bridge.py
python deployment/server/test/check_slam.py
python deployment/server/test/check_slam.py --interrupt
python deployment/server/test/check_slam.py --rgb
python -m pip check
```

验收要求：ROS/OpenCV/CUDA 扩展导入正常、CUDA 前后向和 KNN 内核通过、UniDepth 输出有限的正深度、转换测试通过、桥接双向测试通过。`check_bridge.py` 用 DDS 域 81 和 82 做测试，禁止直接 DDS 通信，测试不需要真实相机。

本次服务器的具体安装和测试结果另见同目录的 `服务器部署验收记录.md`。它会区分已验证内容和待本地实机联调内容。

## 4. 本地 Ubuntu 24.04 环境

### 4.1 准备部署文件

本地采用 **ROS 2 Jazzy + Gazebo Harmonic + TurtleBot4 Simulator 原生仿真**，不再使用 TurtleBot4 Docker 镜像，也不需要创建本地 Humble Conda 环境。本地保留仓库中的 `deployment` 目录即可，不必安装服务器 CUDA、PyTorch 和 UniDepth 依赖。

建议从当前仓库获取最新部署文件，再同步必要的服务器脚本；不要用服务器上的旧文件覆盖本地新配置。本次目录重构后应同步整个 `deployment/` 目录，不能仅复制启动脚本；服务器启动入口为 `deployment/server/run/start.sh`，会显式设置桥接器 `ROS_DISTRO=humble`。SSH 非默认端口可使用 Host 别名或为 `ssh` 增加 `-p 端口`。

### 4.2 安装原生 Jazzy 与仿真器

先按 [ROS 2 Jazzy 官方 Ubuntu 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配置 ROS 软件源并安装 `ros-jazzy-desktop`；按 [Gazebo Harmonic 官方安装说明](https://gazebosim.org/docs/harmonic/install_ubuntu/) 配置 Gazebo 软件源。已有系统安装可跳过对应步骤。然后安装仿真及运行工具：

```bash
sudo apt update
sudo apt install gz-harmonic ros-jazzy-turtlebot4-simulator \
  ros-jazzy-irobot-create-nodes ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-demo-nodes-cpp ros-jazzy-rviz2
```

该系统与 ROS 组合由 [TurtleBot4 官方手册](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_simulator.html) 支持。无需重装本机 NVIDIA 驱动；运行仿真时确认使用硬件渲染。

### 4.3 每个本地 ROS 终端激活环境

在本地图形桌面中打开新终端，不激活 Conda，也不 source 服务器的 `deployment/server/env/activate.sh`：

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
python3 deployment/shared/install/install_bridge.py
```

`install_bridge.py` 只在首次安装或恢复桥接器时执行，安装固定的官方 Zenoh 1.4.0 二进制到 `.deployment/bin`。之后每个本地 ROS 终端只需 source `deployment/local/env/activate.sh`。脚本统一设置 `ROS_DISTRO=jazzy`、`ROS_DOMAIN_ID=42`、CycloneDDS 及回环单播 XML，并拒绝在已激活 Conda 或其他 ROS 发行版的终端中运行。

本机不使用 `deployment/local/install/legacy-humble-environment.yml` 创建 Humble 环境；该文件仅保留供旧环境或可选跨版本隔离测试使用。图形窗口必须在本地图形会话运行，服务器的 SSH 终端不能替代本地显示会话。

### 4.4 启动 TurtleBot4 的 maze 场景

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
bash deployment/local/run/turtlebot4.sh check
bash deployment/local/run/turtlebot4.sh sim rviz:=true
```

项目启动文件复用原生 Gazebo 和 TurtleBot4 节点。默认加载 `maze`，等到 `/world/maze/clock` 有消息后，再由 `clock_bridge` 转发到 ROS `/clock`。单独运行仿真时，RViz 使用 `odom` 作为固定坐标系，从 `/robot_description` 加载模型，并订阅 `/oakd/rgb/preview/image_raw`。启用导航、定位或 SLAM 时，沿用上游的 RViz 导航预设。设置 `localization:=true` 时，默认使用所选场景的同名地图（`maze.yaml` 对应 `maze`），也可用 `map:=/实际路径/map.yaml` 指定地图。

`check` 列出启动参数，其中 `world` 的默认值为 `maze`。`maze` 由 TurtleBot4 Simulator 自带。启动时可用 `world:=<场景名>` 选择其他已安装的场景。只保留一套仿真实例。脚本不再提供 Docker `build` 或容器启动功能。

本地激活脚本为 Gazebo Transport 设置项目专用分区，避免其他仿真实例的 `/clock` 干扰 TurtleBot4 时钟桥接。手动设置的 `GZ_PARTITION` 优先。用 `gz topic` 检查仿真时，也要在同一分区下运行命令。

另开终端，先 source `deployment/local/env/activate.sh`，再运行下面的检查命令。

```bash
ros2 topic echo /clock rosgraph_msgs/msg/Clock --once --timeout 5
ros2 param get /controller_manager use_sim_time
ros2 topic list -t --no-daemon
```

重复运行第一条命令，确认时间戳递增，并检查控制器的 `use_sim_time` 是否为 `True`。如果警告持续出现，先检查 Gazebo 是否已开始播放，再用下面两条命令查看世界时钟和 ROS 桥接器的状态。

```bash
timeout 5s gz topic -e -t /world/maze/clock -n 1
ros2 topic info /clock -v --no-daemon
```

世界时钟有数据但 ROS 时钟不更新时，检查启动日志中的 `clock_bridge`。项目启动文件订阅所选世界的时钟，Gazebo 全局 `/clock` 有其他发布者时仍使用该世界的时钟。

历史仿真验收结果见 [服务器部署验收记录](服务器部署验收记录.md)。仿真相机接入 MonoGS 见第 6.1 节。

## 5. 建立双端 ROS 通信

### 5.1 服务器终端 A：启动桥接器

```bash
cd /nvme/cch/3DGS_SLAM
bash deployment/server/run/start.sh bridge
```

入口会在 Humble 环境中显式设置桥接器 `ROS_DISTRO=humble`。保留终端，桥接器只监听服务器 `127.0.0.1:7447`。可以用 `ss -ltn 'sport = :7447'` 检查。

### 5.2 本地终端 A：建立 SSH 隧道

```bash
ssh -N -T \
  -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=30 \
  -o ServerAliveCountMax=3 \
  -L 127.0.0.1:17447:127.0.0.1:7447 \
  cch@服务器SSH地址
```

保持此终端运行。如果提示端口占用，检查是否已有自己的隧道，不要随意结束其他人的进程。学校网络只允许 SSH 时，这条连接仍可承载双向 ROS 数据；前提是 SSH 服务允许 TCP 转发。

### 5.3 本地终端 B：启动本地桥接器

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
ROS_DISTRO=jazzy .deployment/bin/zenoh-bridge-ros2dds -c deployment/local/config/zenoh.json5
```

本配置用 `deployment/shared/config/cyclonedds.xml` 将 DDS 绑定到 `lo` 并配置单播发现。因此 `ROS_LOCALHOST_ONLY=0` 是有意设置的，不表示 DDS 会监听外网。不要额外改回 `1` 或混用其他 CycloneDDS XML，以免重复选择 `lo` 导致桥接器失败。

本地所有 ROS 节点及桥接器必须 source `deployment/local/env/activate.sh`；服务器所有 ROS 节点及桥接器必须 source `deployment/server/env/activate.sh`。两端使用域 `42` 和各自仓库内的同一份 CycloneDDS XML。仅 source `/opt/ros/jazzy/setup.bash` 不会设置域 `42`，节点会落在默认域 `0`，无法经域 `42` 的桥接器传输。环境修改后须重启已有节点与桥接器，不能只在另一个终端 export。切换过 ROS 环境时先 `ros2 daemon stop`，检查话题可使用 `--no-daemon` 避免旧缓存。

桥接器的 `ROS_DISTRO` 也必须与其本机节点一致：Jazzy 发现消息使用 16 字节 GID，Humble 使用 24 字节 GID。设置错误可能出现 `Received invalid message on ros_discovery_info`、GID 长度或反序列化错误。继续使用 `zenoh-bridge-ros2dds` 1.4.0，不切换到另一套 `rmw_zenoh_cpp`。标准话题已验证，其他消息、服务和 action 仍需逐项验证，桥接器不负责转换不同的消息定义。

### 5.4 先验证普通消息，暂不启动 SLAM

本地另开终端并激活环境：

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
ros2 run demo_nodes_cpp talker
```

服务器另开终端并激活环境：

```bash
cd /nvme/cch/3DGS_SLAM
source deployment/server/env/activate.sh
ros2 run demo_nodes_cpp listener
```

服务器应连续收到 `Hello World`。然后交换两端角色再测试一次。完成后用 Ctrl+C 结束测试节点，保留两个桥接器和 SSH 隧道。2026-11-28 已通过实际 SSH/Zenoh 链路验证 Jazzy → Humble 的 `Hello World` 和 Humble → Jazzy 的独立字符串探测消息。

本机已有旧 Humble Conda 环境时，也可执行 `python3 deployment/local/test/check_cross_distro_bridge.py`，在 DDS 域 85/86 和两个桥接器之间做离线于服务器的双向 String 测试；日志保存在 `.deployment/cross-distro-bridge-test`。这是可选排错工具，本地日常运行不依赖 Humble 环境；该测试不覆盖 SSH、真实服务器或图像传输。

## 6. 本地相机与服务器话题配置

### 6.1 TurtleBot4 仿真相机（默认）

先完成第 4.4 节和第 5 节，再在本机查看实际 OAK-D 图像与内参话题：

```bash
source deployment/local/env/activate.sh
ros2 topic list -t --no-daemon
ros2 topic echo /oakd/rgb/preview/image_raw --field header --once
ros2 topic echo /oakd/rgb/preview/camera_info --once
```

示例话题适用于本次安装；不同版本或命名空间下，以 `topic list -t` 的实际结果为准。在服务器的 `MonoGS/configs/live/ROS_headless.yaml` 中设置：

```yaml
ROS_topics:
  camera_topic: /oakd/rgb/preview/image_raw
  camera_info_topic: /oakd/rgb/preview/camera_info
  depth_topic: 'None'
  depth_scale: 1.0
```

该模式使用仿真 RGB 和内参，由服务器 UniDepth 估计深度。若改为仿真 RGB-D，先确认深度图的配准、编码与单位，再配置 `ROS_rgbd_headless.yaml`，不要仅凭话题名推断单位。

在服务器激活 Humble 环境后，检查真实图像与时钟消息：

```bash
ros2 topic echo /oakd/rgb/preview/image_raw --field header --once
ros2 topic hz /oakd/rgb/preview/image_raw
ros2 topic echo /clock --once
```

结束 `hz` 后再启动 SLAM。仿真相关节点若使用 ROS 时钟，应设置 `use_sim_time=true`；RViz 可用第 8 节的仿真时间参数启动。确认输入与输出时间戳一致，避免混用系统时间和仿真时间。当前验收只证明跨版本标准 String 双向通信，尚未完成真实双端仿真图像、MonoGS 建图与 RViz 的整体验收。

### 6.2 普通 USB 摄像头或视频文件

本地终端 C：

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
python3 deployment/local/run/camera.py --device 0 --width 640 --height 480 --fps 5
```

使用该可选脚本前，本地安装 `sudo apt install python3-opencv python3-numpy ros-jazzy-cv-bridge`。`--device` 可填写摄像头编号或视频文件路径。脚本无需 sudo，但用户必须已经拥有摄像头设备访问权限；缺少设备权限需要设备所有者或管理员处理。文件结束会停止发布，测试长视频时注意服务器帧超时。

没有标定文件时，服务器修改 `MonoGS/configs/live/ROS_headless.yaml`：

```yaml
ROS_topics:
  camera_topic: /camera/color/image_raw
  camera_info_topic: 'None'
  depth_topic: 'None'
  depth_scale: 1.0
```

此时服务器 UniDepth 同时估计内参和深度，适合先连通流程。正式运行建议使用标定参数和去畸变图像。

有标定文件时，JSON 格式如下，数值必须来自真实标定，不能照抄示例作为实际相机参数：

```json
{"width":640,"height":480,"K":[500,0,320,0,500,240,0,0,1],"D":[0,0,0,0,0]}
```

```bash
python3 deployment/local/run/camera.py --device 0 --width 640 --height 480 \
  --fps 5 --calibration /本地实际路径/camera.json
```

脚本随输出尺寸缩放内参，并对图像去畸变；发布的 CameraInfo 对应输出图像。服务器将 `camera_info_topic` 设回 `/camera/color/camera_info`。

### 6.3 RealSense、ZED 等 RGB-D 相机

在本地运行相机对应的 Jazzy 驱动，发布 RGB、CameraInfo、与 RGB 对齐的深度图。具体驱动安装和设备权限取决于相机型号，本项目不会远程接管 USB 设备。驱动也必须使用本部署的 Jazzy 环境及 DDS 配置。

服务器使用 `ROS_rgbd_headless.yaml`，按真实驱动修改其中的话题名和比例：

| 深度消息含义 | `depth_scale` |
|---|---:|
| `16UC1`，每单位为毫米 | 0.001 |
| `32FC1`，每单位为米 | 1.0 |
| 其他设备单位 | 填写“每单位对应多少米” |

深度图必须与 RGB 分辨率一致并已配准，时间戳应来自同一采集时刻。本代码用近似时间同步，允许差值 0.1 秒。仅修改 `depth_scale` 不能解决图像未配准的问题。

当前代码对 CameraInfo、RGB、Depth 采用传感器 QoS，能订阅常见 Best Effort 相机输出。未提供话题必须写成字符串 `'None'`，不要写 YAML 的 `null`。

### 6.4 检查服务器收到图像

服务器已激活环境的终端执行：

```bash
ros2 topic list
RGB_TOPIC=/oakd/rgb/preview/image_raw
ros2 topic info "$RGB_TOPIC" -v
ros2 topic hz "$RGB_TOPIC"
```

仿真示例使用 OAK-D 话题；USB 相机示例将 `RGB_TOPIC` 改为 `/camera/color/image_raw`，其他驱动按实际话题填写。话题名称可见还不等于图像持续到达，需检查频率或消息头。检查完结束 `hz`，避免长期保留额外图像订阅。

## 7. 启动无窗口在线 SLAM

服务器终端 B：

```bash
cd /nvme/cch/3DGS_SLAM
export CUDA_VISIBLE_DEVICES=GPU-替换成实际UUID
bash deployment/server/run/start.sh slam
```

RGB-D 模式：

```bash
bash deployment/server/run/start.sh slam configs/live/ROS_rgbd_headless.yaml
```

脚本会进入正确的 `MonoGS` 工作目录并加上 `--headless`。不要在实时模式添加 `--eval`；相机输入没有真值轨迹，不能进行 ATE 评估。

开始时应看到相机参数就绪、地图初始化等日志。默认启动等待上限 120 秒，运行时等待新帧上限 30 秒。先启动相机再启动 SLAM；如果 SSH 或相机中断，程序会报告超时，不会重复拿同一张图像无限跟踪。

服务器收到的输入和输出（下表列出 USB 相机默认话题；仿真模式按第 6.1 节替换输入话题）：

| 方向 | 默认话题 | 类型 |
|---|---|---|
| 输入 | `/camera/color/image_raw` | `sensor_msgs/Image` |
| 可选输入 | `/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| 可选输入 | `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` |
| 输出 | `/monoGS/cloud` | `sensor_msgs/PointCloud2` |
| 输出 | `/monoGS/trajectory` | `nav_msgs/Path` |
| 定位 TF | `/tf` | `tf2_msgs/TFMessage` |

### 7.1 TurtleBot4 的 `map → odom`

默认 OAK-D 配置 `ROS_headless.yaml` 已启用 `ROS_tf.publish_map_odom` 和 `ROS_tf.use_sim_time`。服务器需要收到仿真 `/clock`、底盘的 `odom → base_link` 以及机器人到 RGB 光学坐标系的 TF。MonoGS 用每幅 RGB 图像的时间戳查询 `odom → RGB 光学坐标系`，结合跟踪结果计算 `map → odom`。有匹配位姿时按 `publish_rate_hz` 广播，位姿超过 `max_pose_age_sec` 后暂停广播，收到新匹配位姿后恢复。

在已激活对应 ROS 环境的服务器和本地终端分别检查：

```bash
ros2 run tf2_ros tf2_echo map odom --ros-args -p use_sim_time:=true
```

若没有输出，先在服务器检查 `/clock`，再用 `ros2 run tf2_ros tf2_echo odom oakd_rgb_camera_optical_frame` 检查相机 TF 链。地图初始化完成且查到匹配的 TF 后，MonoGS 才会开始广播。若先前临时发布了静态 `map → odom`，或 AMCL、SLAM Toolbox 正在发布该边，选定此边的唯一发布节点。

真实相机运行时设 `ROS_tf.use_sim_time: False`。相机独立使用或由其他定位节点提供 `map → odom` 时设 `ROS_tf.publish_map_odom: False`。`ROS_rgbd_headless.yaml` 默认按独立真实相机配置，接入仿真机器人时可启用这两项。

## 8. 本地 RViz 显示及结果保存

本地终端 D：

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
rviz2 -d deployment/local/config/monogs.rviz
```

仿真输入时，在 RViz 命令末尾加 `--ros-args -p use_sim_time:=true`；真实相机输入时使用默认系统时间。Image 显示项的话题改为实际输入，例如 `/oakd/rgb/preview/image_raw`。

在 RViz 中设置 Fixed Frame 为 `map`，添加 PointCloud2 `/monoGS/cloud` 和 Path `/monoGS/trajectory`。点云颜色可选择 RGB8，点大小从 0.01 m 开始调整。

点云和轨迹使用一致的 ROS 坐标系：x 向前、y 向左、z 向上。SLAM 原点由第一帧确定，没有外部定位时不代表地理坐标。

在 SLAM 终端按一次 Ctrl+C，等待保存和后台进程退出，再停止相机、桥接器和 SSH 隧道。正式配置启用结果保存，输出位于：

```text
.deployment/results/live_ROS/运行时间/
  config.yml
  trajectory.tum
  trajectory.json
  point_cloud/final/point_cloud.ply
```

正常停止保存的是前端最近一次收到的后端地图快照，不承诺包含后端尚未同步的最后一次优化。轨迹文件使用输入图像时间戳与 ROS map 坐标；完整 Gaussian PLY 保留原始 optical world 坐标和属性，不是 ROS map 下的 XYZ 点云。

下载结果到本地：

```bash
rsync -av cch@服务器SSH地址:/nvme/cch/3DGS_SLAM/.deployment/results/ \
  "$HOME/3DGS_SLAM/results/"
```

## 9. 无相机的服务器 SLAM 冒烟测试

测试使用低分辨率合成 RGB-D，仅验证 CUDA 建图、消息输出、保存与退出，不评估真实 SLAM 精度，也不能代替双机相机联调。

服务器终端一，激活环境后：

```bash
python deployment/server/test/synthetic_camera.py --seconds 60 --require-output
```

服务器终端二：

```bash
export CUDA_VISIBLE_DEVICES=GPU-替换成实际UUID
bash deployment/server/run/start.sh slam configs/live/ROS_smoke.yaml
```

SLAM 处理 6 帧后应自动保存并退出；终端一应收到非空点云和轨迹，最终成功结束。结果位于 `.deployment/smoke-results`。正式运行不要使用 `ROS_smoke.yaml`，其中的优化迭代次数仅为测试设置。

也可以直接运行 `python deployment/server/test/check_slam.py` 自动管理测试进程；`--interrupt` 验证 Ctrl+C 保存退出，`--rgb` 使用 3 帧纯 RGB 输入验证 UniDepth 估计内参和深度的链路。这些自动测试使用单独 DDS 域 83，不要求启动桥接器。

## 10. 带宽和常见问题

640×480、5 FPS、BGR8 的原始图像约 37 Mbps，10 FPS 约 74 Mbps；深度图和点云另外占用带宽。SSH 和 Zenoh 不会自动将 ROS 原始图像编码成 JPEG。先降低帧率和分辨率，观察延迟后再增加。图像缩放后必须同步调整内参。

正式配置将输出点云限制到 5 万点、发布间隔至少 1 秒，并限制 RViz Path 大小；这些限制只影响可视化传输，完整 Gaussian 地图仍在服务器。进一步压缩图像需要显式增加编码/解码链路。

| 现象 | 检查和处理 |
|---|---|
| `ros2` 不存在或 Python 找不到 `rclpy` | 本地 source `deployment/local/env/activate.sh`，服务器 source `deployment/server/env/activate.sh`；不要在同一终端混合系统 Jazzy 与 Conda Humble |
| 激活时提示变量未定义 | 不要在 RoboStack 激活前启用 `set -u` |
| Zenoh 提示 glibc 版本不足 | 使用安装脚本固定的 1.4.0 构建，不直接换成 latest |
| `lo: the same interface may not be selected twice` | 使用本项目 XML，并保持 `ROS_LOCALHOST_ONLY=0`、桥接配置 `ros_localhost_only:false` |
| SSH 隧道报 `administratively prohibited` | SSH 服务未允许 TCP 转发，需要服务器管理员调整策略 |
| 完全看不到对端话题或 demo 不通 | 检查节点与桥接器都是域 `42`，本地 `ROS_DISTRO=jazzy`、服务器 `humble`；重启使用旧环境的进程，检查 `17447` 隧道与服务器 `7447` 监听 |
| 话题可见但没有数据 | 检查 QoS、两端桥接日志、图像频率及 SSH 隧道；仅有话题名称不算验收通过 |
| `ros_discovery_info` 无效或 GID 长度错误 | 两侧桥接器分别设置正确的 `ROS_DISTRO`，并清理旧 ROS daemon |
| `No clock received, using time argument instead!` | 按第 4.4 节检查 Gazebo 世界时钟、ROS `/clock` 和 `clock_bridge`，保持控制器 `use_sim_time=true` |
| Gazebo RTF 很低 | 先检查渲染日志是否为 `llvmpipe`；原生仿真不要强制 `LIBGL_ALWAYS_SOFTWARE=1`，确认使用 GPU，关闭重复实例；再考虑降低相机帧率、分辨率或雷达采样数 |
| 等待 CameraInfo 超时 | 校正话题名；无内参时明确设置 `'None'` |
| 图像尺寸不匹配 | RGB、CameraInfo 及对齐深度图必须对应同一分辨率 |
| 深度尺度错误 | 确认米/毫米及传感器单位，修改 `depth_scale` |
| CUDA 显卡型号与预期不符 | 优先使用 UUID；检查 `CUDA_DEVICE_ORDER` 和可见设备 |
| CUDA OOM | 先确认卡已分配且显存足够，再降输入尺寸；RGB-D 可省去 UniDepth 推理 |
| `DISPLAY` / OpenGL 错误 | 服务器加 `--headless`；RViz 在本地图形会话运行 |
| 视频播放结束或断网后帧超时 | 恢复数据源后重新启动 SLAM；当前不自动恢复同一会话 |

## 11. 完成部署的验收标准

1. 服务器环境检查、CUDA 内核及 UniDepth 推理通过。
2. 本地与服务器的 talker/listener 经 SSH 隧道双向通过。
3. 服务器持续收到 TurtleBot4 仿真或真实相机 RGB 和所配置的内参/深度；仿真模式还应收到 `/clock`。
4. 无窗口 SLAM 正常初始化并处理相机运动。
5. 本地 RViz 连续显示非空点云及随相机运动变化的轨迹。
6. Ctrl+C 能正常退出，地图和带时间戳的轨迹文件保存成功。

服务器本机的冒烟测试只能证明部分软件链路正常；第 2 项已完成真实双机字符串传输验证，第 3–5 项仍需本地仿真相机或真实相机参与验收。

服务器性能测试及后台等待空闲 GPU 的操作，参阅 [GPU 空闲触发基准测试](GPU空闲触发基准测试.md)。

参考：[RoboStack](https://robostack.github.io/GettingStarted.html)、[Zenoh ROS 2 bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds)、[UniDepth 模型](https://huggingface.co/lpiccinelli/unidepth-v2-vitl14)。
