# 本地 TurtleBot4 原生仿真

本机使用 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + TurtleBot4 Simulator，服务器继续使用 RoboStack Humble。安装、双端 Zenoh 配置、仿真相机接入与排错步骤统一见 [双端在线 SLAM 部署操作手册](../../docs/双端在线SLAM部署操作手册.md)。

在未激活 Conda 的本地图形终端执行：

```bash
cd "$HOME/3DGS_SLAM"
source deployment/local/env/activate.sh
bash deployment/local/run/turtlebot4.sh check
bash deployment/local/run/turtlebot4.sh sim rviz:=true
```

默认加载上游 `warehouse` 场景，首次启动需要下载 Fuel 模型。项目启动文件复用 Jazzy 的 Gazebo 和 TurtleBot4 节点，等场景发布时钟后再桥接到 ROS `/clock`。单独运行仿真时，`rviz:=true` 使用 `odom` 显示机器人，并打开 OAK-D RGB 图像。需要单独显示 MonoGS 点云与轨迹时，执行下面的命令。

```bash
bash deployment/local/run/turtlebot4.sh rviz
```

`monogs.rviz` 使用 `map` 坐标系，订阅 `/monoGS/cloud` 和 `/monoGS/trajectory`；在 Image 显示项中选择实际仿真图像话题。
