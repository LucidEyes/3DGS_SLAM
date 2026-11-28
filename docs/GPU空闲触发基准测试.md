# GPU 空闲触发基准测试

项目路径：`/nvme/cch/3DGS_SLAM`。本流程使用已经部署的项目环境，无需 sudo，也无需显示器。监控仅调用 `nvidia-smi`，不加载模型、不创建 CUDA 上下文。

## 1. 监控规则

每 10 秒检查服务器上的所有 GPU，仅选择名称包含 `Blackwell` 的显卡。必须是**同一张卡**同时满足：

- GPU 利用率严格小于 **5%**。
- **已用显存**严格小于 **1 GB = 1,000,000,000 字节 ≈ 953.674 MiB**。`nvidia-smi` 的 MiB 数值先换算为字节再比较。
- 从第一次满足条件的采样起，持续至少 **300 秒**；触发前再读取一次状态确认。

任一条件不满足，该卡重新计时。各卡分别计时，不拼接不同显卡的空闲时长。查询异常、显卡消失或采样间隔超过 30 秒会重置相应计时；查询异常重置全部计时。利用率恰好 5%、显存恰好 1 GB 都不满足条件。

这里的“持续”依据每 10 秒的采样判断，不能观测采样之间的短暂波动。启动前的再次确认也不等于独占预留显卡；共享服务器的其他任务仍可能在之后启动。

满足条件后，通过 GPU UUID 设置 `CUDA_VISIBLE_DEVICES`，在这张卡上顺序运行**一轮完整测试**。多个候选同时满足时，优先选择已连续空闲更久的卡；时长相同则按卡编号选择。测试结束后监控退出，失败也退出，结果写入状态文件。不会无限重复跑分或重试失败的测试。

## 2. 启动、查看和停止

后台启动：

```bash
cd /nvme/cch/3DGS_SLAM
python3 deployment/server/run/watch_blackwell.py --detach
```

启动后会显示 PID。程序使用独立会话，输入输出均重定向到文件，因此关闭 SSH 不影响运行。文件锁防止同时启动多个监控实例。程序不会自动跨服务器重启恢复；重启后需要重新启动，空闲时间从零计算。

查看最近状态、持续查看日志：

```bash
cd /nvme/cch/3DGS_SLAM
python3 deployment/server/run/watch_blackwell.py --status
tail -f .deployment/gpu-watch/monitor.log
```

`status.json` 每次采样更新，记录 `pid`、`updated_at`、每张候选卡的 `eligible`、`idle_seconds` 和 `remaining_seconds`。触发后还记录 `selected_gpu`、`benchmark_pid`、`output_directory`、`console_log` 和 `returncode`。状态变化如下：

```text
waiting → starting_benchmark → benchmark_running → completed / failed
    └────────────── 收到停止请求 ─────────────────→ stopped
```

停止：

```bash
cd /nvme/cch/3DGS_SLAM
python3 deployment/server/run/watch_blackwell.py --stop
python3 deployment/server/run/watch_blackwell.py --status
```

停止命令会检查 PID 对应的程序路径后发送停止请求。如果测试正在运行，会先请求测试保存并清理其子进程；清理期间等待状态变为 `stopped`。不要反复发送停止请求。`monitor.pid` 和 `status.json` 会保留最后一次运行信息，文件存在不代表进程仍在运行；可用记录的 PID 配合 `ps -p PID` 确认。

监控文件：

| 文件 | 内容 |
|---|---|
| `.deployment/gpu-watch/status.json` | 最新状态和测试结果目录 |
| `.deployment/gpu-watch/monitor.pid` | 最近一次监控 PID |
| `.deployment/gpu-watch/monitor.log` | 启动、条件变化、每分钟状态、触发和退出记录 |
| `.deployment/gpu-watch/samples.jsonl` | 每 10 秒的逐卡指标及查询异常 |
| `.deployment/gpu-watch/console.log` | 监控标准输出和未捕获异常 |

监控日志以追加方式保存，重启监控不会覆盖旧记录。不要手动删除正在使用的锁文件。

## 3. 自动执行的测试全过程

入口是 `deployment/server/run/run_benchmark.sh`，它激活 `.envs/gs-humble` 并运行 `deployment/server/run/benchmark.py`，无需先手动激活 ROS。完整流程：

| 阶段 | 实际检查与输出 |
|---|---|
| environment | ROS、OpenCV、UniDepth、CUDA 扩展导入；图像转换；CUDA 前向/反向；KNN 内核 |
| bridge | 两个隔离 DDS 域 81/82，经本机 Zenoh TCP 17448 双向传输并检查内容；桥接配置及日志保存在本轮目录 |
| rgbd | 发布 640×480 RGB、已知内参和 2 m 深度；使用正式在线 SLAM 优化参数处理 30 帧 |
| rgb | 发布 640×480 RGB；SLAM 配置禁用输入深度和相机内参，UniDepth 估计内参及深度；处理 30 帧 |
| depth | UniDepth V2 单独推理：已知内参与估计内参两种模式，各预热 3 次、计时 10 次 |

图像源使用固定随机种子生成纹理平面，按 30 Hz 发布随时间平移的图像。SLAM 消费最新帧，处理较慢时会跳过中间源帧。两种模式均保存最终配置、轨迹及 Gaussian PLY，并验证帧数、非空 ROS 点云/轨迹及已保存结果。在线 SLAM 测试域为 84，与正常部署默认域 42 隔离。

使用 `MonoGS/configs/live/ROS_headless.yaml` 的正式优化次数，包括初始化 1050 次、跟踪 50 次、建图 50 次，没有使用烟雾测试中减少迭代次数的配置。保留在线流程本身的等待、关键帧节流和后台建图行为。各阶段独立进程；每个 SLAM／推理阶段超时 1200 秒，环境／桥接阶段超时 120 秒。阶段失败会保存异常并继续后续阶段，整轮最终标记为失败；收到停止请求则清理当前阶段并退出。

测试是服务器的合成输入性能基准，不包含真实相机、本地 RViz 或 SSH 隧道的端到端延迟，也不评价重建精度。桥接阶段单独验证本机消息路由是否正常。真实双端联调仍按[双端在线 SLAM 部署操作手册](双端在线SLAM部署操作手册.md)完成。

## 4. 输出及指标口径

每轮自动测试保存到：

```text
.deployment/benchmarks/YYYYMMDD-HHMMSS-随机后缀/
  report.md                    可直接阅读的性能报告
  summary.json                 阶段通过/失败、性能和参数
  suite.log                    整轮进度与顶层异常
  environment.json             CUDA/ROS/线程等关键环境变量
  pip-freeze.txt               Python 包版本
  nvidia-smi-before.txt         启动时 GPU 状态
  environment/                 检查输出及 GPU 采样
  bridge/                      检查输出、GPU 采样及桥接日志/配置
  rgbd/ 和 rgb/
    config.yaml                展开继承后的实际测试配置
    process.log                SLAM 标准输出/错误
    camera.log, camera.json    数据源日志及发布/订阅计数
    timing.json                每帧取帧、跟踪计时及前端统计
    gpu-samples.jsonl          每秒 GPU 和测试进程显存采样
    results/.../               trajectory.tum/json、Gaussian PLY、config.yml
  depth/
    process.log
    gpu-samples.jsonl
    depth.json                 两种推理模式的逐次延迟及统计
```

自动运行时，启动器的完整输出还保存在结果目录旁边的同名 `.console.log` 文件，连环境激活失败等尚未进入测试的错误也会记录。失败阶段另有 `error.txt`，其中保存异常堆栈。`summary.json` 与 `report.md` 在阶段结束后更新，不必等待整轮结束才能查看已完成的阶段。

主要指标：

- **含初始化 FPS**：处理帧数除以前端运行墙钟时间，包含初始建图和保存。Python 启动、模型构造等额外开销体现在 `process_wall_seconds`。
- **预热后完成帧率**：剔除前 5 帧后，以相邻跟踪完成时刻计算；包含取帧、深度推理、等待、调度及与后台建图的资源竞争。
- **Tracking 延迟**：仅跟踪函数耗时；RGB 深度推理开销记在取帧 `acquisition_latency_ms` 中。
- **推理延迟**：CUDA 同步后计时，输出均值、中位数和 P95；默认 FP32，输入从 CPU 开始。
- **进程显存**：每秒汇总测试主进程及其子进程的显存，峰值为采样峰值；前端另记录 PyTorch 分配器峰值。
- **整卡指标**：GPU 利用率和整卡已用显存包含其他任务；与测试进程显存分开报告。共享服务器负载会影响结果。

## 5. 手动复测和参数调整

自动触发会使用上述默认参数。如需在已分配的空闲卡上手动复测：

```bash
cd /nvme/cch/3DGS_SLAM
nvidia-smi --query-gpu=index,uuid,name,memory.used,utilization.gpu --format=csv
bash deployment/server/run/run_benchmark.sh --gpu-uuid GPU-替换为实际UUID
```

手动入口直接运行测试，不等待空闲。不要在监控等待期间另行运行同一测试，避免相互影响。测试本身另有文件锁，防止并行启动多轮。

可使用 `--width`、`--height`、`--frames`、`--source-fps`、`--slam-warmup-frames`、`--warmup`、`--iterations`、`--timeout` 或 `--output-dir`。自定义结果目录必须尚不存在，以免覆盖历史结果；所有参数写入报告。

只验证监控规则，不使用 GPU、不等待 5 分钟：

```bash
cd /nvme/cch/3DGS_SLAM
python3 deployment/server/test/test_gpu_watch.py
```

验证包括 300 秒边界、严格阈值、同卡连续计时、计时互不干扰、异常和间断重置、排除 Ada、重复监控锁，以及模拟触发后的单次执行和成功/失败状态。模拟测试不启动真实基准。

只验证 SLAM 退出时的队列阻塞问题，不运行 GPU benchmark：

```bash
cd /nvme/cch/3DGS_SLAM
CUDA_VISIBLE_DEVICES='' .envs/gs-humble/bin/python deployment/server/test/test_slam_shutdown.py
```

测试使用 `spawn` 子进程和 CPU 消息，不导入 PyTorch 或 ROS。覆盖旧清理逻辑的阻塞复现、大消息积压、消息序列化尚未完成、退出确认握手、子进程崩溃和超时回收。后端收到停止请求后按队列顺序发送结束标记，主进程继续接收并丢弃未处理的地图更新，确认收到标记后允许后端退出；退出失败会报告错误，不再无限等待 `join()`。该测试验证退出协议，不验证 CUDA IPC 或完整 SLAM 的 GPU 运行结果。

## 6. 本次部署验证记录

2026-11-21 23:36（北京时间）已启动后台监控，PID 为 **1122295**。通过后续独立查询确认进程仍运行，父进程为 PID 1，独立会话编号为 1122295；采样文件已连续更新。此 PID 仅代表本次启动，后续以 `status.json` 为准。

启动后 23:36:16 的采样为：GPU 2 已用显存 88869 MiB，GPU 5 已用显存 86376 MiB；两卡均未满足显存阈值。监控状态为 `waiting`，尚未触发本轮 GPU 基准。之后是否触发及结果请查看实时状态文件。

部署验证已完成：

- 12 项监控自动检查通过，日志：`.deployment/validation/gpu-watch-tests.log`。
- 640×480 ROS 图像源实际运行约 2 秒，发布 60 帧并正常退出；未启动 SLAM 或 CUDA 计算。
- 正式继承配置、计时入口及增量报告生成验证通过，确认验证进程未创建 CUDA 上下文。日志：`.deployment/validation/benchmark-cpu-check.log`。
- Python 语法检查和 Bash 入口语法检查通过。

完整 GPU 性能结果将在空闲条件满足后由后台程序生成，不将上述部署验证计作 GPU 跑分结果。
