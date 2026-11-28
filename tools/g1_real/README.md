# G1 EDU 29-DoF 与 Revo2 接入

从仓库根目录执行以下命令。执行后端为 `g1_edu_real`。示例任务使用模式 2。模式 7 还需要任务的初始参考目录和具名源动作。离线检查不会建立 DDS 或机器人网络连接。

```bash
.venv/bin/atlas task inspect --task-config configs/tasks/g1_real_example.yaml
```

## Orin 上的运行条件

控制进程与相机生产者运行在同一台 Orin 上。控制进程需要与项目兼容的 Python 3.11、PyTorch、ScaleBFM 权重、Unitree SDK2 Python 及其匹配的 CycloneDDS，另需 `pyzmq`、`msgpack` 和 OpenCV。相机服务使用自己的 RealSense 环境。项目根锁针对 Linux x86_64，Orin 的 aarch64/JetPack、PyTorch 与 DDS 组合尚待在板端验证。VLM 使用项目配置的 Responses 服务。SAM3 默认使用本机工具，也可由模型工作进程通过 SSH 在指定 GPU 主机上按需启动。远端仅接收 RGB、帧身份和查询短语，返回掩码、分数与框；深度反投影在本地完成。

复制并填写 [执行配置模板](../../configs/execution/g1_edu_29dof_real.yaml)，用 `--execution-config` 选择现场副本。配置中的网卡和 IP 是示例。手部命令 PUB 绑定 Orin **数据面接口**，来源中继订阅该地址并通过自己绑定的 `127.0.0.1:5560` 转发给常驻执行器。手部反馈来自 `5561`。同机部署时通配地址 `0.0.0.0:5560` 会与中继的端口冲突。

核对 `odom.velocity_frame` 和 `odom.frames_aligned` 对应的实际数据。状态估计要求里程计给出骨盆原点的位置，世界系 Z 向上、地面 z=0，且方向与骨盆 IMU 一致。填入相机光学系在具名父 link 下的平移与 wxyz 四元数。相机光学轴采用右、下、前。相机配对使用同次开机的主机单调时钟，在相邻实测状态间插值。图像时间来自取帧端，现场仍需测量相机曝光、传输与 DDS 接收的时间差。

## 输入联调

1. 在板端部署维护的 `realsense_ego_server.py` 上核对 [相机补丁](realsense_aligned_depth.patch)。可先在脚本所在目录使用 `patch --dry-run -p1 -i /absolute/path/to/realsense_aligned_depth.patch`。部署该版本后，现有相机服务用 `--aligned-depth` 启用对齐深度与内参，原 `images.ego_view` JPEG 字段保持兼容。每台相机应只有一个生产者。
2. 用下面的只读探针依次检查 29 个关节、里程计、RGB-D 与双手反馈。将 `site.yaml` 替换为现场配置路径。`body` 只订阅状态，`hands` 只订阅反馈；探针不创建命令发布器。

```bash
.venv/bin/python tools/g1_real/inspect_inputs.py --execution-config site.yaml --source body
.venv/bin/python tools/g1_real/inspect_inputs.py --execution-config site.yaml --source camera
.venv/bin/python tools/g1_real/inspect_inputs.py --execution-config site.yaml --source hands
```

`camera_on_this_boot`、米制深度范围、相机内参及里程计速度方向需要与现场观察对应。核对左右手六通道的方向和行程、使用的阶段姿态以及手腕 TCP 偏置；模板沿用现有 Revo2 配置中的仿真姿态。反馈中的实测位置与命令发送序号来自不同的服务环节。

## 可选的远端 SAM3

在已授权处理现场图像的 Linux GPU 主机上准备同一版项目、SAM3 环境和权重。将下面的示例保存为现场配置，替换已有的 SSH 主机别名及远端项目绝对路径。解释器和权重路径相对远端项目根目录解析。连接复用 OpenSSH 的既有用户认证和主机密钥校验。运行任务时追加 `--sam3-config site-sam3.yaml`。

```yaml
process: true
ssh_host: site-gpu
remote_project_root: /absolute/path/to/agentic_robotics
python: .venv/bin/python
checkpoint: third_party/sam3/pretrained_models/sam3.pt
device: cuda
confidence: 0.5
```

## 闭环执行

现场取得 G1 低层控制权后，由 ATLAS 独占应用侧 `rt/lowcmd`。本后端不会自动释放其他运动服务的控制权。在现场负责人确认站立状态、急停和物理支撑后，再启动会带动机器人和双手的任务。对机器人现场画面使用外部模型服务时，先确认该现场图像的使用范围。

```bash
.venv/bin/atlas run --task-config configs/tasks/g1_real_example.yaml \
  --execution-config site.yaml --control-mode 2 --debug-only
```

策略目标周期为 20 ms，默认 DDS 保持发送频率为 250 Hz。命令过期、状态过期或某些写入错误会终止身体目标发布。停止发布不能证明电机已经停止或进入阻尼模式。离线测试尚未测得板端实时性、稳定站立、双手跟随或任务成功。`online_updates: false` 保留已执行的学习转换，关闭学习线程的在线参数更新。没有独立的现场几何评估时，结果为 `status=unknown`、`geometry_success=null`。

## 离线回归

在具备项目依赖、pytest、OpenCV、`msgpack` 和 `pyzmq` 的项目环境执行 `python -m pytest -q tools/g1_real/tests`。测试使用 CPU 冻结策略、构造的机身状态和本地 Unix 域套接字。它们覆盖具名机身命令、CRC 样例、故障退出、模式 1/2/7、执行配置、深度解码和 Revo2 报文。
