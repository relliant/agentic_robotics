# G1 EDU 29-DoF 与 Revo2 接入

从仓库根目录执行以下命令。执行后端为 `g1_edu_real`。示例任务使用模式 2。模式 7 还需要任务的初始参考目录和具名源动作。离线检查不会建立 DDS 或机器人网络连接。

```bash
.venv/bin/atlas task inspect --task-config configs/tasks/real_robot/pick_up_green_can.yaml
```

## 在同一台 G1 上切换任务

1. 从 [真机任务目录](../../configs/tasks/real_robot) 选择已有 YAML。新增任务时，复制能力要求相近的任务，为它填写独立 `id`、`instruction`、指代物体的 `entities`、`objectives`、可观察 `predicates` 和 `completion_phrase`。这次的[绿罐任务](../../configs/tasks/real_robot/pick_up_green_can.yaml)用蓝碗右侧定位起始目标，完成条件是机器人持住罐子并使它离开桌面。蓝碗是识别线索，左右手由规划器选择。
2. 同机、同传感器、同控制模式的桌面任务复用 `execution_config`、手部配置和已部署的 TensorRT 引擎。mode 1/2 使用语义编译；改用 mode 7 时还要准备匹配的参考动作及目录。新增硬件能力时单独配置和验证相应执行器。
3. 把任务 YAML 同步到 Orin 的同一项目相对路径，用 `atlas task inspect --task-config …` 核对任务 ID、控制模式、实体、完成条件及硬件引用。检查通过仅说明配置可加载。
4. 结束当前回合并关闭应用，在 Orin 用新的 `--task-config` 重新启动。编译、规划和动作解析沿用该次 Orin 任务的身份；应用为新任务建立独立的目标、历史和学习状态。旧帧、旧动作、旧 compiled JSON 及其他任务的学习快照不能直接移用。相同任务的 YAML 在两台主机上可因解析出的本地路径不同而生成不同摘要。

## Orin 上的运行条件

控制进程与相机生产者运行在同一台 Orin 上。控制进程需要与项目兼容的 Python 3.11、PyTorch、ScaleBFM 权重、Unitree SDK2 Python 及其匹配的 CycloneDDS，另需 `pyzmq`、`msgpack` 和 OpenCV。相机服务使用自己的 RealSense 环境。项目根锁针对 Linux x86_64。现场 Orin 使用 L4T R35.3.1、CUDA 11.4、TensorRT 8.5.2 和 Python 3.11 的 CPU PyTorch 2.7，已在该组合上订阅 DDS、采集 RGB-D 并运行冻结策略。VLM 使用项目配置的 Responses 服务。SAM3 默认使用本机工具，也可由模型工作进程通过 SSH 在指定 GPU 主机上按需启动。远端仅接收 RGB、帧身份和查询短语，返回掩码、分数与框；深度反投影在本地完成。

复制并填写 [执行配置模板](../../configs/execution/g1_edu_29dof_real.yaml)，用 `--execution-config` 选择现场副本。配置中的网卡和 IP 是示例。上游手部命令 PUB 默认绑定 `tcp://0.0.0.0:5560`，监听本机所有 IPv4 接口。来源中继连接发布端的实际 IP，手部反馈来自 `5561`。若中继已在同一网络命名空间绑定 `127.0.0.1:5560`，上游 PUB 再绑定该通配地址时会遇到端口占用。

核对 `odom.velocity_frame` 和 `odom.frames_aligned` 对应的实际数据。状态估计要求里程计给出骨盆原点的位置，世界系 Z 向上、地面 z=0，且方向与骨盆 IMU 一致。这台 G1 的相机安装已由现场确认与仿真一致。执行配置直接采用 [Box 仿真前相机](../../configs/tasks/box_transport.yaml) 相对 `torso_link` 的平移和 wxyz 四元数，目标坐标系是彩色光学系（右、下、前）。服务已将深度对齐到彩色图，反投影使用报文中的彩色内参。相机配对使用同次开机的主机单调时钟，在相邻实测状态间插值。图像时间来自取帧端，现场仍需测量相机曝光、传输与 DDS 接收的时间差。

### 在 Orin 构建 ScaleBridge 身体控制进程

从本项目根目录构建。需要 CMake、C++17 编译器、ScaleBridge 随附的标准 G1 SDK（含 aarch64 库与生成的 LCM 绑定），以及项目 Python 3.11 环境中的 `lcm==1.5.3`、`nlohmann_json==3.12.0`。LCM wheel 提供 Python 模块、共享库和 CMake 配置。以下命令仅构建程序并运行状态机、消息编解码与链接探针。

```bash
cmake -S tools/g1_real/native -B tools/g1_real/native/build \
  -DCMAKE_BUILD_TYPE=Release \
  -Dlcm_DIR="$PWD/.venv/lib/python3.11/site-packages/lib/lcm/cmake"
cmake --build tools/g1_real/native/build -j2
(cd tools/g1_real/native/build && ctest --output-on-failure)
ldd tools/g1_real/native/build/atlas_g1_bridge
```

正式配置的 `body_transport.native_executable` 指向上述构建目录内的 `atlas_g1_bridge`。独立的模拟验收请另选构建目录，配置时加入 `-DATLAS_G1_BUILD_UNITREE=OFF`，使用其 `atlas_g1_bridge_sim_only`。该程序在编译时排除了 Unitree 身体写入路径。

## 输入联调

1. 在板端部署维护的 `realsense_ego_server.py` 上核对 [相机补丁](realsense_aligned_depth.patch)。可先在脚本所在目录使用 `patch --dry-run -p1 -i /absolute/path/to/realsense_aligned_depth.patch`。部署该版本后，现有相机服务用 `--aligned-depth` 启用对齐深度与内参，原 `images.ego_view` JPEG 字段保持兼容。每台相机应只有一个生产者。
2. 用下面的只读探针依次检查 29 个关节、里程计、RGB-D 与双手反馈。将 `site.yaml` 替换为现场配置路径。`body` 只订阅状态，`hands` 只订阅反馈；探针不创建命令发布器。

```bash
.venv/bin/python tools/g1_real/inspect_inputs.py --execution-config site.yaml --source body
.venv/bin/python tools/g1_real/inspect_inputs.py --execution-config site.yaml --source camera
.venv/bin/python tools/g1_real/inspect_inputs.py --execution-config site.yaml --source hands
```

`camera_on_this_boot`、米制深度范围和相机内参需要与现场观察对应。核对左右手六通道的方向和行程、使用的阶段姿态以及手腕 TCP 偏置；模板沿用现有 Revo2 配置中的仿真姿态。反馈中的实测位置与命令发送序号来自不同的服务环节。

### 骨盆位置与里程计速度

这台 G1 的 `rt/odommodestate.velocity` 水平分量随机身朝向旋转。换算到里程计 `position` 的水平坐标系时，从同一条消息的 `imu_state.quaternion`（wxyz）取航向角 ψ，按 `vx_odom = cos(ψ)·vx − sin(ψ)·vy`、`vy_odom = sin(ψ)·vx + cos(ψ)·vy` 换算，再按时间积分。

2026-11-29 的直行和转向实测共 297.21 秒。按 Orin 单调接收时间划分不重叠的 2 秒窗口，选取水平位置变化至少 0.15 m 的 24 个窗口，以同一话题的水平位置差作比较。按上述航向角换算后，位移方向误差中位数为 **2.14°**，用完整里程计姿态旋转为 **2.11°**，直接对原始速度积分为 **98.73°**。用完整姿态旋转时，积分长度与位置变化长度之比的中位数为 1.69。这个比值描述本次两个里程计输出的差异，速度幅值仍待独立测距验证。[板端步行分析](ssh://mondo-g1-6514/home/unitree/workspace/atlas-g1.GZ8gGksR/odom-walk-3r7eq4d2/frame_analysis.json)

现场已确认 `position` 是身体 IMU 世界系下的骨盆位置，Z 向上，地面为 `z=0`。本机配置使用 `velocity_frame: odom_yaw` 换算 XY，使用 `vertical_velocity: odom_world_z` 将同条消息的 `velocity[2]` 直接作为世界系 `vz`。`frames_aligned: true` 表示两者共用世界系，省略 `odom_to_imu_yaw_rad` 表示额外航向旋转为零。[状态估计实现](../../src/atlas_harness/adapters/g1_real/state_estimator.py)

## 冻结策略的板端 GPU 后端

现场配置的 `policy_inference.backend` 为 `tensorrt`。开发机用官方 M 权重导出固定 batch 1 的 task embedder 和 actor。导出需要开发机 Python 环境提供 `onnx`，当前项目依赖未显式声明该包。将标准 ONNX、同目录生成的 `.trt8.onnx` 与 `.onnx.json` 三个文件复制到 Orin 同一目录，用板端 TensorRT 和 CUDA 工具链构建 FP32 引擎。以下两条命令分别在开发机和 Orin 的项目根目录运行，`export/` 为两端选定的模型交换目录。

```bash
.venv/bin/python tools/g1_real/export_scalebfm_onnx.py --output export/scalebfm.onnx
.venv/bin/python tools/g1_real/build_scalebfm_tensorrt.py \
  --onnx export/scalebfm.onnx --engine assets/robots/g1_real/scalebfm_m_fp32.engine
```

目标板需要 `g++`、CUDA 头文件、`libcudart`、`libnvinfer` 和 `trtexec`。运行时保留生成的 `.engine`、相邻的 `.engine.json` 和 `tools/g1_real/libscalebfm_tensorrt.so`。初始化会核对引擎与 checkpoint 身份。CPU 计算 FK、特征、历史以及关节名映射和 PD 目标，TensorRT 执行神经网络。

## 只读现场规划

在 Orin 的项目根目录运行采集命令，指定一个新目录。随后通过可信通道将 `observation.json` 和 `rgb.png` 复制到开发机同一个观测目录。投影工具在 Orin 读取原始 `depth_m.npy`。主机对帧和 LowState 的配对精度见元数据中的 `timing_skew_s`。

```bash
.venv/bin/python tools/g1_real/capture_observation.py --output capture-green
```

在具有项目权重与指定 Responses 凭证的开发机上运行下面的命令。`PROJECTION_COMMAND` 需是一个可执行入口，通过标准输入接收 JSON，并通过标准输出返回板端几何摘要。下面的 SSH 示例适用于能从规划主机以既有 SSH 别名访问 Orin 的现场。经 Mac 联通的现场可由可信中转转发相同 JSON 至该命令。`BOARD_ROOT` 和 `BOARD_SSH` 应替换为现场实际部署根目录和主机别名。

```bash
set -a
. ./.env
set +a
PROJECTION_COMMAND="ssh -T $BOARD_SSH $BOARD_ROOT/.venv/bin/python $BOARD_ROOT/tools/g1_real/project_observation_masks.py --capture $BOARD_ROOT/capture-green"
.venv/bin/python tools/g1_real/plan_observation.py \
  --task-config configs/tasks/real_robot/pick_up_green_can.yaml \
  --capture capture-green --output green-plan --diagnostic-phrase 'green beverage can' \
  --projection-command "$PROJECTION_COMMAND"
```

该入口只生成带原帧身份的建议动作。使用 `planner_parsed.json` 查看解析结果，指定 `--diagnostic-phrase` 时，`sam3_diagnostic.json` 单独记录该短语的独立检测，模型实际选择的查询记录在 `planner_trace/`。三维观测和规划目标均采用该帧骨盆原点及 IMU 定向的局部坐标。虚拟 TCP 使用配置偏置，地面与全局位姿仍待标定。

2026-11-29 的现场帧 `77227` 在指定服务完成语义编译、审阅与规划。审阅器查询 `green bottle`、`table`，规划器再查询 `green bottle`，三次均为零候选，独立绿瓶诊断也为零。模型认为仅有部分桌面入镜，返回可解析的 `observe`，建议双手保持 open、维持当前身体目标，等待更完整的桌面观测。该帧没有手部反馈，open 是建议的指令。现场未执行动作。开发机的任务摘要含本机解析路径，该规划结果绑定于开发机任务定义。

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

## 从 Orin 通过 SSH 调用开发机 worker

本站点由 Mac 将开发机 SSH 端口转发至 Orin 的回环地址。如果已有这条隧道，可直接提交任务。断线或重启后，在 Mac 终端执行以下命令并保持连接：

```bash
ssh -NT -o ExitOnForwardFailure=yes \
  -R 127.0.0.1:22022:100.115.123.69:22 mondo-g1-6514
```

Orin 的专用 SSH 配置 `/home/unitree/.ssh/atlas-planner.conf` 将 `atlas-dev` 指向这个端口，校验开发机的 ED25519 主机密钥。专用私钥保存在 Orin。开发机只允许该公钥执行 `model` 和 `sam3` 两个固定命令，分别启动项目环境中的 Responses 客户端和 CUDA SAM3，任务通过 SSH 标准输入输出交换请求。模型凭证仍从开发机项目的 `.env` 加载。编译、调度、深度反投影和身体策略仍在 Orin 运行。网页连接使用独立的隧道。

现场绿罐联调在 Orin 完成语义编译，用第 `106188` 帧做首次规划，随后又采集 `133703`、`136691` 两帧复核。第一个绿罐分割候选得分约 0.977。三次决策均引用当次帧、通过调度并生成右手上抬的控制目标；双手命令为 open，命令写入内存。新画面没有显示已经到达，模型也没有宣布完成。验证使用采集时骨盆原点假定重合的局部坐标、稀疏实测反馈和板端 TensorRT，未驱动实机。诊断结束后关闭此次临时连接；下一次按上述方式重新连接。

## 两阶段真机执行（mode 2）

**先把 G1 可靠悬挂，准备好现场急停，再启动身体控制。** 原运动服务释放时可能立即失去支撑。第一次按 R2 前，独立低层控制器就会驱动 29 个身体关节趋向默认姿态。网页与 CLI 共用一个控制 owner；现场只启动这一套身体控制器。打开两个 Orin SSH 终端，均进入 `/home/unitree/workspace/atlas-g1.GZ8gGksR`。在第一个终端执行以下命令，也可使用网页的「启动身体控制」。

```bash
.venv/bin/atlas control start
```

1. 观察网页上的模式交接与默认姿态阶段。用实测输入预热冻结策略后，原生进程通过 Unitree SDK 核对活动服务，必要时释放一次并复查。它取得有效机身反馈后，在标称 5 秒内按 ScaleBridge 的标准关节姿态和启动增益写入目标。默认段结束时锁存实测关节位置并持续保持。观察各关节的目标和实测角度，现场确认身体已进入预期姿态。
2. 维持外部支撑，逐步放低机器人至脚接地、姿态稳定。看到等待校准提示后，按一次实体遥控器 R2，采集该时刻的根姿态作为站姿参考的锚点。确认现场准备好后，松开并再按一次 R2 放行策略。继续沿用已确认的里程计世界坐标和地面零点。
3. Orin 上的冻结 ScaleBFM 根据实测状态产生具名身体目标，通过 LCM 交给唯一的 C++ 身体写入进程。mode 2 逐步跟踪竖直、0.76 m 的骨盆目标和双侧虚拟 TCP。`standing_transition` 表示参考过渡，`standing_tracking` 表示跟踪终点。结合关节实测角度、骨盆高度、倾角和现场观察判断是否站稳。站立阶段可独立运行，手指任务命令数为零。

确认站稳并准备抓取后，在第二个 Orin 终端执行：

```bash
.venv/bin/atlas task start --task-config configs/tasks/real_robot/pick_up_green_can.yaml
```

`task start` 默认通过 Orin 的 `atlas-planner.conf` 连接 `atlas-dev`，分别调用 `model` 和 `sam3`。切换绿瓶只需将任务文件名换为 `pick_up_green_bottle.yaml`。其他站点可用 `--model-worker-command` 和 `--sam3-worker-command` 分别覆盖。

任务在第二个终端选择。控制进程在板端重新加载该任务，核对任务身份以及执行配置与当前真机的兼容性。编译期间身体继续跟踪站立参考。出现 `phase=task` 后，同一个跟踪器开始执行任务，绿罐任务的初始手指命令为 `open/open`。准备失败时，第二个终端返回具体错误，可向同一站立进程重新提交兼容任务。回合完成后两个终端输出结果，模型的 `model_declared_finish` 和现场是否真正持罐离桌分别判断。保持阶段可在控制终端按 Ctrl-C，或在另一 Orin 终端执行 `.venv/bin/atlas control shutdown` 请求停止控制。物理紧急情况使用现场急停。

低层标称每 5 ms 发一次身体命令。两次高层目标之间，低层持续写最近接纳的目标，即使策略某一轮耗时数秒。高层标称每 20 ms 处理新的有效 LowState tick。以网页中策略提交、低层接收、匹配的 DDS 写入回执和实际关节角分别判断各环节。低层高频写入无法替代高层及时更新姿态。相机插值继续使用同一开机时基下的实测包围帧，手部服务使用原有 200 ms 租约。

**遥控阻尼与网页暂停有不同的现场效果。** 低层开始发令后，第一次按 `L2+B` 请求阻尼，低层覆盖当前身体目标并持续发送阻尼命令；释放组合键后再按一次退出。退出或 `atlas control shutdown` 会停止身体发令，机器人可能失去支撑。网页「暂停任务」继续闭环保持身体和最近的手部目标。阻尼报文的实际写入可从低层回执核对，机械效果需要现场验证。

2026-11-29 在 Orin 预热后的 300 次测量中，GPU actor（含数据传输）中位数 4.68 ms、P95 7.89 ms、最大 8.76 ms。实际 mode 2 `TrackingLoop.tick` 用记录的 q/dq/IMU、合成静态里程计、真实状态估计与双手计算以及内存命令接收端，中位数 39.72 ms、P95 42.33 ms、最大 44.57 ms，300/300 次超过 20 ms。这次回放未启用快适应、现场 DDS、相机、模型调度或物理发布。板端 30 个变化状态的 CPU/GPU 最大 raw/history 绝对偏差为 5.96e-6，具名 PD 目标最大偏差为 7.75e-7 rad；该组 q/IMU 来自步行记录，dq 固定取自另一次采集。`online_updates: false` 保留已执行的学习转换，关闭学习线程的在线参数更新。没有独立的现场几何评估时，结果为 `status=unknown`、`geometry_success=null`。

## 网页监控与任务暂停

本站点在 Orin 项目目录运行 `.venv/bin/atlas dashboard --port 8767`，Mac 用 `ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8767:127.0.0.1:8767 mondo-g1-6514` 转发网页，再打开 `http://127.0.0.1:8767`。已有监控台和网页隧道时直接用浏览器访问。打开或刷新页面只查询状态。点击“启动身体控制”并确认后，站姿控制器执行上述模式交接；若已从 CLI 启动，页面会连接已有进程。抓取任务仍用第二个终端提交，规划和网页的 SSH 转发可同时使用。

点击暂停后，先等控制进程回执。请求排队期间仍可能在完成前一个周期。成功应用后，每个新 LowState 驱动同一策略跟踪最后有效的骨盆和 TCP 参考，双手维持最近发送的具体目标。此前还未发过手指命令时只保持身体。手部面板分别显示本地发送、服务反馈和租约时间；确认实物抓取须观察现场。恢复后继续保持并等待恢复边界之后的新配对帧，直到重新规划的动作激活。关闭标签页或断开网页 SSH 隧道后，身体控制进程继续运行。

## ScaleBridge 板端模拟验收

在本机 Orin 上用实际 FP32 TensorRT 引擎、Python LCM 适配器和独立 ARM 模拟程序分别接入绿罐、绿瓶任务。每次经过 1,000 次默认姿态写入和两个模拟 R2 上升沿，再让高层策略停顿 3 秒。下列间隔来自低层模拟写入时间戳。

| 任务 | 停顿期间写入 | 平均间隔 | 最大间隔 | 新策略回执累计（停顿前 → 结束 → 保持目标写入后） | 阻尼写入 |
| --- | ---: | ---: | ---: | --- | ---: |
| 绿罐 | 592 | 5.071 ms | 5.334 ms | 6 → 6 → 7 | 42 |
| 绿瓶 | 592 | 5.065 ms | 5.846 ms | 6 → 6 → 7 | 42 |

两项各采了 6 个未人为停顿的高层周期，合计范围 60.39–71.12 ms，actor 计时 4.75–8.33 ms。两个低层子进程都以 0 退出，读取线程均已停止。这里的相机、手部、规划动作和 DDS I/O 为模拟输入输出。真实运动服务交接、电机跟随、稳站、阻尼机械效果及持罐离桌仍需现场验证。

## 离线回归

在具备项目依赖、pytest、OpenCV、`msgpack` 和 `pyzmq` 的项目环境执行 `python -m pytest -q tools/g1_real/tests`。测试使用 CPU 冻结策略、构造的机身状态和本地 Unix 域套接字。它们覆盖具名机身命令、CRC 样例、故障退出、模式 1/2/7、执行配置、深度解码和 Revo2 报文。
