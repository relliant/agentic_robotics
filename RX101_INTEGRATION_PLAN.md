# RX101 V2（31-DoF）机器人接入与多机器人切换计划

> 制定日期：2026-11-27  
> 源模型路径：`/home/sia_luo/Project/RX_tendor_sim/URDF_RX101_ASSY_V2_31dof_202608251956`（只读引用，不修改源目录）

---

## 1. 背景与目标

当前仓库的任务配置、仿真适配器与控制管线主要面向 Unitree G1（29-DoF 身体 + Revo2/Dex3 灵巧手 + `ScaleBFM` 全身跟踪器），在多处存在 G1 专属硬编码（根 link `pelvis`、相机挂载 `torso_link`、摔倒高度 `0.30 m`、`body_dof == 29` 强校验、MuJoCo 仅允许 `mjJNT_HINGE` 驱动关节与 `dex3` 手部、运行时直接实例化 `ScaleBFMTracker`）。

本计划的目标是在**不破坏现有 G1 在 Isaac / MuJoCo 下所有行为与配置**的前提下，将 **RX101 V2（31-DoF）** 接入当前仓库，并补齐多机器人切换架构，使支持该架构的任意任务均可通过 `--robot-config` 在 **Isaac 与 MuJoCo 双后端** 下显式切换 G1 或 RX101。

### 已确认设计决策
- **全身控制策略**：先建立 `WholeBodyController` 抽象接口与双后端多机器人资产/配置切换，为 RX101 提供显式策略插件接入点；在真实 RX101 策略就绪前严格 fail-fast，不伪造未验证的平衡控制器，也不套用 G1 `ScaleBFM` checkpoint。
- **目标仿真后端**：同时覆盖 **Isaac（USD）** 与 **MuJoCo（MJCF）** 双后端，统一通过 `--robot-config` 切换。
- **RGB-D 相机挂载**：将相机挂载从任务配置硬编码中解耦至 Robot Profile（可选 `camera_mount`），RX101 默认挂载于 `neck_pitch_link`；未声明时回退任务原有配置以保持向后兼容。

---

## 2. RX101 V2 源资产盘点（只读实测）

源文件：`/home/sia_luo/Project/RX_tendor_sim/URDF_RX101_ASSY_V2_31dof_202608251956/urdf/URDF_RX101_ASSY_V2_31dof_202608251956.urdf`  
（注：同目录 `.csv` 与 URDF 在部分质量和夹爪限位上存在差异，统一以 URDF 为准。）

- **总体规模**：36 个 link，35 个 joint，总质量 **19.7134 kg**（所有 link 均有正质量与非零惯量对角项）。
- **网格资源**：36 个 `.STL` 文件（`meshes/<link-name>.STL`），每个 link 同时作为 visual 与 collision 网格，无独立简化碰撞体。
- **根 link 与零位关键坐标**（相对 `base_link`）：
  - 根 link：`base_link`（无 `pelvis` / `torso_link`）
  - 末端足部 link：`l_ankle_roll_link` `[0.0, 0.074, -0.484] m`、`r_ankle_roll_link` `[0.0, -0.074, -0.484] m`（显著矮于 G1）
  - 躯干上段：`waist_pitch_link` `[0.0, 0.0, 0.08] m`
  - 颈部末端：`neck_pitch_link` `[-0.0002, -0.0185, 0.373] m`（注意：`neck_yaw_link` 挂载于 `waist_yaw_link`，而非 `waist_pitch_link`）
  - 腕部与夹爪基座：`l_wrist_pitch_link` `[0.15, 0.1, 0.15] m`、`l_gripper_link` `[0.2623, 0.1298, 0.15] m`、`r_gripper_link` `[0.2623, -0.1298, 0.15] m`
  - URDF 中无内置相机、palm、TCP 或传感器 link。

### 自由度分解（31 个独立主动 DoF + 2 个 mimic 关节）

| 部位 | 独立 DoF | 关节清单与特征 |
| :--- | :---: | :--- |
| 双腿 | 12 | `l/r_hip_pitch_joint`、`l/r_hip_roll_joint`、`l/r_hip_yaw_joint`、`l/r_knee_joint`、`l/r_ankle_pitch_joint`、`l/r_ankle_roll_joint`（revolute） |
| 腰部 | 3 | `waist_yaw_joint`、`waist_roll_joint`、`waist_pitch_joint`（revolute） |
| 双臂与手腕 | 12 | `l/r_shoulder_pitch_joint`、`l/r_shoulder_roll_joint`、`l/r_shoulder_yaw_joint`、`l/r_elbow_joint`、`l/r_wrist_roll_joint`、`l/r_wrist_pitch_joint`（revolute，无 `wrist_yaw`） |
| 颈部 | 2 | `neck_yaw_joint`、`neck_pitch_joint`（revolute） |
| 平行夹爪 | 2（+2 mimic） | 固定基座 `l/r_gripper_joint`；主动 `prismatic` 关节 `l/r_finger1_joint`（`[-0.0285, 0.014] m`，effort `15`，vel `0.1`）；从动 mimic `prismatic` 关节 `l/r_finger2_joint`（`[-0.014, 0.0285] m`，`multiplier=-1, offset=0`） |
| **合计** | **31** | **29 个转动身体关节 + 2 个主动平行夹爪移动关节（+2 mimic）** |

---

## 3. 当前仓库阻塞点清单

1. **配置与任务身份校验**（`src/atlas_harness/storage/tasks.py`）：
   - `capabilities.body_dof` 硬编码校验 `!= 29`；
   - Robot Profile 未声明 `root_body`、`fall_height_m`、`camera_mount`、`controller_config`；
   - `asset_source` 白名单仅含 `{"urdf", "scaletrack_revo2", "scaletrack_dex3"}`（Isaac）与 `{"mjcf"}`（MuJoCo）。
2. **手部控制器工厂**（`src/atlas_harness/adapters/hands.py`）：
   - 仅支持 `dex3` 与无 discriminator 的 `revo2`，尚无单主动+从动 mimic 平行移动夹爪控制器。
3. **全身控制器绑定**（`src/atlas_harness/app/runtime.py`、`src/atlas_harness/app/composition.py`）：
   - 直接实例化 `ScaleBFMTracker`（硬编码 29 维 G1 关节与 14 个命名 link），无统一的 `WholeBodyController` 抽象与工厂；
   - `TrackingLoop.measured_poses_world` 将根位姿键名固定为 `pelvis`（保留外部语义键兼容性时需从观察根位姿读取而非硬查 `body_pose_w["pelvis"]`）。
4. **Isaac 后端适配**（`src/atlas_harness/adapters/isaac_arena/{shared_robot,launcher,adapter,tasks/common,tasks/box_transport}.py`）：
   - `shared_robot.py` 与 `adapter.py` 硬编码 29 关节数量；
   - `tasks/common.py` 硬编码接触传感器路径 `/World/envs/env_.*/Robot/pelvis/.*` 与任务级 `camera.link`；
   - `adapter.py` 摔倒高度阈值硬编码 `0.30 m`。
5. **MuJoCo 后端适配**（`src/atlas_harness/adapters/mujoco/{adapter,launcher,tasks/box_transport}.py`）：
   - `adapter.py` 仅允许 `mjJNT_HINGE` 关节（拒绝 `mjJNT_SLIDE`），硬编码 29 关节与 `0.30 m` 摔倒阈值；
   - `launcher.py` 直接读取 `configs/control/scalebfm.yaml`，且仅允许 `dex3` 手部；
   - `tasks/box_transport.py` 强绑定预导出的固定场景+G1 MJCF，尚未支持按 `--robot-config` 动态组合场景与机器人。

---

## 4. 分阶段实施方案

### Phase 1：Robot Profile Schema 与多机器人配置体系
- **扩展 `src/atlas_harness/storage/tasks.py`**（对现有 G1 v1 Profile 保持完全向后兼容）：
  - 在 Robot Profile 中新增可选字段：
    - `root_body`（缺省 `"pelvis"`；RX101 为 `"base_link"`）
    - `fall_height_m`（缺省 `0.30`；RX101 设为 `0.20`）
    - `camera_mount`（可选 `{link, offset: {xyz_m, quat_wxyz}}`；RX101 默认挂 `neck_pitch_link`，未提供时沿用任务 `camera.link`/`offset`）
    - `controller_config`（指向全身控制器配置 YAML；G1 默认 `configs/control/scalebfm.yaml`，RX101 指向显式控制器声明）
  - 扩展 Isaac `asset_source` 白名单增加 `"rx101_usd"`，继续严格拒绝未知 `asset_source`；
  - 将 `capabilities.body_dof` 校验放宽为与选中 `body_config` 中唯一 `joint_names` 数量匹配的正整数；
  - 将 `robot_profile` 与 `controller_config` 的内容哈希纳入 `TaskDefinition.definition_digest`，确保切换机器人或控制器时任务身份与 `FastLearner` scope 自动隔离。
- **新增 RX101 配置文件（`configs/robots/`）**：
  - `configs/robots/rx101_body.yaml`：29 个转动身体关节名称、默认站姿、初始 PD 刚度/阻尼、armature、action_scale、URDF `effort_limit`/`velocity_limit`、`selected_body_names`（含 `base_link`、`waist_pitch_link`、`neck_pitch_link`、双侧髋/膝/踝/肩/肘/腕）。
  - `configs/robots/rx101_gripper.yaml`：`controller: parallel_gripper`，声明左右侧 `l/r_finger1_joint` 限位（`[-0.0285, 0.014]`）、五阶段位置目标、`l/r_finger2_joint` mimic 关系（`multiplier: -1.0, offset: 0.0`）、执行器参数及 `l/r_gripper_link` TCP 偏置。
  - `configs/robots/rx101_v2_isaac.yaml` 与 `configs/robots/rx101_v2_mujoco.yaml`：分别面向 Isaac 和 MuJoCo 后端的完整 Robot Profile。

### Phase 2：平行夹爪控制器（`parallel_gripper`）
- 新增 `src/atlas_harness/adapters/gripper/hand.py`：
  - 复用 `HandStage`（`open` / `preshape` / `close` / `carry` / `release`）五阶段状态机与时间插值逻辑，兼容现有 `TrackingLoop` 调用契约；
  - 输出主动 `l/r_finger1_joint` 及按 mimic 规则展开的 `l/r_finger2_joint` 目标，严格校验米制位置限位与符号；
- 扩展 `src/atlas_harness/adapters/hands.py`：
  - 增加 `_validate_parallel_gripper`，注册 `controller == "parallel_gripper"` 到 `validate_hand_config`、`create_hand_controller`、`initial_hand_targets` 与 `public_hand_context`（确保 VLM/Planner 获得无路径泄漏的夹爪上下文）。

### Phase 3：`WholeBodyController` 抽象与运行时解耦
- 新增 `src/atlas_harness/adapters/controllers.py`：
  - 定义 `WholeBodyController` 协议（`joint_names`、`body_names`、`mode`、`reset()`、`act()` 及可选 `reference_fk()`）；
  - 注册 `scalebfm` 后端指向现有 `ScaleBFMTracker`；
  - 为非 G1 机器人（如 RX101）提供显式控制器配置与工厂入口：
    - 当 `controller_config` 声明的策略尚未配置真实 checkpoint/插件时，在构建阶段显式 fail-fast 报错，严禁静默回退到 G1 `ScaleBFM`；
    - 预留标准插件/checkpoint 注册点，后续接入训练好的 RX101 策略（Torch/ONNX/IsaacLab）时无需再改运行时主干。
- 更新 `src/atlas_harness/app/runtime.py` 与 `src/atlas_harness/app/composition.py`：
  - 通过 `controller_config` 与控制器工厂创建 tracker，替换对 `ScaleBFMTracker` 与 `configs/control/scalebfm.yaml` 的硬编码；
  - 保持现有 G1 默认路径（含 mode 1/2/7 与 `FastLearner` scope）零回归。

### Phase 4：Isaac 与 MuJoCo 双后端多机器人适配
- **Isaac 后端**：
  - `src/atlas_harness/adapters/isaac_arena/shared_robot.py`：移除 `len(body_names) != 29` 硬编码，改为校验非空唯一且各参数字典键集与 `joint_names` 精确一致；`hand_actuator_config` 支持 `parallel_gripper`。
  - `src/atlas_harness/adapters/isaac_arena/launcher.py`：接受 `asset_source="rx101_usd"`，透传 `root_body`、`fall_height_m`、`camera_mount`、`controller_config`。
  - `src/atlas_harness/adapters/isaac_arena/adapter.py`：解除 `len(body_names) != 29` 限制；将 `fall_height_m` 参数化（默认 `0.30`）。
  - `src/atlas_harness/adapters/isaac_arena/tasks/common.py` 与 `box_transport.py`：
    - 接触传感器 prim 路径改为 `/World/envs/env_.*/Robot/{root_body}/.*`；
    - 相机 prim 路径与偏置优先读取 `robot["camera_mount"]`，未配置时回退 `task["camera"]`；
    - 允许加载 `rx101_usd` 资产。
- **MuJoCo 后端**：
  - `src/atlas_harness/adapters/mujoco/adapter.py`：
    - `_joint()` 同时支持 `mjJNT_HINGE` 与 `mjJNT_SLIDE`（供平行夹爪移动副使用）；
    - 解除 `len(body_joint_names) != 29` 硬编码；
    - 支持配置 `fall_height_m`（默认 `0.30`）。
  - `src/atlas_harness/adapters/mujoco/launcher.py`：
    - 解除 `body29` 与 `dex3` 硬编码，支持 `parallel_gripper` 执行器与关节动力学校验（被动 mimic 关节由 MuJoCo `equality/joint` 约束驱动，不要求独立主动执行器）；
    - 从选中 Robot Profile / `controller_config` 读取 `selected_body_names` 与 `root_body`，不再硬编码读取 `configs/control/scalebfm.yaml`。
  - `src/atlas_harness/adapters/mujoco/tasks/box_transport.py`（及后续 MuJoCo 任务插件）：
    - 支持基于任务场景 MJCF 与选中 `robot["mjcf_path"]` 的显式组合/校验，绑定选中机器人的 `root_body`、`freejoint`、初始高度与相机名称，使同一 MuJoCo 任务可通过 `--robot-config` 切换 G1 或 RX101。

### Phase 5：RX101 双后端资产导出工具与 CLI 集成
- 新增 `tools/export_rx101_assets.py`（只读源 URDF，绝不改写 `/home/sia_luo/Project/RX_tendor_sim/`）：
  - **源校验**：校验源 URDF 与全部 36 个 STL 网格的字节大小与 SHA-256，产出受控 manifest；
  - **`mjcf` 子命令**：离线生成 `assets/robots/rx101_v2/robot.xml` 与网格拷贝/引用，包含：
    - `base_link` `freejoint`；
    - 29 个转动关节 + 4 个夹爪 `slide` 关节（其中 `l/r_finger2_joint` 绑定 `<equality><joint ... polycoef="0 -1 0 0 0"/>` mimic 约束）；
    - 31 个显式 PD 驱动 `<actuator><motor .../>`（与 `MuJoCoAdapter` 的 `mjDYN_NONE / mjGAIN_FIXED / mjBIAS_NONE` 契约一致，且关节无额外被动阻尼/弹簧）；
    - 挂载于 `neck_pitch_link` 的 RGB-D 相机元素；
    - 生成带 SHA-256 的资产 manifest。
  - **`usd` 子命令**：在显式启动 Isaac `AppLauncher` 后调用 `convert_robot_urdf_after_app_launch` 生成 `assets/robots/rx101_v2/rx101_v2_31dof.usd`，并校验 `l/r_finger2_joint` mimic 约束与链接层级。
- **CLI 集成**（`src/atlas_harness/app/cli.py`）：
  - 确保 `atlas task inspect --task-config <task.yaml> --robot-config <robot.yaml>` 对任意 `(任务, 机器人)` 组合均能正确输出资产就绪状态、手部上下文与 `definition_digest`。

---

## 5. 关键修改与新增文件总览

| 类型 | 文件路径 | 核心职责 |
| :--- | :--- | :--- |
| 新增配置 | `configs/robots/rx101_body.yaml` | RX101 29 个转动身体关节参数与 `selected_body_names` |
| 新增配置 | `configs/robots/rx101_gripper.yaml` | `parallel_gripper` 限位、五阶段目标、mimic 与 TCP |
| 新增配置 | `configs/robots/rx101_v2_isaac.yaml`、`configs/robots/rx101_v2_mujoco.yaml` | RX101 双后端完整 Robot Profile |
| 新增模块 | `src/atlas_harness/adapters/gripper/hand.py` | 平行夹爪五阶段状态机与 mimic 展开 |
| 新增模块 | `src/atlas_harness/adapters/controllers.py` | `WholeBodyController` 协议与控制器工厂/注册表 |
| 新增工具 | `tools/export_rx101_assets.py` | RX101 源校验、MJCF 导出、USD 导出与 manifest 生成 |
| 修改核心 | `src/atlas_harness/storage/tasks.py`、`src/atlas_harness/adapters/hands.py`、`src/atlas_harness/app/runtime.py`、`src/atlas_harness/app/composition.py`、`src/atlas_harness/app/cli.py` | Profile Schema 扩展、夹爪工厂、控制器解耦与 CLI 检查 |
| 修改 Isaac | `src/atlas_harness/adapters/isaac_arena/{shared_robot,launcher,adapter,tasks/common,tasks/box_transport}.py` | 支持 `root_body`、`fall_height_m`、`camera_mount` 与通用 body DoF |
| 修改 MuJoCo | `src/atlas_harness/adapters/mujoco/{adapter,launcher,tasks/box_transport}.py` | 支持 `mjJNT_SLIDE`、`parallel_gripper` 与场景-机器人动态组合 |

---

## 6. 验证与验收门控

1. **纯离线单元测试（无 GPU/仿真依赖）**：
   - 运行现有全量单测，确认 G1（Revo2/Dex3、Isaac/MuJoCo、mode 1/2/7）零回归；
   - 新增单测覆盖：
     - RX101 Isaac/MuJoCo profile 解析、`definition_digest` 隔离与未知字段拒绝；
     - `parallel_gripper` 五阶段插值、限位裁剪与 `finger2 = -finger1` mimic 展开；
     - `WholeBodyController` 工厂对机器人-策略错配及未配置策略的显式 fail-fast；
     - `MuJoCoAdapter` 对 `mjJNT_SLIDE` 与自定义 `fall_height_m` 的处理。
2. **CLI 多机器人切换检查**：
   - 分别以 `--robot-config configs/robots/rx101_v2_isaac.yaml` 与 `configs/robots/scaletrack_g1_dex3.yaml` 运行 `atlas task inspect`，核验资产路径、相机挂载、手部上下文与 `definition_digest` 正确切换（MuJoCo 侧同理）。
3. **MuJoCo 资产与物理前序冒烟（CPU）**：
   - 导出 `assets/robots/rx101_v2/robot.xml` 后，通过 `launch_mujoco(..., robot_config="configs/robots/rx101_v2_mujoco.yaml")` 完成场景加载、`reset_episode()`、1 次 `mj_forward`、`neck_pitch_link` RGB-D 采集（非全黑、深度有限）以及 5 步零目标/夹爪开合 `control_tick`。
   - 仅验收数值有限、mimic 联动与传感器/执行器通路，不宣称站立平衡或闭环任务成功。
4. **Isaac USD 资产与场景前序冒烟（GPU）**：
   - 导出 `assets/robots/rx101_v2/rx101_v2_31dof.usd` 后，验证 `launch_isaac_arena(..., robot_config="configs/robots/rx101_v2_isaac.yaml")` 可正常创建 `Articulation`、`base_link` 接触传感器与 `neck_pitch_link` 相机，并完成 `reset_episode()` 与 RGB-D 采集。

---

## 7. 非目标与安全边界

- 不修改 `/home/sia_luo/Project/RX_tendor_sim/` 下的任何原始文件；
- 不以 G1 `ScaleBFM` 或未验证的启发式站立控制器冒充 RX101 闭环策略；
- 不改变现有 G1 任务（含 `Atlas-Move-PickPlace-Box-G129-Revo2-v0` 及 Scene13 等）的物理步长（1 ms × 20）与评估语义。
