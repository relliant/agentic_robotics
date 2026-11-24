# 切换与新增任务

## 范围

共享 ATLAS 底座通过任务包选择语义、真实参考输入和可信场景／独立评价插件。当前控制能力仍是 **G1 body29 + Revo2 左右手 + 冻结 ScaleBFM**，不是任意机器人或真机部署框架。新增任务不需要修改公共 compiler、dispatcher、model worker；但必须有人提供真实资产、参考运动和任务插件。改一句 instruction 不会创造不存在的运动能力。

原搬箱任务保留原仓库／箱／货架、运输／支撑／释放／退手／稳定观察要求；没有变成 reach-only 演示。新任务模板仅供填写，不是第二个已验证物理任务。

## 1. 选择一个已准备好的任务包

统一选择参数是 `--task-config`。默认仍使用[搬箱包](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport.yaml)。从仓库根执行：

```bash
TASK=configs/tasks/box_transport.yaml
.venv/bin/atlas task inspect --task-config "$TASK"
```

inspect 不导入场景插件、不加载模型或 CUDA、不联网。输出 task ID、definition digest、公开语义／能力、编译模式、可信插件名称、解析后的资源路径与存在性。**存在不等于有效、稳定或任务可成功。** 缺项不会自动回退搬箱或生成替代参考。

下列命令会调用配置的真实模型服务，仅在需要实际编译时显式执行；本次重构验证没有执行它：

```bash
set -a
source .env
set +a
export API_REASONING_EFFORT=xhigh API_REASONING_SUMMARY=auto
.venv/bin/atlas task compile --task-config "$TASK" \
  --model-trace-output tmp/my_task_model_trace
```

编译结果以 JSON 写到标准输出，可自行保存。`atlas demo compile` 是同一路径的兼容命令，不是另一套七阶段编译器。

下列命令会进行新编译并启动真实 Isaac，**不是 inspect 的后续自动步骤，也不是本次授权的离线验证命令**：

```bash
OMNI_KIT_ACCEPT_EULA=Y DISPLAY=:1 .venv/bin/atlas run \
  --task-config "$TASK" --debug-only --seed 17 \
  --model-trace-output tmp/my_task_model_trace
```

`--debug-only` 只跑单个 debug，不附带 main 组。默认非 headless，启动后显示原生面板。`atlas run` 本身不自动录机器人视频；完整视频由现有 recorder wrapper 负责，公开事件的归档／离线渲染见[过程回看指南](/home/sia_luo/Project/agentic_robotics/docs/model_process_video.md)。旧封存录像缺失的模型文字不能事后补造。

### 官方七任务配置

| 配置 | 任务目标／场景 |
|---|---|
| [box_transport.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport.yaml) | 原仓库箱子搬运、货架支撑、释放、退手及稳定观察；原包保留 |
| [double_desk.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/double_desk.yaml) | 双桌场景中的锤子入筐，不是另一个箱子任务 |
| [boxing_bag.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/boxing_bag.yaml) | 当前官方静态 BoxingTarget 场景，不使用旧悬挂沙袋变体 |
| [warehouse_navigation.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/warehouse_navigation.yaml) | live validation 仓库、目标标志和六个障碍物 |
| [open_door.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/open_door.yaml) | live inference 物理门、门把手／门闩和通过门口 |
| [sit_sofa.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/sit_sofa.yaml) | 原沙发场景与箱形障碍，坐到实际座面 |
| [football_single.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/football_single.yaml) | 单球门踢球，使用实际数值源作 reference-only 编译 |

新增六包复用当前 Revo2 physical-links 资产、原身体控制及初始等待 catalog。它们不是六套新的 ScaleBFM 输入适配，也不是六条开环播放脚本。模型仍根据所选任务和真实参考规划动作；腿部任务未扩展为脚部快速残差学习。各包的准备／离线验证状态见[实现状态](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md)，**本轮不包含新任务原生运行或成功率结论**。

记录时的场景版本与当前 live profile 分开保存；版本不同不构成拒绝参考的门槛，但不能偷偷切回 replay 场景或关闭门闩以改变任务。官方数据的许可证与场景资产的许可证分别核对，数据可下载不代表所有资产授权已验证。

## 2. 新建任务

复制并填写[任务模板](/home/sia_luo/Project/agentic_robotics/configs/tasks/template.yaml)，保留原包。模板的 `REPLACE` 路径和 `your_task_module` 不能直接运行。

### 公开定义

- `id`：新的稳定任务标识；`revision`：定义修订，正整数。
- `instruction`、`semantics.objectives`：任务目标，不写手工执行顺序。
- `entities`：任意命名实体 ID → grounding phrase；可以为空、单实体或多个实体。
- `predicates`：每项的自然语言含义和依赖的实体 ID。reviewer 返回 true／false／null，unknown 不能伪装成成功。
- `outcomes`：报告用的谓词集合与序列观测要求。它们**不是执行／释放／重试／finish 的放行门槛**；模型决定动作，独立模拟器评价另报。
- `revision_fields`：慢修订允许改的 `entities`（只能改短语，不换实体 ID）、`completion_phrase`、`predicate_params`。不能改任务身份、资产、参考来源、机器人或执行能力。
- `capabilities.hand_modes`：左右分别列出已有控制器支持的模式子集；当前是 open/preshape/close/carry/release。release 使用 open pose，但有独立插值时长，不是任意关节控制。

阶段是模型给出的描述性字符串，不是全局 enum，也没有固定七阶段数量或顺序。多个 segment 可以使用相同 label，但每段必须有唯一 `segment_id`。

### 执行选项

`execution` 声明初始描述性阶段、初始双手模式、默认 attempt 标签及可用 profile，不是任务状态机。

- 必须存在 `tracking: {adaptation: false}`。
- 若任务需要快速残差适应，显式声明 profile 的 `adaptation: true`，并在 `learning_attempt_kinds` 列出适用 attempt 标签；两者同时满足才启用。
- `phase_profiles` 给编译段提供 profile 默认值；`stage_profiles` 为在线 execute 的 stage 提供默认值。模型也可以在 execute 明确选择 `execution_profile`。
- `release_bias_ticks` 是该 profile 被实际激活时执行的平滑 bias 释放效果，不是公共代码推断“下一步应退手”。
- `auxiliary_holds` 可选；只有包明确声明才派生辅助等待参考。不会统一生成 post-release wait 或强制 successor 链。

左右手不同的 execute 示例（非可直接提交的完整 decision，来源／身份由当前请求提供）：

```json
{
  "kind": "execute",
  "stage": "LEFT_APPROACH",
  "reference_id": "actual_source__left_approach_1",
  "hand_stages": {"left": "close", "right": "open"},
  "attempt_kind": null,
  "reason": "Use the selected reference with independent hand commands.",
  "execution_profile": "tracking",
  "tcp_offset_local": [[0.22, 0, 0], [0, 0, 0]]
}
```

名义 TCP 偏移已没有 0.15m 幅值上限，但仍要求 finite 的 pelvis-local 左右 `[2,3]` 数组。保留 quintic、动态插值时长与每 tick 0.008m 速率；null 保留，零目标平滑撤销。它没有增加 IK／碰撞可行性保证。独立 fast 残差的每坐标 ±0.12m、探索、投影和速率限制未取消。

## 3. 提供真实参考或示范

相对路径都按**项目根**解析，不按 YAML 所在目录解析。插件私有内容中的路径是否解析由该插件定义；公共 `required_assets`、robot、inputs 使用 loader 规则。

- `inputs.reference_config`：真实初始等待 catalog，沿用现有 catalog 格式。
- `inputs.source_references`：真实 source ID → NPZ/JSON 共用 stem。加载检查实际 ID、50Hz、命名布局、坐标和区间；切片保留原帧和 provenance。
- demo 模式：填 `demo_manifest`，授权 demo 媒体；只宣称 manifest 实际提供的机器人媒体／人类媒体来源。
- reference-only：`demo_manifest: null`。仍由 TaskCompiler 模型根据真实 source catalog 规划，**没有伪造 demo 或 read-demo 工具**。
- 可跨任务复用 NAS／官方 reference；新任务 binding 与原 source identity 分开，不改原 motion 的 task/demo provenance，也不一律标成 official_dataset。
- 缺 foot-support 标签仍保持 unknown，不构成运行这些参考的新增门槛。

CLI 的可选 positional manifest、`--reference ID=PATH`、`--reference-config PATH` 是明确覆盖，纳入 digest。`--reference` 提供的新映射整体替换包内映射；重复 ID 报错。省略时使用包内值。

## 4. 实现场景与独立评价插件

`root_plugin: module:function` 是人编写可信配置指定的入口，**不允许模型提交代码或改插件**。接口位于[task_plugin.py](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/task_plugin.py)，原搬箱实现位于[box_transport.py](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/tasks/box_transport.py)。

工厂接收解析后的 task 私有配置和 robot 配置，返回实现以下接口的对象：

- `physics_dt_s`、`substeps_per_control_tick`：当前 0.001 秒 ×20，50Hz 控制。
- `make_sim_cfg()`、`make_scene_cfg()`：构造原生配置。
- `post_spawn()`：场景后处理，不推进 physics。
- `randomize_episode(scene, *, seed)`：仅在 episode 开始随机化／reset。
- `evaluate(scene)`：内部 GT 的独立评价，仅输出评价结果，不把 GT 带进 observation/model/learner。
- 可选 `after_control_tick(scene)`：每个完整控制 tick 的二十次子步后、render／RGB-D／观测前调用一次。用于门闩等任务局部物理交互；不能推进 physics 或写机器人动作。未提供时保留旧行为，非 callable 配置报错。异常作为控制故障传播；部分子步失败不会调用。episode reset 仍通过 `randomize_episode`，attempt 重试不能重置门闩或世界。

`robot.initial_quaternion_wxyz` 可选，必须是有限、近单位（范数误差 ≤1e-5）的四维 wxyz 数值；新任务构造 helper 归一化后用于初始世界朝向。缺省不会向配置写入默认值或改变旧 digest。它不改变身体默认关节角或执行中姿态。

场景必须提供共享 adapter 所需的 robot 与 RGB-D camera 接口。插件不能调用另一套 `env.step` 或额外 simulation.step。IsaacArenaAdapter 始终是唯一 stepper。按插件需求配置 `required_assets` 与私有 `plugin_config`；插件应验证所有支持字段，未知字段报错，不静默忽略。

AppLauncher 启动后才导入需要 Isaac 的插件。inspect 不执行插件，因而不会证明插件可导入或其私有 schema 正确。模型只接收显式 public_context，不接收整份 YAML、随机化状态、私有评价几何、source 本机路径或秘密。

## 5. 任务隔离、切换和兼容

一次 application 固定 `task_id + definition_digest`，同任务慢语义修订另用 `spec_version`。结束并关闭 application 后，再构造新 application 切换任务；不支持运行中热换场景。

身份贯穿编译、参考 binding、worker job、capture 来源、review／decision、session/evidence、结果和 trace。E/A/V/S 数字相同也不能串入另一任务。相同任务的旧观测不因年龄被拒绝；来源、身份、schema、数值和物理约束仍检查。

不同任务新建 learner/replay；debug 与 main learner 仍隔离，同任务 main episode 间学习仍保留。可选快照包含 opaque scope（任务、机器人命名布局、TCP/action 维度、fast 与 hand 配置）；旧无 scope 或不匹配快照不会静默跨任务加载。

旧 schema-v1 只对历史搬箱 ID 做显式迁移；旧 compiled JSON 必须通过 [load_compiled_task](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/storage/tasks.py) 的 `allow_legacy_box=True` 并提供所选任务与实际 source/demo context。它不重写历史文件，也不会把任意旧 JSON 猜成新任务。

## 验证边界

离线 fixtures 使用真实编译／参考准备／应用装配／spawned fake model／CPU 冻结 actor，加上不进行物理的反馈。它们能检查双手独立命令、task A/B/A、重试不 reset、连续等待、语义修订和归档；**不能证明新任务物理可行、Revo2 稳定、真实服务支持 xhigh 或公开摘要**。历史 Dex3/Revo2 失败结果与已交付视频仍保留，没有因通用化而变成成功。
