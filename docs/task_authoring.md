# 切换与新增任务

## 范围

共享 ATLAS 底座通过任务包选择语义、真实参考输入和可信场景／独立评价插件。身体控制固定为 **ScaleTrack G1 body29 + 冻结 ScaleBFM**；`--robot-config` 只能在已准备的整机手部／资产 profile 之间选择，不能替换身体策略、训练、P/I 映射或把系统变成真机部署框架。新增任务不需要修改公共 compiler、dispatcher、model worker；但必须有人提供真实资产和任务插件，mode 7 还要求实际参考运动。mode 1/2 可不提供全身 motion，直接接受稀疏世界系目标；这不证明任意目标可达或稳定。改一句 instruction 不会创造不存在的运动能力。

原搬箱任务保留原仓库／箱／货架、运输／支撑／释放／退手／稳定观察要求；没有变成 reach-only 演示。新任务模板仅供填写，不是第二个已验证物理任务。

## 1. 选择一个已准备好的任务包

统一选择参数是 `--task-config`。默认仍使用[搬箱包](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport.yaml)。从仓库根执行：

```bash
TASK=configs/tasks/box_transport.yaml
.venv/bin/atlas task inspect --task-config "$TASK"
```

inspect 不导入场景插件、不加载模型或 CUDA、不联网。输出 task ID、definition digest、公开语义／能力、编译模式、可信插件名称、解析后的资源路径与存在性。**存在不等于有效、稳定或任务可成功。** 缺项不会自动回退搬箱或生成替代参考。

下列命令会调用配置的真实模型服务，仅在需要实际编译时显式执行；inspect 与离线 fixture 不会自动调用它：

```bash
set -a
source .env
set +a
export API_REASONING_EFFORT=xhigh API_REASONING_SUMMARY=auto
.venv/bin/atlas task compile --task-config "$TASK" \
  --model-trace-output tmp/my_task_model_trace
```

编译结果以 JSON 写到标准输出，可自行保存。`atlas demo compile` 是同一路径的兼容命令，不是另一套七阶段编译器。

下列命令会进行新编译并启动真实 Isaac，**不是 inspect 的后续自动步骤，也不是离线验证命令**：

```bash
OMNI_KIT_ACCEPT_EULA=Y DISPLAY=:1 .venv/bin/atlas run \
  --task-config "$TASK" --debug-only --seed 17 \
  --model-trace-output tmp/my_task_model_trace
```

`--debug-only` 只跑单个 debug，不附带 main 组。默认非 headless，启动后显示原生面板。`atlas run` 本身不自动录机器人视频；完整视频由现有 recorder wrapper 负责，公开事件的归档／离线渲染见[过程回看指南](/home/sia_luo/Project/agentic_robotics/docs/model_process_video.md)。旧封存录像缺失的模型文字不能事后补造。

### 机器人 profile 选择

`--task-config` 始终选择任务包；可选的 `--robot-config` 独立选择一个完整机器人 profile。它只替换任务 YAML 中的硬件选择（robot ID、body/hand config、asset source/USD 和 articulation self-collision）；任务的场景、可信插件、初始位置／朝向、参考、评价和私有 `plugin_config` 仍由任务包拥有。省略该参数保留任务原有机器人选择，不额外注入 profile 身份；显式 profile 的规范内容进入 digest 和 learner compatibility scope，因此切换 profile 必须关闭并重建 application，不能与另一 profile 共享 replay 或 snapshot。此次 schema-v3 语义迁移会有意改变旧 v1/v2 定义的 digest；省略 robot selector 不会撤销这次迁移或继续沿用旧语义 learner。

当前 profile 为：

| profile | robot ID／资产 | 手部与 TCP |
|---|---|---|
| [scaletrack_g1_dex3.yaml](/home/sia_luo/Project/agentic_robotics/configs/robots/scaletrack_g1_dex3.yaml) | `scaletrack_g1_dex3`；`scaletrack_dex3`；self-collision=true | 每手 7 个独立 Dex3 仿真关节；虚拟 wrist TCP 使用与先前 Revo2 mount+TCP 相同的派生 wrist-local offset `[0.1315, ±0.0029999997115406985, -2.8845930144516527e-10]` m，仍未标定。正式 USD 已由 `atlas robot compose-scaletrack-dex3` 生成并静态复开：43 revolute joints、46 rigid bodies、1 articulation root；这不是物理接入或任务成功。 |
| [scaletrack_g1_revo2.yaml](/home/sia_luo/Project/agentic_robotics/configs/robots/scaletrack_g1_revo2.yaml) | `scaletrack_g1_revo2_physical_links`；`scaletrack_revo2`；self-collision=false | 每手 6 个独立 command channel，10 个关节由原生 mimic 约束耦合；虚拟 wrist/base TCP 未校准。 |

两者都保留冻结 body29/ScaleBFM，手目标独立于 29D body action。profile 不是动态热切换选项，也不证明 TCP、碰撞、抓取或任务可行。示例：

```bash
TASK=configs/tasks/box_transport.yaml
ROBOT=configs/robots/scaletrack_g1_dex3.yaml
.venv/bin/atlas task inspect --task-config "$TASK" --robot-config "$ROBOT"
```

同一 `--robot-config` 也传给 `task compile`、兼容的 `demo compile` 与 `run`。inspect 仅显示解析后的 profile/路径与 digest，不导入插件、模型或 Isaac。

### 仿真后端选择：Isaac 与正在接入的 MuJoCo（2026-11-26）

任务顶层可选 `simulator_backend: isaac | mujoco`；省略按 Isaac 解释，但不把默认字段补入旧 canonical identity。仍只用 `--task-config` 选择任务／后端，`--robot-config` 独立选择匹配后端的整机 profile，不增加 `--simulator`。已有七任务和旧 profile 不改写；不同后端不得复用 compiled/replay/snapshot 身份。

新增 [MuJoCo 搬箱配置](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport_mujoco.yaml)与 [MuJoCo Dex3 profile](/home/sia_luo/Project/agentic_robotics/configs/robots/scaletrack_g1_dex3_mujoco.yaml)。新 profile 仍为 schema1，显式声明 `simulator_backend: mujoco`、`asset_source: mjcf` 与 `mjcf`，不能混用 Isaac 的 `usd` 字段。错误后端组合直接报错，不自动转换资产或更换机器人。

**当前这两个新配置不是可运行任务承诺。** 正式原场景 MJCF／manifest 尚未完成；inspect 会如实列出缺失文件。以下命令仅解析配置，不启动 MuJoCo、模型或 CUDA：

```bash
.venv/bin/atlas task inspect --task-config configs/tasks/box_transport_mujoco.yaml \
  --robot-config configs/robots/scaletrack_g1_dex3_mujoco.yaml --control-mode 2
```

MuJoCo 的可信工厂与[插件接口](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/mujoco/task_plugin.py)是后端本地接口，不要求实现 Isaac 的 `make_scene_cfg`。工厂先检查明确的 scene／robot／asset manifest，真实 manifest SHA 固定在新任务私有 `plugin_config` 中；`validate_model` 核对原生模型，`randomize_episode` 只在 episode reset 使用，`evaluate` 仍模拟器私有。可选 `after_control_tick` 不得额外推进物理。MuJoCo adapter 是该后端唯一 stepper；不会同时调用 `env.step` 或 donor controller。新增字段不恢复插件整包 unknown-key 拒绝。

原生静态 RGB-D／状态、机器人草稿检查已经通过，**不是原场景加载、机器人动力学或任务成功**。箱体任务尺度下的COM／惯量已由零步PhysX查询取得，并通过独立积分及箱体MJCF零步核对；不再是缺失的源属性。固定／mocap刚体绑定的零半径direct flex已通过合成面及真实136个仓库／货架碰撞网格的零步核对：不增加DOF，保留源三角索引、顶点与货架开口。源四边形显式按0–2拆分，raw货架面不冒充PhysX meshSimplification；完整组合场景、材质和正式发布仍未完成。不能用实心凸包或任意惯量代替。实现状态和运行边界见[运行说明](/home/sia_luo/Project/agentic_robotics/docs/runtime_composition.md)。完整 fresh-model MuJoCo debug、LocoManiLab 任务和真机连接不是 inspect 的自动后续操作。

### 当前 MuJoCo 验证任务：LocoManiLab 原生 Scene13

**最新骨盆修复后全流程结果（2026-11-27）：** 用户批准仅修复Scene13插件的解剖骨盆映射并进行一次fresh-model／mode2／seed17／debug-only重跑；该回合已CLOSED。真实语义编译完成（稀疏空segments），执行24,906个50Hz tick／498.12编码秒／498,120个1ms物理步后以`fall`结束；model finish=false，独立评价complete／geometry=false，child／supervisor0／0仅表示正常收尾。canonical pelvis现映射为`robot_model.base.correct_naming("support")`；严格native拓扑校验区分dummy freejoint holder `robot0_pelvis`和`mobilebase0_support`／未加前缀的`manipulator_mount`物理内容。reset时support/mount z=0.7593696289062499m，dummy为−0.03363037109375m；support/mount刚性重合，hip-pitch与waist子节点附着于mount。没有改spawn、跌倒阈值、donor、资产、惯量、关节范围、被动动力学、PD/effort、reset或步进；旧tick0段落是历史body-frame选择失败，不是动态摔倒。

唯一stepper完成20步/tick；24,950次`mj_forward`、零blocked/录制附加step，final time498.1199999951329s。末阶段为`assess_adaptive_withdrawal_response`；保存的控制观测root-z最低0.2700488973863918m、最大tilt0.48970260489454576rad支持z<=.30m的fall判定，但无最终root quaternion/contact/force/torque/raw-action/substep历史，不能归因唯一物理原因。21个动作accepted/activated、0 rejected（8 execute、13 observe），没有close/grasp或completion transition；一次attempt、无retry/slow revision；fast统计28/14/224/7，actor version仍0，未采用训练snapshot，冻结ScaleBFM未训练。`model_requests=22`是worker提交数，不是provider调用数。

实际工具结果包括26次SAM3（25 no_detection、1次detected handle）、9次recent evidence、1次attempt summaries；child PID／模型加载／checkpoint-at-inference／raw mask未独立归档，不能过度宣称推理来源。双原始视频各24,907帧（frame0加每个完整returned tick），50Hz PTS0..498.12，encoder／full decode／逐PTS通过且capture_errors为空；抽样画面不证明连续全身可见、冰箱打开或成功。父线程独立计数为24个public archive、23个complete、1,327条record；sequence22因fall时reviewer/planner仍in-flight而缺status sidecar，不能使用agent误算的“23个总archive”或补造结果。文档前7,577项输入一致、donor clean、旧44运行与12准备原件保持封存不变，当前run另行sealed。[权威报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-pelvis-repair-20261127.wyaOCfUY/result_analysis.md)。

已另行批准的Drawer→Oven计划现已CLOSED：fridge之后每项各一次fresh-model／Scene13 G1-Dex3／mode2／seed17／debug-only，均到达native construction/reset、真实模型规划与闭环控制，但独立评价均为complete／geometry=false。Drawer为363 tick／7.26s／7,260步，finish=true，accepted/activated/rejected=1/0/0（仅finish），无SAM3、fast更新或已激活manipulation。Oven为1,724 tick／34.48s／34,480步，finish=true，2/1/0，激活left-TCP approach但没有close/grasp；一次真实SAM3检出2个candidate，fast20/10/160/5、actor adoption0，无retry/slow revision。worker submission为1/2，但completed provider request为3/6；child/supervisor0/0仅表示正常收尾，不是成功。

双路原视频分别每视角364／1,725帧，full decode／全50Hz PTS通过；public archive分别3/3 complete、38 records和4/4 complete、94 records。parent实际查看sample sheet，但不能据此证明连续可见、接触或final joint fraction。[批次权威报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/result_analysis.md)。既有plugin/YAML和v1/v2/recorder-wrapper离线核验限制保持；旧fixture本身不证明native recorder readiness，本批实际录像证据另列，也不是success-rate experiment。[父线程closure](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_batch_closure_verification.json)在文档前通过：8,451输入在两任务pre/post/current一致，Drawer49/Oven51、修复fridge89、历史44和准备12 seals不变，donor clean。未找到batch-matching process；但历史root-env PID918333（2026-11-22）未触动，ordinary `ps`确认被拒绝fd检查的PID329342为既有root-owned AliSecCheck（2026-10-26）；未绕过访问或发信号，不能称全部历史worker已消失。两次授权launch均已消耗，无repeat/main/other task/hardware/download/Mac授权；这些文档修改发生于运行后；修改前的文档字节属于8,451项冻结输入，原pre/post快照不回写。

当前Scene13任务配置和可信native选择如下；配置存在及已运行不等于任务成功，也不自动授权再次启动：

| 任务包 | 私有 `native_environment_class` | 原生开度／保持条件 |
|---|---|---|
| [Fridge](/home/sia_luo/Project/agentic_robotics/configs/tasks/locomanilab_open_fridge_scene13.yaml) | 省略，缺省 `IThorKitchenOpenFridge` | 原生spec／连续1s |
| [Drawer](/home/sia_luo/Project/agentic_robotics/configs/tasks/locomanilab_open_drawer_scene13.yaml) | `IThorKitchenOpenDrawer` | 初始.20；成功≥.80，连续1s |
| [Oven](/home/sia_luo/Project/agentic_robotics/configs/tasks/locomanilab_open_oven_scene13.yaml) | `IThorKitchenOpenOven` | 初始.10；成功≥.50，连续1s |

三个选择复用[既有Scene13插件](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/mujoco/tasks/locomanilab_open_fridge.py)，仅在native构造边界从固定类集合显式选择，不开放任意module import或模型驱动import。校验真实SPEC_TASK/open行为、FloorPlan13及cache key、SemanticFixture.stable_id、semantic与compiled目标joint；从已加载spec验证有限正值`hold_seconds`，按native `_raw_success()`与`data.time`计算保持。50个true样本只覆盖.98s，第51个才可达到1s；false/reset清空保持起点。原生reset/calibration/physics、support骨盆映射与唯一stepper不变，receipt内fridge标签仍是资源包历史producer，不是新任务runtime身份。新YAML保留mode2／空inputs／同一native profile与Scene13资源根；旧fridge YAML字节和digest不变，不复用另一任务的compiled artifact或learner。

**保留的历史tick0尝试：** 修复前同一日唯一Scene13/G1-Dex3 mode2 seed17 debug在tick0/time0以fall结束，0 physics step／44 forward、无online或SAM3，双视频各一帧，2个archive完整／8条record；7,370输入与44个run original已封存。这是促成已完成骨盆修复重跑的历史证据，不是修复后结果或对已另行批准OpenDrawer/OpenOven计划的禁止。下段是此次修复重跑前的准备历史。

**此前准备边界（2026-11-27）：** 一次新环境受保护准备已成功构造真实Scene13＋G1/Dex3、原生seeded reset并取得640×480机器人RGB-D；同model/data、time0、真实jitter／contact ground snap已验证。43forward（目标40＋辅助3），physical step／模型API／完整debug均0。tmp五点深度射线检查四通过，一点render geom791／ray827、差10.232mm而失败；射线不排除geomgroup，renderer使用自己的MjvOption，尚未证明选中同一表面。不能据此认定生产相机错误，也不能宣称准备全部通过。owner／adapter／camera已关闭，7153输入在文档前完全保持，12份原件封存。[本轮结果与限制](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-native-prepare-20261127.dtsLwFVb/result_analysis.md)。按停止规则未再次native，真实SAM3／spectator／完整录制及唯一一次fresh-model debug仍未执行；授权未消耗。下文资源缺失与修复记录是先前阶段历史。

原 HumanoidArena USD→MJCF 路线暂停但保留，不再作为当前验证前置。新增[原生开冰箱任务](/home/sia_luo/Project/agentic_robotics/configs/tasks/locomanilab_open_fridge_scene13.yaml)、[原生 G1/Dex3 profile](/home/sia_luo/Project/agentic_robotics/configs/robots/locomanilab_g1_dex3_mujoco.yaml)及[独立手配置](/home/sia_luo/Project/agentic_robotics/configs/robots/locomanilab_dex3.yaml)。它们仍使用既有两个 selector，不增加机器人框架或第二身体controller。

- task 为schema3／backend=mujoco／显式mode2，`inputs: {}`，真实语言目标为Open the refrigerator；TaskCompiler仍需模型语义编译，segments为空，不需要motion/catalog或隐藏mode7预热。
- native profile 的43项具名物理表保留原生passive dynamics／hard ranges／motor effort，包含双hip-roll88Nm；身体kp/kd、defaults/action scale、冻结ScaleBFM和P/I保持，不把它冒称Isaac资产的物理等价物。手的14项具名effort配置不改变旧scalar配置行为。
- 可信native插件可显式提供`construct_native_scene`，由真实donor生命周期构造同一model/data；原箱任务仍走scene_path／manifest分支。reset限episode开始，retry不重置世界；controller-free wrapper不能省去原生jitter/contact/snap或用空reset替代。
- 私有成功评价仍为原生开度阈值与连续1秒仿真保持，不照搬20Hz的20ticks为50Hz下的.4秒，也不把GT传给模型／learner或用于自动结束。

从本项目独立环境仅做配置检查：

```bash
.venv-mujoco/bin/atlas task inspect \
  --task-config configs/tasks/locomanilab_open_fridge_scene13.yaml \
  --robot-config configs/robots/locomanilab_g1_dex3_mujoco.yaml
```

**配置已实现，不代表该任务已就绪。** 正常RoboCasa安装已收到1526个receipt内资产，但首轮构造在缺失donor-tracked NullGripper辅助XML处失败。用户随后授权最小修复：现已补齐该真实文件并验证Git blob；一次受保护重试跨过该缺口，在加载另一个缺失的donor基础世界XML时失败。这是项目精简检出的资源遗漏，不是否定用户训练资产。重试有3次forward／0step／0API，没有完整任务初始化、reset、RGB-D、控制或debug；不冒称完全没有辅助native调用。按停止规则未继续补下个文件或再构造。真实SAM3、旁观预览及完整录制接线仍待完成。详见[环境指南](/home/sia_luo/Project/agentic_robotics/tools/mujoco/README.md)、[首次结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/result_analysis.md)和[修复后监督结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-null-gripper-repair-20261126.mbb68v_v/native-zero-after-repair-1tsgpvpk/supervisor.json)。旧Isaac任务、全局mode7和默认进程内SAM3保持。

2026-11-27后续[静态资源核对](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-resource-closure-20261127.xidsh3_f/result_analysis.md)已确认现有Scene13的1520引用、G1的50网格引用及1526项receipt双位置size／SHA均通过；选定Python路径的calibration／metadata／support配置存在。缺少的semantic-overrides是可选项，passive路径不需要Loco controller ONNX。新增确认缺项仍为基础世界XML，但其自身递归依赖尚未知；两次固定官方URL请求均TLS EOF，未取得内容，本地也无对应blob。没有补齐文件或再次构造，7090输入在文档更新前保持；不能把静态核对通过等同完整资源就绪，也不批量补全donor中未选的文件。

同日后续连接检查已取得固定官方基础世界XML；按用户要求审查后，该文件自身0外部file／include／extension依赖，empty asset不要求创建meshdir目录。现已将476bytes原样恢复到[正常donor路径](/home/sia_luo/Project/agentic_robotics/third_party/humanoid_benchmark/robosuite_src/robosuite/models/assets/base.xml)，Git blob匹配且donor clean。7130基线仅该资源缺失→存在，五个选定XML根及3052次receipt位置检查通过。[恢复证据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-base-resource-repair-20261127.xl7x5IyO/result_analysis.md)覆盖上段“尚未取得／未知自身依赖”的历史状态，不覆盖动态构造/reset/RGB-D的未验证边界；本轮没有再次native或debug，也未调整任务、物理或控制器配置。

### 每回合固定 control mode：1／2／7

`--control-mode {1,2,7}` 与 task／robot 两个 selector 独立。优先级是 CLI → 任务顶层可选整数 `control_mode` → 默认 7；bool、字符串、其他模式均拒绝。同一 application 只创建一个冻结 ScaleBFM，并从第一个控制 tick 使用所选 mode。**不支持回合内切换**；换模式必须关闭／重建 application，不能跨模式复用 replay 或 snapshot。默认／显式 7 保持既有 digest 和 public definition 形状；1／2 各自有独立 digest 与 learner scope，旧编译产物不会被静默改绑。

| 模式 | 可控目标 | 全身 motion／启动依赖 |
|---|---|---|
| 1 | `left_tcp`、`right_tcp` | 无；episode reset 后从实测 TCP 位姿开始保持 |
| 2 | 双 TCP，加可选 `pelvis` | 无；pelvis 初始目标也取实测位姿 |
| 7（默认） | 原 reference selection＋root-local TCP offset | 实际 source/catalog、原启动 entry 与 bridge |

离线查看 mode 1（只检查，不启动模型／Isaac）：

```bash
.venv/bin/atlas task inspect --task-config "$TASK" --robot-config "$ROBOT" --control-mode 1
```

同样的 selector 可用于 `task compile`、`demo compile`、`run`。注意 compile 仍真实调用配置模型，run 仍启动原生仿真，本次离线实现检查不会自动执行它们。

mode 1/2 可使用 `inputs: {}`；已有 task 的 motion/catalog/demo 声明在稀疏模式下不自动加载。若明确提供 positional demo manifest，则在已有媒体授权下用于语义编译；没有 demo 时不提供读取工具。显式 `--reference`／`--reference-config` 与稀疏模式冲突会报错，不伪造 catalog。TaskCompiler **没有被跳过**：仍由模型处理允许修订的实体／完成描述，返回 `segments: []`；不输出动作片段或假 reference ID。mode 7 的非空来源／segment 检查保持。

稀疏动作示意（不是可直接提交的完整 decision，外层 identity 和真实 source-frame IDs 必须来自当前请求；数值仅说明格式，不是原场景可执行目标）：

```json
{
  "kind": "execute",
  "stage": "APPROACH",
  "reference_id": null,
  "hand_stages": {"left": "preshape", "right": "open"},
  "attempt_kind": null,
  "reason": "Move the left virtual TCP toward the visually selected target.",
  "execution_profile": "tracking",
  "world_targets": {
    "left_tcp": {"position_m": [0.4, 0.2, 1.0], "quaternion_wxyz": [1, 0, 0, 0]}
  },
  "duration_s": 2.0
}
```

- 位姿是 world Z-up、米、wxyz；TCP 是手配置中的**虚拟、未标定**坐标，完整 mount＋TCP 固定变换用于转换为 actor wrist 条件。不能把物体 GT 注入这些目标的推理输入。
- mode 2 可增加同样结构的 `pelvis`，mode 1 拒绝它。mode 7 拒绝 `world_targets`／`duration_s`；稀疏模式拒绝非 null reference 和 `tcp_offset_local`。动作不能改 mode。
- 省略某部位保留该部位原有轨迹；省略 quaternion 保留其旧**命令目标朝向**，不跟随实测姿态漂移。新目标从当前生成位姿／导数连续接续，不跳回模型引用的旧截图。
- `duration_s` 是正有限轨迹时长，默认 2 秒；为保持 TCP 0.008m/tick 可自动延长，不是 episode／请求时限。位置没有幅值上限，但也没有 IK、碰撞或物理稳定保证。
- `observe` 可以更新目标，也可以仅发送独立手命令；未显式选择 profile 时保持当前 profile。目标／手／profile 在实际控制激活边界一起应用，单 pending slot 背压不变。
- 插值结束后持续闭环保持，仍推理 actor、执行手命令、推进 physics 和 capture；这不是到达判断、成功或 mode 7 的 terminal wait。fast 是否启用仍由 profile＋attempt 决定，不能因插值结束自动停用。
- 实测 pose、模型 goal、interpolated nominal、bias、residual 与最终 command 分开公开；图像与实测姿态来自同一次 observation。累计 bias 使用 episode 初始实测 pelvis 朝向作为固定存储锚点，不随身体转动拖动世界目标；这不是 mode 1 的隐藏 pelvis 目标。retry 不 reset 世界／目标时钟／手命令／tracker history；explicit release 仍按速率平滑释放。

首次实现阶段只完成接口／真实 CPU checkpoint／fake 模型与反馈验证。随后三项真实编译及重跑的失败边界见[当前实施状态](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md)：仍无 mode 1/2 原场景物理成功证据；cuRobo IK／MotionGen 不在该执行路径内。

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

新增六包复用当前 Revo2 physical-links 资产、原身体控制及初始等待 catalog。它们不是六套新的 ScaleBFM 输入适配，也不是六条开环播放脚本。模型仍根据所选任务和真实参考规划动作；腿部任务未扩展为脚部快速残差学习。各包的实际状态见[实现状态](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md)。此前七任务批次只有搬箱进入物理，六项在编译阶段失败；后续 schema3／原生接入修复与足球重跑已分别结束，最新结果不能当作同批同条件实验。具体结果及录像状态见实现状态，不能把配置可解析、动作激活计数或模型 finish 当作物理成功。

记录时的场景版本与当前 live profile 分开保存；版本不同不构成拒绝参考的门槛，但不能偷偷切回 replay 场景或关闭门闩以改变任务。官方数据的许可证与场景资产的许可证分别核对，数据可下载不代表所有资产授权已验证。

## 2. 新建任务

复制并填写[任务模板](/home/sia_luo/Project/agentic_robotics/configs/tasks/template.yaml)，保留原包。模板的 `REPLACE` 路径和 `your_task_module` 不能直接运行。

### 公开定义

- `id`：新的稳定任务标识；`revision`：定义修订，正整数。
- `instruction`、`semantics.objectives`：任务目标，不写手工执行顺序。
- `entities`：任意命名实体 ID → grounding phrase；可以为空、单实体或多个实体。
- `predicates`：每项的自然语言含义和依赖的实体 ID。reviewer 返回 true／false／null，unknown 不能伪装成成功。
- `schema_version: 3`：当前任务包格式，语义中不再配置观察数量／时长阈值。
- `outcomes`：仅保留报告／attempt 路由使用的具名空声明，例如 `outcomes: {done: {}}`。原搬箱保留 `grasp/support/done` 名称；它们不是谓词集合、AND/OR 条件或执行／释放／重试／finish 的放行门槛，空声明也不自动表示成功。模型决定动作，独立模拟器评价另报。
- `revision_fields`：慢修订仅允许改 `entities`（只能改短语，不换实体 ID）和 `completion_phrase`。不再有 `predicate_params`，也没有 outcome 的 `required/min_frames/min_span_s/stable_s/stable_predicates`。不能改任务身份、资产、参考来源、机器人或执行能力。
- 旧模型输出若仍带 `predicate_params`，解析边界只丢弃这一废弃字段并在现有日志／公开事件中说明；原始公开输出保留。不是忽略任意未知字段：任务身份、实际 reference、源区间、左右手结构和 finite 数值仍检查。仅含废弃字段的 slow patch 不产生新 spec。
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

名义 TCP 偏移及已执行 fast residual 吸收形成的累计 TCP bias 都**没有累计幅值上限**；仍要求 finite 的 pelvis-local 左右 `[2,3]` 数组。保留 quintic、动态插值时长与每 tick 0.008m 速率；null 保留，零目标平滑撤销。它没有增加 IK／碰撞可行性保证。独立 fast 残差的每坐标 ±0.12m、探索、投影和速率限制未取消。

### 参考与手部执行边界

startup 与通用 reference bridge 不再按项目自设的关节速度／加速度、链路线速度／加速度／角速度或脚部位移上限拒绝，也不按 startup 的 metadata `max_velocity_jump` 拒绝。现有指标和有限差分误差仍作为诊断记录，不证明动力学或接触可行。2 秒 quintic／local-tangent、50Hz、finite/shape、命名 FK、通用桥真实关节硬限位 hull、SO(3) 分支和端点连接仍保留；raw hold-loop 的接续检查未删，参考结束仍闭环等待模型。

adapter 的独立手部目标按实际 articulation hard range 检查，不再使用额外收紧的 soft range；手控制器插值与实际范围仍生效。body29 的 ScaleBFM PD equilibrium targets 继续原样下发，不裁剪或混合。1ms×20、跌倒 `root z <= .30m`、质量／惯量／增益／碰撞、独立任务评价和 fast residual 约束不因本次放宽而改变。

模型再次选择同一个 reference ID 时，执行层区分当前状态：**仍在执行**的参考只更新阶段／独立手命令等，不倒回 cursor；**已经耗尽并进入 terminal wait** 的参考则重新走 proposal → 连续桥接 → 目标参考，不把它当成已完成的阶段更新。此时手命令、profile 和 planned TCP offset 等到实际目标参考激活再应用，不能在桥接前仅凭 ID 相同就提前激活／完成。`execute` 与带 `reference_id` 的 `observe` 都遵循此规则；无 reference 的 `observe` 不自动重播身体动作。整个过程不重置世界、tracker history 或累计 bias，参考耗尽也不会自行重复，仍由模型选择下一动作。

### 主动 observe 与动态 release

`observe` 不再只能表示静止看图。模型可提交 `observe`，并可选：一个 `reference_id`（沿实际 reference body trajectory，例如其中已有的转身、腰部和步伐）、左右独立 `hand_stages`、`execution_profile` 和左右 TCP offset。没有 `reference_id` 时，这些手/TCP 命令应用到当前参考，身体 tracking 与视觉采集继续；纯观察则保留当前手模式、当前参考和当前 offset。与 `execute` 一样，手命令和 Planned TCP offset 走同一实际执行接口；`open`／`close` 不只是文本标签。

模型可以在 `observe` 中选择实际源的转向或腰部片段，但不是自由生成 torso command。编译和准备的每个 reference metadata 都含数值运动学摘要：采样帧数/时间、root 相对 yaw 的起末/范围/跨度、相对于初始 root 的位移范围，以及每个命名关节的起末/范围。摘要描述数组，不是接触、可通行性、物体状态或成功证据。公开 `robot_context`（若显式 profile 选择）只包含 robot ID、asset source、公开 physical 标记和手拓扑／模式语义；不含本机资产路径、私有场景参数或 simulator GT。

release 由模型选择并通过当前 hand controller 的 `release`/open 目标和其独立插值时长动态执行；没有基于 grasp/support 的本地放行规则。独立 simulator evaluation 仍单独报告。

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

场景必须提供共享 adapter 所需的 robot 与 RGB-D camera 接口。插件不能调用另一套 `env.step` 或额外 simulation.step。IsaacArenaAdapter 始终是唯一 stepper。按插件需求配置 `required_assets` 与私有 `plugin_config`。

**插件只校验自己消费的必需输入与既有数值／物理约束，不再对整份配置另设未知字段白名单。** 共享 loader 已识别的 `control_mode` 等元数据不能因插件旧字段表而再次被拒绝；嵌套配置允许额外未消费字段，`required_assets` 只解析／检查该插件实际需要的资产。缺必需字段、必需文件缺失或已消费的值非法仍报错；忽略额外字段不意味着它获得执行效果。上游任务 schema、mode／身份／digest 校验没有放宽，任务专有扩展可放在已有 `plugin_config` 内。Warehouse 的 `randomization.obstacles`、Sofa 的 `randomization.cartons` 是物理对象枚举，新增条目表示新增对象而不是额外元数据，仍需完整对象配置。

AppLauncher 启动后才导入需要 Isaac 的插件。inspect 不执行插件，因而不会证明插件可导入或其私有 schema 正确。模型只接收显式 public_context，不接收整份 YAML、随机化状态、私有评价几何、source 本机路径或秘密。

## 5. 任务隔离、切换和兼容

一次 application 固定 `task_id + definition_digest`，同任务慢语义修订另用 `spec_version`。结束并关闭 application 后，再构造新 application 切换任务；不支持运行中热换场景。

身份贯穿编译、参考 binding、worker job、capture 来源、review／decision、session/evidence、结果和 trace。E/A/V/S 数字相同也不能串入另一任务。相同任务的旧观测不因年龄被拒绝；来源、身份、schema、数值和物理约束仍检查。

不同任务新建 learner/replay；debug 与 main learner 仍隔离，同任务 main episode 间学习仍保留。可选快照包含 opaque scope（任务、机器人命名布局、TCP/action 维度、fast 与 hand 配置）；旧无 scope 或不匹配快照不会静默跨任务加载。

旧 schema-v1 仍只适用于历史搬箱 ID；v1/v2 配置在 loader 内存中规范化为 v3，然后计算 canonical digest。废弃参数、required 集合与观察数量／持续时间门槛被删除，源文件不自动改写。新版 outcome 必须是具名空声明，不能换名恢复隐式合取。

正常 compiled JSON 继续与所选 task/digest/definition 精确绑定：旧 artifact 不会被静默换 digest 并冒充新编译，也不会带入旧 learner/replay/snapshot。历史搬箱无定义格式的显式兼容入口仍是 [load_compiled_task](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/storage/tasks.py) 的 `allow_legacy_box=True` 加实际 source/demo context；不是任意旧任务的自动升级开关。历史 trace／录像／报告保持原样，实际新运行使用新鲜编译。

## 验证边界

离线 fixtures 使用真实编译／参考准备／应用装配／spawned fake model／CPU 冻结 actor，加上不进行物理的反馈。它们能检查双手独立命令、task A/B/A、重试不 reset、连续等待、语义修订和归档；**不能证明新任务物理可行、Revo2 稳定、真实服务支持 xhigh 或公开摘要**。历史 Dex3/Revo2 失败结果与已交付视频仍保留，没有因通用化而变成成功。
