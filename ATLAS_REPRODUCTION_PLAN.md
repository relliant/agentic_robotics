# ATLAS 完整机制最小实现：固定目录、资源复用与执行框架

## Context

目标是依据 ATLAS 公开机制，在 HumanoidArena / Isaac Lab 中，以冻结 ScaleBFM 和 G1＋强脑 Revo2 实现完整闭环：**人类视频与指令 → 人体运动恢复/重定向 → VLM 任务编译 → SAM3＋RGB-D → 导航及操作参考 → 全身执行 → 快速在线适应 → 慢速语义修订 → 保留世界状态的恢复与重试**。

“最小”仅减少任务种类和工程规模，不删除机制模块。不以论文数值对齐为当前目标，不宣称已取得 ATLAS 原版 harness。

本版固定目录、模块职责和依赖方向，纳入已核查的 GVHMR、远端动作库、BrainCo 资产、cuRobo 与 Arena 任务。**用户已于 2026-11-18 确认框架并批准开始实施；当前正在创建工程、环境和接入代码，尚未完成端到端运行。不安排测试矩阵、通过率和开发门控。** 文中的结果判断、残差限幅与慢系统候选选择属于运行算法。

### 2026-11-19 用户确认的职责调整

**所有高层规划，以及实体关联、实际抓握、承重支持、释放、退手与任务完成判断，由多模态模型根据连续观测负责。** SAM3、RGB-D、cuRobo 与现有几何模块是模型可调用的辅助工具；不继续把手写接触点、承重或完整物体几何证明作为完成框架的前置工作。模型选择下一动作、参考片段和恢复策略；程序仅负责结构化输出合法性、来源/时间/版本匹配、动作限幅、连续衔接、唯一控制时钟和物理步进。未知不能自动松手或判成功；“模型规划”不是由 API 以 50 Hz 输出关节命令。下述正常阶段是任务语义和技能目录，不是强制自动转移的规划器。

先完成供应商无关的 agent／调度／结果复核接线，用户随后提供已有 API；不为此更换供应商或提前上传媒体。网络获取允许在单条命令中使用用户转发的 `http://127.0.0.1:7897`，不修改系统代理或 TLS。

### 2026-11-19 用户批准的分阶段输入路线

当前实施状态：root base/perception/simulation 已实际安装（Isaac 5.1.0.0、SAM3 import通过），并完成 provider-neutral TaskCompiler、PTS DemoReader、SAM3工具、父进程watchdog和原场景Python入口接线。官方1135帧/22.70秒配对机器人示范与实际CUDA cuRobo 14-link FK源已持久化，尚无模型阶段结果和可执行catalog。原场景ZIP下载在约38.9%处因curl 56/SSL_read EOF中断，已停止，未提取。真实USD转换尝试停在Omniverse EULA确认处；未代用户接受、未进入物理。SAM3的HF匿名访问HTTP401后，用户指定ModelScope来源；现已下载并逐字节哈希匹配官方权重，实际CUDA单帧RGB推理通过。API仍未配置。局部检查不等于完整任务成功，以 docs/implementation_status.md 的实际证据为准。

第一阶段改用 **HumanoidArena 官方机器人搬箱示范 → TaskCompiler → SAM3/RGB-D → 冻结 ScaleBFM → 快/慢适应及世界保持恢复**，暂缓 GVHMR/GMR 人体到机器人重定向。官方数据是否含可用 body29/root/时间戳和配套视频须逐项核实，不把文件名当作动作覆盖证明；原手型动作不直接当作 Revo2 指令，数据中的对象 GT 不进入 agent/learner。若使用本地渲染机器人示范，明确其来源，不称为真人视频。

第二阶段在其余闭环机制跑通后，再加入人类视频恢复与重定向，降低对机器人示范数据的依赖。下文第 4.1 节的人类视频主链和相应资源要求作为第二阶段目标保留，不再阻塞第一阶段；此前“必须先接通人类视频、不得以机器人数据替代”的前置要求被本次用户决定取代。完整搬箱语义、模型规划/结果判断、真实视觉、同一冻结控制器及适应/恢复机制不变，不以 open-loop 数据回放冒充闭环成功。

## 1. 项目规则：先固定结构，再实施

### 1.1 固定目录

项目根为 [agentic_robotics](/home/sia_luo/Project/agentic_robotics)。**用户已经确定的目录结构不移动、不重命名；所有第三方仓库统一放在现有 [third_party](/home/sia_luo/Project/agentic_robotics/third_party) 下，保留原仓库名称和内部布局。** 下列目录是已经批准的实施布局，不构成重排现有目录的授权；文件是否就绪以实际工程和 README 状态为准。

特别区分：services 和 tools 下的目录只存本项目自编的 adapter 和入口；只有确需隔离的工具才另设 uv 环境声明，不按仓库或 worker 数量各建环境。这里绝不放置或搬入 SAM3、GVHMR、cuRobo、ScaleRetarget 等第三方仓库源码。它们只依赖 third_party 内的对应源码；ScaleRetarget 继续保留在 ScaleBFM 仓库内部。项目外已有仓库仅作源码/资产来源，不复用其环境。

```text
agentic_robotics/
├── CLAUDE.md                              # 已创建的项目规则
├── ATLAS_REPRODUCTION_PLAN.md             # 已同步的批准方案
├── pyproject.toml / uv.lock / .python-version  # 共享主环境；根 .venv
├── src/atlas_harness/
│   ├── app/
│   │   ├── cli.py                        # 正式命令入口
│   │   ├── composition.py                # 唯一依赖装配点
│   │   └── workers.py                    # 进程生命周期与后台任务
│   ├── core/
│   │   ├── ports.py                      # tracker、hand、vision、VLM 等协议
│   │   ├── session.py                    # session/episode/attempt 状态
│   │   ├── task_executor.py              # 完整任务状态机及恢复
│   │   ├── reference_manager.py          # 时序、来源切换、全身参考仲裁
│   │   ├── reference_editor.py           # 对齐、TCP 编辑与连续过渡
│   │   ├── grounding.py                  # mask/depth 几何与实体关联
│   │   ├── outcome.py                    # 观测驱动的声明式结果判断
│   │   ├── slow_revision.py              # 候选比较、修订版本和证据规则
│   │   └── vlm_agent.py                  # 自有有界工具循环、上下文与角色策略
│   ├── learning/                         # replay、ensemble、prior、actor、trainer
│   ├── adapters/
│   │   ├── isaac_arena/                  # 任务派生、场景、相机、唯一物理步进
│   │   ├── scalebfm/                     # actor-only、训练特征 FK、history
│   │   ├── brainco/                      # Revo2 通道/关节映射与手部阶段
│   │   ├── sam3_client/                  # SAM3 worker 客户端
│   │   ├── kinematics_client/            # cuRobo worker 客户端
│   │   └── vlm/                          # 已授权供应商的官方 SDK 适配
│   └── storage/                          # 模型与动作文件读写
├── services/
│   ├── sam3/                             # 分割 worker；优先复用根 uv 环境
│   └── kinematics/                       # cuRobo stdio worker；已确认冲突，独立 uv 环境
├── tools/
│   ├── gvhmr/                            # 视频恢复；独立 pyproject/lock/Python pin/.venv
│   └── retarget/                         # GMR/动作导入；复用根 uv 环境
├── configs/
│   ├── tasks/                            # Arena 派生任务与阶段配置
│   ├── robots/                           # body29、Revo2、camera、sim mount/TCP
│   ├── control/                          # ScaleBFM、reference、fast learner
│   ├── services/                         # worker、现有 API 接入、超时与限额
│   └── agents/                           # 自有角色 prompts、工具白名单、记忆与预算
├── third_party/
│   ├── ScaleBFM/
│   │   └── pretrained_models/            # ScaleBFM 权重的唯一指定目录
│   ├── sam3/
│   ├── GVHMR/                            # 已存在，不重复 clone
│   ├── IsaacLab/                         # 已纳入固定版本源码
│   ├── HumanoidArena/                    # 已纳入来源源码快照
│   └── curobo/                           # 已纳入来源源码快照
├── assets/
│   ├── vendor/                           # Arena、G1、Revo2 原始资源及许可
│   └── robots/g1_revo2/                  # 组合 USD 与配套资源
├── models/                               # SAM3、GVHMR、人体模型；不含 ScaleBFM
├── data/
│   ├── demos/                            # 原视频、指令、PTS 与授权说明
│   ├── source_motions/                   # 选中的 NAS 原始 CSV＋来源
│   ├── human_motion/                     # 正式恢复人体参数＋时间映射
│   └── reference_motions/                # 50 Hz 全身参考＋阶段/骨架元数据
├── docs/                                 # 架构、资源及使用说明
└── tmp/                                  # 唯一可整体删除的一次性工作区
    ├── analysis/
    ├── diagnostics/
    ├── downloads/
    └── conversions/
```

### 1.2 依赖方向与代码归属

- **core**：负责任务、参考、几何与慢系统选择规则；可用 NumPy 等普通数值库，不导入具体 adapter。ports 定义在 core，由 app 注入实现。
- **learning**：允许 Torch，但不导入 simulator、VLM、SAM3 或 ScaleBFM 实例。ensemble 是学习的命令—响应模型，不是另一个 ScaleBFM，也不通过 ScaleBFM 反传。
- **adapters → core 的 ports＋对应上游**：SDK/上游导入只出现在对应 adapter 或独立服务/工具中；adapter 不直接互调，由 app/core 编排。
- **app → core＋learning＋adapters＋storage**：唯一装配层，创建一个冻结 tracker，启动异步 worker。storage 不反向依赖 app。
- **services/tools → 自身上游**：各自维护所需入口和数据读写，可复用项目主环境，但不因复用环境而导入或启动 Isaac app。代码模块、运行进程和 uv 环境分别划分，独立 worker 不等于独立环境。
- Isaac 应用在专属入口启动后才导入场景代码；不通过包级初始化隐式启动 Isaac、DDS、LCM 或模型下载。

### 1.3 环境与资源规则

1. **优先共用项目内 uv 环境，只为实际不兼容的依赖拆分。** 所有环境由本项目用 uv 新建并锁定；兼容的模块共用同一解释器和已安装依赖，不为每个第三方仓库或 worker 单独建环境。不复用其他仓库 Conda/venv、site-packages、外部 editable 安装或用户全局 PYTHONPATH。上游源码放在本项目 third_party，资源路径直接在配置中指定，不硬编码工作机其他项目的绝对路径。
2. **ScaleBFM 权重只放指定目录。** 网络恢复且主环境 hf CLI 就绪后，在项目自己的环境中执行 `hf download WeishuaiZeng/ScaleBFM`，local-dir 指向上面树中的 ScaleBFM/pretrained_models，只获取需要的权重。M/XL 架构与权重必须对应。
3. **一次性脚本及输出只放 tmp。** 下载压缩包、诊断报告、临时转换草稿也放这里。正式转换器在 tools 或 adapter；正式资产、动作参考和模型进入 assets/data/models，不依赖 tmp。
4. **网络阻塞及时汇报。** 有限定位后，若需要用户网络/访问权限协助，立即报告目标、具体错误、影响及已尝试操作；不无限重试、不关闭 TLS、不修改 SSH 信任/代理、不偷偷换非官方镜像。

## 2. 采用一个真实 Arena 任务，保留完整语义

推荐源任务：**`Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby`**，数据别名 `HOI_pp_box`；`Wholedoby` 是原注册拼写。

原指令：**“Move the box from the table onto the shelf.”** 即从桌面取箱子、搬到货架、放稳并松手；仅拿起或持物不算完成。

复用依据：
- [原任务配置](/home/sia_luo/Project/HumanoidArena/isaaclab_twist2_g1/tasks/g1_tasks/move_pickplace_box_g1_29dof_dex3_wholedoby/move_pickplace_box_g1_29dof_dex3_hw_env_cfg.py)。
- [仓库、箱子与货架场景](/home/sia_luo/Project/HumanoidArena/isaaclab_twist2_g1/tasks/common_scene/base_scene_pickplace_box.py)。
- [现有运行配置](/home/sia_luo/Project/HumanoidArena/isaaclab_twist2_g1/tasks/common_env_config/pickplace_box_sonic.yaml)。
- [物理成功判据](/home/sia_luo/Project/HumanoidArena/isaaclab_twist2_g1/tasks/g1_tasks/move_pickplace_box_g1_29dof_dex3_wholedoby/mdp/rewards.py)。

项目拟注册独立派生 ID `Atlas-Move-PickPlace-Box-G129-Revo2-v0`，任务配置中注明源任务；不冒用 Dex3 名称掩盖机器人变更。完整保留 warehouse、21 cm CubeBox、货架、质量/碰撞、初始化与任务随机化、目标和原物理成功定义。替换机器人、身体控制器、手部动作/观测接口；相机挂载按实际 link 适配。不导入原 TWIST2/SONIC 控制 provider 或启动 DDS。

**当前资产状态：** Arena 代码存在，但本机该仓库的任务 assets 尚未恢复，场景 USD 目前不可直接启动。批准后按 [资产获取说明](/home/sia_luo/Project/HumanoidArena/docs/04_environment_setup.md) 获取本任务的资产及全部传递引用，保持原相对目录。不拿程序生成箱子/台面代替配套资产。原场景在 import 时用 PROJECT_ROOT 拼路径，项目 adapter 显式绑定项目资产根和 spawn 路径，不改上游、不依赖外部运行目录。

本任务采用**双手夹持/承托箱子**，匹配箱体尺度与已有双手动作候选。首版使用一台 G1、头部 RGB-D、一个任务；保留任务本身的场景复杂度，不另扩多任务、楼梯、长途导航或真机部署。

GT 箱体 pose、货架 AABB、随机化采样值、reward/success mask 留在仿真器内部，不另建记录目录。状态机、VLM、SAM3、ScaleBFM 与 fast learner 不读取它们；任务结果由视觉和机器人状态判断。

## 3. 完整数据流和运行流程

```mermaid
flowchart LR
    D["人类视频＋指令"] --> H["GVHMR 人体恢复"]
    H --> G["已有 GMR 重定向"]
    G --> R["50 Hz ReferenceMotion"]
    N["NAS 动作子集"] --> I["重采样＋cuRobo FK"]
    I --> R
    D --> V["异步 VLM：任务编译"]
    V --> T["TaskSpec＋阶段状态机"]
    C["真实 RGB-D＋采集位姿"] --> S["SAM3 RGB mask"]
    S --> P["深度融合：箱子／货架／支持面"]
    C --> P
    T --> P
    P --> M["动作选段＋导航／持物／放置参考编辑"]
    R --> M
    T --> M
    M --> U["nominal n＋residual u"]
    U --> B["唯一冻结 ScaleBFM"]
    B --> E["Arena 任务＋G1 Revo2"]
    T --> A["独立 Revo2 手部阶段"]
    A --> E
    E --> C
    E --> F["实际状态与 TCP c"]
    F --> U
    F --> L["replay→ensemble＋actor"]
    U --> L
    L --> U
    P --> O["结果观察与证据"]
    F --> O
    T --> O
    O --> W["慢 VLM：phrase／done 修订"]
    W --> T
    O --> T
    T --> Q["按失败阶段恢复与重试；不 reset"]
    Q --> P
```

正常阶段：

`OBSERVE → GROUND_BOX → NAV_PREGRASP → ALIGN → BIMANUAL_REACH → HOLD → CLOSE → LIFT → VERIFY_GRASP → GROUND_SHELF → CARRY → ALIGN_PLACE → LOWER_TO_SUPPORT → VERIFY_SUPPORT → RELEASE → RETREAT → VERIFY_DONE`

- 找不到目标：换观察位置、补充证据、请求慢系统修订后重新 grounding。
- 抓空：确认未持物后打开手、收手/回直立，再观察箱子当前位置，开始新 attempt。
- 搬运时滑移或视觉丢失：先停步、维持持物参考并补充观察；不能一律打开手。根据观测重抓、调整或在已识别可达支持面安全放下；不可恢复则明确终止。
- 放置未形成支持：保持抓握，重定位货架/支持面并调整下放；不能在空中直接 release。
- 松手后未稳定：重新观察箱子，选择局部调整或再拾取；不回写箱子初始位置。
- API 超时/遮挡：结果为 unknown，沿阶段相应的 standing/carry hold 参考等待，不暂停控制线程。
- 跌倒/控制异常：明确终止当前 episode。远端虽有 fallAndGetUp 动作，但动作文件存在不等于已具备可用自主起身策略；本版不做这一承诺。

生命周期：attempt 是一次阶段操作尝试（如拾取、放置），episode 是完整搬箱任务，session 是当前进程内的持续学习上下文。attempt 边界不 reset 世界、不清 tracker history，残差通过恢复/过渡参考连续处理；新 episode 才显式初始化场景。同一运行内跨 episode 保留 learner 和必要缓冲；不默认保存或恢复整套 session。模型参数可按需手动保存/加载，未加载时从未训练 learner 开始。

## 4. 各模块如何实现

### 4.1 两条参考来源：视频主链＋现有动作库辅助链

**视频主链必须真实进入任务，不能被 NAS 动作播放替代。** 使用已存在的 [GVHMR](/home/sia_luo/Project/agentic_robotics/third_party/GVHMR)，当前版本 `ee960bb6e2ea2d381aa97f08e9b71ef320b624b1`，不再 clone。

1. 将有授权的人类拾取—搬运—放置视频和原始 PTS 保存为 DemoBundle，首例优先选静止相机示范。按真实时间戳重采样成 30 Hz 输入，保留原视频时间→30 Hz→50 Hz 的映射。
2. 复用 [GVHMR demo 的预处理与 predict 路径](/home/sia_luo/Project/agentic_robotics/third_party/GVHMR/tools/demo/demo.py)。注意上游逐帧复制视频却固定写 30 fps，不能对任意 fps 输入仅修改封装帧率，否则动作速度和 VLM 阶段时间戳会错位。
3. 读取 `smpl_params_global`，不拿 `smpl_params_incam` 或渲染器二次平移/转向后的结果充当原始世界运动。显式转换人体坐标轴、尺度与 joint layout，确认 betas/pose 形状；输出数值数组＋JSON，不以不可信 pickle 作跨环境协议。
4. 复用 [AmassLoader](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleRetarget/scaleretarget/loader/amass_loader.py) 的 SMPL-X 处理语义和 [GmrRetargeter](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleRetarget/scaleretarget/retargeter/gmr_retargeter.py) 的现成 Mink GMR，不重写人体重定向算法。适配 root_orient、pose_body、trans、betas、gender、fps，不只改扩展名；必要时直接提供其命名人体 frame 接口。
5. 输出 root＋body29，再用 cuRobo 批量 FK 补齐 body pose，计算 joint/body 线速度和角速度，得到 50 Hz ReferenceMotion。手指动作不由这条人体恢复链提供。
6. VLM 在同一时间线上给出 reach/contact/lift/carry/place/release/retreat 段；编译结果不可变，每次 attempt 只创建编辑视图。

**现有动作辅助链：** 已成功访问 [远端数据根](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/)，并正式复制六个选定 SOMA CSV 候选及来源元数据至本项目；尚未完成 FK 编译、支撑标注与可执行索引。优先复用转换后的 G1 SOMA CSV：

- [SOMA 120 Hz 动作目录](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/g1_soma120_20261103T120318Z/csv/)。
- [转换元数据](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/g1_soma120_20261103T120318Z/.conversion-config.json)。
- [拾取后行走候选](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/g1_soma120_20261103T120318Z/csv/230425/item_pick_up_walk_R_001__A350.csv)。
- [搬运循环候选](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/g1_soma120_20261103T120318Z/csv/230124/lift_crate_walk_ff_loop_180_R_001__A140.csv)。
- [双手拾取候选](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/g1_soma120_20261103T120318Z/csv/231116/small_light_two_hands_pick_up_front_high_R_001__A516.csv) 与 [配对放置候选](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/g1_soma120_20261103T120318Z/csv/231116/small_light_two_hands_put_down_front_high_R_001__A516.csv)。
- [LAFAN 行走/起身候选](ssh://mondo-aliyun-sh-h100/data/nas_ray/home/sia.luo/supermimic/data/lafan1_g1/)。

元数据称完整 SOMA 库有 142,220 文件；本次只做有限目录和代表样本检查，未穷举全库。正式只导入选中小子集，不下载全 NAS。文件名只提供候选语义，未找到独立对象交互标注，选段时需结合轨迹/可视化确定用途。

SOMA CSV 为无表头 36 列：root xyz（米）＋quaternion xyzw＋29 joint（弧度），右手系 Z-up，现存文件是 **120 Hz 而非 50 Hz**；无手指、body pose/velocity 或内嵌关节名。导入器按来源 joint manifest 映射，四元数归一化/连续化＋SLERP，位置和关节按真实时间重采样，转换 wxyz，再用 cuRobo FK/速度计算编译。LAFAN 的 fps/单位单独读取自身 provenance，不套用 SOMA 的 120 Hz。

### 4.2 BrainCo Revo2 资产与手部控制

权威运动学来源为 [左手 URDF](/home/sia_luo/Project/md_wla_brainco/assets/revo2_description/urdf/revo2_left_hand.urdf)、[右手 URDF](/home/sia_luo/Project/md_wla_brainco/assets/revo2_description/urdf/revo2_right_hand.urdf) 和配套 STL。资源树未发现原生 Isaac USD。

仿真组合路径：复用已核查的 [标准 G1 body29 URDF](/home/sia_luo/Project/curobo/curobo/content/assets/robot/g1/g1_29dof_rev_1_0.urdf)，将 body 描述/mesh 与 Revo2 原始资源纳入 assets/vendor；项目资产生成器移除原固定 rubber hand、挂接左右 Revo2，按浮动基座生成一个完整 articulation 的 USD。cuRobo YAML 的 synthetic base 不导入物理机器人。身体 default pose/actuator 参数取 ScaleBFM 配置，手的质量/惯量/碰撞来自 Revo2 描述，保留真实手部动力学，不把手变成无质量装饰。生成资产及引用完整落地，不修改来源 URDF。

- 每手 **11 个 revolute 关节＝6 个独立坐标＋5 个 distal mimic**，不是 Dex3 的 7 关节。
- 独立坐标为 thumb metacarpal、thumb proximal、index/middle/ring/pinky proximal；mimic 倍率分别为 thumb 1.0945、index 1.131、middle 1.267、ring 1.252、pinky 1.271，offset 为 0。
- [现有六通道定义](/home/sia_luo/Project/md_wla_brainco/assets/agx-sonic-source-20261012-r1/revo2/src/revo2_control/sonic_contract.py) 的顺序为 `thumb_flex, thumb_opposition, index, middle, ring, pinky`，归一化范围 [0,1]，硬件 raw 范围 0..1000。这是命名/单位事实，不是本版硬件执行授权。
- body29、六通道、URDF 11 关节三套顺序显式按名称映射。保留 USD 中的 mimic 关系；若 importer 未保留，项目生成层显式补耦合，不能把 11 关节当作 11 个独立动作。
- `HandController` 管理 open/preshape/close/carry/release，分别插值六个独立目标。**未找到可直接复用的权威生产手势表**：本版编制明确标注 sim-only 的姿态配置，结合模型几何、轴向与限位定义，不把全零或 URDF 极限自动称作硬件 open/close；未来真机姿态/命令标定独立提供。
- 身体 tracker 始终只输出 29 维，手的 12 个独立控制量不拼进 checkpoint 输入/输出，不由 fast actor 输出。

已有 [G1＋Revo2 组合参考](/home/sia_luo/Project/supermimic/data/g1_description/g1_29dof_revo2.urdf) 可提供左右安装变换的仿真初值，但其中手指为 fixed，不能用它替代关节化 Revo2，也不能称其为实测安装标定。

显式保存每侧 `T_wrist_hand` 和 `T_hand_tcp`：

$$T_{world,tcp}=T_{world,pelvis}T_{pelvis,wrist}T_{wrist,hand}T_{hand,tcp}.$$

首版 TCP 定义为手掌上的固定任务接触 frame，依据组合模型几何记录为 sim calibration；不是任意变化的指尖接触质心。实际 c 来自实际腕部/手掌 pose，不来自 target。未来硬件 mount/TCP 尚无权威标定记录，单独列为真机接入需求，不阻止本版建立自洽仿真坐标。

### 4.3 cuRobo：复用求解器，保留 ScaleBFM 训练特征计算

复用 [cuRobo](/home/sia_luo/Project/curobo) 的 [body29 配置](/home/sia_luo/Project/curobo/curobo/content/configs/robot/unitree_g1_29dof.yml)、[多 landmark 配置](/home/sia_luo/Project/curobo/curobo/content/configs/robot/unitree_g1_29dof_retarget.yml)，以及 [FK 示例](/home/sia_luo/Project/curobo/curobo/examples/getting_started/forward_kinematics.py) 的 `KinematicsCfg`、`Kinematics.compute_kinematics()`、`JointState`；IK 复用 `IKSolverCfg.create()` / `IKSolver`。

- 当前 body 配置是 6 个 synthetic base＋29 body＝35 维。项目派生配置将 synthetic base 锁定为零，世界 pelvis pose 外乘；不把 quaternion 分量填进其三个旋转标量，不让辅助 IK 移动虚拟基座来伪造可达。
- 用途：NAS/GMR 轨迹的批量 FK、操作站位与手腕可达性、必要的辅助 arm IK。固定支撑阶段还应锁住非求解关节，不把求解结果直接绕过 ScaleBFM 下发。
- 当前 with_hand 配置是另一种每手 7 关节的模型，不是 Revo2；不宣称已有 BrainCo 指尖 IK 或精确手部碰撞模型。涉及手部碰撞时需使用组合 Revo2 几何补充，而非 rubber-hand spheres。
- 50 Hz 仿真侧直接读取 Isaac 实际 body-link pose，并乘同一 mount/TCP 变换，不为读取 c 每 tick 同步调用远程 FK。
- ScaleBFM 内部、与训练特征绑定的 FK 保持原实现。独立 Cartesian wrist 参考编辑本就不要求全身 IK，不额外求解后覆盖 tracker。

### 4.4 VLM：复用用户已有 API，在本项目定制 agent

**用户已拥有可用的多模态 API。首版直接适配这个 API，不重新选择供应商，不要求自建推理服务器、额外网关或模型微调。** API 的具体协议/模型能力在接入时依据其文档配置，不因本会话加载某个供应商技能而替用户更换服务。可用 API 不等于已经授权上传所有视频/相机帧；实际媒体发送范围仍显式配置。

分三层，避免把 agent 逻辑塞进 HTTP/SDK 客户端：

1. **ModelClient / 模型适配层**：只处理 endpoint、鉴权、图片/视频能力、messages、tools、结构化响应、超时/有限重试、取消、request ID 与 usage。使用该 API 官方支持的协议/SDK；若原生为 Claude 则用官方 Anthropic SDK，不假定任意多模态 API 都支持同一种 function calling、JSON schema 或视频输入。
2. **本地 VlmAgent / agent 层**：管理角色提示、任务上下文、可调用工具、证据与会话记忆，以及有界的“观察证据→请求模型→校验工具请求→执行白名单工具→追加结果→再次请求→提交结构化产物”循环。它在本地异步 worker 运行，不是云端模型服务器。工具轮数、总时限、token/费用预算、取消条件明确配置；循环不是无限自主执行。
3. **TaskExecutor / 确定性执行层**：消费模型选择的结构化动作和结果复核，校验技能参数、来源、时效与连续性后执行；不自动选择下一阶段。模型可决定观察、站位、选段、恢复与重试，但不拥有物理步进、关节目标、tracker 权重或当前 attempt 语义版本的直接写权限。

一个 agent runtime 使用任务编译、在线规划、结果复核和慢修订角色，不默认扩成多个互相聊天的自治 agent：
- **TaskCompiler**：`compile_task(DemoBundle, keyframes) → TaskSpec`。根据视频和指令确定不变任务身份、实体、find phrase、接触方式、阶段时间、参考 ID、手部计划和声明式完成条件。
- **OnlinePlanner**：根据当前 TaskSpec、参考目录、连续观测、模型复核与近期 attempt 摘要，选择下一受限技能、参考 ID、局部对齐/末端编辑参数、观察或恢复/重试；只提交结构化决策，不输出关节命令或任意代码。
- **OutcomeReviewer**：`assess_outcome(EvidenceBundle) → OutcomeAssessment`。负责实体关联，以及抓握、承重支持、释放、退手和稳定完成的判断，引用真实缓存序列中的帧与采集时间，证据不足必须返回 unknown；不要求另一个手写接触检测器来确认模型输出。程序校验多帧时序与任务语义，但单帧模型自信度不等于物理真值。
- **SlowRefiner**：`propose_patch(EvidenceBundle, TaskSpec) → SpecPatch`。诊断漏检、错对象、过早完成等问题，只提出 find phrase、done phrase、已有完成谓词参数的修订。

agent 工具首版限定为读取/分析任务资料：读取指定 demo 时间段和 reference 元数据、读取内存中的近期 EvidenceBundle、对指定缓存 RGB 帧调用 SAM3、读取当前 TaskSpec 与近期尝试摘要。需要新观察时只返回受限的观察请求，由状态机决定何时执行及是否允许；agent 不直接移动相机/机器人。工具不能读取任意文件、访问密钥、执行 shell/Python、读取 simulator GT 或向硬件写命令。工具结果包含来源、时间、版本和错误状态。

若 API 支持原生 tool/function calling，直接映射白名单工具；若只支持图文对话，可让模型输出受限 action JSON，由本地解析/校验后调用工具并回传结果。后者属于应用层协议，不能声称具有 API 原生 schema 保证。格式错误只作有限修复重试，失败返回明确错误/unknown，不提取任意文本当执行指令。

定制内容以项目自有配置和代码管理：角色 prompts、allowed_tools、输出 schema、记忆选择规则、预算/超时、补丁权限。agent 只在内存中保留当前任务、近期尝试摘要和必要关键帧；每次按当前阶段选取上下文，不保存整套事件或修订日志。首版不需要另建向量数据库。慢系统对候选的采用仍按第 4.9 节的证据比较规则，不允许 agent 自己提出后立即自批生效。

关键帧按时间戳发送；若使用原生视频需先确认该 API 的实际支持。长响应完整结束且 schema 合法后才消费；拒答、截断、断流或超时不是成功。VLM 的分析/工具循环始终不阻塞 50 Hz 控制，也不进入快系统的 c/n/u 输入。agent 定制发生在项目自己的 runtime/core/adapters/configs 中，第三方 agent 框架若将来确需引入，其仓库也只能放 third_party；首版不依赖通用 Agent SDK、托管 agents 或任意工具执行。

### 4.5 SAM3＋RGB-D：同时定位箱子与货架支持面

复用 [Sam3Processor](/home/sia_luo/Project/agentic_robotics/third_party/sam3/sam3/model/sam3_image_processor.py) 的 `set_image()` / `set_text_prompt()`。SAM3 worker 仅接 RGB 和 phrase，返回 mask、box、score；depth 不交给 SAM3。

- 输入来自真实 camera sensor，使用 RGB＋`distance_to_image_plane`、K、采集时 camera pose；不使用 Arena policy observation 中的零占位图。
- 首版使用头部 640×480 RGB-D；不依赖可选 Dex3 wrist camera，也不将全局 spectator camera 偷换成机器人视觉。
- 图像布局在 adapter 明确转换，优先 PIL/RGB 或明确 CHW；不能把 HWC 的 shape[-2:] 当作高宽。
- 同一个 frame_id 的 mask、depth、K、capture pose 反投影，过滤无效深度和遮挡，分别维护箱子、货架、可放置支持面的 entity track 与不确定度。
- 可见点云/表面测量是模型可选的分析工具，不把手写箱体补全、接触点或承重证明作为执行框架前提；实体关联、抓握、支持和放置规划由模型负责。不把单侧可见表面质心冒充箱体中心，不用 GT 箱体 pose 或货架 AABB 代替感知。
- 感知不足时增加观察视角；不把推测补全当成已观测。机器人/root/camera 状态通过显式 LocalizationAdapter 提供，物体真值隔离。
- 模型显式加载本地 checkpoint，禁用隐式 HF 下载。异步结果带 frame、spec、episode ID，过期结果不得与新深度拼接。

### 4.6 基于动作库与示范编辑的统一 ScaleBFM 执行：导航、持物与放置

**移除 SONIC planner、其模型和 adapter 依赖。导航、持物、放置及可恢复阶段都由同一个冻结 ScaleBFM 执行，不切换另一套身体控制器。** 当前 ScaleBFM 的接口仍是“机器人状态＋未来全身参考 → body29 joint targets”，不是仅输入目的地或语言就生成路线与步态。因此保留项目自有的局部导航、动作选段和参考编辑层，但不引入另一个学习式动作规划模型。

统一链路：**视觉目标／任务阶段 → 已有动作片段＋视频示范参考编辑 → 拾取 reach/hold 的快系统末端残差 → 同一个冻结 ScaleBFM**。其他阶段保持全身参考执行，按第 4.8 节连续接管已有偏置，不将抓取探索直接扩展到行走、搬运或放置。

1. **建立小型动作参考库。** 从第 4.1 节已核查的 NAS 候选中选择站立、起步、行走循环、转向、停止、持物起步/行走/转向/停止，以及收手/回直立片段；操作主参考仍来自视频的 GVHMR＋GMR 链。所有来源按各自真实 fps 重采样为 50 Hz，统一 body29/link 名称、米/弧度、Z-up 和 wxyz，并用现有 cuRobo 补齐 FK/速度。入库时整理片段用途、root 位移/转角、入口/出口状态、支撑相位和允许衔接关系；支撑信息由轨迹分析整理，不假定原文件已有接触标注。未找到合适片段时明确报告覆盖缺口，不用文件名冒充已具备能力。
2. **模型根据视觉决定局部站位与选段。** OnlinePlanner 根据连续观测、机器人当前位姿和可选几何/可达性工具，选择箱前/货架前局部 SE(2) 对齐、动作片段及有界末端编辑。模型决定继续、转向、停步、补充观察或重新选段；确定性执行层只检查目录成员、参数、来源、支撑衔接及连续性，不另写自动路线/技能规划器。未知区域不视为空闲，不读取物体 GT，也不承诺有限动作库能完成任意路线。
3. **整段对齐，而不是移动 root 伪造行走。** 在片段接入时确定整体平移和 heading 对齐，将同一 SE(2) 变换施加于 root 与所有 world-frame body pose，并相应旋转速度；保留原始关节运动、真实脚步和支撑时序。需要转向或改变行走距离时选择相应转向/步行/停止片段，不对静止腿脚仅增加 root 位移，也不每 tick 任意重锚参考来掩盖跟踪误差。
4. **连续衔接与唯一参考时钟。** ReferenceManager 持有当前片段、支撑相位、参考 cursor 和未来六帧窗口；ReferenceEditor 负责入口对齐与过渡。优先在相容支撑相位衔接，位置/关节使用平滑过渡、旋转使用四元数插值，同时约束支撑脚漂移与速度突变；不能把任意两段逐关节混合当成可执行过渡。起停使用真实起步/停止段，循环重复时累计 root 位移并对齐下一周期，不能跳回原点。跨 navigation/manipulation/carry/place/recovery 连续切换，不清 tracker history；其他模块不独立推进时钟。新结果未就绪时由既定参考完成可用停止段并进入站立/持物 hold，不冻结摆腿中间帧。
5. **拾取参考来自视频并按目标编辑。** 将示范 reach/contact/lift 段的 root/heading 与当前站位对齐，保留全身协调参考。左右 TCP nominal 来自观测目标几何及示范接触关系，施加有界末端编辑；拾取 reach/hold 再叠加快系统实际残差，并用同一 mount/TCP 变换换算为 wrist-link 参考。方向沿用对齐后的示范/阶段几何。mode 固定 7，非编辑 link 保留相应全身参考；NAS 只作导航、搬运和恢复补充，不能替代视频主链。
6. **持物优先使用已有搬运动作。** 选择 lift_crate 等候选族中适用的完整持物起步、行走、转向与停止参考，保留其 root、腿、脚步及持物上身协调，不用自由摆臂步行覆盖抓握。根据抓握阶段观测与已执行参考，在同一 root frame 下连续调整上肢/双 TCP，保持双手相对关系、箱体净空和手部 carry 姿态；调整有界，不假定任意上/下身拼接都可行。不依赖箱体 GT，也不在开始搬运时突然清零已施加的腕部偏置。没有相容搬运片段或净空不足时先停步持物并重新选段/观察，无法恢复则明确终止。
7. **放置、退手与阶段恢复仍走同一执行链。** 到货架前以持物停止段进入稳定站位，重新观察支持面，编辑视频 place/lower 段；观测到支持后才 release，随后执行示范 retreat/恢复直立参考并观察箱体稳定。抓空后的收手、重新接近等恢复使用已有相容参考，不 reset 世界；持物失败先维持抓握并停止，不一律开手。跌倒仍按第 3 节终止，不将起身动作文件的存在写成自主起身能力。

动作索引与衔接配置纳入现有 control 配置和 ReferenceMotion 元数据；模型选段，dispatcher 校验并提交，ReferenceManager 管理唯一时钟与连续执行，ReferenceEditor 施加有界编辑。模型名义 TCP 偏移与快系统残差分开，当前实现以 80-tick quintic 写入 future6，闭合前需偏移稳定后的 25 个实际 HOLD ticks。编辑后的 world-frame 参考统一派生 ScaleBFM 所需 absolute/relative channels；不只改 joint_pos 留下旧 body pose，也不将 fast learner 的 nominal 改成实际位置以降低误差。

### 4.7 冻结 ScaleBFM 与唯一物理步进

采用 M 版 actor-only 纯 Torch：复用 `HumanoidTransformer` / `TaskEmbedder`，只载入匹配的 actor 和 actor_task_embedder 参数，冻结权重，不实例化 PPO/critic/training runner。M 为 embedding 256、4 heads、4 layers；XL 不能混用此结构。

不要直接导入带 CLI/AppLauncher/TRT 副作用的 exporter，或强依赖 torch_tensorrt 的 BFMAgent。项目 wrapper 保留显式 mode masking；原 native act_inference 不能当作 mode-aware 推理。

| 输入 | 形状与含义 |
|---|---|
| root quaternion history | [B,3,4]，wxyz |
| base angular velocity history | [B,3,3]，body frame |
| q / dq / raw action history | 各 [B,3,29] |
| future body position | [B,6,14,3]，当前 pelvis frame |
| future body quaternion | [B,6,14,4]，wxyz，当前 pelvis frame |
| mode | [B] int64，首版固定 7 |
| future offsets | [1,6,1]，运行使用确定性 [0,1,2,3,4,5] |

history 为 oldest→newest，初始状态填实际 q/dq/root，raw action 初始零；使用完整 pelvis inverse rotation，不是 yaw-only。训练随机末帧 offset 与部署固定窗口明确区分。保留训练 proprio/task 特征构造，不增加 heightmap、物体 pose 或其他 critic 特权输入，不套额外 observation normalizer。

输出：`q_target = q_default + action_scale ⊙ raw_action`，不是 current q＋delta。raw_action 入 history，q_target 按名字写 body29；default pose、每关节 gains/armature/limits/action scale 复用 [ScaleBFM G1 配置](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleTrack/source/scaletrack/scaletrack/robots/g1_29dof.py)，不沿用 TWIST2 全局 0.5 scale。

**唯一物理 owner 是 IsaacArenaAdapter**：physics dt=.005，decimation=4，每控制 tick 按顺序执行四次 targets→write_data_to_sim→sim.step→scene.update。之后才采样 c_next。若采用这条手动步进路径，就不再额外调用 env.step；episode reset 也由同一 owner 执行。

### 4.8 快系统：真实 transition 学习末端命令—响应

$$x_t=n_t+u_t,\qquad \hat c_{t+1}=f_\psi(c_t,x_t),\qquad \Delta u_t=\pi_\phi(c_t,n_t).$$

本箱子任务将双手 TCP 按固定左右顺序拼成 c/n/u 的 6 维向量。**这是将末端残差机制扩展到双手，不宣称与论文单腕实验配置完全一致。** 模型输入仍只有实际末端与命令/nominal，不增加图像、VLM embedding、phase、成功标签或物体真值。phase 只作为分段/采样元数据。

- 小型动力学 ensemble＋独立固定随机 priors（首版可配置为 3 个 MLP），用真实 `(c_t,x_t,c_next)` 学习；actor 在可微模型 rollout 中优化 reach/hold 平方位置误差与残差变化惩罚，无 critic，不更新 ScaleBFM。
- actor 输出 Δu，外部积分并限制幅值/速率，保持双手合理间距；训练样本使用**实际送出的** u/x，不能用限幅前 proposal 冒充执行值。
- 首轮学习作用于拾取的 reach/hold；前 5 次拾取 attempt 有界探索，闭合前 hold 0.5 s＝25 ticks。carry/place 不盲用抓取分布的探索；已施加偏置由参考过渡连续接管/平滑释放，不能在抓住箱子时突然清零。
- 成功和失败 attempt 的 transition 都进入容量有限的内存 replay buffer，供在线训练采样，不默认落盘。goal relabel 为 `n'=n+d,u'=u-d`，保持 x 不变；若新样本超出允许域则舍弃该重标记，不能裁剪后沿用旧响应。
- 控制与训练分离，ensemble/actor 后台训练；控制侧 actor 参数副本只在 attempt 边界替换。同一运行内持续学习，模型参数可按需保存/加载；replay 不含仿真 GT 标签。

### 4.9 结果判断与慢系统修订

阶段和最终结果依赖观测序列：取起后箱子是否跟手运动；放置时是否接近已识别支持面；释放并退手后箱子是否仍在该支持面上稳定。未知保持 unknown。**“箱子拿起来了”不是任务完成，“VLM 单帧说完成”也不够。** 原 Arena 物理判据保留在仿真任务内部，不作为 agent 输入，也不要求单独落盘。

EvidenceBundle 仅在内存中保留近期尝试前后/失败/后续关键帧、必要 mask、实体轨迹、机器人/手状态和判断矛盾；不包含 GT 对象位置，不存完整 RGB-D 流或逐 tick 记录。

慢系统只提议 find phrase、done phrase 和声明式谓词参数，不能改原任务身份/目标、任意重写状态机、执行代码或控制关节。候选与 incumbent 在同批缓存证据上比较，比较期间保留该批数据：减少漏检而不增加错对象，减少后续矛盾而不增加假成功；证据不足保留旧版本。采用的 patch 在下一 grounding/attempt 边界生效，当前 attempt 固定 spec 和 actor version。只保留当前配置、比较所需候选和近期修订摘要，不维护完整修订档案。

## 5. uv 环境与进程划分

**按“只因已证实的不兼容拆分”原则，采用共享主环境＋GVHMR 离线环境＋最小 cuRobo 环境。** 实施中已确认 `isaacsim-kernel 5.1 → websockets==12` 与 `nvidia-curobo → viser>=1 → websockets>=13.1` 无法共存。因此 cuRobo 在现有 services/kinematics 下独立管理；不修改上游依赖、不用互斥 group 交替覆盖主环境。SAM3、重定向和其余兼容模块仍共用主环境，不按 worker 数量建环境。

| 环境 | 计划 Python / 依赖 | 共用模块 |
|---|---|---|
| 根目录主环境 | Python 3.11；Isaac Sim 5.1.0；IsaacLab `18c7c58d7a6758b6119401945b881e21c8ec0392`；Torch 2.7.0 / torchvision 0.22.0 cu128；NumPy>=1.26,<2 | Arena、冻结 ScaleBFM、SAM3 图像分割、ScaleRetarget/GMR、NAS 导入、fast learner、VLM 客户端和任务执行 |
| GVHMR 离线环境 | Python 3.10；Torch 2.3.0+cu121 / torchvision 0.18.0+cu121；NumPy 1.23.5；匹配 cp310/cu121/torch2.3 的 PyTorch3D 0.7.6 | 视频预处理、人体运动恢复及所需人体模型工具 |
| cuRobo 求解环境 | Python 3.11；本项目 third_party/curobo 来源；CUDA 12 依赖，独立 uv 声明/lock | 仅批量 FK、固定 pelvis IK 及 stdio 服务包装；不安装 Isaac |

合并依据与接入方式：

- **cuRobo 因实际依赖冲突独立。** Python/CUDA 大版本相容不足以证明整个依赖树可共存；上述 websockets 冲突已被依赖解析确认。保留上游 `nvidia-curobo[cu12]` 及其完整声明，在项目内独立锁定，不绑定外部仓库环境、不引入 CUDA 13 extras。求解器生产导入链不使用 viser 也不构成删除上游依赖的理由。
- **ScaleRetarget/GMR 合入主环境。** [包声明](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleRetarget/pyproject.toml#L10) 要求 Python>=3.11,<3.12，与主环境一致，未另行锁死 Torch/NumPy。项目入口直接复用现有 GMR 和所选 loader/formatter，显式声明 Mink、MuJoCo、SMPL-X、所用 QP solver 及导入链需要的依赖；不照搬整个训练/开发/FBX-Blender 安装栈。默认 GMR 使用 DAQP 时补齐对应后端，不把 `proxqp` extra 当作 DAQP。必要的源码加载范围限定为本项目 third_party，不修改上游或设置全局 PYTHONPATH。
- **SAM3 优先合入主环境，不因文档中的 Python 3.12 就预先拆分。** [包声明](/home/sia_luo/Project/agentic_robotics/third_party/sam3/pyproject.toml#L10) 允许 Python>=3.8、列出 Python 3.11，NumPy 要求为 >=1.26,<2；[README](/home/sia_luo/Project/agentic_robotics/third_party/sam3/README.md#L67) 则写 Python 3.12+、Torch 2.7+，安装示例使用 Torch 2.10。这种差异意味着共用有依据，但不能声称已兼容。首版仅接入所需图像分割路径，不默认加入 FlashAttention 等可选加速栈；若接入时发现明确需要更新 Python/Torch，才为 SAM3 增设项目内环境，不为压缩环境数量强行升级仿真主栈。
- **GVHMR 暂不合并。** [上游 requirements](/home/sia_luo/Project/agentic_robotics/third_party/GVHMR/requirements.txt#L1) 固定 Torch 2.3、torchvision 0.18、NumPy 1.23.5、timm 0.9.12，并指定 cp310/cu121/torch2.3 的 PyTorch3D wheel；与主环境以及 SAM3 的 NumPy/timm 要求不一致。保留这一套离线环境，比为减少一个环境而迁移整条人体恢复依赖更直接。其他模块也只有明确出现依赖或二进制兼容冲突、且同环境分进程不能解决时才拆分，不因“可能冲突”先建环境。

uv 管理保持简单：根目录的 pyproject/uv.lock/.python-version 管共享主环境；tools/gvhmr 和 services/kinematics 各维护确有兼容性理由的独立声明、lock 和 .venv。其余 worker 与 retarget 工具不各建环境。依赖按用途分组，不将不兼容环境强并到同一 workspace lock。所有入口显式使用相应项目内解释器，不回退到当前 shell 的 Conda、系统 site-packages 或其他仓库环境。Hugging Face CLI 复用主环境。

**环境复用不等于合并运行进程。** 仿真、SAM3、模型分析与训练按需要分进程。同环境 worker 用有界队列；cuRobo 通过本地 stdio 传输有界数值 JSON 与显式 joint/link 名称，复用求解子进程，不使用 pickle、网络端口或运行记录文件。离线 GMR/NAS 导入器按关节名重排后调用该 FK 接口；GVHMR 通过数值 NPZ＋JSON 交接。CUDA worker 独立启动，避免在已初始化 CUDA/Isaac 后 fork。同步 FK/IK 仅限离线或分析 worker，50 Hz 控制只消费就绪结果，不等待 API、重定向或训练。

离线恢复/重定向结束并卸载模型后再启动长期仿真与视觉服务；VLM 使用用户已有 API，不在本机常驻大模型。环境拆分不改变 tmp 规则，也不增加运行记录体系。三套 lock 已生成；root base、GVHMR 和独立 cuRobo sync 及后两环境的导入检查已完成，官方 ScaleBFM M CPU/CUDA 推理已通过。根 lock 联合解析 base/perception/retarget/simulation，但 Isaac 组尚未安装；导入与实际 GPU 求解分别记录于 [实施状态](/home/sia_luo/Project/agentic_robotics/docs/implementation_status.md)，不从 lock 存在推断全部就绪。官方站下载使用用户授权的命令级代理。NVML 警告仍存在，Isaac/Vulkan 尚未验证；不修改驱动或重启。

## 6. 坐标处理与状态归属

统一右手系、米/弧度；world 为 episode 锚定坐标，quaternion 规范 wxyz，外部 xyzw 在 adapter 边界转换。ScaleBFM 的 pelvis-local 转换只发生在 tracker 输入边界。名称映射和骨架版本随资源保存，不能靠数组长度推断顺序。

异步结果按所属会话/阶段、采集时间和实际使用的模型版本关联；跨 reset、模型版本不相容或服务重启导致的过期结果不拼接为有效 transition。ReferenceManager 管参考时钟，executor 管阶段，simulator 管物理，learner 管模型，storage 管模型与动作文件读写，VLM 不拥有这些状态的写权限。

## 7. 已核查资源与仍需补齐的内容

**已有且可复用：** ScaleBFM/SAM3/GVHMR 源码；Arena 完整任务定义；Revo2 URDF/STL 和六通道定义；cuRobo G1 body/landmark 求解配置；远端 SOMA/LAFAN 动作。源码存在不等于模型、资产和运行环境已齐。SONIC planner 及其上游仓库不纳入本版依赖或资源获取清单；既有 Arena 配置和 Revo2 通道定义链接只作历史参数/通道来源，不导入其控制 provider，也不删除或移动用户已有文件。

**实施时补齐：**
- 官方 ScaleBFM M 权重已下载至指定目录并完成 CPU/CUDA actor-only 推理；仍需 SAM3 权重/权限、GVHMR 及检测/人体模型资源和许可。
- Arena 本任务 warehouse/box/shelf USD 与全部引用资源；项目组合 G1＋Revo2 USD、sim-only 姿态/mount/TCP 配置。
- 一段与完整搬箱任务匹配且有使用授权的人类示范、指令；NAS 只补充已有动作，不替代这个输入。
- 用户已有多模态 API 的协议文档、model/endpoint/凭据接入方式及媒体发送范围；不要求另选供应商或另搭模型服务，未确认接入和媒体权限前不调用、不上传。
- 项目内第三方源码、可直接使用的资源路径配置，以及按实际兼容性合并后的 uv 依赖锁定文件。

实施已落地源码快照、项目环境声明、六个 NAS 候选、关节化 G1＋Revo2 URDF、参考/学习/模型调度与低层接线。官方 ScaleBFM M 的 CPU/CUDA actor-only 数值推理已通过；模型 dispatcher、nominal TCP 编辑、慢修订、spawned worker 与跨环境 stdio 已通过合成接口检查；另行完成实际 CUDA cuRobo 的 14-link FK、root 世界变换、左右腕扰动 seed IK 与 FK 回算。数值求解不等于碰撞/支撑可行或物理任务成功。完整视频参考目录、正式应用装配、真实 GVHMR/GMR/SAM3、Isaac/USD 转换及完整任务仍未完成。VLM 供应商和媒体权限未配置，没有上传媒体或发送硬件命令。网络恢复、安装进度与资产/许可缺项分别记录，不能混同。

## 8. 已批准的实施顺序（实施中）

按依赖组织，不按验收门控组织：

1. **固定工程骨架**：落实第 1 节目录与规则、ports、共享主环境与必要隔离环境的 uv 配置和正式入口；同步现有正式方案。所有新增项目代码在上述自有目录，来源仓库不原地修改。
2. **资源接入和机器人资产**：接入 third_party 源码，下载指定权重/场景并配置路径，导入小型 NAS 子集，生成 G1＋Revo2 USD、body29/手部名称映射及 sim calibration；网络/许可阻塞及时报告。
3. **统一执行底座**：项目派生 Arena 任务、真实 RGB-D、唯一 physics owner、冻结 ScaleBFM、手部 adapter、ReferenceManager、内存中的执行状态。
4. **视频与参考编译**：30 Hz 时间轴 → GVHMR → 现有 GMR → cuRobo FK → 50 Hz reference；NAS 同样编译为可由 ReferenceManager 使用的 50 Hz reference；VLM TaskSpec 与源视频阶段关联。
5. **完整任务连接**：SAM3 与几何、局部站位/净空与动作片段选取/衔接、视频参考的双手 reach/hold 与夹持/抬升、已有持物动作的 carry、示范支持面放置/release/退手、观测判断及按阶段恢复重试；全部身体动作由同一个冻结 ScaleBFM 执行。
6. **快速与慢速适应**：内存 transition/replay buffer、ensemble/actor worker、控制侧参数更新；近期缓存证据驱动 phrase/done patch 和下一 attempt 应用。
7. **统一使用方式**：提供资源导入、资产生成、视频编译、启动任务及按需保存/加载模型参数的 CLI 与说明。一次性诊断仍只在 tmp，正式动作参考和模型不依赖 tmp，不默认保存整套运行过程。

关键自有实现落点已在第 1 节树中固定：composition/ports/task_executor/reference_manager/reference_editor、三个感知与语义 core 模块、learning、各上游 adapter、两个 service 和两个离线 tool。框架扩展时优先调整 adapter/配置，避免重写任务核心。
