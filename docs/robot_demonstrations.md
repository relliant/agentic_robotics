# 第一阶段：官方机器人示范，不先做人类重定向

用户在 2026-11-19 决定先用官方 HumanoidArena 搬箱机器人数据接通其余 ATLAS 机制，之后再接 GVHMR/GMR。机器人示范不是另一个在线控制器；身体仍由一个冻结 ScaleBFM 执行，任务规划和观测判断仍由模型负责。

## 官方来源与实测内容

- [官方 raw 仓库](https://huggingface.co/datasets/WilliamWang16/HumanoidArena_raw)，revision `fd66c68926abc90c0211ae2076c828a65b7be02d`，公开非 gated，CC-BY-NC-4.0。
- [官方 LeRobot V3.1 仓库](https://huggingface.co/datasets/WilliamWang16/HumanoidArena_dataset_v3_1)。其 40D action 是 reference label，**不是 ScaleBFM raw action**；XY 是局部增量，不能简单累加成 world trajectory。本阶段选择 raw 的 measured world root/body29，避免混淆。
- 任务名保留官方拼写 `Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby`。源手型为 Dex3，当前运行机器人为 Revo2；不复用原手指关节命令。

已有限下载三个普通 TWIST2 候选（非全量数据、非 multicam）：

| Episode 后缀 | 帧数 | 视频长度 | 当前证据 |
|---|---:|---:|---|
| 1776697709461516 | 230 | 4.60 s | schema/时钟小样本，不作为完整任务示范 |
| 1776604071712259 | 914 | 18.28 s | 本地关键帧可见夹箱、搬运、放入货架 |
| 1776605980780576 | 1135 | 22.70 s | 本地关键帧可见夹箱、搬运、放入货架；末帧手臂有所移开，选作后续 TaskCompiler 输入候选 |

三段手部二值信号均为零。**这不能证明没有搬箱**：实际画面可见双臂夹持；也不能仅凭手指开合推断释放或任务完成。完整 release/retreat/稳定窗口仍需观测序列判断。没有用对象 GT 替代语义判断，没有调用配置外的多模态 API。

## 已落地的正式来源与 FK

选定的 22.70 秒录制已持久化，不依赖可删除的 tmp：

- [原始官方 NPZ](/home/sia_luo/Project/agentic_robotics/data/source_motions/humanoidarena/Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby_1776605980780576.npz)：SHA-256 `8323d19de1561b89e83faa5fbeffac93d817cb40a5ac93c30f7de4906b0b3632`。
- [配对官方视频](/home/sia_luo/Project/agentic_robotics/data/demos/humanoidarena/Isaac-Move-PickPlace-Box-G129-Dex3-Wholedoby_1776605980780576_front_rgb.mp4)：SHA-256 `e235c108de75de99fd1a18a5648ea29ae93d1b28d48ca1426ba990ae79a19669`。
- [示范 manifest](/home/sia_luo/Project/agentic_robotics/data/demos/humanoidarena/arena_box_twist2_1776605980780576.json)：`official_robot_recording`，demo ID 为 `arena_box_twist2_1776605980780576`，明确记录来源 revision、许可与视频哈希。
- [参考 NPZ](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1776605980780576_measured.npz) 与 [参考 JSON](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1776605980780576_measured.json)：实际项目 cuRobo CUDA stdio worker 完成全部 1135 帧、14 个指定 link 的 FK，`joint_pos=(1135,29)`，`body_pos=(1135,14,3)`。不是 fake FK。

正式文件经 `atlas demo inspect` / `atlas motion inspect` 重载通过。视频覆盖 `[0,22.70)` 秒；参考首末采样时间为 `0 / 22.68` 秒，相差的 0.02 秒是最后一帧的显示时长，不是丢帧。`source_demo_id` 已绑定；支撑全部为 `unknown`，successors 为空，没有 execution/hold/phase 声明，未填可执行 catalog。该结果证明来源、时钟、命名和数值 FK 管线，不证明机器人能跟踪或完成任务。

## 新增六任务的正式来源（2026-11-24）

从官网链接的 [ModelScope HumanoidArena_raw](https://www.modelscope.cn/datasets/Twang2026/HumanoidArena_raw) 各选一条实际 TWIST2 记录，不按成功率筛选。六个原始 NPZ 的 SHA-256 均核对官方条目，正式参考均使用现有项目 cuRobo FK 生成；旧搬箱文件和 Hugging Face provenance 不改写。

| 任务 | 正式参考元数据 | 原始帧数／频率 → 50Hz 参考帧数 | 媒体绑定 |
|---|---|---|---|
| DoubleDesk | [1776266674455679](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1776266674455679_measured.json) | 670／50Hz → 670 | [配对机器人视频 manifest](/home/sia_luo/Project/agentic_robotics/data/demos/humanoidarena/arena_double_desk_twist2_1776266674455679.json) |
| Boxing | [1777011443470446](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1777011443470446_measured.json) | 387／50Hz → 387 | [配对机器人视频 manifest](/home/sia_luo/Project/agentic_robotics/data/demos/humanoidarena/arena_boxing_twist2_1777011443470446.json) |
| OpenDoor | [1776652048295961](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1776652048295961_measured.json) | 603／50Hz → 603 | [配对机器人视频 manifest](/home/sia_luo/Project/agentic_robotics/data/demos/humanoidarena/arena_open_door_twist2_1776652048295961.json) |
| SitSofa | [1776749241315109](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1776749241315109_measured.json) | 312／50Hz → 312 | reference-only；所选官方 revision 中未列出 NPZ 声明的配对 MP4 |
| VisNavi | [1776435375070891](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1776435375070891_measured.json) | 632／50Hz → 632 | reference-only；所选官方 revision 中未列出 NPZ 声明的配对 MP4 |
| Football Single | [1775473802349215](/home/sia_luo/Project/agentic_robotics/data/reference_motions/arena_twist2_1775473802349215_measured.json) | 238／100Hz → 119 | reference-only；原 NPZ 内嵌 RGB/depth，没有外部配对视频声明 |

元数据保存每个 artifact 的实际 repository URL、40-hex revision、仓库相对路径、SHA-256、task、schema 和时钟。前三条 MP4 已核对哈希与逐帧 PTS 对应关系。后面三条没有创建虚构 manifest、demo ID 或读 demo 工具；reference-only 仍走模型编译，不是开环播放。

Football 原记录没有 `schema_version` 和 canonical q29 副本，按已核实的显式旧版 TWIST2 命名协议导入，不伪造 v2 标签。其真实时钟是 100Hz、dt=.001、decimation=10，复用既有转换采样到 50Hz：参考时间 0..2.36s，原末采样为 2.37s，0.01s 未落在目标网格的尾段由 `dropped_source_tail_s` 明确记录，不补造端点帧。其它五条是 v2／50Hz。源时钟差异不会改执行侧的 .001×20。

这些是实际数据／数值 FK 证据，不是新任务原生场景、物理跟踪或成功证据。原始归档里的对象 GT 和内嵌图像不进入数值参考；数据许可证记录为 CC-BY-NC-4.0，不代替场景资产许可证核查。

## 导入边界

[raw importer](/home/sia_luo/Project/agentic_robotics/tools/retarget/import_arena.py) 支持已核实的 `twist2_episode_v2` 和上述 Football 旧版协议，不是任意 NPZ／SONIC／MimicLite 导入器：

- `robot_qpos_before_decimation` 是 TWIST2 顺序，按明确 joint names 重排；v2 必须与发布包中的 canonical state 交叉核对，Football 旧版缺失 canonical 副本如实记录。
- `robot_root_position` / `robot_root_orientation` 是实际 world xyz / wxyz；保留真实 root 位移、腿脚和 body29 运动。
- 有配对视频时，`vision_frame_indices` 按实际源频率与 local ffprobe PTS 核对；无视频不创建媒体声明。`system_timestamp` 是不规则 wall-clock，不能用作动作时间轴。
- 该来源录制物理参数为 dt=.001、decimation=20；导入数据本身不改变执行侧配置。当前项目执行也为 dt=.001、20 substeps、50Hz 控制（2026-11-23 的独立改动），不是导入器自动复制源控制器参数。
- 原始 `robot_action_mimic`、`vla_action*` 和 Dex3 手命令不是新的身体控制输入。模型 nominal/learner residual 与最终 ScaleBFM actor 输出仍分离。
- 对象 GT 只存在于原始源归档，数值引用轨迹、模型上下文及学习输入不复制这些字段。正式输入读取采用 `allow_pickle=False`。
- FK 复用独立 cuRobo 数值进程，输出命名 body pose/velocity；支撑默认 `unknown`，不自动生成 phase、hold、stop、release 或成功标记。

正式准备命令：

```bash
.venv/bin/atlas motion import-arena EPISODE.npz FRONT_VIDEO.mp4 OUTPUT_STEM \
  --motion-id MOTION_ID --demo-id DEMO_ID \
  --revision fd66c68926abc90c0211ae2076c828a65b7be02d \
  --expected-sha256 NPZ_SHA256 --expected-video-sha256 VIDEO_SHA256 \
  --body-names BODY_NAMES.txt

.venv/bin/atlas demo inspect DEMO_MANIFEST.json
```

旧 `NPZ VIDEO OUTPUT` 形式继续使用搬箱任务／Hugging Face 默认值。新增 `NPZ OUTPUT` 形式可不带视频；其它来源显式传入身份，例如：

```bash
.venv/bin/atlas motion import-arena EPISODE.npz OUTPUT_STEM \
  --motion-id MOTION_ID --expected-task OFFICIAL_SOURCE_TASK \
  --repository Twang2026/HumanoidArena_raw \
  --repository-url https://www.modelscope.cn/datasets/Twang2026/HumanoidArena_raw \
  --source-artifact-path REPOSITORY_RELATIVE_NPZ \
  --revision IMMUTABLE_40_HEX_REVISION --expected-sha256 NPZ_SHA256 \
  --body-names BODY_NAMES.txt
```

有配套视频时，在此形式追加 `--video FRONT_VIDEO.mp4 --demo-id DEMO_ID --expected-video-sha256 VIDEO_SHA256`；显式 `--manifest-output MANIFEST.json` 在媒体验证后写现有 `atlas-demo-v1`。无视频不能指定 demo ID 或输出虚构 manifest。导入时检查原始 task，不要求其等于之后消费参考的任务；跨任务复用保留原 provenance。

这些是离线 source 准备命令，不运行原 TWIST2/SONIC controller，不产生可直接调度的完整技能库。正式源文件、视频和数值 motion 必须位于可保留的 data 目录，不能让生产路径依赖 tmp。

## 编译与执行顺序

1. 验证来源、关节名、PTS 和数值数据，生成 measured reference source。
2. [compile_demonstration](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/task_compilation.py) 在独立 worker 中使用任务包和已授权 demo frames，或 reference-only source metadata，由配置的模型规划 CompiledTask。段数／标签由模型决定，不固定七阶段；没有 API 时不编造输出。
3. 按模型选择切取真实 source 帧，复用连续参考切换；unknown 支撑和没有预验证 stop／successor 图不是执行门槛。有限参考耗尽后继续闭环跟踪派生的静止终点等待参考，保留待完成的模型工作；不把它冒充源数据支撑证据。
4. 用 [run_isaac_task](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/runtime.py) 装配原场景、冻结 ScaleBFM、快学习、模型复核及世界保持重试。机器人相机是在线观测，示范视频不能冒充当前相机。
5. 原搬箱场景／服务已实际执行过，但历史任务失败证据仍有效；新任务的真实服务和原生仿真需在离线工作后单独授权。使用既定服务和精确模型、xhigh/auto；不因观测年龄拒绝模型动作，不增加用量或请求时长限制。SAM3 单帧推理／数值 FK／配置存在性不等于任务判断或物理成功。

完整源候选、数值 FK、参考技能可执行性、模型语义质量和真实物理成功是不同层次的证据，不能互相替代。
