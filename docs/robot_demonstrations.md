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

## 导入边界

[raw importer](/home/sia_luo/Project/agentic_robotics/tools/retarget/import_arena.py) 只支持已核实的普通 `twist2_episode_v2`：

- `robot_qpos_before_decimation` 是 TWIST2 顺序，按明确 joint names 重排，并与发布包中的 canonical state 交叉核对。
- `robot_root_position` / `robot_root_orientation` 是实际 world xyz / wxyz；保留真实 root 位移、腿脚和 body29 运动。
- 视频是 640×480、50Hz；`vision_frame_indices` 配对 actual video PTS。`system_timestamp` 是不规则 wall-clock，不能用作动作时间轴。
- 该来源录制物理参数为 dt=.001、decimation=20；这不改变本项目执行侧 dt=.005、四 substeps、50Hz 控制的配置。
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

这些是离线 source 准备命令，不运行原 TWIST2/SONIC controller，不产生可直接调度的完整技能库。正式源文件、视频和数值 motion 必须位于可保留的 data 目录，不能让生产路径依赖 tmp。

## 编译与执行顺序

1. 验证来源、关节名、PTS 和数值数据，生成 measured reference source。
2. [compile_demonstration](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/task_compilation.py) 在独立 worker 中给配置的模型发送有授权的 demo frames，得到七阶段 CompiledTask；没有 API 时不编造输出。
3. 按模型阶段切取真实 source 帧，补充经核实的支撑、起停、hold 与恢复动作，检查实际接续；不把任意静止一帧当可用 hold。
4. 用 [run_isaac_task](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/runtime.py) 装配原场景、冻结 ScaleBFM、快学习、模型复核及世界保持重试。机器人相机是在线观测，示范视频不能冒充当前相机。
5. 用户提供 API 后验证真实模型时延与证据新鲜度。SAM3 已从用户指定 ModelScope 下载并与官方文件哈希比对一致，实际CUDA单帧RGB推理通过；这不是实时RGB-D或实体/任务判断。Isaac 首次启动仍需用户确认 Omniverse EULA，原场景资产仍缺。

完整源候选、数值 FK、参考技能可执行性、模型语义质量和真实物理成功是不同层次的证据，不能互相替代。
