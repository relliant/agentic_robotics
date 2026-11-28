# 实施状态与剩余接线

更新：2026-11-27。这是独立实现的进度说明，不是 ATLAS 官方 harness、论文数值复现或机器人任务成功报告。

**当前模型用量规则：** 用户于2026-11-23要求删除全部本地模型用量上限，覆盖本文历史段落中的“在线默认保持”。在线/离线均不设字符、token、帧数、媒体字节、工具轮数或请求时长额度；保留显式取消、数据授权/来源/schema和物理/数值执行防护，不要依据历史诊断恢复限制。

**当前动作接纳规则（同日后续明确覆盖）：** 用户要求“动作不新鲜也没关系，直接接受动作”“取消所有门控”。已删除模型动作/证据年龄、辅助复核否决、抓握/支持/释放/完成前置、25 HOLD tick、阶段/手命令配对、参考支撑/后继/stop图资格和retry次数上限。保留实际来源/帧时间对应、当前episode/attempt/spec身份、动作schema、有限数值/物理范围、连续执行、背压、显式取消和跌倒终止。unknown仍是unknown，但不是项目否决动作的许可规则。后文旧规则及旧fixture仅作历史记录。修复本身没有启动Isaac/API；用户随后要求原场景全流程录像，第四次debug已实际接纳并激活1个模型动作，但在815tick/16.30秒的BIMANUAL_REACH阶段跌倒。等待参考的累计yaw未改，完整任务仍未成功；详见后文第四次运行结果。

## Scene13 三路渲染分组修复（2026-11-27，离线验证）

用户要求统一修复可见窗口、机器人RGB-D和旁观录像的颜色。源码及旧图像核对发现项目独立renderer漏掉官方的group0隐藏设置，显示了RoboSuite的绿色机器人／黄色环境碰撞几何。新`MuJoCoRenderOptions`由Scene13插件显式选择`(0,1,1,0,0,0)`；launcher向viewer（持锁）、camera及adapter传递同一不可变配置，RGB／depth使用同一scene option。未声明该配置的MuJoCo任务保持默认分组，不把group0在所有原始MJCF中都当成碰撞。物理碰撞、资产、材质、相机位姿、reset／step、控制与学习参数保持。

最新Fridge／Drawer／Oven的旧录制脚本均已封存，因此在[新v5临时录制目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-render-fix-20261127.yexn55ne/recorder_v5)创建修正版，从adapter配置生成并传递旁观scene option，覆盖preview／frame0／控制tick／final；原v4编码器不变。双环境真实MjvOption无model检查、实际camera／launcher／adapter配合stand-in的接线、时钟与关闭路径通过；录制fixture使用生产配置和fake renderer／encoder，三任务×Scene13／generic组合在两环境通过。第一版录制fixture使用任意mask且标签错误，其旧结果保留，不作为生产分组证据；修正版本明确检查Scene13`[0,1,1,0,0,0]`和generic`[1,1,1,0,0,0]`。语法、CLI help及diff-check通过。没有native model/data构造、实际新渲染、物理step、API或episode；尚未验证修复后的实际画面，也不据此解释旧ray/depth差异或任何任务结果。[修复与核验记录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-render-fix-20261127.yexn55ne/result_analysis.md)。下文运行结果属于修复前，原输入快照与录像不回写。

## Scene13 骨盆映射修复后全流程结果：498.12 秒后 fall（2026-11-27）

用户批准仅修复Scene13插件的解剖骨盆映射，并执行一次fresh-model／原生G1-Dex3／mode2／seed17／debug-only重跑。该回合**已CLOSED，未完成任务**：[权威结果报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-pelvis-repair-20261127.wyaOCfUY/result_analysis.md)及原始证据保留。运行完成24,906个50Hz控制tick／498.12编码秒／498,120个native1ms step后以`fall`结束；model finish=false，独立评价complete／geometry=false。child／supervisor0／0只代表正常收尾，不代表成功。

- 修复仅改变插件骨盆映射与既有拓扑验证：canonical pelvis为`robot_model.base.correct_naming("support")`，严格区分dummy freejoint holder `robot0_pelvis`、`mobilebase0_support`和未加前缀的`manipulator_mount`物理内容。reset时support/mount z=0.7593696289062499m，dummy z=−0.03363037109375m；support/mount刚性重合，hip-pitch和waist子节点附着于mount。初始十个private arrays与43项具名joint before/current完全相同。没有改spawn、fall threshold、donor、资产、惯量、joint range、passive dynamics、PD/effort、reset或物理步时序。此前tick0是错误body-frame选择的历史结果，不是动态摔倒。
- 实际20个1ms substep／完整tick；24,950次`mj_forward`、0 blocked step、0录制附加step，最后native及returned time为498.1199999951329s，无partial tick。最后stage为`assess_adaptive_withdrawal_response`。保存的control-observation root-z最低0.2700488973863918m、最大tilt0.48970260489454576rad，支持z<=.30m fall criterion；它们不是substep极值或完整最终姿态。没有保存最终root quaternion/contact/force/torque/raw action/substep history，**不存在唯一物理原因结论。**
- 一次attempt、无retry或slow revision；21个action accepted/activated、0 rejected（8 execute、13 observe），执行的稀疏目标为approach/alignment/backoff/retraction，手为preshape（早期右手open），没有close/grasp或completion transition。`model_requests=22`是worker submission，不是provider call。fast末统计为model28／actor14／replay224／snapshot7／dropped6310；adopted actor version仍0，未记录任何训练snapshot采用，冻结ScaleBFM未训练。
- 真实公开工具调用／结果为36：26次`run_sam3_on_cached_frame`（25 no_detection、1 detected handle，sequence7）、9次`read_recent_evidence`、1次`read_attempt_summaries`。这些是configured root-environment process tool的实际运行结果；但没有独立归档child PID、model load、checkpoint-at-inference或raw mask，不能过度断言SAM3来源、语义准确性或frame0录制器调用SAM3。
- 双原始MP4各24,907帧（frame0加每个完整returned tick），50Hz PTS0..498.12；两个encoder、full decode与逐帧PTS全部通过，`capture_errors=[]`，没有padding／额外物理／native rerender或公共replay生成。父线程查看双方contact sheet及最终spectator：后期靠冰箱倾斜伸手、最终低torso/pelvis与折叠腿接近地面，robot view末段被身体遮挡；这是抽样可见性，不是连续全身覆盖、开门成功或接触／原因重建。
- 父线程独立统计public trace为**24 archives／23 complete／1,327 records**；sequence22有8条record且没有status sidecar，是fall终止时reviewer完成、planner无response/result/worker-result/status的in-flight记录。不要使用agent第二份报告误算的“23总archive”，不要补造缺失output或将coverage称完整。
- 文档前7,577项输入pre/post/current逐项一致，donor clean、无owned run process；旧44份run originals和12份preparation originals再次核验不变，当前run在审计后另行sealed（排除Python bytecode）。现有verifier只运行一次，结论还结合视频、trace status、hash和lifecycle字段检查。旧ray/render surface comparison差异仍是未解决的诊断方法限制，不是已证实生产camera defect或通过的ray test。

已另行批准的Drawer→Oven批次现已CLOSED：fridge之后每项各一次fresh-model／Scene13 G1-Dex3／mode2／seed17／debug-only，均到达native construction/reset、真实模型规划与闭环控制，但独立评价均为complete／geometry=false。Drawer为363 tick／7.26s／7,260步，finish=true，accepted/activated/rejected=1/0/0（仅finish），无SAM3、fast更新或已激活manipulation。Oven为1,724 tick／34.48s／34,480步，finish=true，2/1/0，激活left-TCP approach但没有close/grasp；一次真实SAM3检出2个candidate，fast20/10/160/5、actor adoption0，无retry/slow revision。worker submission为1/2，completed provider request为3/6；child/supervisor0/0仅表示正常收尾，不是成功。

双路原视频分别每视角364／1,725帧，full decode／全50Hz PTS通过；public archive分别3/3 complete、38 records和4/4 complete、94 records。parent实际查看sample sheet，但不能据此证明连续可见、接触或final joint fraction。[批次权威报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/result_analysis.md)。既有plugin/YAML和v1/v2/recorder-wrapper离线核验限制保持；旧fixture本身不证明native recorder readiness，本批实际录像证据另列，也不是success-rate experiment。[父线程closure](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_batch_closure_verification.json)在文档前通过：8,451输入在两任务pre/post/current一致，Drawer49/Oven51、修复fridge89、历史44和准备12 seals不变，donor clean。未找到batch-matching process；但历史root-env PID918333（2026-11-22）未触动，ordinary `ps`确认被拒绝fd检查的PID329342为既有root-owned AliSecCheck（2026-10-26）；未绕过访问或发信号，不能称全部历史worker已消失。两次授权launch均已消耗，无repeat/main/other task/hardware/download/Mac授权；这些文档修改发生于运行后；修改前的文档字节属于8,451项冻结输入，原pre/post快照不回写。

执行前离线证据仍单独保留，不以本批native结果反向改写早期fixture：

- [integration summary](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/integration_checks/summary.json)覆盖63个既有scope及真实CPU冻结actor／fake反馈Drawer→Oven→Drawer隔离。双环境parent source-extracted真实SemanticJoint/Fixture检查执行生产selector/reset/evaluate、.8/.5阈值、.98s false／1s true与owner/RNG/time负例；[root结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_contract_root/result.json)、[MuJoCo结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_contract_mujoco/result.json)。插件v1的sys.path/manual-reset/覆盖结果等缺陷原件保留，v2修正，不把旧结果重标通过。
- wrapper最初错误假设具体class名、spec方法、fixture display name、fraction方法；parent用source-extracted真实semantic类与production selector-generated Scene13Environment显式复现旧错误并检查现有wrapper及每任务七个负例。[root wrapper结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_wrapper_root/result.json)、[MuJoCo wrapper结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_wrapper_mujoco/result.json)不是native构造；之后两次正式episode的实际frame0证据独立存在。
- [父线程recorder核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/parent_recorder_lifecycle_verification.json)逐任务检查四组合成双视频及decode/allPTS；共享、按环境覆盖的`fixture_result`不是每任务独立通过证据。[实际supervisor main＋fake Popen负例](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-drawer-oven-20261127.ZlO4hCK5/recorder_checks_v3/supervisor_guards_v3/result.json)覆盖一次child、repeat、缺baseline和hash drift，无真实child。初版失败全部保留。

**保留的历史tick0尝试：** 修复前同日的Scene13/G1-Dex3 mode2 seed17 debug在OBSERVE／tick0／time0以fall结束，physics0／blocked0／forward44，online worker／fast／slow／真实SAM3均0；双原始视频各1帧PTS0，public trace2/2 complete、8 records，文档前7,370输入一致且44个run originals已封存。该body-frame选择失败触发后续已完成的窄修复，不能当作修复后episode结果，也不禁止另行批准的两项不同任务。下文关于零步、准备失败、未启动或授权未消耗的段落均是本次修复重跑前的历史证据。

## Scene13 组合构造／reset／静态 RGB-D 已到达；准备停在深度比较方法（2026-11-27，全流程尝试前）

用户要求继续获批计划并运行一次新环境仿真。本轮在项目NumPy2.2.5／MuJoCo3.3.1环境执行一次受保护的目标准备，**真实Scene13＋G1/Dex3组合构造、seeded reset和640×480机器人RGB-D已得到，但准备整体未通过，完整debug尚未启动。** [本轮结果报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-native-prepare-20261127.dtsLwFVb/result_analysis.md)。以下资源修复及更早失败段落保留当时状态，不代表组合reset现在仍未到达。

- 实际组合nq160／nv149／nu43，reset保留同一model/data，派生seed11400714785074694806；实际jitter、collision clearing、contact-based ground snap路径接通。43次mj_forward中40次属于组合目标、三个辅助模型各1次，全部time0；physical step／被拦截step／donor control／模型API均0。不能沿用先前失败的0或3次forward计数。
- 同frame0实际RGB为480×640×3／uint8，深度307200像素全部finite positive（0.293259–1.555931m）；native相机K、同capture外参检查通过。主线程查看了[原始机器人图像](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-native-prepare-20261127.dtsLwFVb/robot_rgb.png)，并独立核对保存PNG与NPZ像素精确一致。本次headless准备没有可见passive viewer或第三人称视频。
- tmp五点射线检查四通过、一失败：pixel(400,300)的render geom791／ray geom827，深度差10.232mm，超过预设5mm。检查器给mj_ray的geomgroup=None会跳过group排除，renderer则使用MjvOption；本次没有证明表面筛选一致，未保存足以归因的geom／scene-option细节。**这是未解决的诊断方法缺口，不是已证明的生产相机故障；child exit1／准备失败保持，不改阈值重写通过。** 断言之后的关节地址／private dynamics快照没有执行。
- owner close正常返回1次，adapter／camera关闭；7153输入pre/post和文档前current逐项相同，donor clean，12份原生证据封存。之后仅更新状态文档，不改生产源、配置、物理、环境、资产或旧证据。

按准备失败停止规则，没有第二次native、真实Scene13 SAM3、spectator预览／recorder接线或完整debug。录制器bounded memory、部分encoder初始化失败回收、重复close及runtime接线仍待完成。模型finish与独立任务评价均未评价；完整debug0、一次授权未消耗，不能确认整项计划成功。

## Scene13 基础世界资源已精确补齐；静态引用复核通过（2026-11-27，以下为本轮native准备前）

用户要求“核对文件依赖并完成最小补齐”。已审查此前下载的真实基础世界XML，外部file／include／native extension均0；empty asset下`meshdir`声明不要求创建额外目录。主线程与独立只读复核确认固定身份后，仅将476bytes原样排他物化到[正式donor资源](/home/sia_luo/Project/agentic_robotics/third_party/humanoid_benchmark/robosuite_src/robosuite/models/assets/base.xml)。Git blob `b52d438e453ba0a2d808052c8b85f5d0026860bb`、SHA256 `6b24417576ecc2300a52b1643da0c1e7edeac68d434fbdd4d11fc656dd302f9c`与固定提交匹配，donor clean；没有手写XML或改原始配置值。[本次恢复报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-base-resource-repair-20261127.xl7x5IyO/result_analysis.md)。

恢复后7130输入仅该文件缺失→存在，7129保持，旧失败证据未改写。独立复核五个选定XML根通过：Scene13的1520引用／1519唯一路径、G1的50mesh均存在，base／NullGripper／NoActuationBase各0外部文件依赖；1526项receipt双位置共3052次size／SHA通过。donor现1442已物化／907未物化，后者不是任务必需缺项数，没有批量恢复。

**已确认的静态资源缺项已补齐，不是完整原生任务就绪证明。** 本轮网络／native import／构造／forward／step／模型API／debug均0；未改生产源码、任务／机器人配置、物理设置或环境。构造／seeded reset／RGB-D／真实SAM3／旁观与完整录制仍待实际验证。下节“仅暂存”和更早的缺失／TLS失败均保留为当时状态，不代表该资源现在仍缺失；一次完整debug授权未消耗。

## Scene13 官方下载连接本次成功；精确资源当时仅暂存（2026-11-27，以下为补齐前）

用户要求检查官方资源下载连接。既有Mac7897→host17897转发未修改，对同一官方固定提交URL的一次curl请求现已成功：CONNECT200、TLS1.3／证书及hostname校验通过、HTTP200、476bytes、无重定向。实际Git blob为`b52d438e453ba0a2d808052c8b85f5d0026860bb`，与固定树完全相同；SHA256为`6b24417576ecc2300a52b1643da0c1e7edeac68d434fbdd4d11fc656dd302f9c`。[连接检查报告及原始字节](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-download-connection-20261127.BI9S1pLv/result_analysis.md)。

主机本地DNS查询8秒未返回，但显式代理请求成功；此前两次TLS EOF根因仍未知，没有修改DNS／TLS／代理／服务或换镜像。请求前后7090输入保持。本轮仅暂存精确字节，**没有补写正式donor资源或审查该XML自身引用**，后续无需重复下载，但仍需先审查再最小物化；不据此宣称完整资源就绪。没有新增native／forward／step／模型API／debug，完整debug仍0。下节网络失败是先前静态审计阶段的历史结果，原件保留，不代表当前仍无法取得文件。

## Scene13 原生资源核对完成；确认缺项的获取当时受阻（2026-11-27，以下为连接复查前）

用户要求“先核对原生构造所需资源，再补齐确认的缺项”。本轮完成静态Python构造／reset路径与现有XML引用审查，没有再次启动原生任务。[完整核对与阻断报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-resource-closure-20261127.xidsh3_f/result_analysis.md)。

- 固定donor的2349个跟踪条目中，1441个已物化文件全部匹配原Git blob，908个未物化；**908不是选定任务的必需缺项数**，未批量恢复。
- Scene13的1520处XML引用／1519唯一路径与G1的50处mesh引用全部存在。主线程独立枚举实际含file属性的形式，现有选定XML无include、native extension或遗漏的file属性。1526项receipt在正式和安装目录共3052次size／SHA核对通过。
- 选定Python路径所需task calibration、physics metadata、support specs与generic G1 controller JSON存在。语义覆盖YAML的缺失在源码中明确可选；被动机器人路径没有证实需要controller ONNX或未选teleop／VLA／HEFT资源，不把它们列为补齐前置。
- 新增确认的必需缺项仍是基础世界XML，固定blob `b52d438e453ba0a2d808052c8b85f5d0026860bb`。其内容尚未获取，**自身递归依赖未知，不能声称完整任务只缺这一个文件**。
- 对同一固定提交官方URL，经既有授权代理的两次正常TLS请求均unexpected EOF；第二次curl exit35／HTTP000／download0。本地Git对象清单无该blob。未绕过TLS、修改全局设置、换镜像或进一步重试，本轮恢复文件数0；补齐仍未完成。
- [文档更新前主线程scope复核](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scene13-resource-closure-20261127.xidsh3_f/audit_scope_result.json)为7090／7090输入保持、0新增监控路径、donor clean、diff-check0，旧失败证据保持。随后仅更新当前状态文档，不改生产代码／配置／物理／上游或环境。

本轮native构造／forward／step／模型API均0；下节上一阶段重试的3次forward不可改写为0，也不是本轮调用。完整debug仍0，一次授权未消耗，model finish／独立评价未评价。后续必须先获得精确官方资源并审查它自身的依赖；静态核对不替代reset、RGB-D、真实SAM3、旁观预览和完整录制接线。

## Scene13 最小资源修复：NullGripper 已补齐，重试停在基础世界 XML（2026-11-26）

用户明确要求“按照最小修复继续”后，仅恢复固定donor revision中的真实NullGripper辅助XML：1432bytes，Git blob `bd40cadf5f6be1e86109677853674bc7d4e04d7a`，SHA256 `1a5e9d8bcf5f3d52ea4726f16adfb007212faa6cc8d80507831d489ae6b516e9`。直连官方URL因DNS失败，随后通过既有授权代理对同一URL一次请求成功；未改TLS／全局proxy或使用用户checkout。[修复receipt](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-null-gripper-repair-20261126.mbb68v_v/proxy-attempt.FK4Y4WvZ/recovery_result.json)确认6921输入仅该文件缺失→存在，donor工作树clean，未改上游源码或生产设置。

随后只做了一次受保护零步构造重试。[监督结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-null-gripper-repair-20261126.mbb68v_v/native-zero-after-repair-1tsgpvpk/supervisor.json)为child exit1／passed=false，6922输入pre/post相同：已跨过NullGripper，在`ManipulationTask → MujocoWorld`加载缺失的基础世界XML时失败。固定提交跟踪该`base.xml`，blob为`b52d438e453ba0a2d808052c8b85f5d0026860bb`；仍是项目filtered checkout资源遗漏，不是用户训练资产缺失。

本次记录**3次mj_forward、0次物理step、0次API**，owner close调用1次；没有进入完整任务的`_initialize_sim`、reset、RGB-D或控制。不能沿用第一次失败的“0 forward／没有任何辅助native构造”说法。完整debug仍0次，model finish／独立评价未评价，一次授权未消耗。按准备失败停止规则没有补取base.xml或再次构造。下节保留NullGripper修复前的环境／实现及首轮失败证据，不代表该文件现在仍缺失。

## LocoManiLab Scene13：环境与接线实现、首次资源缺口记录（2026-11-26；最小修复前）

用户随后明确允许在本项目建立 `.venv-mujoco`，并要求继续按修订计划执行。这覆盖下节历史记录中的“隔离尚未决定”。保持一个 editable `atlas-harness` 源码包，独立 uv 清单／lock 位于 [tools/mujoco](/home/sia_luo/Project/agentic_robotics/tools/mujoco)，不改用户 Loco checkout／环境／训练数据，也不运行其控制器。

- **真实安装与依赖隔离：** 新环境 Python3.11、NumPy2.2.5、MuJoCo3.3.1、SciPy1.15.3、Numba0.61.2、Torch2.7.0+cu128；正常安装完整 donor 元数据，共142 distributions，`uv pip check` exit0。根共享包声明允许NumPy<3，但根uv约束仍固定1.26.0；根225个locked包的版本／来源／sdist／wheels保持，根215份installed METADATA不变。根editable只有dry-run，未实际sync或重装。两份lock各自offline check通过。
- **不是删断言绕过：** 非editable RoboCasa1.0.1与项目固定donor editable RoboSuite1.5.2实际正常导入，原始版本assert全部执行通过，导入前后sys.path不变。安装布局自然没有RoboCasa旁的bundled robosuite_src，不是隐藏目录／注入路径。1029 RECORD哈希、213资源、806 Python文件与源一致，donor1440监控文件保持且git clean。[安装核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/environment_install_v1.json)、[实际原始导入](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/native_import_v1.json)。导入未构造任务或执行native step。
- **既有身份与数值：** 两环境各63组原task/profile/mode身份及34项保护输入保持；actual CPU frozen actor在合成状态／fake反馈上跨环境27/27数组精确相同，新环境CUDA最大绝对差1.0728836059570312e-6（rtol0/atol2e-5）。Torch↔NumPy／SciPy边界通过。[跨环境结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/cross_actor_comparison.json)。NumPy2环境真实learner CPU/CUDA float32/64、128×128/batch128/horizon5及故障清理145+426检查通过；[结果与限制](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/learner_numpy2_20261126T082739Z/results.json)。首个wrapper预建输出目录而失败，原件保留，不是生产数值故障。
- **模型worker解释器：** 主线程实际运行production `BackgroundWorker`＋fake handler，spawn继承新解释器／NumPy2.2.5，production SAM3配置／lazy factory明确选root解释器，未提前启动服务或模型，normal close／handler cleanup／child exit0通过。[结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/spawn_environment_v1/result.json)。这不是实际模型API或SAM3推理。
- **SAM3工具隔离最终假模型生命周期检查通过：** 显式MuJoCo配置采用root环境私有stdio子进程，旧Isaac默认进程内路径保持。不设字节／帧／检测数／推理期限；保留完整RGB-D身份、invalid depth特殊值和全部detections。两环境各484种safe-array shape往返及负例通过。早期stdout／父进程竞态／身份／empty-array及v3覆盖不足、v4异常退出后重启的失败证据保留；修后[主线程实际process检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/sam3-main-nem8rpt7/result.json)通过异常退出终止且不重启、实际65536字节满pipe并发close、CLI在模型close异常后恢复stdout。使用fake segmenter，不是Scene13上的真实CUDA SAM3推理。
- **receipt内包数据安装完成：** [实际安装结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/asset-install-main-egkyfamm/result.json)记录1520 copied／6 reused，再检查1526 same／0 missing，重复执行0 copied／1526 reused。原包1019文件、正式资产含receipt的1527文件、donor1440文件和root215 metadata保持。该范围不包含所有动态加载的RoboSuite辅助资源。
- **原生任务／profile／接线已实现：** [Scene13任务](/home/sia_luo/Project/agentic_robotics/configs/tasks/locomanilab_open_fridge_scene13.yaml)为schema3、mode2、inputs为空；[native G1/Dex3 profile](/home/sia_luo/Project/agentic_robotics/configs/robots/locomanilab_g1_dex3_mujoco.yaml)保留43个具名关节的原生passive dynamics／hard ranges／effort，双hip-roll88Nm，不改身体kp/kd、P/I或冻结actor。插件提供明确native构造hook和canonical→native name maps；旧scene_path／manifest与派生物理校验保留。双环境launcher／loader／hands stand-ins及63旧scope通过；这不是原生物理验证。[回归目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-launcher-native-regression-20261126)。

**实际原生构造尝试失败，完整debug仍为0次。** [受保护的零步准备](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/scene13-native-zero-qi8sugz1/supervisor.json)在G1正常加载NullGripper辅助XML时FileNotFoundError／child exit1；没有到达组合model/data、forward、reset、RGB-D、physics step或控制。5882项输入pre/post完全相同，owner close调用一次，未调用Loco controller或模型API。lazy preflight通过并不覆盖这条动态辅助依赖，是本次资源检查的实际缺口。

该缺失XML由固定donor revision跟踪，Git blob为`bd40cadf5f6be1e86109677853674bc7d4e04d7a`，只是项目filtered checkout没有物化；相关NoActuationBase已存在且与原receipt匹配。**这是项目资源准备遗漏，不是用户训练资产不存在。** 最小正常补齐应取该revision真实文件并验证Git blob，不手写XML、绕过gripper loading或改路径／断言；本轮按准备失败停止规则未补取、未做第二次构造。完整来源和失败链见[结果报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/result_analysis.md)。

原生spawn controller pose hook仍是source明确可选分支：缺省保留native MJCF init_qpos，contact-based ground snap属于必须保留的原生reset；不能引入SONIC或用ATLAS defaults／空reset替代。本次尚未执行该reset。真实源谓词＋fake状态的[私有评价检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/scene13-evaluation-main-u1cbq6_4/result.json)通过50%开度／完整1秒保持、失败重置、时钟／owner负例，.4秒不通过；不是实际任务评价，GT不进入模型／learner或自动结束任务。

[tmp recorder](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-recording-wrapper-20261126.7kTq9p/mujoco_episode_recording.py)的v1重现旧Door20ns容差问题并保留原件；v2改为每帧20次.001浮点累计的expected clock，编码PTS仍为50Hz。短合成双路normal／cancel／error解码与逐PTS通过，主线程独立NumPy cumsum检验100001时间戳与10个负例通过。8-spacing容差不是任意算术实现的通用证明；真实renderer／runtime录制接线尚无，frame列表内存、部分encoder初始化失败清理及重复close行为仍待收敛。没有修改历史Isaac recorder或补造缺帧。

[11项离线收尾](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-isolated-env-20261126.5MUGe3oW/scene13-closure-main-bnqhaw84/result.json)全部exit0：compileall、diff-check、两lock offline check、新环境pip check、两环境help/status/Scene13 inspect。root已接受Decord tag缺陷不变，未重复pip check或重装。**这些不是Scene13／步态成功，也不意味着完整录制就绪。** 后续真实资源闭包、reset／640×480 RGB-D、SAM3、spectator预览及完整接线仍待完成。一次seed17 fresh-model debug授权未使用；model finish／独立评价未评价，没有新任务physics、API、机器人视频或Mac交付。文档更新在失败检查关闭后，不回写其输入快照。

## LocoManiLab 原生 scene13：历史隔离前的资产与导入阻断记录（2026-11-26）

用户明确改用 LocoManiLab 原生任务验证 MuJoCo，并批准修订计划。当前目标为 `IThorKitchenOpenFridge_scene13`、原生 G1/Dex3、显式 mode2；旧任务和全局默认 mode7 不变。**暂停原 HumanoidArena USD→MJCF 视觉路线，保留其代码／草稿／失败证据，不将其作为新路线前置。** 用户已存在的训练数据与这里的原生任务运行资源是不同事项，不否定此前训练。[完整结果与阻断报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-scene13-20261126.fy78i4jl/result_analysis.md)。

- **来源／正式资产已就绪：** benchmark 固定提交 `2f96b798aa85e32444db582f4ca9bfdefe79c7f3`，本项目自有 checkout，不改用户 Loco 环境。固定 HF 清单选择1526文件，真实请求5个官方压缩包区间429159931bytes，选中文件33102905bytes；不是只下载33MB。[正式资产](/home/sia_luo/Project/agentic_robotics/assets/locomanilab/scene13)不依赖tmp，逐文件size/SHA与1520处XML引用／1519唯一依赖闭包全通过；许可未推断。实际 `_prepare` 全量复用在禁止网络/index/range哨兵下通过，0传输且receipt逐字不变。工具v4的部分复用/冲突测试使用合成选择与假传输，不能代替真实下载证据。
- **最小依赖：** [准备工具](/home/sia_luo/Project/agentic_robotics/tools/prepare_locomanilab_assets.py)和mujoco-simulation组加入pyarrow19.0.1、zstandard（实际0.25.0）。Arrow26与根NumPy1.26的真实import失败保留；pin19后真实Parquet/Zstd检查通过，没有升级根NumPy或改MuJoCo3.13／Torch2.7／Isaac5.1／Kit／Decord。
- **原始场景真实解析：** [内部结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-scene13-20261126.fy78i4jl/native_scene_static_v1/native_result.json)及子进程exit0已核对，1476mesh／2865geom／330body，冰箱关节存在且范围[0,1.5708]rad，warning全0；1forward／0step／time0。原XML timestep仍是.002s，不冒称已接好ATLAS.001×20。没有组合机器人、任务reset或RGB-D。
- **原始G1真实解析：** [原生报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-scene13-20261126.fy78i4jl/native_robot_static/native_robot_static_report.md)确认一个free root、43hinges/motors、body29＋hands14、all selected14 names，1forward／0step／time0，原生非world质量36.1652352kg。不是组合Robosuite G1FloatingBody或scene13。身体effort仅27/29与旧配置相同（双hip-roll原生88Nm／旧139Nm），被动damping/armature/frictionloss非零；手28个open/close目标合法不等于驱动等价。必须独立native profile，不可删物理校验或改原生参数来套用旧profile。
- **确切导入阻断：** 固定robocasa initializer会插入bundled robosuite路径，并断言MuJoCo==3.3.1、NumPy==2.2.5；根环境为3.13.0／1.26.0且项目NumPy<2。主线程[AST literal条件核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-scene13-20261126.fy78i4jl/main_import_boundary_v1.json)对实际已导入根版本得出两条件false，donor未import、源码和sys.path未变。**这不是完整donor import堆栈，也不是XML/API不兼容证明。** 没有删断言、路径注入、改上游、静默换根依赖、另建环境或以空reset替代原生任务。
- **生命周期尚未接入：** 源码审查显示真实reset的forward/contact链可保留同一model/data；早期“有env.step所以不能复用”的过强判断已撤回。但仍需保留semantic joint、calibration、seeded jitter、collision clearing与ground snap；不能只拼XML。源成功保持为1秒仿真时间；v3构想误建议沿用20Hz的20tick阈值到50Hz回调，已在新v4勘误中纠正，旧报告保留，没有实现该错误。

[收尾离线检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/locomanilab-scene13-20261126.fy78i4jl/closure_offline_v1/summary.json)通过compileall、diff-check、CLI help/status与offline lock check。子检查快照149基线输入147精确保持，仅两份依赖文件变化；该集合包含三份随后更新的文档，因此文档更新后的差分为三文档＋两依赖共5路径，不冒称最终仅2路径变化。新增工具／资产不在此旧输入集合内。既有223包版本／来源／制品保留，仅新增两包。63组旧task/profile/mode真实loader身份／生产AST learner scope、完整compose AST均与基线相同。旧checker和两次迁移尝试的exit1原件保留：两次输出目录已存在拒绝、一次正确检测到两份依赖变更；最终仅新输出／允许已审计依赖文件后通过，没有改生产。status只是presence；本次未重复历史CPU actor配对。此后只追加收尾文档，不回写旧检查快照。

**本次停在原生任务Python构造／reset的依赖边界，按计划报告具体缺口。** 后续需先确定项目自有隔离或其他合规运行边界，不把它当已批准的新环境或大规模源码移植。scene13 plugin／task YAML／native profile、组合reset、相机、完整接线与获批一次fresh-model debug均未完成；没有API、任务physics、EpisodeResult、视频或Mac交付，model finish／独立评价均未评价。下节是此前USD路线的历史进展，不再是当前验证前置。

## MuJoCo 阶段一：后端接口已接入，正式原场景资产仍未完成（2026-11-26；原USD路线现暂停）

用户批准[实施计划](/home/sia_luo/.claude/plans/steady-jingling-elephant.md)，优先兼容 MuJoCo，随后接入 LocoManiLab 任务，再准备 G1 真机；RX 暂缓。本阶段保持单一 atlas-harness 工程及既有目录分层，不新建 contracts／registry／runs-session 框架，不改外部仓库或接管用户的 LocoManiLab 环境。没有启动新的完整模型任务或硬件接口。

- **后端与身份：** task schema3 的可选 `simulator_backend` 缺省解释为 Isaac，但不注入旧 canonical payload；独立 schema1 MJCF profile 进入既有 digest/scope。`run_isaac_*` 仍固定 Isaac，新增 `run_mujoco_*` 复用私有编排；CLI 由 task/profile 选择，不增加 `--simulator`。原七任务 × 无显式机器人／Dex3／Revo2 × mode1/2/7 的63组 definition/scope 基线保持，`compose_application` AST 未改。[主线程最终scope复跑](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/runtime_checks/main_exact_scope_results/final_scope_identity_results.json)比较完整函数AST，并从生产AST提取实际scope构造语句，加载每组真实配置计算63个hash，全部等于修改前值，不只是检查字段名存在；133基线输入无越界变更，Dex3 YAML与8个learning源文件逐字保持。新增 MuJoCo 任务/profile 是资产待准备的集成配置，**不是可直接运行的正式场景**。
- **控制接口：** 新 adapter 按名称查询 body29＋独立双手、qpos/dof/actuator，唯一推进20×1ms；同一20ms目标在每个子步用新 q/dq 重算显式PD，仅按正式effort限幅。body目标不按关节位置范围裁剪；手目标按硬限位检查。link-origin Jacobian速度、根角速度body frame、50Hz、跌倒z≤.30、相机同tick、warning／非有限／异常时间推进故障、关闭清理保留。显式PD和MuJoCo接触求解**不等价于PhysX implicit drive**，不能由接口测试推导稳定性。
- **离线回归：** [编排与CPU证据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/runtime_checks)含18组双后端模式／debug-main生命周期替身检查，以及真实冻结CPU checkpoint的12组before/current配对（共24次推理），raw-action history／PD targets／scope精确保持；主线程已重复CPU配对。sparse实际dispatcher假反馈覆盖retry／revision／取消／故障；mode7晚到finish／abort跨15000的检查使用假tracking，不能写成15002次真实actor或原生物理。
- **adapter／插件复核：** [主线程数值检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/adapter_checks/final_numerics_results.json)验证不连续地址、倒序actuator、20次新PD、越位置范围body目标原值、非法手／NaN下发前拒绝、reset清除旧warning后新warning报错、四元数范数溢出及相机metadata检查。[新旧实际评价函数配对](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/launcher_plugin_checks/main_independent_evaluator.log)覆盖不对称support corners、不同对象ID、5位置和错误路径；[实际launcher替身复核](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/launcher_plugin_checks/main_independent_cleanup.log)覆盖两次initializer的uint64派生seed及model/camera/viewer/adapter构造故障清理。均无真实任务物理或API。
- **确有原生但零步的证据：** 项目环境 MuJoCo3.13 的[合成模型静态RGB-D/state检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/adapter_checks/native_no_step_after_finite_results.json)通过，`mj_step`禁止，只有2次forward、time0；640×480、K焦距243.2px、ROS基变换、2m光轴深度与link-origin速度核对通过。不是正式G1或原仓库。首次因3.13使用`cam_projection`而非旧`cam_orthographic`失败，日志保留；显式兼容分支后通过。
- **源资产审计：** 一次明确范围的Kit静态USD读取已完成，[审计](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/native_usd_audit/static_usd_inspection.json)记录46刚体／43转动＋2固定连接、质量／局部关节坐标／原始网格／source-layer hashes，未创建任务或推进物理。`export_ready=false`，报告complete不代表转换完成。机器人MJCF仅在tmp制作草稿，材质／UV／贴图未映射，不作为正式模型或相机语义等价证据。
- **机器人草稿的实际原生核对：** [主线程离线导出回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/robot_export_main_results.json)通过旋转／非对称多边形、非有限／退化／自交拒绝、Gf行变换、图唯一父节点及复制草稿的XML／OBJ／配置指纹负例；没有为此修改生产配置。[MuJoCo机器人静态结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/robot_native_static_main.json)已实际通过：46刚体／43hinges／43motors，只有3次`mj_forward`、0次`mj_step`，time0。46刚体质量／COM／完整惯量与USD审计对照通过（惯量最大绝对差5.21e-18），三组姿态的独立关节图位置误差≤8.89e-16m；14个现有tracker FK连杆最大位置差4.30e-7m、旋转矩阵分量差8.47e-8。配置初始qpos按MJCF遍历顺序而非actuator顺序、独立手初值、armature／hard ranges及相机安装／243.2px／ROS基核对通过。草稿XML SHA为`c4182e8c5442de8f92c6b7e44ee3dbeb9b6cbe63b0900c28a3cb2c35593b341b`；仍是tmp机器人草稿，没有场景、材质映射、正式资产发布或动力学／抓取证明。旧两版草稿及主线程修正前源码保留，不冒称其也经过原生验证。
- **箱体源属性已补齐：** 一次visible Kit内存组合下的PhysX property/cooking query以0物理步／2次update取得任务.01尺度、.05kg对应的COM、主惯量／主轴及4个VALID凸体；5个来源／配置／脚本hash前后保持。独立原polygon fan积分与COM最大差1.09e-8m、完整惯量最大差7.33e-11kg·m²。首版严格共面fixture失败保留，后续测量不伪称原面严格共面；重新凸包化也不等于原PhysX接触。箱体MJCF草稿实际0step／1forward检查通过，质量精确.05kg、完整惯量差0、网格坐标差≤1.16e-8m。详见[箱体报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/box_resolved_query/result_analysis.md)。Kit日志有自动提交历史崩溃报告的尝试但无本次上传成功确认，不宣称零网络行为；没有新模型API调用。
- **凹面表示进展：** [零半径direct flex原生检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/rigid_flex_static_main/result.json)实际通过固定／mocap绑定、`flex_rigid=true`、无新增DOF、面间空隙／上下侧接触／mocap位移，均0step；这是合成面接触构造，不是原场景或动力学等价。[真实源面分析](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/scene_quad_analysis.json)包含134仓库＋2货架碰撞网格；四边形Newell平面最大偏差分别1.08e-10m／9.63e-5m，未检出投影凹面、严格交叉或零法向。非平面四边形仍须显式选择对角线，不把生面当作PhysX已烹制简化面。
- **真实源表面草稿已通过原生核对：** 新增[scene_export](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/mujoco/scene_export.py)，保留136网格／146408顶点／289645三角形，源quad固定0–2对角线，不移动顶点。首次native夹具误用`flex_elemadr`索引flattened buffer，失败原件保留；只改用`flex_elemdataadr`后[实际结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/scene_surface_native_main_v2/result.json)通过全部顶点／三角索引逐值对照、源货架开口无接触及实际面两侧接触，mocap平移／yaw后顶点差≤4.45e-16m。共5forward／0step／time0／warning全0，源hash保持；nq7/nv6全属诊断探针，表面无新增DOF。详见[表面报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/scene_surface_result_analysis.md)。
- **视觉源采集部分完成，不能当作正式资产：** 新增[visual_audit](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/mujoco/visual_audit.py)，采集default-time UV／法线／面级绑定／材质图和asset来源。首次原生因privacy读回不符在资产读取前失败，native0/outer1、28输入保持；工具随后仅本地转发SimulationApp的`enable_crashreporter=False`，不改上游或持久隐私设置。第二次日志明确无crash reporter，但采集600s未完成，经30s退出等待后终止，native−9/outer1、29输入保持。实际取得195/214可见Mesh视觉记录（robot63/63、warehouse132/136、box0/4、shelf0/11）及198份与旧审计hash精确一致的拓扑；不能误称完全停在启动阶段。最终outcome／审计汇总缺失，具体阻塞调用未知。402原始证据文件封存，所属进程已退出。超时后增加remote asset在`Attribute.Get`前的未解析来源保留，离线替身通过，**尚无修后原生复跑**，不称其已证实解决超时。详见[视觉采集报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/visual_source_result_analysis.md)。
- **尚缺的真实工作：** 剩余19个视觉记录、完整来源汇总、机器人／箱／场景组合与视觉材质、正式scene/robot/manifest及任务hash绑定。raw货架三角面与源PhysX `meshSimplification`差异已明确，未取得实际简化面，不能声称接触等价。不能用整块凸包封死货架。网格分类v1把“所有点都是凸包极点”误当凸性，结论已撤回；v2/v3是保留原件的后续诊断，候选分类不证明碰撞等价。
- **环境与边界：** 前期只在项目root环境安装已有lock版本的MuJoCo3.13及其5项依赖，没有改现有Isaac/Torch/Kit/Decord、全局proxy或Loco环境。现已加入独立`mujoco-simulation = ["mujoco==3.13.0"]`组。首次`uv lock --offline`因缺少Isaac索引缓存而失败，保留日志；随后仅手工补充已有MuJoCo条目的两处组引用，`uv lock --check --offline`通过，`uv sync --locked --offline --only-group mujoco-simulation --inexact --link-mode copy --dry-run`检查9包并报告无变更，没有实际sync安装。[语义差分检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/dependency_group/metadata_only_result.json)确认223个包的版本／来源／依赖／制品保持，只有root两处group metadata新增；这两份依赖文件是前述6路径scope检查之后的批准内追加修改。[追加依赖后的主线程复核](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/runtime_checks/main_final_scope_results/final_scope_identity_results.json)再次通过63实际AST scope／完整compose AST／133输入检查：仅允许原6路径加这两份依赖文件，并重新验证完整依赖TOML只含上述metadata变更；8个learning源及Dex3保持。该检查之后又在新MuJoCo资产模块内推进表面导出及视觉源捕获，未据此回填旧scope快照。Loco文档固定3.3.1，相关任务子模块源码尚不齐备；未发现项目3.13后端的具体冲突，但不宣称完整Loco运行栈兼容，也不把文档pin本身当作实际任务失效证据。没有新API调用、完整MuJoCo/Isaac任务、视频交付或真机DDS/LCM/serial/CAN操作；不存在本轮task success结果。

本项保留修改前的7处dirty-tree工作，尤其已删除的spacing限制、learning初始化／探索／RNG及所有既有Isaac物理设置。[视觉阶段收尾检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/mujoco-stage1-20261126.fn3hy43l/visual_audit_main_review/closure/result.json)通过compileall、diff-check、CLI help/status、offline lock check及63真实scope／完整compose AST／133基线复跑；8learning/Dex3保持，402封存原文件hash未变，无本次native/监督进程。该检查之后只补本文收尾链接和报告文字，不改写原运行输入。完整原场景资产和一次另行明确范围的fresh-model debug仍未完成；不自动进入Loco任务、main实验组或硬件阶段。

## 软件双 TCP 间距已删除；mode2 输入与腿部输出通路通过离线核验（2026-11-26）

用户要求直接删除软件双手间距约束，并调查搬箱“抬手但腿不前进”是否存在软件限制，随后批准执行更新后的计划。[完整实现／结果报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/tcp-spacing-removal-20261126.YJ03x1zp/result_analysis.md)。以下新规则覆盖历史“保留 spacing 限制”，不改写历史原生结果或先前投影修复证据。

- **完整删除** `hand_spacing_min/max`、控制／训练投影的双手距离耦合、径向／球壳修正、handoff spacing 拒绝及权重数值身份中的两个字段；不是放大范围或只删报错。生产只改四个 learning 文件及 fast YAML，随后更新本文和 CLAUDE。
- 保留每坐标残差幅值0.12m、每tick变化0.008m、shape／有限输入及派生算术、真实空交集与 impossible mask；非法行的有限零 placeholder 不可执行。手硬限位、驱动、碰撞、资产、物理1ms×20、P/I、冻结actor、探索／初始化、bias原子吸收与显式释放均不变。没有自动闭手、强制pelvis、替代控制器或新增门控。
- 继续format2、严格numeric key-set。新权重正常保存／加载；真实 sealed-before FastLearner.save 的旧spacing权重被明确拒绝，不自动迁移。旧fast YAML已删字段仍按原有未知配置策略拒绝，不恢复task-plugin额外字段门控。
- [主线程数值复核](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/tcp-spacing-removal-20261126.YJ03x1zp/parent_numerics/results.json)重复145＋426项检查：CPU／CUDA float32/64、每组8192随机行独立逐轴oracle、重合／过近／过远TCP、空交集、非有限／溢出、mixed-invalid梯度；实际128×128、batch128、horizon5 learner训练、frozen priors／故障清理、200seeded探索与真实before-save/current-reject通过。FastConfig既有某些NaN/Inf正数检查边界未扩大修改，projection有限参数检查仍拒绝执行。
- [主线程生命周期](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/tcp-spacing-removal-20261126.YJ03x1zp/parent_lifecycle_v2/results.json)使用真实CPU checkpoint、dispatcher／TrackingLoop与假反馈，确实走tracking→reach新投影→tracking吸收，RNG／raw history保留；mode1／2明确等settled后actual observe仍各3次新推理／控制／目标时钟，preview不推进，mode2先改pelvis后hands-only保留目标。1→2→7→1各有replay后关闭／重建，scope隔离与worker清理通过。首版主线程fixture漏attempt_kind的失败脚本／日志保留，修fixture后通过；未修改生产生命周期。
- [主线程mode2配对](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/tcp-spacing-removal-20261126.YJ03x1zp/parent_mode2/results.json)固定Box归档首组L/R位置、相同合成状态／三帧历史，以全六帧pelvis `[-1.6,-5,.8]` 对 `[-1.25,-5,.8]`。mode2信号进入24个特征分量、逐名腿PD有响应，最大差0.119167rad；mode1精确mask。TCP朝向是合成identity，不伪装成原生省略朝向时的测量。独立NumPy条件误差约9.48e-8，整体世界旋转／平移误差1.19e-7；production sparse window与SciPy完整TCP→wrist计算约2.22e-16m／1.11e-16四元数分量误差。实际adapter配native-shaped替身完整返回，29个不同身体目标按乱序native names精确转发、20次1ms步进／更新，非法手目标写入前拒绝。
- 早期mode2 v1／v2夹具分别存在插值偏移配对、零wrist占位等覆盖局限，保留原件；以上结论依据主线程修正结果，不把旧数值冒充归档双手条件。数值敏感性没有“足够走路”的人为阈值。

**未发现rootXY clamp、锁脚、腿输出过滤或holding停止physics的具体软件限制，因此没有附加“行走解锁”修改。真实正常步行、抓锤子和Box跌倒原因仍未确定。** 本阶段没有新增API／Isaac／硬件、视频渲染／Mac交付，没有修改recorder clock故障或自动重跑；上述是数值／接线和假反馈，不是间距删除后的原生任务成功。

## 插件修后 tmux 三任务最终收尾（2026-11-25→26；间距删除前运行）

[原批次](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-tmux-restart-20261125.vkNRiEtq)按用户指定DoubleDesk1→Box2→Door2，正式Dex3、fresh-model、各一次debug-only完成尝试。修改前主线程核验batch_result／batch_closed、所属native／recorder／encoder／model helper退出、143项frozen pre/post/current及各任务110项provenance一致；[468原文件封存](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/tcp-spacing-removal-20261126.YJ03x1zp/batch_evidence_before.json)后再次hash核对不变。不是只等Box退出就修改，未发cancel/Event/信号。

| 任务 | 完成控制tick／时间 | 每路原视频帧数 | 终止原因 |
|---|---|---|---|
| DoubleDesk mode1 |8293／165.86s|8294|旧双TCP间距不可行|
| Box mode2 |7822／156.44s|7823|fall|
| Door mode2 |56903／1138.06s，之后又推进一步|56904|recorder时钟校验失败|

三项都是native0／outer1，**model finish=false；独立evaluation complete／geometry=false**，不是结果未知或成功。既有监督器六视频全量解码／逐PTS通过；本次没有重解码。trace status分别12/12、11/12、127/128，Box sequence10和Door sequence126缺sidecar，不能声称公开归档全部完整。accepted／activated／rejected分别7/7/0、6/6/0、121/121/0，不是API次数。

- DoubleDesk没有close动作，Dex3 preshape是张开；“没闭合抓取”和末端spacing故障分开。最后held nominal重建间距约.918874m，在原每轴.008变化率下一步最小约.896466m，仍超过旧.85上限；这是真实旧软件限制下无解，不是原Door算法误判。不是完整保存的fault tick输入。新离线实际reach投影通过，不等于物理抓取通过。
- Box确为mode2，tick455 pelvis激活`[-1.25,-5,.8]`，tick2488/4014省略并保留该目标，tick5852再改`[-1.18,-4.93,.88]`；首组虚拟TCP目标L/R `[-.98,-4.70,1.30] / [-.98,-5.18,1.30]`，后续完整坐标与朝向见报告。reach/tracking是fast profile，不是腿开关。相机eye／target两个未变偏移公式独立反算，14.98／79.98／149.98s rootX相对reset前移.291316／.372322／.402329m；不是完全锁根，但也不证明正常迈步。camera pose为frame i的物理步前root（tick i−1），图像采集在步后。缺同步feet/contact/q/dq/raw-history，不能解释fall原因。
- Door frame56904 reported time1138.07999998对expected1138.08，实际`np.isclose(rtol=0, atol=2e-8)`因浮点差`−2.0000015865662135e-8s`略超20ns而失败，**不是严格相等检查**。original_control已执行，最后新物理状态未进入录像；最后已录frame56903／PTS1138.06，container duration1138.08不是另一帧。该新recorder问题未修，不归因于取消或spacing。主线程[证据校正](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/tcp-spacing-removal-20261126.YJ03x1zp/parent_recorded_evidence.json)覆盖第一版审计的exact-equality用语，历史原件不改写。

## 稀疏三项重跑未完成；插件重复字段门控已删除（2026-11-25；以下为 tmux 重启前历史）

用户要求“重跑3任务仿真，补齐录像入口的control-mode参数”，随后要求删除任务插件不必要的新增字段拒绝，而不是逐个补白名单。共享 recorder 已接入 `--control-mode {1,2,7}`、独立双手与稀疏目标公开状态，并在 source 环境后保留既定 xhigh／auto；composition 时不提前读取未 reset 的 target 状态。正式 Dex3、各一次 fresh-model debug-only、episodes1／seed17，按 DoubleDesk1 → Box2 → Door2 串行启动，未追加 Football／main／Revo2。

[重跑失败诊断](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-rerun-20261125.c2Jhc1sc/failure_diagnosis/result_analysis.md)：

- 三项真实语义编译均成功、segments=[]，每项7条公开记录及完整 status；上一轮 CLI None→{} 错误已跨过。DoubleDesk／Box 启动 AppLauncher 后分别被旧插件顶层字段表拒绝 `control_mode`，尚未构造任务 SimulationContext／scene／控制。两项 native/child0、outer1，无 EpisodeResult／视频；Kit exit0不代表成功。
- Door 实际进入 mode2／SparseTargets、正式 Dex3 场景／控制／运行期模型请求。末端日志先报 `Subscription cannot be changed during the event call`，再出现 Carb Mutex 递归断言；缺 capture_manifest／EpisodeResult／supervisor_summary／post-provenance，未正常最终化。具体触发调用方未知，不能归因为用户取消、工具 timeout、投影／spacing或模型任务失败。
- Door 双原片各123帧、50Hz、PTS0..2.44s，完整解码和逐帧PTS通过，但只是部分 episode；最后公开receipt tick106不是最终物理tick。实际首帧能见机器人／门，机器人RGB能见把手，不证明全程可见。运行期trace未完成，reviewer validated_action不能当作planner动作激活。
- 三项模型 finish／独立评价均未知／未评价，不写false。批次缺 batch_result／batch_closed，不补造正常关闭。无运行中native／recorder／本批runner／encoder；没有自动重跑、公开渲染或Mac交付。修改前141项prelaunch/current一致；DoubleDesk／Box各110项pre/post/current一致，Door只有pre/current、post缺失。

**按最新要求删除插件层额外键门控。** 仅改 DoubleDesk、Box、Boxing、Football 与 common 五个生产文件：删除顶层白名单，将嵌套 exact-key 检查改为必需键检查，资产仅解析各插件所需名称。不再为 `control_mode` 添加特例。保留必需字段、既有类型／有限值／物理约束和独立评价；上游loader的schema／mode／identity仍验证。未消费字段被忽略不意味着实现了功能，物理对象枚举也不变成任意metadata map。任务YAML、资产、P/I、actor、fast／projection和Door原生逻辑未改。旧诊断中“补白名单、保留其余未知字段拒绝”的建议已被用户此要求取代，保留原诊断作为历史记录。

[修复报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/plugin-field-gates-20261125.l2E2HxyY/repair_report_zh.md)及[主线程工厂回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/plugin-field-gates-20261125.l2E2HxyY/after/factory_matrix_results.json)：真实loader／resolver／load_task_plugin／配置生成覆盖七任务×mode1/2/7共21组；同21组扩展配置可接纳、全部生成字段与合法baseline一致。14组默认／显式mode7任务机器人组合的identity及before/current配置保持；复现8个旧control_mode错误，83个负例保持拒绝，35个未改行为函数AST相同。网络／子进程／Torch／native导入有禁止哨兵；Isaac配置类是严格stand-in，非原生场景。首版fixture误在Warehouse物理对象枚举中插入metadata导致缺字段失败，错误与源码保留，最终仅修fixture，不改场景逻辑。

[27项CLI／静态检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/plugin-field-gates-20261125.l2E2HxyY/after/static_results.json)通过；[范围与原始证据核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/plugin-field-gates-20261125.l2E2HxyY/after/final_scope_results.json)确认141个冻结输入中仅五个插件源码变化、其余136项不变，旧30文件和本轮34文件size／SHA均保持。文档是修后更新，不重写native输入hash。**本修复阶段未启动API／Isaac，未修复或验证Door原生断言；离线工厂通过不是稀疏物理稳定或任务成功。**

## 稀疏模式第一轮真实启动：编译通过，原生前接线失败（2026-11-25；以下为重跑前记录）

用户随后要求 mode1 双桌拿锤子、mode2 搬箱、mode2 修复后的开门各跑一遍确认链路。采用正式Dex3 profile，严格按 double_desk→box_transport→open_door 各一次 fresh-model debug-only；[三项结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-native-20261125.ba5xel2f/result_analysis.md)已经关闭，**三项均未进入Isaac／物理／控制，不能确认链路可用**。没有追加Football、main、Revo2或自动重跑。

- 三项真实语义TaskCompiler均通过，segments=[]，task/digest/mode精确匹配；每项一个已完成的归档请求与provider response ID、7条公开记录，合计21条，三份status均complete/errors=[]/dropped0。编译媒体帧数和工具调用均0，不是视觉闭环。服务未提供公开reasoning summary，不补造。
- 随后同报 `sparse control modes do not accept source references or a reference catalog`。CLI将稀疏包内部的空source map `{}` 传给runtime二次加载，而loader把任何非None参数视为显式reference覆盖。错误在原生launch调用之前，非服务错误、非物理跌倒、非Door投影故障。三个child/outer都是1/1；batch exit0只表示编排收尾。
- 无EpisodeResult／native metadata／capture／MP4，model finish与独立geometry均未评价，不写false冒充实际评价；没有新视频渲染或Mac交付。[证据审计](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-native-20261125.ba5xel2f/attempt_evidence_audit.json)与[30文件hash清单](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-native-20261125.ba5xel2f/attempt_evidence_manifest.json)保留失败。
- [主代理关闭核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-native-20261125.ba5xel2f/main_native_closure_verification.json)确认修复前141项pre/post/current输入hash完全一致、无原生／recorder残留，Corplink inactive/dead/MainPID0。
- 关闭后仅窄改CLI转发：mode1/2传reference_sources=None，mode7原map不变；不放宽loader，不改物理／actor／fast／任务。此前离线检查漏掉了真实CLI→runtime→loader二次加载接缝。[8项静态复核](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-native-20261125.ba5xel2f/postfix_static_checks/results.json)通过；修正文档前141项中只CLI变化。修后原生尚未重跑，稀疏原生稳定／任务成功和Door修复原生效果仍未验证。

[最终增强回归与主代理独立执行](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-three-task-native-20261125.ba5xel2f/cli_handoff_offline/parent_verification.json)通过真实CLI main／parser→runtime→loader二次加载：修前3项均捕获None→{}并重现同一错误，修后3项均None→None并到达AppLauncher前的故意停止哨兵；可见入口、不带headless。显式reference/catalog负例、非法mode3与修前／当前mode7默认／显式选择的CLI转发保持。编译边界是归档identity加最小compiled替身，非新编译证据；provider/compiler/catalog/preparation及主代理motion loader均设禁止调用，未加载原生模块或Torch。v1局限保留。检查无新增API／Isaac，不能替代修后原生验证。

## 固定 ScaleBFM mode 1／2／7 已实现并通过离线接线验证（2026-11-25；以下为首次真实启动前的实现阶段）

用户批准[实施计划](/home/sia_luo/.claude/plans/fluffy-humming-goose.md)：同时支持 mode 1 双 TCP 世界位姿、mode 2 双 TCP＋pelvis，以及兼容的默认 mode 7 全身 reference；**每个 application 固定一种模式，关闭／重建才能切换**。本项只授权实现与离线验证，未调用真实模型服务、Isaac 或硬件，也未接入 cuRobo IK／第二身体控制器。后文历史原生结果不因本次修改重新解释。

- `--control-mode {1,2,7}` 在输入检查、digest、编译与 composition 前解析，优先级为 CLI → task → 7。默认／显式 mode 7 的14组任务／机器人 baseline digest 与完整 public context 保持精确一致。mode 1／2 的 task identity、learner／snapshot scope 隔离；动作不能换 mode。
- 稀疏模式仍调用 TaskCompiler，但返回语义编译 `segments: []`。不加载 motion/catalog，不做 mode-7 预热，不建 full-body startup bridge；已有任务的 reference 声明在此模式未使用。显式授权 demo 可选，无绑定 reader 时不提供 demo 工具。模式选择不改七任务 YAML、原场景或独立评价。
- `world_targets` 接受 world Z-up 米制位置和可选 wxyz 朝向；省略部位保留原轨迹、省略朝向保留旧命令目标。public robot context／提示明确 TCP 是**配置中的虚拟、未标定工具坐标**，不是 wrist 原点或物体 pose；即使省略 robot profile 也公开该含义。新目标从当前生成位姿／导数连续接续，默认2s且必要时延长以保持0.008m/tick；没有新的幅值／usage／episode 限额。
- SparseTargets 独占稀疏50Hz目标时钟，preview不推进。冻结 actor 使用官方 mode mask，保留 named P/I、三帧 raw history、六帧 future 和原 PD 公式；实测 root 始终用于 world/local 转换。插值完成继续闭环保持，不等于实测到达、任务成功或 mode-7 terminal wait。
- 独立手命令、profile、fast residual、slow revision、world-preserving retry 保留。稀疏 bias 使用 episode 初始实测 pelvis 朝向作固定存储锚点，身体转向或 mode-2 pelvis 更新不拖动世界目标；先吸收 residual 再 reset，不清空累计 bias／探索 RNG。profile 指定的适应不会因曲线结束自动停用。目标安装后的 profile 故障按 control fault 终止，不吞为 action rejection 后继续执行。

**最终离线证据：** [验证目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/final-_hqlev7b)与[汇总](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/final-_hqlev7b/verification.json)。实际 spawned fake TaskCompiler／角色 worker／parser／dispatcher，加真实冻结 CPU checkpoint 和假反馈，mode1 Dex3／mode2 Revo2 分别走目标、单手更新、保持、slow revision、retry、finish；另测 abort、取消与故障，共186／181／156／4／4个假反馈 ticks。均只 reset 一次、无残留新子进程；fake 独立 geometry 均 false，模型 finish 不是物理成功。主链的 tracking profile 不启用 fast，另用真实控制模块验证适应、c/n/u/x/next-c、TCP往返、固定锚点、吸收与 explicit release。105项运行源码／配置前后hash不变；29项CLI help/status、七任务×三模式inspect、compileall与diff-check全部exit0。

[独立 tracker／目标数值检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/targets/verification.json)验证 mode1/2 inactive槽扰动不改变输出，独立 task267 特征误差≤2.3842e-7；近π且非零速度的中途换目标，位置／角速度有限差分误差分别≤1.5587e-6／5.8950e-6（epsilon=1e-5s）。mode7 对实际 before tracker 进行5次变动 future／历史的配对 CPU 调用，raw、target、history全相同；before快照与HEAD tracker SHA一致。另有[mode7 terminal-wait／bridge／active-observe回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/mode7_ported/results.json)、same-ID repeat 与实际CPU 1→2→7→1 application生命周期／错scope snapshot拒绝检查。旧fixture接口漂移和首轮 unavailable-tool 失败证据保留，不恢复已删 caps/gates。[Mode7 learner scope v2检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/final_scope/results_v2.json)从真实before／current runtime AST执行scope构造／hash，以实际task或profile选定配置比较14组，canonical字段与SHA均一致；不是完整历史runtime重跑。早期手写公式／统一Revo2输入的v1仅为中间证据，不作为该结论依据。

[公开trace审计](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/final-_hqlev7b/public_trace_audit.json)通过28个JSONL／564事件和28个complete状态（errors=[]／dropped=0），parent receipt均匹配实际worker事件、identity变更与revision激活对应。归档complete不表示abort／取消／控制故障变为任务成功；敏感内容哨兵扫描没有匹配，未读取.env。另有mode1/2各20000tick的纯目标源保持／晚到新目标连续性检查，无actor／physics，不代表长期站稳。

**范围边界：** 本项未改物理／资产／增益／P-I映射／学习网络、loss或探索设置。134项 dirty-tree baseline 中另发现共享投影的并行 Door 修复，且CLAUDE／本文含并行Door文档更新；这些不归为本项修改、不回滚。最终检查使用当时当前投影。CPU／假模型／假反馈与静态检查均不证明 mode1/2 原生站稳、抓取或任务成功；本次没有新视频或Mac交付。完整说明见[本项实施报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/sparse-modes-20261125.efy4q3v8/implementation_report_zh.md)。

## 六项既有录像已交付 Mac；后续 Door／Football 验证请求（2026-11-25）

用户要求严格按“先交付已结束录像，再修复开门，最后重跑开门和足球”执行。第一步已完成：[交付包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/atlas_task_recordings_20261125_dogr0tf8/README.md)包含 DoubleDesk／Warehouse／Boxing／Sofa／Door／Football 六项最新已结束 episode，24个视频、314个payload，共399680671bytes，加一份manifest。Box既有包未重复传输。Mac目录为 Downloads/atlas_task_recordings_20261125_dogr0tf8；Mac实际逐文件SHA-256及manifest校验全部匹配。[回传回执](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/atlas_task_recordings_20261125_dogr0tf8_mac_receipt.json)已在主机再次核对SHA=a3199f4ed2340318a650d377cd818ab324459ae59986c2b4c947b2393efcc313；manifest SHA=6db1671e7a1e6cd2fe2d9b5de5359d3d10b874750cca79694703c2a30bb4139d。

- 12路完整原片；Warehouse／Boxing／Sofa共9个已完成公开过程视频；DoubleDesk双sidebar与Door单sidebar共3个只覆盖部分公开过程的伴随视频。各自失败／遮挡及incomplete状态原样保留。
- Door现存旁栏经[独立审计](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/door-sidebar-delivery-audit-fjAQqpRq/door_sidebar_delivery_audit.json)通过full decode及9621帧／50Hz／PTS0..192.40全对齐。主代理看过首末图：可见excerpt、incomplete和末帧truncated标记。视频有效不等于完整公开文本覆盖。
- DoubleDesk／Door完整replay／manifest仍缺，Door还缺机器人sidebar，Football未制作sidebar／replay；未重启停止的renderer。包内229个公开trace／status文件保持原记录。历史报告中的Mac pending只表示其编写时点，不修改封存报告。
- 这些是修复前、不同批次的运行，不能算统一成功率，也不是修复后验证。随后只做窄Door投影修复及离线检查，再各一次串行Door→Football fresh-model Dex3 debug-only；当前尚无新原生结果。

## Door 残差可行性投影修复及最终离线复核（2026-11-25）

[修复报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/door-projection-repair-20261125.du9e0w9w/repair_report_zh.md)记录窄修改及中间失败。仅改共享learning投影与learner无解mask/异常清理；控制器、场景、评价、P/I、冻结ScaleBFM、fast初始化/探索及配置不变。保留每坐标±.12m残差、±.008m/tick变化、[.12,.85]m间距和原1e-6数值容差。旧合法candidate/previous原样返回；两者失败才在真实残差交集构造相对向量box与间距球壳交点，恢复左右残差后复核。真正无解明确报错，不下发有限但非法的诊断witness，也不以NaN作mask替代。

- [主代理最终集成检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/door-projection-repair-20261125.du9e0w9w/parent_final_integration_report.json)：CPU/CUDA各float32/64精确切线、n/previous/delta梯度及五步递归、空交集检查通过。实际加载正式fast配置128×128/ensemble3/horizon5，真实replay/actor更新的新旧loss和所有更新权重完全相同且有限；200步带探索控制u/delta/x完全相同；真实无解保持控制状态、恢复learner梯度标志/prior冻结且不更新actor。
- [主代理独立box oracle](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/door-projection-repair-20261125.du9e0w9w/parent_final_oracle_report.json)：CPU float32/64各8192行，每种6534合法/1658无解，4604旧合法输出精确保留，1930旧误判被恢复；三个输入的梯度均有限，旧合法路径三类梯度完全相同。NumPy独立枚举64顶点并计算最近点；分类排除2e-6边界带，所有接纳输出另外按原容差检查，不声称覆盖所有浮点输入。
- 第一版曾漏掉spacing合法但幅值/slew交集为空的情况，并在未激活sqrt(0)分支污染nominal/previous梯度。主代理实际复现的两个red报告及中间源码保留。最终完整合法性检查与求sqrt前有限替身修正了这些具体反例，不覆盖历史证据。
- 此处是合成状态数值/真实学习控制模块证据，没有新API/Isaac，也不能重建旧Door原生故障tick。最终CLI/范围检查和共享输入冻结后，只执行本次请求的Door→Football各一次fresh-model正式Dex3 debug-only；旧同ID参考重复执行修复保持。

## 足球重跑已关闭；同 ID 参考重复执行修复（2026-11-25）

用户在看到足球长时间不动后要求“结束本次仿真，保存证据后修复”。发出任何取消前，模型已主动 abort，原生与录像正常收尾；没有发送 cancel-file、Event 或信号。以下足球是祖先材质补正后的**一次独立 fresh-model Dex3 debug**，不是下节五任务批次里没有 EpisodeResult 的启动失败，也不是执行逻辑修复后的运行。

- [本次足球结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/football-dex3-ancestor-retry-20261125.ydiyqdey/result_analysis.md)：12445 ticks／248.90s，native 0／outer 1，模型 finish=false，独立评价完成且 geometry=false，最终阶段 EXECUTE_SECOND_TRACKING_KICK。29 个 runtime worker submissions 不是 API 次数；29 accepted／27 activated／0 rejected／26 completed 不是实际踢球次数，两个 tracking attempt 标签也不证明两次真实踢球。fast 各计数和 slow revision 均为0。
- 原生有效 physics material 检查已通过：实际 Ball instance-proxy collider 解析到 Ball 祖先绑定的专用材质，static friction=.5、dynamic friction=.4000000059604645（.4 的 float32 表示）、restitution=.75、max/max combine。旧绑定 blocker 已跨过；剩余 instance collision-property warnings 不被抹除，不代表所有覆盖值生效，也不证明踢球成功。
- 双原片各12446帧、50Hz、PTS0..248.90，已有完整解码与逐帧 PTS 核验。主代理看过末帧：机器人直立、足球在机器人与球门之间地面，球门部分裁切；只作样本观察。[90文件 SHA-256 封存](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/football-dex3-ancestor-retry-20261125.ydiyqdey/football_evidence_manifest.sha256.json)保留31个 complete 状态、errors=[]、dropped=0；parent586条、worker546条、合计1132条公开记录。[原生关闭核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/football-dex3-ancestor-retry-20261125.ydiyqdey/main_native_closure_verification.json)在修改源码前确认无本批进程，168项运行前／运行后／当时现存输入完全相同。

**根因与窄修复。** terminal wait 保留原有限参考 ID，旧 dispatcher 因 ID 相同调用 `continue_current`，只更新阶段／手状态，不重新排程，因此同 tick activated → completed。只修接纳分支仍不够：`_commit_proposal` 先于 `tracking.tick`，延迟激活分支仍会看见旧 ID，在桥接前提前激活，随后被 bridge ID 切换清掉。现在仅改 dispatcher 两处条件：正在执行的同 ID 仍即时更新且不 rewind；耗尽后的显式重复选择走既有 proposal／physical entry／commit，并且在 terminal wait 不激活，等实际目标参考成为 current 后才应用手命令、profile 和 planned offset。带 reference 的 observe 同样适用；无 reference 的 observe 不自动重播。

[真实 dispatcher 回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-repeat-repair-20261125.8zz5364k/dispatcher_regression_report.json)使用真实 `_tick()` 和 ReferenceManager、fake tracking／worker，对照修前源码及[主代理用归档中间版本重新复现的失败证据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-repeat-repair-20261125.8zz5364k/dispatcher_acceptance_only_reproduction.json)，验证延迟激活、execute／observe 重复、运行中同 ID 不 rewind、背压和多轮生命周期。[真实足球源与桥接检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-repeat-repair-20261125.8zz5364k/football_reference_report.json)使用本次归档编译绑定、正式 Dex3、CPU production FK／bridge 和实际 XML hard limits：119帧半开区间[0,2.38)，初始 start 仅一次，两轮耗尽后的重复分别经过101帧桥，目标 payload 0..118 每轮恰好一次；target0 是桥尾 payload，不另重复源帧0。从当前终点作非零世界 XY／yaw 接续，不重置世界，并非强行保持第一次执行的同一 SE(2) 数值。源数组不变。这些是离线调用／数值证据，不是新的 Isaac 物理／模型服务／actor inference 或踢球成功；fake world/history/bias 检查不代替真实 tracker 状态证明。

ReferenceManager、物理、P/I、冻结 ScaleBFM、fast 初始化／探索／独立限制、任务定义／评价／资产均未改；未恢复 episode／模型／动作上限。修复阶段未再启动 native/API。运行时不变的168项 hash 与运行后 dispatcher／文档修改明确分开，旧失败证据不重标。

### 七任务与后处理最新口径

[七任务最新比较 v2](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-latest-results-20261125.dvCJF3/latest_seven_comparative_v2_zh.md)是不同批次／修订／cap条件的描述性汇总，**不报告合并成功率**。Box208.62s模型abort、DoubleDesk300s旧ticklimit、Warehouse53.18s和Boxing135.04s模型finish但geometry=false、Sofa28.10s按既有evaluator两者true、Door192.40s控制故障、Football248.90s模型abort。Sofa仍不证明seat-force分支或长期稳定。

- Box旧包公开渲染／全审计／Mac hash交付完成，不重复；Warehouse／Sofa／Boxing公开渲染与全审计已完成，主代理看过实际样本，Mac未交付。Boxing replay为197250帧／789页，覆盖713条记录（393公开事件＋320receipts）。这覆盖下文“renderer仍运行／审计pending”的旧时点状态。
- Door旧renderer已停止，原因未知，仅留下第三人称 sidebar，缺机器人 sidebar／完整 replay／manifest；保留末尾 unfinished worker，不重启。DoubleDesk原片／两sidebar有部分审计，完整replay／manifest仍缺，旧renderer不重启。新足球仅完成raw evidence封存，public sidebar／replay与Mac交付尚未进行。
- [Door投影独立复核](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-latest-results-20261125.dvCJF3/door_projection_parent_verification.json)进一步证明：现有顺序投影在float32／float64均可能误报 impossible，而同一约束有可行残差（spacing=.8485568889m、max amplitude=.1110653058m、max slew=.00789511763m）。这是CPU反例，不是原生故障tick重建；仍缺bias／planned／residual／proposal／cursor，不能认定上次Door必由该算法缺陷造成。此次没有修改Door投影，也没有重跑Door。

## Episode 去限与五任务原生接入修复（2026-11-25；五次原生尝试已关闭，以下保留当时结果）

用户已批准删除 episode tick limit，而非提高上限。CLI、四个 runtime API 和当前录像入口已移除 `max_ticks`；实际循环使用无界计数，没有替代墙钟／动作／请求上限。模型 finish／abort、协作取消、跌倒、真实控制／worker 故障和资源清理保持，50Hz 节拍和选定 episode 数量不变。[去限运行时v2检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/episode-unlimited-native-fixes-20261125.n64dchea/runtime_checks/unlimited_runtime_v2_report.json)使用真实 `run_dispatcher`／`ModelDispatcher` 配 fake tracking／worker：先execute，terminal wait超过15000ticks后接纳observe，再分别由finish／abort于15002ticks结束，各3个接纳动作和3002次状态更新。初版另覆盖15021tick协作取消、fall／control／fatal worker fault及异常清理，手动dispatcher15027tick迟到finish；不把初版手动tick称为runtime循环测试。四API旧keyword均TypeError，CLI／录像旧flag均明确拒绝。真实direct-task／debug-main编排配应用／simulator替身执行1个direct、1个debug和选定3个main；[关闭顺序检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/episode-unlimited-native-fixes-20261125.n64dchea/runtime_checks/close_order_report.json)实际断言debug已关闭再compose main。当前录像取消fixture确认同Event、返回结果后finalize capture。以上没有Isaac／真实模型／encoder，不是原生物理验收。

启动前完成的五项窄修改为：Warehouse/Sofa 三处初始位置字符串改为数值；Boxing 接受冻结 tuple；Football 在现有 post_spawn 创建并验证同数值球体物理材质；Door 按每个状态／属性缓冲区设备生成 int32 索引。保留场景／随机化／评价数值及1ms×20、fall .30、P/I、冻结 actor 和 fast 配置。**后续原生验收表明Football修复不完整**：创建成功不代表对instance内碰撞体的绑定生效；以下离线检查不能覆盖这项原生缺口。

- [五项场景工厂检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/episode-unlimited-native-fixes-20261125.n64dchea/plugin_checks/scene_factories_report.json)：实际task package、正式显式Dex3选择、launcher解析、真实plugin.make_scene_cfg配严格配置替身。UsdFileCfg使用安装源码及继承字段契约，旧physics_material参数明确拒绝；实际初始pos/rot/scale/size有限且为数值。不是原生场景。
- [最终材质与Door生命周期检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/episode-unlimited-native-fixes-20261125.n64dchea/plugin_checks/material_and_door_report.json)：真实Football.post_spawn配精确导入替身，10组成功／missing Ball／invalid material／无collider／错误有效binding／helper异常／系数错误或非有限／combine错误／只有all-purpose绑定检查。有效材质按physics purpose解析，使用TraverseInstanceProxies，float32系数误差仅作1e-6表示容差，诊断保存实际系数和collider路径。Door不替换reset／capture_and_lock／after_control_tick／restore或writer，实际执行两次初始状态恢复→锁定→转动handle→解锁→USD／tensor／dynamic-control恢复，20次setter索引均与实际CUDA状态／CPU属性设备一致，4次dynamic-control写入，非leaf数组及初始状态保持。USD/PhysX仍为替身，不能称原生验证。
- [Boxing最终检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/episode-unlimited-native-fixes-20261125.n64dchea/plugin_checks/boxing_final_report.json)：实际包的两个frozen cylinders通过，list/tuple均可用，六类空／坏字段／非Mapping结构仍拒绝，原配置不变。早期plugin v1/v2的文本检查及不完整生命周期fixture保留为历史，不将其当作最终完整验证。
- [输入范围检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/episode-unlimited-native-fixes-20261125.n64dchea/scope_report.json)：133项修改前源码／配置／文档／当前录像工具中仅12项批准路径改变；两份YAML逐字仅三token修正，只有Warehouse/Sofa显式Dex3 digest改变，其余五task不变。不重绑旧artifact／learner。CLI help/status、七task inspect、compileall、diff-check通过；status仍仅本地presence。
- [新批次编排检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/five-task-dex3-unlimited-20261125._dt8svx7/batch_offline_report.json)：七组严格subprocess替身检查确认五项顺序／debug-only／无cap、每项仅一次、共享输入漂移／缺finalization／已有native／服务active／STOP_BATCH不启动下一项；无API或仿真。

### 新五任务原生验收：全部关闭，既有独立评价通过1项

[新批次结果分析](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/five-task-dex3-unlimited-20261125._dt8svx7/result_analysis.md)与旧六次批次分开。按warehouse_navigation → boxing_bag → football_single → sit_sofa → open_door顺序各一次fresh-model Dex3 debug-only，5 attempted、无unattempted、stopped_reason=null；没有DoubleDesk／box重复集或Revo2／main。批次exit0只表示调度闭合。

| 任务 | ticks / 仿真秒数 | 每路原片帧数 | native / outer | 模型finish | 独立geometry | 实际终止 |
|---|---:|---:|---|---|---|---|
| Warehouse | 2659 / 53.18 | 2660 | 0 / 0 | true | false | 模型结束，明确目的地区域占用仍unknown |
| Boxing | 6752 / 135.04 | 6753 | 0 / 0 | true | false | 模型结束，明确实际impact未确认 |
| Football | 无EpisodeResult | 无录像 | 0 / 1 | 未评价 | 未评价 | fresh编译通过，post_spawn有效材质绑定失败 |
| Sofa | 1405 / 28.10 | 1406 | 0 / 0 | true | true | 按未改动的独立评价器通过 |
| Door | 9620 / 192.40 | 9621 | 0 / 1 | false | false | nominal/handoff手间距控制故障 |

- [主代理闭合核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/five-task-dex3-unlimited-20261125._dt8svx7/main_native_closure_verification.json)使用既有精确runtime argv分类器，确认无native／recorder进程；167项输入在prelaunch、批次结束文件和主代理复核时完全相同。各任务前后输入不变。该核验发生在随后文档／Football源码补正之前；不得称补正后的hash仍等于运行时hash。
- 原生四集都短于300s；没有ticklimit终止，但越旧界限的证明来自前述15002tick真实runtime＋fake边界检查，不能由本批短集代替。模型finish与独立评价分报，不因前两项finish就判物理完成。
- Football实际compiler归档含validated_action、成功worker_result与complete status。安装的`apply_nested`跳过instance根，未给`/World/envs/env_0/Ball/geometry/mesh`绑定；最终有效physics-purpose检查如实失败。最终预启动fixture已经使用TraverseInstanceProxies，缺口是binder stand-in没有复现真实helper的instance skip／no-op，而不是当前代码仍用旧predicate。原始失败日志及[只读诊断](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/five-task-dex3-unlimited-20261125._dt8svx7/football_single/material_binding_readonly_diagnosis.md)保留。批次关闭后源码改为在可编辑Ball祖先直接绑定相同材质，保留强physics-purpose和有效collider检查。[补正v2检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/five-task-dex3-unlimited-20261125._dt8svx7/football_single/ancestor_binding_offline/results_v2.json)实际执行AST提取的已安装decorator及binder源码，复现instance skip/no binding；生产helper配严格替身验证精确配置／一次祖先Bind／purpose／strength／proxy遍历和七类失败，另验证真实post_spawn惰性导入接线（该接线用例拦截helper，并非完整USD集成）。v1只是镜像算法，不能称安装helper执行。项目compileall和diff-check通过；真实USD继承／原生效果仍未验证，没有追加Kit或仿真。
- Door已越过旧reset索引设备错误，进入真实控制；最终阶段WIDEN_DOOR_OPENING_WITH_LEFT_HAND，报`control fault: ValueError: nominal/handoff command cannot satisfy hand spacing within limits`。[只读v2定位](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/five-task-dex3-unlimited-20261125._dt8svx7/open_door/spacing_fault_readonly/diagnosis.md)确认抛出点是ActorController.command的残差投影：候选及上一残差叠加当前nominal都不满足[.12,.85]m间距，发生于本次tracker／手／physics下发前，不是continue_handoff路径。按真实slice_reference_motion读取[5.10,7.12)的101源帧，未编辑参考TCP间距为.4404619366–.8199646139m，不能据此重建原生故障：实际bias、planned edit、previous residual、proposal、slew与cursor没有终端记录。null TCP字段不代表旧偏置被清除；末尾fast计数是post-finalization累计快照，不是所有更新只发生在finalization。保留物理限制，不声称物理不可达或模型规划缺陷。没有完整原生reset/lock/unlock/restore各阶段遥测证明。
- Sofa主代理实际看末帧，呈坐姿在沙发左端/前缘；既有evaluator可通过proxy力范数>=5N或至少两个proxy几何入区，native仅保存boolean，不能区分分支或证明承重力／长期稳定。模型辅助seated predicate仍unknown。
- 四任务原始双视角的encoder和supervisor视频检查通过；主代理已查看全部首末双视角。Boxing悬袋、Door隔墙仍局部遮挡，不称全程全身无遮挡。部分spectator元数据文字残留translation-following，而实际固定eye/target采样未动；差异保留在审计，不改sealed manifest。
- 四任务公开过程renderer已经且只启动一次，完整分页／source／receipt审计、最终样本复核及Mac逐hash交付仍pending。Door含20worker traces而仅19worker results/complete statuses，必须保留末尾unfinished，不由已完成归档的errors=[]宣称全部完整。Football只交付真实日志/公开编译记录，不造占位视频。

旧DoubleDesk renderer现已停止，停止原因未知；两原片与两旁栏各15001帧、50Hz、PTS0..300已通过[部分审计](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/six-task-dex3-semantic-v3-20261125.l0wnh3zw/double_desk_public_process_postprocess/partial_sidebar_audit.json)。完整replay和render_manifest缺失，未重启或宣称完整交付；这与新五项验收及更早已交付包保持分离。

## 无阈值语义与执行检查放宽（2026-11-25；实现及离线验收完成，六次尝试均已结束）

用户已批准新方案并明确要求开始执行，替代上一轮失败报告中“只澄清 schema、保留 required”的历史建议。该旧报告、五份失败 proposal 和足球 provider 错误原样保留；新一轮不是把旧错误重新标成成功。

- 任务包升级到 schema3：移除活动 `predicate_params` 和 outcome 的 `required/min_frames/min_span_s/stable_s/stable_predicates`，outcome 名称仅作为空报告／路由标签，不新增 AND/OR 或自动成功。指令、objectives、实体／谓词描述与独立 geometry evaluation 保持。旧模型字段在解析入口有说明地丢弃，不吞掉其他身份／来源／数值／schema 错误。
- 旧 v1/v2 配置在内存规范化后计算新 digest；七份用户任务及 template 仅迁移 schema 与上述语义字段。场景、plugin_config、参考、初始姿态、物理和独立评价保持原值；旧 artifact／learner 不静默改绑新身份。慢修订只保留 entities/completion phrase，废弃字段专有 patch 不产生新 spec。
- 执行层移除 startup 六项人为运动上限、startup metadata 速度跳变拒绝及 generic bridge 的同类中段拒绝；保留诊断、2s/50Hz插值、有限数值、FK、真实关节硬限位 hull、SO(3)、端点和 raw hold-loop 接续。手部由 soft range 改按 articulation hard range，body29 PD targets 不变。
- 保持 1ms×20、用户 fall `z<=.30m`、资产／质量／惯量／增益／碰撞、P/I／冻结 ScaleBFM、独立 fast residual／探索／初始化及 `.008m/tick` TCP 平滑。放宽本地执行拒绝不等于物理成功或动力学改善。
- 离线整合通过并冻结共享输入后，按 double_desk → warehouse_navigation → boxing_bag → football_single → sit_sofa → open_door 顺序各做一次 fresh-model Dex3 debug-only，全程双视角与公开过程；不重复 box、不加 main 或 Revo2。足球先前仅有未知下层原因的 ResponsesClientError，语义改动不被称为 provider 修复。

本次修改前123项输入快照位于[semantic-relaxation-20261125.o1hjbavm](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm)。实现及离线验收已完成：

- [真实源归档proposal回放](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/semantic/actual_source_archive_report.json)使用正式Dex3任务定义、实际source mapping／timestamp／frame count，五份历史proposal只在内存fixture修改新身份，再通过真实compile_task及prepare_task_catalog：双桌10段、导航2段、拳击9段、沙发3段、门12段。原trace不改，也不是fresh API编译；早期宽泛0..1000s catalog fixture不作为实际源验证证据。
- [语义检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/semantic/report.json)通过八配置、v2限定字段迁移／v3严格空outcome、compiled round-trip／foreign identity拒绝、digest/source/time/no-frame/NaN/Inf/缺手侧负例、deprecated-only slow worker不score／stage／version bump；现有公开事件说明旧字段被丢弃。
- [物理接口数值检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/physical/report.json)通过超旧caps但有限的startup／bridge、合法旧输出逐值相等、finite-input溢出／FK／SO(3)／hard hull／raw join拒绝，以及手soft外hard内、body PD原样、1ms×20／render与dtype-aware fall .30。删除幅值上限没有删除派生metrics的finite检查。
- [真实CPU actor逐值对照](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/physical/actor_entry_parity.json)分别完成startup与generic bridge各95组paired steps，共380次实际冻结actor调用：before/current参考数组、public raw／PD targets、私有三帧history差值均为0。反馈由参考构造，不是Isaac。旧hand_stage诊断不兼容的失败另存，随后只修改tmp fixture以适配当前协议；没有改回旧生产接口。
- [应用整合命令结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/integration/cpu_integration_commands.json)通过真实CPU Revo2/Dex3/Revo2 scope隔离、七任务actual-source/spawned fake compilation/真实actor，以及主动observe独立手/TCP/转向源/terminal wait；两机器人fake-feedback各403tick，model finish=true与geometry=false分报。七任务plugin仅factory替身，不是原生场景验证。
- [CLI命令结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/integration/cli_commands.json)记录help/status、七任务Dex3 inspect、项目compileall和diff-check均exit0。status仍仅presence检查。
- [逐值配置与输入范围检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/semantic-relaxation-20261125.o1hjbavm/integration/scope_report.json)覆盖123项baseline，其中24项计划内变化、99项不变；八任务YAML除批准语义迁移完全相同，private scene/plugin/reference/physics/evaluation、body actor/learning/正式robot资产/recorder未改。不是全系统／全部上游文件的证明。

### schema3 六项重跑：六项均已关闭，零任务成功

[五项续跑结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/six-task-dex3-semantic-v3-continuation-20261125.lbCHkP1S/batch_result.json)已记录5 attempted、无未尝试项；合并DoubleDesk恰好6次。六项均有真实fresh compiler validated_action及成功worker final，task/digest匹配，不是前一批的编译错误。后五项分别在原生场景构造／reset失败：Warehouse/Sofa坐标字符串、Boxing冻结tuple、Football不支持的UsdFileCfg材质参数、Door CPU索引提交GPU状态接口。各native0／outer1、episode_manifests=[]、视频验证false，无EpisodeResult／capture，因此物理任务结果未评价／unknown；Door已经进入原生reset。123项共享冻结输入及各任务前后录像监测输入不变。新机位尚无后五项原生画面验证；旧批次不得再称五项未运行。以下首项与相机准备过程保留为历史记录。

[首批结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/six-task-dex3-semantic-v3-20261125.l0wnh3zw/batch_result.json)记录目前1 attempted／1进入物理／0 success：DoubleDesk fresh真实编译已通过并完成15000控制ticks／300s，终止原因是现有episode tick limit，native0／outer1，model finish=false、独立geometry=false。监测输入前后不变。两路原片均15001帧、50Hz、PTS0..300s，编码／完整解码／逐PTS检查通过；公开过程渲染、进一步审计和Mac交付仍待完成。

主代理实际检查首帧：第三人称几乎完全墙体遮挡，机器人RGB正常；终帧第三人称可见机器人上半身及两桌，但近桌遮挡下半身，机器人视角可见闭合右手而不能据此认定抓取成功。保留全部原片，不声称全程全身可见。发现首帧问题后仅写STOP_BATCH阻止下一项，没有取消当前DoubleDesk，也没有运行中修改共享输入。

DoubleDesk自然结束且确认无活动原生／recorder进程后，应用了[第三人称相机修正](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/six-task-dex3-semantic-v3-continuation-20261125.lbCHkP1S/camera_fix_scope.json)：六项新任务采用对应官方donor的固定世界camera eye／OpenGL forward和16/36光学比例，避免原root/anchor中点与radius扩展把机位推入墙体；具体遮挡prim及唯一成因仍未证明。仅修改tmp spectator support，robot RGB-D／控制／物理／场景／独立评价不变，box旧构图和native metadata函数保持。应用版本逐字等于已复核草稿，实际task初始root／world-up look-at静态视锥检查通过；109项录像监测输入中只有该support改变（随后另做文档状态更新）。这些检查不证明原生无遮挡或全轨迹可见。

[续跑入口](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/six-task-dex3-semantic-v3-continuation-20261125.lbCHkP1S/launch_remaining_five.py)仅运行尚未尝试的warehouse_navigation→boxing_bag→football_single→sit_sofa→open_door，维持总计恰好六次尝试，不重跑DoubleDesk／box、不加main／Revo2。stubbed bookkeeping五组检查通过，但不是仿真证据；启动后共享输入继续冻结。旧schema2七任务批次的完整公开过程与Mac交付已完成，见下节，不作为新schema3运行证据。

## 累计偏置去限、主动观察与独立机器人选择（实现完成；七任务首轮已结束）

用户已批准直接删除累计 `TcpReferenceBias` 幅值上限、让 observe 执行双手／TCP／可选身体参考，并通过 `--task-config` 与独立的 `--robot-config` 选择任务和整机。修改完成后安排七任务各一次串行 Dex3 全流程 debug，使用真实模型新鲜编译、各自场景和独立评价，完整记录双视角及公开模型过程。这覆盖后文历史保留 bias bound、observe 不下发命令、单一 selector 和离线阶段授权描述；历史失败证据原样保留。

- 累计偏置实现保留 root-local 累积、成功吸收后才清除已转移 residual，以及失败原子性；显式 release 时长按实际位移和 .008m/tick 推导。独立 fast residual 限制／探索／初始化保持。[bias 离线报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/active-observe-robot-selection.g1l4tre1/bias/outcomes.json)通过每手累计 .24m（跨旧约 .207846m 上限）、旋转／溢出原子性与 1m 释放235tick、最大采样变化 .0079786271m 的检查。
- `observe` 无参考时应用左右独立手命令和可选 TCP，保留当前身体执行；指定真实参考时共用连续切入路径。完整源与运行切段各自生成按命名 root／joint 计算的运动学摘要。[正式链离线报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/active-observe-robot-selection.g1l4tre1/observe/outcomes.json)使用真实官方源、spawned fake planner、真实冻结 CPU actor 和 fake simulator，共372控制tick：左 close／右 open 下发，左 TCP .04m 在80tick完成，observe 激活5.66–8.50s转向源，终点等待4tick后 fixture 模型finish，reset仅1次。30接受／29激活来自 fixture 多次选择observe；无模型错误／拒绝。fixture finish=true、独立geometry=false不是物理成功。
- 两份整机 profile、正式 Dex3 composer、每手七关节 controller、loader／CLI／runtime 和共用场景选择已实现。Revo2使用既有physical-links资产及自碰撞false；Dex3使用官方ScaleTrack身体＋HumanoidArena Dex3供体及自碰撞true。七份任务源文件保持原样。七任务×两机器人构造替身、旧Dex3各手模式逐值比较和省略 profile 的 HEAD digest 对照已通过。[实际 CPU A/B/A 应用](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/active-observe-robot-selection.g1l4tre1/selection/cpu_scope_aba.json)分别构造 Revo2、Dex3、Revo2，learner scope 隔离并恢复原值、各 replay=0。直接 launcher 的可选 robot_config 同样经 canonical loader，未增加第二份解析器。
- 录像入口已增加 robot selector 透传、实际配置来源、逐帧PTS核验和各任务非物理相机构图。[录像离线报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/active-observe-robot-selection.g1l4tre1/recording/outcomes.json)通过真实FFmpeg两路各7帧、0–.12s逐PTS及取消／迟到callback检查；七相机姿态数值有效并不证明原生画面无遮挡。

历史首轮状态（2026-11-24）：[七任务批次报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-dex3-20261124.yyqlaiuq/batch_status.md)记录首项box生产fresh编译失败，CLI child/outer均1，未启动Kit／物理／encoder、没有视频，输入前后不变。原错误只有ResponsesClientError，细因未知；随后一次同任务、同服务／模型、xhigh/auto的正式compiler诊断明确返回HTTP502，没有降档、换provider或自动retry。中间文本探针本身误用`.text`而记录AttributeError，保留为诊断缺陷，不作为API成功／失败证据。该历史批次的已尝试1/7、进入物理0/7、其余6项未启动，不被后述 retry 批次重写。

最后一次扩展CPU回归为Revo2 403tick／7 terminal-wait tick、Dex3 402tick，两者无拒绝／模型错误；Dex3七目标每手及历史虚拟TCP精确相等已断言。此前372tick结果是较早fixture运行，异步到达时序导致重复运行tick不同，不是物理重复实验。最终112项既有baseline中91项不变，21项为本轮批准修改，用户任务／adapter和actor／learning保持；新增文件不计入旧baseline。

**正式 Dex3 USD 已通过原生 CLI 生成并重开核验。** [组合报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/active-observe-robot-selection.g1l4tre1/native_composition/composition_report.json)确认43 revolute、46 rigid body、一个 articulation root；native exit0且实际报告存在，五项组合输入前后hash一致。TrackingLoop支持直接腕部TCP与Revo2的mount+TCP两种表示；[逐值对照](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/active-observe-robot-selection.g1l4tre1/selection/virtual_tcp_parity.json)确认新Dex3的虚拟偏移精确等于历史约定，并非新掌部标定。不以 CPU／替身／合成视频／静态USD结果代替物理成功。共享 P/I、冻结身体actor、1ms×20步进及用户已有 `z <= .30m` 跌倒阈值保持；后述 retry 批次已实际进入一项物理运行。

### 七任务 Dex3 retry 批次（2026-11-25；已关闭，未成功）

[retry 批次结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-dex3-retry-20261125.2rAYo0Ia/batch_result.json)的 7/7 授权尝试均已关闭，主进程确认没有活动 simulator 或 recorder。批次 orchestrator 的 exit 0 仅表示它完成了调度，**不是任务成功**：7 attempted、1 进入物理、0 success。每个任务的运行前后输入 hash 均不变。

- `box_transport` 是唯一进入物理的一项：10431 completed control ticks／208.62s，native 0／outer 1；模型在第二次 pickup attempt 后 abort，`model_declared_finish=false`、独立 `geometry_success=false`。接受／激活／拒绝为 15／13／0；15 个 runtime worker jobs 不是 API 调用计数。fast 计数 model/actor/replay/snapshot 为24/12/192/6，`adopted_actor_version=0`；slow revision 为0；2 attempts／1 retry，两个 attempt actor version 均为0。动作生命周期不证明实际闭手、抓取、接触或支撑；审计没有终端 bias-limit `ReferenceEditError`，但没有最终 bias 数值遥测。
- 两路原始视频各10432帧，完整解码且逐50Hz PTS 为0..208.62s。实际抽检画面在180s及末帧均显示箱在地面、机器人空手；确切失抓／接触原因没有记录，不作因果结论。后续公开过程渲染及交付已完成：两个旁栏各10432帧，完整分页 replay 为189500帧／758页，723条源记录（399公开事件＋324 parent receipts）全覆盖；17份选中归档均complete、errors=[]、dropped=0。主代理实际查看双视角、终帧旁栏与离线 replay 样本。replay不是额外仿真，旁栏只是excerpt。含五视频的154 payload＋manifest 已交付 Mac Downloads/atlas_seven_task_dex3_retry_20261125_2rAYo0Ia，全部payload与manifest逐hash匹配；manifest SHA256为`cf92d32a6cd650a4a91f69be9b78d76560323a9802f1c5907852e9eab7c4b880`，返回的[Mac收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-dex3-retry-20261125.2rAYo0Ia/mac_delivery_verification.json)已在host复核hash。原历史报告不改，新README区分schema2旧批次与schema3后续工作；没有重复渲染或重复交付更早两机器人包。
- `double_desk`、`warehouse_navigation`、`boxing_bag`、`sit_sofa` 与 `open_door` 都在 fresh compilation 因 `invalid structured output: unknown outcome parameter group` 失败，未启动 Kit/物理/encoder、没有 capture manifest 或视频。`football_single` 同样未进入物理，记录为 `ResponsesClientError`，其底层原因未保留；这**不是** HTTP 502 的证据。没有在本批次进行 prompt/parser 修复、provider 替换或自动重试，分析／交付阶段尚未追加运行；这些状态记录不改变用户既有的全流程调试授权。

详见 [box finalized audit](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-dex3-retry-20261125.2rAYo0Ia/box_transport_analysis/finalized_audit.json) 与各任务 launch logs。该批次没有建立完整运输、物理成功率、接触原因或新服务健康结论。

## 跌倒高度阈值调整（2026-11-24，七任务接入后）

用户明确要求允许下蹲／弯腰接触地面物体，将共享 [IsaacArenaAdapter](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/adapter.py#L219) 的跌倒条件由根部世界坐标 `z < 0.45m` 改为 **`z <= 0.30m`**，包含等号；适用于所有使用此 adapter 的任务。阈值以观测自身 dtype 表示，避免原生 float32 的 `0.30` 在与 Python float 比较时被误判为高于边界，不增加容差带或其它姿态判据。此前七任务接入阶段没有修改 fall classifier 的记录仍是历史事实，此次修改来自后续明确要求。

[离线边界报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fall-height-030.7uwny4fo/report.json)通过 float32／float64 共22个高度用例，分别经实际 reset 观测和 control_tick 观测检查，包括0.30、相邻可表示浮点数、0.30–0.45m区间及正常高度。物理／相机输入为CPU替身；完整二十子步及callback顺序、显式取消、部分子步故障传播均保持。此次97项代码／配置哈希对照仅 adapter 改变，项目 compileall 和 git diff --check 通过。导航／开门独立成功评价中的直立条件、ScaleBFM、学习、参考、资产和物理参数未改。

**没有启动 Isaac 或模型服务；降低终止阈值不证明低姿态稳定、地面物体可达／抓取成功，也不证明所有倒地姿态均能由高度识别。** 历史物理结果不按新阈值追溯重写。

## 七类官方任务最小接入：代码／数据与离线验证（2026-11-24）

用户批准按 `--task-config` 接入官网七类任务，不设成功率前提。本轮范围仅为代码、官方数据准备和离线验证，**没有新增 Isaac 仿真或真实模型服务调用**；六个新任务的原生端到端联调是下一阶段，未沿用历史搬箱授权自动启动。

### 任务包与真实输入

原 [box_transport.yaml](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport.yaml)／插件／正式输入保持不变，新增 [DoubleDesk](/home/sia_luo/Project/agentic_robotics/configs/tasks/double_desk.yaml)、[Boxing](/home/sia_luo/Project/agentic_robotics/configs/tasks/boxing_bag.yaml)、[VisNavi](/home/sia_luo/Project/agentic_robotics/configs/tasks/warehouse_navigation.yaml)、[OpenDoor](/home/sia_luo/Project/agentic_robotics/configs/tasks/open_door.yaml)、[SitSofa](/home/sia_luo/Project/agentic_robotics/configs/tasks/sit_sofa.yaml)、[Football Single](/home/sia_luo/Project/agentic_robotics/configs/tasks/football_single.yaml) 六包和 adapter-local 场景／评价插件。不是只改 instruction 或将新任务编码进共享 dispatcher 的 Box 分支。

- 每类一条官网链接的 ModelScope TWIST2 原始记录，六个 NPZ 哈希核对官方条目；复用现有命名转换和真实项目 cuRobo FK，生成正式 body29／14-link 参考。原搬箱 Hugging Face 数据与 metadata 不重写。具体来源／revision／artifact／SHA 和媒体见[机器人示范文档](/home/sia_luo/Project/agentic_robotics/docs/robot_demonstrations.md)。
- 新参考帧数：DoubleDesk670、Boxing387、VisNavi632、OpenDoor603、SitSofa312、Football119。前三种配对媒体是 DoubleDesk／Boxing／OpenDoor，视频哈希及逐帧 PTS 已验证。SitSofa／VisNavi 声明的 MP4 不在所选官方 revision 的列表中，因此 reference-only，不是伪造示范或待下载占位。
- Football 原始238帧／100Hz／.001×10，无 schema_version、无 canonical q29 副本，内嵌 RGB-D 而无外部配对视频。显式旧版命名协议与真实时钟核验后，既有转换产生119帧／50Hz，0.01s网格尾差写入 metadata；不把原始记录标成 v2，不把内嵌图像／对象 GT 导入数值参考。
- 所有源的 support 保持 unknown，无强制 stop／successor 图；reference-only 仍由模型编译。记录的 source profile 与实际 live profile 分离，不增加“来源任务必须等于消费任务”的限制。

### 保持不变与最小共享接口

保留当前 Revo2 physical-links 资产、P/I、冻结 ScaleBFM、PD／历史、双手、学习空间、参考桥／终点等待和保留世界的重试。新增机器人初始 wxyz 的可选字段只作用于显式配置，缺省不注入旧包或改变 digest。共享 adapter 新增可选 `after_control_tick(scene)`：完整二十子步后、render／观测前一次；无 callback 与旧路径一致，部分子步失败不调用，异常作为控制故障传播。Door 用它实现已有门关节的物理门闩，不是第二个 stepper 或新的身体控制器。

SitSofa 源root高度范围 .4939098358–.8027507663m，没有建立与现有 .45m 跌倒阈值的冲突，因此没有增加／放宽 fall classifier。导航／足球等 tracking profile 不扩展脚部残差。既有累计 TCP bias fault 和 observe 手命令语义问题没有顺手改动；数据许可证也不代替场景资产许可证核查。

### 已完成的离线证据与收尾状态

证据目录：[seven-task-integration.lfjyz702](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702)。所有临时 fixture／日志位于 tmp；正式配置、参考和媒体不依赖 tmp。

- [导入合同检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/import_contracts_report.json)：23项实际数据／接口检查通过，重算六源／三媒体哈希及实际PTS，检查正式数组白名单、无tmp依赖、原Box默认与schema／时钟／命名／媒体错误拒绝。旧／新／source-only parser+handler路径另外用惰性 importer/save替身核对参数；不能把这部分称为额外真实FK。已有正式六源此前确实由项目cuRobo生成。
- [共享接口对照](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/interfaces_report.json)：旧版与当前默认 adapter 的 reset、100控制tick／2000子步／目标张量／事件顺序一致；覆盖 callback 数量／时序、部分步异常、callback异常、取消、旧plugin兼容、可选四元数。
- [七包验证](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/regression/seven_packages_report.json)：全部实际源可重载，spawned fake-model 编译保留 task/digest；重复描述性 label 配唯一 segment ID，双手独立；三类 reference-only 无读demo工具；原Box重复编译一致。每条实际源各一次真实冻结 CPU actor reset/act 生成有限 `[1,29]` 输出。该脚本用 fake factory 检查插件dispatch，不冒充原生场景构造。
- [A/B/A应用回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/regression/runtime_check_final.json)：393／387／385tick，共1165次真实冻结 CPU actor 调用，物理反馈／模型为替身；每application仅reset一次、2次action activation、2次语义修订、3个attempt，隔离learner/replay。模型finish=true而独立geometry=false是刻意分离的fixture结果，不是任务成功；after-close训练计数不冒充循环内快照采用。
- [终点等待回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/regression/reference_dispatcher_report.json)：全部源帧、4001个stationary unknown-support wait tick、158旧窗口对照；pending请求穿过60控制／capture tick并激活迟到动作，retry不reset世界／历史。历史旧fixture协议失败日志保留，修正的是tmp fixture，不恢复旧scalar手命令或门控。
- 初始265项现存输入已建立hash基线；[受保护输入对照](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/scope_report.json)核对原Box digest仍为 `f26c41a6f02b51b12a070d4cc95a2588051ab50380b84a21a92813e1dc429833`，原控制／学习／资产／数据不变。此覆盖不是所有third-party文件的全量哈希声明。

任务私有行为已完成源码复核和两组CPU替身检查：[DoubleDesk／Boxing／Football fixture](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/exercise_new_task_plugins.py)、[Nav／Sofa／Door报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/owned_plugin_cpu_fixture.json)。覆盖实际工厂／惰性场景构造、共有robot/camera/contact/sim/actuator与Box值对照、确定性reset、评价正负例。复核修正了Basket／BoxingTarget／TargetSign世界到父局部变换并保留Scale op、Boxing供体代理部位选择优先级、Sofa单座面候选及身体部位优先级、Door只修改门叶DOF而保留把手属性；相应用例包含非单位父变换／已有Scale op和异构双DOF。Football使用官方瞬时进球区域及实际球材质，不伪装连续进球事件；导航要求四个ankle pitch/roll部位进入真实目标区域并保持直立。

Door在episode reset后获取真实native状态，其门闩路径通过既有tensor／DynamicControl属性施加与恢复门叶锁定，并同步USD；不存在以静态USD角度冒充运动读数的fallback。**本轮对此使用fake view／monkeypatched DC／USD替身，没有实际执行原生门闩物理。** Sofa座面发现、真实接触与所有新场景的composed BBox仍需原生阶段检验。独立评价只是模拟器内报告，不是模型动作放行条件。

开发期间旧standalone admission fixture因过时API失败，以及新增替身测试的Matrix对象identity／变量名错误均保留为历史失败；修正当前协议调用和tmp fixture后通过，不更改生产控制语义来满足旧断言。[最终离线汇总](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/seven-task-integration.lfjyz702/final_offline_verification.json)的18个命令全部exit0，覆盖全项目syntax／help／status／七包inspect／共享接口／导入／两插件fixture／当前参考协议／七包实际源fake编译及CPU actor／protected scope／diff；检查期间103项代码、配置和文档hash无变化。此前265项现存输入保护检查同样通过，旧Box digest不变。检查结束后仅补记本文验收结果；不把presence-only的status当准备度证明。**配置可解析、数值FK和CPU替身通过不等于新USD已原生加载、物理跟踪稳定或任务成功。** 真实模型fresh编译、原生场景与完整录像尚未执行，不报告成功率。

## 最新真实全流程：Dex3公开过程与Revo2空标记修复（2026-11-24）

用户在模板离线阶段之后，明确要求新的Dex3原场景全流程和公开模型过程录像，并同时修复Revo2；必要的后续全流程debug无需逐次批准。此授权不含硬件、驱动/服务/upstream修改、盲目物理调参或main实验组。Dex3运行中只作只读诊断/独立草稿；生产Revo2修复在Dex3退出之后应用，两次运行各自保持共享输入不变。

**两次新全流程均已结束，但都没有完成搬箱。**

| 项目 | Dex3（新任务包诊断） | Revo2（新physical-links资产） |
|---|---:|---:|
| 控制tick / 最后PTS | 12789 / 255.78s | 7331 / 146.62s |
| 每路原始帧数 / fps | 12790 / 50 | 7332 / 50 |
| native / outer退出 | 0 / 1 | 0 / 1 |
| 终止原因 | 累计TCP bias越界control fault | 同一错误 |
| 接受 / 激活 / 拒绝 | 26 / 9 / 0 | 16 / 10 / 0 |
| worker提交（不是API总数） | 27 | 17 |
| 模型 / 辅助错误 | 0 / 0 | 0 / 0 |
| attempt / retry | 3 / 2 | 2 / 1 |
| attempt actor版本 | 0 / 0 / 4 | 0 / 0 |
| fast model/actor/replay/snapshot | 40 / 20 / 320 / 10 | 44 / 22 / 352 / 11 |
| adopted_actor_version | 4 | 0 |
| slow activated | 0 | 0 |
| model finish / 独立geometry | false / false | false / false |

原始错误均为 `control fault: ReferenceEditError: accumulated TCP bias exceeds the reference edit bound`，不是记录的fall终止。Native0不意味着任务成功，fast收尾计数也不意味着新快照在循环中采用。第一轮/第二轮重试解释是模型解释，不自动成为接触或物体GT事实。

### Revo2实际修复与加载证据

- 源URDF中十个空 `*_tip_link` 没有物理几何/惯量，却在旧转换资产中成为刚体，历史PhysX每个解析为1kg。生产composer现在只排除严格校验的这十个末端空标记及其十个fixed joints/关系目标；真实 .002kg `*_touch_link`、主动/从动关节、mount和实体属性保留，不猜补替代质量或修改upstream。
- 新正式资产为 [scaletrack_g1_29dof_revo2_physical_links.usda](/home/sia_luo/Project/agentic_robotics/assets/robots/scaletrack_g1_revo2/scaletrack_g1_29dof_revo2_physical_links.usda)，由生产composition生成，task YAML已选择它。旧正式资产/hash不变，不依赖tmp草稿。
- 第一次native composition因草稿假设fixed joint位于root直属路径失败，native0但显式failure/no output；保留失败证据。修正为在实际graph按名称/body关系定位后，root/nested替身检查通过，随后native retry及独立重开通过。
- 静态64body/51revolute/10mimic/单articulation；10506保留属性exact，1160关系比较仅过滤被排除标记。450项修复前现存输入中只composer和task YAML改变。
- [实际post-reset metadata](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-empty-marker-repair.VVc32CuV/recording/revo2_native_metadata.json)核验64body/51joint/10mimic，逐body质量合计 **34.12114153569564kg**，比历史逐项总和少10kg。保留named masses与历史匹配，十个touch各 .0020000000949949026kg；no tip/dangling target，self-collision=false，1ms×20。COM/principal axes/inertia已记录，没有未记录历史数据的相等结论。
- P/I、冻结actor、fast初始化/探索、手增益、2s startup、场景、模型配置和bias策略不混改。新旧运行的fresh切段、模型时序/决策不同，**本轮146.62s非fall不能被称为单变量因果证明、唯一旧翻倒根因或一般稳定性**。

### 实际画面与共同控制故障

- Dex3主代理已查看首末、全程contact sheets和209.1–255.78s十组额外双视角帧。209.1/210s箱在桌前靠近手，219s后空手且箱在腿侧/地面，最后站立、箱在身旁后方地面。确切失抓时刻、可靠载荷和接触原因不确定。见[逐样本视觉记录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-public-process-20261124.LTOPSYUd/parent_visual_review/visual_findings.md)。控制观测minrootz .711518765m/max tilt .339359995rad，非子步/长期稳定证明。
- Revo2主代理已看实际首末及10组均匀、101.78/145.10s两组动作边界双视角样本；114.04s箱仍在桌面，末帧站在红桌前、箱仍桌面上，不是运输成功。见[逐样本视觉记录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-empty-marker-repair.VVc32CuV/main_review/visual_findings.md)。控制观测minrootz .754248679m/max tilt .274352644rad/max angularspeed2.463929415rad/s；7332状态、sampling_errors=[]，无额外step；没有子步/接触/真实力矩记录。见[本轮结果报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-empty-marker-repair.VVc32CuV/main_review/result_analysis.md)。
- 共同故障来自persistent TcpReferenceBias吸收fast residual后的累积范数边界，不是已取消的nominal planned-offset .15m cap。最终实际bias/residual未记录；直接数值fixture仅证明可能累积越界，不是原生精确重放。尚未删除/增大边界、自动释放/衰减或清空修正；先吸收后release也不能防止吸收本身报错。
- Dex3公开trace另显示observe+close/close在6124/6497/6863/7143被接受，但手命令仍由先前execute/preshape维持。已记录[接口诊断](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-public-process-20261124.LTOPSYUd/observe_hand_interface_diagnosis.md)，不能把接受解释为手已闭合。旧批准要求删除表达且保留observe语义；本轮没有恢复文字/改写同义提示或悄悄改变动作语义。

### 录像与公开过程交付状态（持续后处理）

- Dex3双原片12790帧、Revo2双原片7332帧均已独立全decode/逐50Hz PTS核验；包含reset frame0到最后完成tick，没有补尾物理。相机计数无重复不等于每帧独立渲染证明。Dex3456项、Revo2457项封存的运行前后输入均经独立比较一致。
- Dex3公开归档1022记录，194公开summary、2summary-unavailable；最后取消worker的status为incomplete/RuntimeError/dropped0，不能补造缺失回复。真实配置服务提供了公开摘要，但不据此推断内部计算预算或隐藏思维。Revo2有765条归档记录、161条公开summary、2条summary-unavailable，19个JSONL/18份status；现存status均complete/errors[]/dropped0，最后s17的4条事件缺status，整份归档须标缺失/不完整而不是complete。
- Dex3第三人称公开旁栏版已完成全decode/逐PTS，主代理实际查看0/6160/12789帧，已送Mac并逐SHA核验，见[部分交付收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-public-process-20261124.LTOPSYUd/parent_visual_review/third_person_sidebar_delivery_receipt.json)。旁栏标excerpt，长source metadata可能占满页；不是全文回看，也不是隐藏推理。
- **最终后处理与交付已完成**：两机器人各自双原片、双公开旁栏和完整分页回看均已全解码／逐PTS核验，主代理查看了双视角、旁栏和回看样本。Dex3的1022条源记录对应561公开事件＋461 receipt，完整1316页；Revo2的765条对应424公开事件＋341 receipt，完整899页。旁栏是excerpt，分页回看是离线文本阅读辅助，不是额外仿真或隐藏推理。
- Dex3完整包81个payload＋manifest已复制到Mac Downloads/atlas_dex3_public_process_complete_20261124_LTOPSYUd，逐文件hash全部相同；manifest SHA256 `b479ce38190f523e87d8dcd531663f4bd9a748c12e129ce766e653a668520389`。[Mac回传收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-public-process-audit-20261124.LTOPSYUd/mac_delivery_verification.json)本机hash也已验证。
- Revo2完整包62个payload＋manifest已复制到Mac Downloads/atlas_revo2_public_process_20261124_VVc32CuV，逐文件hash全部相同；manifest SHA256 `5c3c4c0067e236d46350dbe756cd09efdb12b9e978fb872bdda7d6aa4f996220`。[Mac回传收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-empty-marker-repair.VVc32CuV/mac_delivery_verification.json)本机hash也已验证。两份公开归档仍按各自缺失原因标incomplete，没有补造回复。封存报告中的待修复／待交付是当时状态，不追溯重写；最新bias／observe修复及七任务工作见本文顶部。

## 任务包通用化与公开模型过程（2026-11-24；实现和离线验证）

用户批准将仓库拆分为共享 ATLAS 底座与显式任务包。当前统一入口是 `--task-config`，新增 `atlas task inspect`／`atlas task compile`；旧 `atlas demo compile` 复用同一路径。公共编译／调度／worker 不再规定 box/shelf、固定七阶段或左右手相同命令。新增任务提供公开语义、真实参考（可选授权 demo）及可信 scene/evaluator 插件，不需要修改这些公共组件。当前能力仍限定 G1 body29＋Revo2＋冻结 ScaleBFM，切换任务必须关闭并重建 application；模板不是可直接运行或已物理验证的第二任务。

- 使用说明：[任务编写指南](/home/sia_luo/Project/agentic_robotics/docs/task_authoring.md)、[可复制模板](/home/sia_luo/Project/agentic_robotics/configs/tasks/template.yaml)、[公开过程回看指南](/home/sia_luo/Project/agentic_robotics/docs/model_process_video.md)。搬箱包保留原完整运输／支撑／释放／退手／稳定观察要求。
- task ID／definition digest 与同任务 spec version 分离，贯穿编译、来源、异步 work、session、参考 binding、结果与面板；learner/snapshot 仅接收 opaque scope，不导入任务或模拟器对象。每个任务新建 replay，旧无 scope 快照不静默迁移；模型 finish 与独立模拟器评价分列。
- 两种编译方式均由模型规划：真实 demo 模式和 reference-only 模式；后者没有伪造 demo/read-demo 工具。segment ID 唯一，描述性 phase 可重复；source provenance 与当前任务 binding 分开，不强制后继图或 support 资格。
- 根环境新增 `API_REASONING_EFFORT=xhigh`／`API_REASONING_SUMMARY=auto`；实际 payload 传递已用 fake opener 检查，无设置时省略、失败不降级／去参数重试。没有调用真实服务，不能宣称该服务支持这些参数或实际分配了特定计算量。
- 模型名义 TCP 的 0.15m 幅值上限已从 prompt／parser／controller 同步删除，指定的 observe/revise 表达也已删除。动态 quintic 时长保留每 tick 0.008m 速率；旧合法范围仍80tick，大偏移不意味着 IK／碰撞可行或物理稳定。独立 fast ±0.12m、探索／投影不改。计算溢出在更新状态前报错，不损坏原插值。
- 公开归档记录服务公开 summary、公开输出／工具结果、错误／取消和稀疏执行事件，保留全文后才进入有界 UI。不是隐藏思维链；不存 raw/encrypted reasoning、续接私有状态、凭据、base64 或对象 GT。父进程接收与实际动作边界 tick 分开，不按 wall time 推造同步。归档失败／拥塞标 incomplete，不否决动作。

**已核对的离线证据：**

1. [完整 A→B→A 应用回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/runtime_check_final.json)：真实装配／spawned fake model／冻结 CPU actor，分别405／386／383控制调用，共1174次。每臂2次execute激活、0拒绝／模型／辅助错误，2次语义修订至v3、3个attempt，只reset模拟器／tracker一次，左close／右open真实到各HandController；热切换拒绝，面板任务与修订事件版本核对通过。fixture模型finish=true、独立geometry=false，不是任务物理成功。worker提交9／10／11不是API计数。
2. 每臂开始 replay 为0；A的短适应段在关闭时排空并训练，关闭后 model/actor/replay/snapshot为4／2／9／1，B全0；第二个A从新状态开始。episode内公布计数为0、采用版本0，**不能把关闭后训练说成循环中采用了新快照**。初版fixture错误要求短段在32样本发布点前已公布replay，失败日志保留，修正的是断言时点，不是生产learner。
3. [编译 A/B/A](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/compilation_check.json)覆盖真实 demo 解码、无demo参考模式、重复phase／不同segment及源数组切片；[30项加载/schema/来源检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/loading_lkqon9p2/report.json)覆盖两种现代序列化形态、显式旧搬箱兼容且不改历史文件、错身份／来源／区间／命名布局／双手／profile等。
4. [工厂stand-ins回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/scene/factory_standin_parity.json)：实际归档基线／当前scene和sim构造器、actuators、确定性假场景随机化逐值相等。评价器成功分支的私有mask是替身，只证明wrapper输出等价，不是原生geometry计算或物理证据。原配置忽略的装饰项移除，不据此调物理。
5. [tracking-only成对回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/scene/baseline_current_actor_history_pair.json)：归档的ReferenceManager／TrackingLoop与当前版本共享当前tracker/actor/手及假反馈，200tick startup＋100tick reach pre-tail的future6、每个命名目标、全部history张量精确相等，共600次实际CPU actor调用。双方未启用适应；**不是整个旧应用的独立重放或探索轨迹等价证明**。
6. [当前终止等待回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/scene/continuity_report.json)覆盖官方reach全部120帧、future6、4个新鲜actor等待tick、残差吸收／停止等待探索、手和nominal插值继续、及时直连／迟到同源SE(2)桥接。报告中的HEAD比较字段是继承的历史字段；本轮基线比较以第5项归档报告为准。
7. [六种辅助角色失败检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/scene/auxiliary_nonveto_generic.json)：reviewer／refiner／scorer各自PermissionError和NonRetryableWorkError不否决合法planner输出，scorer分支实际到达；显式取消仍传播。
8. [最终边界检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/final_boundaries_20xqndr8/report.json)通过xhigh/no-retry假transport、旧范围quintic逐值相等／大偏移速率／重定向／原子溢出、启动前失败的下一episode身份与unknown tick／incomplete／线程清理、实际task inspect在禁止网络和CUDA初始化时仍成功且无Isaac模块加载。初版fixture误读inspect的嵌套task字段而失败，修正后通过，失败日志保留。
9. [公开摘要SSE/JSON检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/video/check_responses_sse_trace.py)使用假transport，覆盖重复相同delta仍逐段保留、done/completed只补后缀、不同item/index分别累计、非前缀修正明确标replace、无summary、断流／取消／失败与私有字段脱敏。初版按文本set去重会丢重复delta且重复完整结果，已改为每item/index累计文本；没有真实服务能力结论。[两个spawned假job核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/worker_ids_fnc1jlo1/report.json)确认相同episode/attempt/spec下每job使用不同UUID producer，4个event ID互不重复，1200字符公开摘要完整存档而UI只保留摘录，worker关闭后不存活。

10. [最终整集公开过程渲染](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/video/renderer_verified_flyxbeo2/report.json)：实际假应用生成297条原始事件，按完整身份关联132个receipt，核对18个带UUID父进程的实际tick；渲染165条公开内容／404页，全文分页逐行无丢失。450帧合成源／旁栏逐PTS相等，4040帧回看逐50Hz PTS及三视频全解码通过，源和trace hash不变。实际查看编译“尚未开始仿真”、接收118、激活228、修订260／400、完成375和终止405样本。早版把producer限定为字面量parent，漏读实际parent-UUID生命周期tick，已修复；旧v2错误画面保留，不作为最终通过证据。
11. [合成边界渲染](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/video/render_edges_ur_2gv3c/report.json)：真实CLI＋FFmpeg，60帧源／旁栏PTS一致，9页／90帧回看全解码；实际查看公开摘要、无摘要、取消、INCOMPLETE及unknown同步画面。取消没有receipt时仍unknown；不同任务／多runtime episode／冲突receipt／已有输出目录明确失败。两组视频都是合成演示，不是机器人录像或真实服务推理。
12. [当前录像wrapper接线](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/active_recorder_check.json)：真实parser不再强制manifest/reference或默认覆盖任务catalog；显式旧参数保留。通过只读代理装饰选中的frozen插件，不向生产BoxTransportTaskPlugin赋值；只增加spectator camera，原physics/randomizer/evaluator转发不变。初版仅测试手建Namespace和可变fake插件遗漏了这两类故障，最终fixture已覆盖实际parser／frozen插件。[取消](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/recorder_cancellation_final/fixture_result.json)和[迟到回调](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/recorder_late_final/fixture_result.json)实际CLI假生命周期检查通过；没有native相机或新场景可见性证据。
13. [最终范围与语法检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/generic-task-template.fg8yjvow/final_scope.json)记录相对重构前工作树基线的88项、14个保护路径、新文件和当前tmp录像wrapper哈希；compileall／diff-check及实际CLI help/status通过。范围是记录的源码／配置／文档，不冒充所有资产、checkpoint或历史封存视频的完整hash审计。

本次没有真实API／Isaac／Kit／硬件、新的Dex3/Revo2物理运行或main组；没有证明新任务可行、公开summary服务能力或Revo2稳定性。冻结actor/P-I、fast初始化／探索配置、手控制器、2秒startup、1ms×20、资产／质量／惯量／增益／Revo2 self-collision=false均保持。历史失败结果和封存视频不因通用化变为成功。

## Dex3等待修复后的全流程与Revo2自碰撞修改（2026-11-24）

用户先要求再运行一次Dex3全流程、然后修改Revo2自碰撞；两项已完成。随后用户又明确要求关闭自碰撞后的Revo2也运行一版ATLAS全流程并展示全部结果，**这一集新的Revo2原场景/真实模型/完整录像运行已完成：537tick/10.74秒，BIMANUAL_REACH翻倒。实际自碰撞false，关闭自碰撞没有消除本次翻倒；不是旧503tick固定reach诊断，也没有额外重跑或main组。**

- **Dex3：4732tick/94.64秒，模型主动abort，未完成搬箱。** native0/outer1，finish=false、独立geometry=false；接纳18/激活10/拒绝0，worker提交18（非API总数），模型/辅助错误0。pickup后一次recovery，最终GROUND_BOX。fast12/6/96/3，采用actor版本0，两attempt版本均0；无slow revision。
- 实际status含`terminal_wait`→contact/lift/carry三个桥接，采样tick1031/3071/3581，证明耗尽后继续运行并接入后续模型动作，不是精确FSM切换或wait计数。旧recorder未保存continuation_status/wait_ticks。参考等待修复不再在reach末端强制终止，不能因此称完整运输成功。
- 实际43joint/46body/34.734233484kg、self-collision=true；控制观测minrootz.754266m/max tilt.313750rad，没有子步/接触/真实力矩证据。已查看首末、两视角各10个全程样本与73.6–80秒八组carry样本：75秒箱子离桌且在双手之间/下方，76秒落在脚边地面，随后空手运动。不是可靠持物/放置；掉箱精确时刻和唯一根因未确证。模型理由中的“white table”与红色桌面不一致，不把模型描述当成环境真值。
- 441运行输入hash前后一致；三份4733帧50fps完整视频全decode/逐PTS0..94.64通过，无padding。17文件封存包送达Mac Downloads/atlas_dex3_terminal_wait_20261124_khss43RR，16payload＋manifest逐hash一致；[回传收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-terminal-wait-full-flow-20261124.khss43RR/mac_delivery_verification.json)hash匹配。[封存报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-terminal-wait-full-flow-20261124.khss43RR/postprocess/delivery_unsealed/result_analysis.md)的后续计划是封装时点状态，新的Revo2运行授权以后续用户请求为准。
- **Revo2生产改动：** [task.py](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/task.py#L172)仅把`enabled_self_collisions=official_body_asset`改为`False`。这是整个机器人articulation内部自碰撞开关，不是选择性排除腕/手某一对；外部环境碰撞配置、质量/惯量/mimic/增益/P-I/冻结actor/fast初始化与探索/1ms×20/启动/源资产不改。
- [离线配置比较](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-terminal-wait-full-flow-20261124.khss43RR/revo2_offline/post_edit_task_cfg_comparison.json)用轻量Isaac配置替身执行实际task/simulation工厂，唯一差异为articulation self-collision true→false；legacy urdf仍false。441监控输入仅task.py变化、440不变，精确一行替换、compileall、CLI help/status、diff-check通过，见[范围核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-terminal-wait-full-flow-20261124.khss43RR/revo2_offline/scope_verification.json)。该修改阶段没有native/API启动，不能称运行时过滤或稳定性已验证。旧Dex3临时包装刻意检查历史模板self-collision=true，现在会拒绝新模板，不可无声复用改变对照条件。

## Revo2关闭自碰撞后的真实全流程结果（2026-11-24）

**537tick/10.74秒，BIMANUAL_REACH阶段fall，任务失败。** 实际stage articulation self-collision=false，51joint/74body，runtime float32质量44.121139526kg；74项质量重新求和44.121141536kg，差约2.009e-6kg来自求和精度，非质量修改。1ms×20、P/I、冻结actor、fast初始化/探索、startup、资产/惯量/mimic/增益不改。关闭自碰撞没有消除本次翻倒；不是已验证稳定性修复，也不确定历史自碰撞是否曾贡献。

- Native0/outer1；finish=false，独立geometry=false。接纳1/激活1/拒绝0，worker提交2（非API总数），模型/辅助错误0，第二个reviewer未返回。单pickup attempt失败，fast四计数均0、采用actor版本0，无retry/slow revision；探索仍启用。
- Fresh compile reach[0,2.2)、contact[2.2,4.58)、lift[4.58,5.38)、carry[5.38,10.84)、place[10.84,20.8)、release[20.8,21.58)、retreat[21.58,22.7)。不是与Dex3及历史Revo2完全相同的切段/时序，不能把时长差当作受控单变量改善。
- status采样326为bridge、426为reach/preshape、537结束，不是精确FSM边界。已查看两视角首末、各10个全程样本以及9.4–10.74秒各8个窗口样本：10.60秒近水平翻倒，10.74秒最终跌倒。未采集逐tick/substep状态、接触、真实力矩或actor历史，不虚构最大倾角/最低rootz/唯一根因。
- 本次共享recorder监控80项前后hash完全一致；不是Dex3包装441项覆盖。启动前Corplink inactive/dead/MainPID0，收尾无活动native进程。无shortread/EPERM/Traceback/physics-error匹配；已知NVML/NGX/OptiX/MDL及41/51actuator提示保留，不从这些提示确定原因。
- 三视频均538帧/50fps，全decode和每PTS0..10.74通过，无尾帧填充。27文件包（26payload＋manifest）已送Mac Downloads/atlas_revo2_self_collision_off_20261124_khss43RR，逐hash全部一致；[Mac收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-self-collision-off-full-flow-20261124.khss43RR/mac_delivery_verification.json)回传hash匹配。包含Revo2双原片/原速合成、两组摘要、关键失败画面与审计；Dex3此前交付包不修改。
- [封存结果与两组汇总](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-self-collision-off-full-flow-20261124.khss43RR/postprocess/delivery_unsealed/result_analysis.md)、[独立审计](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2-self-collision-off-full-flow-20261124.khss43RR/postprocess/audit.json)。没有自动重跑、main组或追加物理调参；后续运行须另获授权。

## 参考耗尽后持续闭环等待（2026-11-24；仅生产修复与非物理验证）

用户明确要求“参考耗尽了应该持续等待模型发送下一个动作，而不是直接停止”，随后批准修复计划。**正常有限参考耗尽不再结束episode：全部真实源帧执行完后，进入明确的派生末姿态等待；最新观测→冻结ScaleBFM→手控制→唯一adapter控制tick的路径持续运行。** 不冻结仿真、不重复旧PD、不自动重播技能或切回initial hold。Revo2自碰撞修改及一次尚未使用的503tick验证暂缓，本轮没有Isaac/Kit/真实API启动。

- [ReferenceManager](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/reference_manager.py)提供完整future6；等待仅持有固定末姿态与计数器，关节/线/角速度为0、support=unknown，使用`terminal_wait:`身份与`wait_elapsed`时间域，保留已完成source/reference、末帧索引及真实源时间。原catalog和源数组不扩展。源末速度非零到等待零速度可能导数不连续，**不称C1、已验证制动或物理稳定**。
- 及时提交的同源相邻cut保持直接接续；迟到同源cut仍继承原SE(2)世界变换，但复用既有entry从当前零速度等待参考进入。桥接frame0已由当前帧表达，目标frame0由bridge末帧表达；同current_reference更新stage/hand/offset不重播。
- [Dispatcher](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/dispatcher.py)只完成execution记账，不结束attempt、不改模型选择的手阶段；pending模型job保留、capture继续，无pending时按原单槽提交。下一模型payload及已有progress/UI明确显示等待，旧job的context不回写或伪造新时间。
- [TrackingLoop](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/composition.py)等待时不再生成已结束pickup的探索/replay transition，既有残差连续吸收入reference bias；手部与planned-offset插值、tracker history、探索RNG和世界不重置。保留真实fault/fall/cancel/finish/abort和原episode max_ticks，未增加参考等待超时、模型用量限制或动作门控。

**已完成的非物理检查：**

- [六组manager/dispatcher检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-terminal-wait.L3eQFCtz/reference_dispatcher_report.json)：全部真实帧消费、4001个等待参考tick固定存储、preview不改变真实状态、及时/迟到同源/异源entry、同reference更新、不吞损坏entry；延迟job跨60个等待控制tick，observe/revise/retry/finish/abort/fall/fault/fatal、原ticklimit及显式取消均保持。另十组旧动作接纳检查全部通过。
- [真实CPU tracking检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-terminal-wait.L3eQFCtz/continuity_report.json)：实际官方reach[0,2.4)120帧全部消费，末5帧115..119确实成为current；contact[2.4,4.58)109帧用于真实FK/限位bridge。125次真实冻结CPU actor调用含4次wait和1次simulator故障前actor调用；变化的假q/dq/root角速进入history，手/body命名完整，非零SE(2)继承及目标frame0不重复。4个等待tick的手目标逐值等于独立推进的既有close插值，planned offset起点/时钟/目标与探索RNG不变，残差转移后零新pickup replay。
- 第一等待命令扣除既有planned slew后与前一命令差2.7851766e-7m：初版诊断固定2e-7m容差失败并保留报告；按实际float32 nominal/addition和float64 tracking独立重建，分别精确/1e-12核对通过，差异在逐坐标舍入界内。没有为通过检查更改生产精度、残差或容差防护。
- [修改前后CPU回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-terminal-wait.L3eQFCtz/baseline_cpu_report.json)：动态加载HEAD旧manager/TrackingLoop，与新代码分别运行200tick启动/hold和100tick未触及末端lookahead的reach，共600次真实CPU actor调用；参考window、全部命名目标与每个history张量逐元素相同。两侧均是假反馈，不是物理回放或稳定性证据。
- [真实spawn与录像生命周期检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/reference-terminal-wait.L3eQFCtz/worker_recording_report.json)：capacity=1、timeout=None的阻塞假模型job跨过耗尽与30个等待控制tick，继续capture且无重复提交，释放后迟到execute接入bridge。阻塞worker关闭调用handler.close且无存活子进程。56张逐帧变化的合成图像全decode/逐50Hz PTS通过；取消、迟到progress与失败收尾fixture通过。**这是合成录像与假Tracking，不是机器人录像或物理稳定证据。**
- compileall、CLI help/status、diff-check通过；status仅为本地存在性。本轮83个受监控生产/config/robot资产输入中只有预期6文件变化，其余77相同；P/I、actor/fast初始化、1ms×20、2秒startup、增益/质量/资产/自碰撞均未改。独立只读代码审查未发现具体缺陷。

## Dex3真实模型全流程尝试与视频交付（2026-11-24；修复前）

唯一获准的新Dex3自主全流程debug已实际执行，**594个控制tick/11.88秒，BIMANUAL_REACH，参考耗尽而终止，非fall终止；未完成搬箱。** [封存结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-full-flow-20261124.vbxuEgrh/video_delivery/result_analysis.md)保留真实fresh编译、模型动作、物理与录像结果，不能被本次离线修复改写为成功。

- native0/outer1，模型finish=false、独立geometry=false；真实planner选择execute/reach/preshape，接纳1/激活1/拒绝0，模型/辅助错误0，worker提交2（非API总数），第二reviewer未完成。fast收尾12/6/96/3、adopted0，无retry/slow revision；不是预定只跑reach的固定日程。
- 43joint/46body、34.734233484kg，self-collision=true；实际仅open/preshape，未实测模型close/carry/release。最终rootz.795450m/倾角.0322148rad，最小rootz.754266m/最大采样倾角.269231rad。样本显示站立伸手、箱子仍在桌上，不是抓取成功或长期稳定；未捕获子步接触/穿透/真实力矩。
- 446输入hash运行前后一致；三份完整595帧/50fps视频（两原片＋原速双视角），PTS0..11.88、容器11.90秒，全decode/逐PTS通过，包括等待与失败，不补帧。采样全身/桌箱可见；相机frame_id推进不是每帧独立渲染证明。
- 13文件包已送达Mac Downloads/atlas_dex3_full_flow_20261124_vbxuEgrh；本轮补做12payload及封存manifest的逐文件SHA-256，全部一致。[Mac交付收据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dex3-full-flow-20261124.vbxuEgrh/mac_delivery_verification.json)复制回服务器且收据hash相同。旧包未改；其“后续Revo2”段仅为封装时点计划，现被用户优先修复持续等待的要求暂缓。没有追加Dex3/Isaac/真实API或main组。

## Dex3 / Revo2 手部对照：首组包装错误与获准续跑（2026-11-23）

用户批准同一ScaleTrack身体、同一固定reach日程的Dex3→Revo2对照；这不是新的自主搬箱全任务。[首组报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/hand-comparison.5PEiGovV/failure_analysis.md)记录：一次静态Kit组合成功（零任务物理），随后Dex3完成290tick/5.80仿真秒，在tick290构造bridge时报`reference entry target must name its root_body`，native0/outer1。不是fall；原始fell=null。未进入bridge/reach，Revo2未启动，不能据此宣布Dex3通过或比第七次8.64秒更稳定。

- 错误来自临时目录直接slice官方源，漏掉生产执行元数据；合成bridge的时序/生命周期夹具绕过了真实构造器。只读CPU实际builder复现缺失字段，补明确pelvis或生产等价元数据后101帧构造通过；不是物理成功，也不是官方动作不可用。
- 真实Dex3组合46刚体/43转动关节/单articulation，总质量34.73423348kg；self-collision=true（原完整Dex3任务false），保持共同虚拟TCP。它是手装配/命令/驱动的集成对照，非纯质量或几何消融。
- 保存30tick（0..9、270..289），600个post-update＋30个tick_start；每tick20次native target相同，按实际名称与目标误差0，probe/observer errors为空。控制摘要最小rootz.754266m、最大倾角.121649rad、最终z.787912m，仅覆盖启动/等待。
- 新singleton接触矩阵已解析腕pitch与同侧Dex3掌部的实际刚体路径，左右峰值44.818/59.396kN，双向向量相加0。它确认此Dex3混合体也有大腕掌法向力，不证明Revo2第七次的对方shape、不证明穿透/solver错误或翻转根因。接触溢出、cooked shape与真实电机力矩未知。
- 无新模型/API请求、finish=null、独立geometry=false、fast计数全0；无生产P/I/初始化/探索/物理/正式资产修改。433原始输入及11冻结脚本运行前后不变。
- 三份完整录像各291帧/50fps、PTS0..5.80s，通过全decode/逐PTS；实际检查首末及5时刻。相机缓存有重复，编码数不等于独立新渲染。九文件包已送达Mac Downloads，全部文件hash一致，见[交付核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/hand-comparison.5PEiGovV/mac_delivery_verification.json)。旧失败证据保留。

用户随后明确要求继续Dex3完整对照；获准范围为原定最多503tick/10.06s的启动→bridge→reach窗口，再进行同条件Revo2比较。下节记录此次续跑的独立结果，旧尝试不覆盖，也不把有限reach窗口称作完整搬箱。

## Dex3 / Revo2 补齐两组物理对照（运行2026-11-23，核对2026-11-24）

**Dex3完成503tick/10.06秒的预定窗口，Revo2于432tick/8.64秒发生fall。两组均实际进入reach，结果支持优先排查Revo2手部集成，但未确定唯一翻倒原因。** [完整报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/hand-comparison-repaired.jwr8RdYp/video_delivery/comparison_analysis.md)与[同条件核对](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/hand-comparison-repaired.jwr8RdYp/post_compare_conditions.json)保留范围和限制。

- 临时装配改用生产prepare_task_catalog；真实CPU bridge builder/ReferenceManager预演通过。复用旧Dex3 USD/report并核对hash，没有追加静态Kit。随后恰好Dex3、Revo2两次fresh串行物理运行，无第三组/自动补跑；生产P/I、fast初始化、探索、1ms×20、增益/资产均未改，不重放旧PD/状态/residual。
- 固定tick290前提交，bridge296–395，reach396从源frame1开始。Dex3到tick502时future6为107..112，完成后停止，不执行503或补尾部hold；源末五帧只是lookahead。日程为共同固定选择，不冒充历史第七次未保存的精确模型commit时刻。
- 两组native0/outer0、application_closed=true，分别termination=scheduled_window_end/fall、fell=false/true、窗口completed=true/false。outer0是诊断正常收尾，不是Revo2物理成功。新模型/API请求0，finish=null，独立geometry=false；没有新自主全任务或main组。
- 两组初始root姿态、身体29显式名称q/dq、root线/角速度及seed完全一致。30个共享命名刚体的质量/完整惯量矩阵、身体actuator配置一致。166个共同保留tick的未编辑reference字段hash全部相同，范围仅为实际记录的ID/frame/time/q/dq/bodypos/quaternion，不包含未记录在该字段组的body twists。434输入、14冻结脚本、2静态产物运行前后不变。
- Dex3最终rootz=.798525m、倾角=.026160rad、线速=.108684m/s；Revo2最终rootz=.402152m、倾角=1.101702rad、线速=3.994885m/s。保留子步最大倾角.270076/1.101702rad、最大角速4.131472/16.706333rad/s。已实际查看共同reach12时刻与末帧，Dex3站立伸手、Revo2翻倒；Dex3仍有约.27rad倾斜，不能称完全正常或长期稳定。每组n=1。
- 新singleton矩阵解析到实际wrist_pitch↔同侧Dex3 hand_palm / Revo2 base刚体对；左右峰值Dex3为71.477/76.434kN、Revo2为94.406/93.826kN。双向向量相加0、传感器缓存时间误差0/outdated0。**大腕手接触力并非Revo2独有，不能单凭峰值定因。** cooked shape、穿透、摩擦、contact overflow和真实电机力矩仍未知；矩阵(1,1,1,3)不是shape ID。
- 当前native逐刚体求和质量34.7342334837/44.1211415357kg，Revo2十个tip_link各1kg。共同身体外的手刚体16/44个。本对照改变手装配＋其原生命令/驱动，非纯质量或碰撞消融；两组self-collision=true（原完整Dex3环境false），共同虚拟TCP未标定为Dex3掌心。质量异常是候选，不是已证实唯一根因。
- 详细采样Dex3为237tick/4740post-update、Revo2为166tick/3320post-update，各另有tick_start；每保留tick20次native目标完全相同，body29 named/native误差0，每tick内部post-update间隔1ms，捕获body29 q hard-limit超出0。不是全程每子步、全手目标/dq/真实力矩验证。observer/probe/capture errors均为空。
- 物理终止时fast model/actor/replay/snapshot全0；finish_attempt提交pending、worker关闭后为16/8/107/4与8/4/36/2。两组adopted版本0，无循环中新快照采用；不能把收尾训练计数称为已在运行中使用。探索仍启用，107/107及36/36reach tick；单手u范数最大左/右.167910/.152703m与.081892/.065937m。x不是residual，未做关闭探索的物理对照。
- 七份视频全部decode/每帧PTS通过：Dex3原片/双视角504帧、PTS0..10.06s；Revo2433帧、PTS0..8.64s；同步对比504帧，Revo2结束后71帧显著注明静态占位/no further physics。原片不补帧、不删等待或失败。相机tick_start缓存连续比较62/235与62/164次frame counter未增加；50fps不是独立渲染证明。控制及采样墙钟144.81/156.50秒，视频按仿真时间播放。
- 两次预检查Corplink均inactive/dead/MainPID0，无shortread/EPERM/Traceback/PhysX-articulation-mimic Error规则匹配，已知NVML/OptiX/NGX/MDL仍在，各15条MDL错误行。离线NPZ分析两次性能超时，随后精确Zip索引读取成功；没有因此重跑物理。
- [视频与指标包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/hand-comparison-repaired.jwr8RdYp/video_delivery)保留完整原片、同步对比、两张样本图与机器可读摘要。18文件已实际复制到Mac Downloads/atlas_hand_comparison_20261123_repaired_jwr8RdYp；Mac逐一核对17个payload（含7视频）及封装hash清单，全部一致，并生成第19个本地收据文件。收据已复制回服务器并核对其hash，见[交付核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/hand-comparison-repaired.jwr8RdYp/mac_delivery_verification.json)。报告中的待传输措辞明确属于封装时点，当前交付已完成。后续应优先核查Revo2手部挂载/有效碰撞、指尖质量和mimic/驱动；未做第三次启动或参数修改，完整任务及唯一因果仍未闭合。

## 第七次全流程：有界切入采样与控制/物理证据关联（2026-11-23）

用户要求准备切入窗口采样并运行一次全流程。已完成一集新编译、原场景debug：**432tick/8.64秒，BIMANUAL_REACH阶段fall，native0/outer1，完整任务失败。** [汇总报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-seventh/failure_analysis.md)保留实际运行、CPU重放、原生力通道语义、资产核查及不确定性；没有追加第二次仿真或main组。

- 模型finish=false、独立geometry=false；接纳1/激活1/拒绝0，模型/辅助错误0，worker提交2（非API次数），第二reviewer未完成。Fast model4/actor2/replay32/snapshot1、执行采用版本0；有训练更新但无新快照采用、retry或慢修订，ScaleBFM保持冻结。
- tmp-only采样保存切入前20tick＋reach36tick，共56条完整记录，每条含tick_start及20次既有scene.update后的原生状态，errors=[]；1120个post-update严格1ms递增，native target每tick下发20次且内部完全不变。post-update时间=原始adapter时钟+.001，tick_start直接用原始时间；首个pickup命令为tick396/7.920秒，首个后置子步7.921秒。不能以异步status的tick401判定精确FSM边界。
- 实际冻结checkpoint在CPU重放全部56tick，raw误差1.91e-6、q_target误差8.34e-7rad；另按字面名称核对native q/dq→tracker为0、actor I-order q-relative误差4.45e-8、dq为0，raw history及native命名目标一致。边界重叠future位置/关节为0差异，tick395→396最大目标变化.0468334rad。窗口内没有发现新P/I、重复缩放、目标下发或记录步进错误；这不是全部输入语义/物理兼容性证明。
- 36个reach tick都有探索；单手残差范数最大.0818923m。保持已记录状态/历史，仅去除future6腕残差的冻结输出敏感度最大.105532rad，**不是关闭探索的物理对照，不能据此判其为根因或无影响**。执行fast版本来自元数据，不能由冻结ScaleBFM重放推断fast权重。
- 原生运动时序：7.520秒倾角.139134rad；7.824秒角速度>1rad/s，但桥接末端7.900秒倾角已减到.036870rad，因此不能把此前速度升高直接称为失稳。reach后8.212秒倾角>.2，8.494秒角速度峰值16.7063rad/s；8.520秒左髋目标跳变1.465432rad已晚于显著运动增长。最终rootz.402152m、倾角1.101702rad、线速度3.994885m/s，末帧实际可见横倒。
- 具体待查候选是腕pitch/hand-base的成对反向net-normal-force：左右峰值94.4/93.8kN，最早保留子步已有63.3/65.4kN。独立传感器body顺序重算吻合，但没有counterpart/shape/penetration，不能直接宣布自碰撞或solver故障。只读资产核查确认base固定挂wrist_yaw、mount与配置一致、有convex-hull且self-collision开启；未取得binary USD的有效cooked形状/过滤，未证明重叠或资产缺陷。cached actuator估计、全零DOF actuation buffer与projected reaction不是同一力矩，不能当成实测电机力矩。下一步应针对这四个刚体补齐接触双方与有效形状证据，**尚未执行，不自动重跑或调参**。
- 相机私有缓存56次tick_start的55次相邻比较有12次frame counter不增加；未触发额外lazy update或修相机。433个编码帧不证明433个独立新渲染，也不证明其为翻倒原因。
- 三份完整433帧/50fps视频，PTS0–8.64秒、容器8.66秒，完整解码/逐帧PTS通过；首末双视角及末36帧双视角已检查。五文件包已送达Mac Downloads中的atlas_full_task_debug_20261123_seventh，三个Mac视频hash均一致，见[交付核验](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-seventh/mac_delivery_verification.json)。
- 82个监控输入运行前后一致，原79个第六次输入在启动前一致。Corplink预检查inactive/dead/MainPID0；无short-read/EPERM/Traceback/physics Error规则匹配，已知NVML/OptiX/MDL仍在。本次源[0,2.26)与第六次[.98,2.2)不同，模型时序与采样墙钟开销也不同，不作单变量比较。生产P/I、初始化、探索、1ms×20、增益、质量/碰撞、已取消门控/额度均未改；唯一翻倒根因仍未闭合。

## 第六次全流程：1ms物理步长后仍在reach翻倒（2026-11-23）

用户在步长修改完成后另行要求原场景全流程与完整录像，已执行一集正式新编译debug-only。**438tick/8.76秒，BIMANUAL_REACH，reason=fall，native0/outer1；任务失败。** [本次报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-sixth/failure_analysis.md)与[原始manifest](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-sixth/recording/debug/capture_manifest.json)保留结果。

- 模型finish=false、独立geometry=false；接纳1/激活1/拒绝0、模型与辅助错误0，worker提交2（非API次数），第二reviewer未完成。Fast model/actor/replay/snapshot均0、采用版本0，没有新训练快照、retry或慢修订；探索仍在，零学习更新不意味着零探索残差。
- 已实际查看9个全程和12个密集样本（有重叠）：开始及等待可见全身/桌子/箱子；8.70秒明显失衡，8.76秒末帧身体翻转、双脚朝上，机器人RGB倾斜。1ms×20没有消除翻转；没有native逐子步状态/接触/实际力矩/raw-action记录，不能确定物理注能源。
- 79个监控输入前后一致；启动前Corplink inactive/dead/MainPID0，完整日志没有short-read/Operation not permitted/Traceback/physics Error匹配，已知NVML/OptiX/MDL仍在，不是已证明的跌倒原因。
- 新编译reach是官方源0.98–2.2秒，第五次为0–2.2秒；保存的bridge/reach采样tick为326/426，不是精确边界。切片、模型响应时序和进入状态不同，不能按8.76对19.52秒作单变量改善/恶化结论。
- [五文件视频包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-sixth/video_delivery)的三个完整视频均439帧/50fps，PTS0–8.76秒、容器8.78秒，完整解码与每帧PTS通过。未删等待/失败、未补静帧；起点为episode reset，不含此前Kit加载。已复制到用户Mac Downloads/atlas_full_task_debug_20261123_sixth，三个视频hash逐一一致。后处理一度因旧ffmpeg不支持fps_mode失败，改用tmp脚本兼容参数后完成，未重跑物理。稀疏画面不是每帧render/接触验证。
- 没有main组、追加Isaac启动或运行后物理调参。当前保留1ms×20、P/I、初始化修复与探索；完整搬箱及翻转根因仍未闭合。

## 当前执行步长：1 ms × 20，控制仍为50 Hz（2026-11-23）

用户要求“直接修改，不用再对照了”后，按已说明的窄范围修改：[唯一stepper](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/adapter.py#L43-L44)改为`PHYSICS_DT=0.001 / SUBSTEPS=20`，[仿真配置工厂](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/task.py#L232-L251)同步`dt=0.001 / render_interval=20`，[任务声明](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport.yaml#L19-L28)同步。每20ms仍仅执行一次策略/参考推进，20个子步保持同一组目标，完成后渲染/采集一次；相机周期仍为20ms。没有新增`env.step`、状态瞬移或目标混合。

这是采用HumanoidArena TWIST2搬箱配置的更细物理步长，**不是已经证实的翻转根因修复**。ScaleTrack训练原本使用5ms×4；旧值不能仅因与TWIST2不同就称为错误。此前包括第五次debug在内的物理结果均属于旧5ms×4设置，不改写历史视频/manifest。步长修改及离线检查阶段未启动Isaac或在线API；随后另行授权的第六次真实运行结果见上节，仍未解决翻转或完成任务。

- [专项离线报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/physics-1ms-change.qBORZ3/timing_report.json)通过：实际adapter方法在假sim/scene上执行100个控制tick、2000个子步调用；每tick目标→write→step→update顺序和20次目标保持、一次render/capture/observe正确，总时间2秒误差小于1e-12。非对称目标及反序关节按名称逐值转发，没有额外缩放/裁剪；有限数值、手部限位、缺失/重复名称、dt不匹配、预取消/停止和中途异常行为保持。配置工厂使用无副作用构造替身，不是原生Isaac配置/物理实例验证。
- [composition CPU夹具](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/physics-1ms-change.qBORZ3/composition.log)通过参考tick/策略调用顺序、连续残差交接、首次snapshot0、attempt不reset及episode参数/RNG保留。临时副本只将假sim子步计数4→20及对应断言8→40；原历史脚本未覆盖。假物理/假tracker不算真实控制运行。
- [语法与CLI检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/physics-1ms-change.qBORZ3/smoke_report.json)：compileall、help、status全部exit0。status只报告本地存在性；本轮未导出API环境，阶段二GVHMR/SMPL-X资源仍未补齐，不是本次步长修改的前置条件。
- 75个生产源/配置hash中仅上述三个文件变化；AST/YAML核对除步长/子步/渲染间隔和说明外无行为变化。P/I、ScaleBFM defaults/scale/PD/历史、快系统初始化及探索、参考/桥接、质量/碰撞/资产和已取消门控/额度保持不变。复用录像wrapper仅把“四个子步”的说明改为“配置的子步”，不增加步进或改写旧结果。当前文档同步，诊断及原文件备份均在[tmp证据目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/physics-1ms-change.qBORZ3)，生产不依赖该目录。

## 第五次全流程：初始化修复后仍严重翻转（2026-11-23）

用户要求再次运行后，已完成一次正式新编译、原场景debug-only，输入seed17、实际11400714785074694806。**本次仍未解决reach严重翻转，任务失败；不能根据终止reason不是fall声称稳定。** [报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fifth/failure_analysis.md)和[原始结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fifth/recording/debug/capture_manifest.json)分别记录画面与程序结果。

- 976tick/19.52秒，最终BIMANUAL_REACH，程序reason为`official reference ended without a model-selected continuation`，native0/outer1；模型finish=false、独立geometry=false。接纳1、激活1、拒绝0，模型/辅助错误0，worker提交2（非API次数），第二job只保留到reviewer请求开始。
- 实际检查的18.32/18.52秒样本明显后仰，18.72–19.32秒样本显示严重身体翻转/腾起；19.52秒末帧第三人称被墙遮挡。初始及等待样本可见机器人全身、桌子/箱子和机器人视角箱体，不能据此宣称全程无遮挡。没有足够native状态/力矩/接触轨迹证明翻转注能源。
- 终止时快学习计数model4/actor2/replay32/snapshot1，采用actor版本0；没有采用新训练snapshot、retry或慢修订。修复后的首次snapshot0仍保持版本0，不能再用该数字推断首次同步被跳过。ScaleBFM保持冻结。
- 79个监控输入运行前后一致，与第四次仅两个初始化修复文件不同；但新编译reach为0–2.2秒（第四次0–2.3），进入bridge/reach状态的采样tick为776/876（第四次636/736）。模型时延/动作进入状态不同，不能按19.52对16.30秒宣称单变量因果或稳定性改善。
- [最终视频包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fifth/video_delivery_final)包含三份完整977帧/50fps视频，PTS0–19.52秒、容器19.54秒，完整解码及每帧PTS通过；没有剪掉失败/遮挡或变速。17个全程样本和11个密集reach样本（有重叠）已查看；编码帧率不保证独立原生render pose。五文件已送达用户Mac Downloads/atlas_full_task_debug_20261123_fifth，三个视频hash相同。
- 启动前Corplink inactive/dead/MainPID0；完整日志无short-read/EPERM/Traceback/physics Error规则匹配，已知NVML/OptiX/MDL错误仍在，不能当成确定翻转原因。未改物理/资产/增益/探索/P-I/门控，未启动main组或自动复跑。用户随后要求对照HumanoidArena TWIST2核查ScaleBFM接入；其后又明确结束继续对照、要求直接修改，当前窄范围步长调整另记于上方。

## 快系统初始化修复（2026-11-23；修复阶段仅离线验证）

用户要求先修复初始化，并批准窄范围方案后，已修改两处生产代码：

- [Actor](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/learning/models.py#L24-L35)仅将最后一个Linear的weight/bias零初始化，保留隐藏层随机初始化、动力学ensemble及固定随机prior、全部可训练参数和原保存格式。初始化不再产生网络自身的随机残差增量；加载已有权重后不会再次清零。
- [ActorController](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/learning/control.py#L40-L64)用私有首次同步状态区分“新建执行副本”与“已采用version0”。首次snapshot0完整加载；成功后仍仅在attempt边界采用严格更新版本。同版本/旧版本不覆盖，None不消耗首次同步机会，episode残差重置不撤销参数同步状态。参数加载不清残差、不重置探索RNG或世界。

**检查已通过，均非Isaac物理结果：**

- [11组专项CPU检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fast-init-fix.ji3uwi6h/initialization_report.json)：首次snapshot0全参数逐张量一致、None→0/首次高版本/加载失败后恢复/版本单调；只零输出层且隐藏层/RNG消耗/dynamics与改前一致；可行nominal且关闭探索时80tick严格零漂移；噪声序列、限幅和非零handoff保持；真实快学习优化器能从零输出学出非零更新，隐藏层与输出层均有梯度，prior仍冻结；保存/加载已训练权重及人为非零version0保持原值，格式仍为2。真实训练线程接收64条合成转移、发布snapshot2，但执行副本直到下一attempt才采用，线程正常退出。
- [composition回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fast-init-fix.ji3uwi6h/composition.log)通过命名映射、残差吸收/平滑释放、首次同步、非运行中热换、attempt不reset以及episode仅清残差而不倒退权重/版本/RNG。使用假物理/tracker；临时副本移除了历史`object_released`门控断言，未恢复生产门控。原[fast数值检查输出](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fast-init-fix.ji3uwi6h/fast_numerical.log)通过。
- [实际官方参考＋冻结ScaleBFM回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fast-init-fix.ji3uwi6h/reference_actor_report.json)：三组各80tick，共240次真实CPU actor调用，状态由官方源提供的夹具代替物理；零actor且关闭探索的腕部编辑及PD输出与未编辑组逐元素完全相同。源命名/FK/SE2及名义bridge1..100→target1仍通过。另[启动装配回归](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fast-init-fix.ji3uwi6h/startup_integration.log)完成200次真实冻结actor/假状态调用。项目compileall、CLI help/status均exit0；status仅报告本地存在性，本轮未导出API环境或发请求。

**探索未被关闭，不能把上述零基线描述成生产初始残差永远为零。** 同一实际源夹具开启原探索后，最大单手残差0.158739m、单坐标约0.120m，与未编辑组的右踝俯仰PD目标最大差0.604690rad；这是参考编辑/控制接口数值，不是原生关节变化、物理加速度或稳定性改善证明。FK仍出现已知只读NumPy→Torch警告，未隐去或为此修改tracker。

75个生产源/配置hash核对，仅上述两个learning文件变化；P/I、ScaleBFM、参考源/桥接、物理/资产/增益、手部控制、跌倒判据及已取消门控保持不变。没有新Isaac/API运行，第四次reach翻倒的物理因果仍未闭合，完整任务仍未成功；本次修复不授权自动复跑。历史诊断和视频未覆盖。诊断脚本、旧版本备份与新报告均在[本次临时目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/fast-init-fix.ji3uwi6h)，生产不依赖它。

## 当前分阶段路线

2026-11-19 用户决定：第一阶段使用官方 HumanoidArena 机器人搬箱示范，暂缓 GVHMR/GMR；TaskCompiler、SAM3/RGB-D、模型规划、冻结 ScaleBFM、fast/slow 与世界保持重试不减。第二阶段再加入人类视频恢复/重定向。示范来源不等于任务成功证据，也不许可对象 GT 进入 agent/learner。

## 已落地与检查范围

### 模型负责规划和观测判断

- [ModelDispatcher](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/dispatcher.py) 消费模型的 `execute / observe / revise / retry / finish / abort`。它不调用原17阶段FSM，也不自动选择safe-stop/hold或下一步。模型选定reference后，在实际进入时切换手部命令与偏移；同reference更新不rewind。优先执行已提交后继；有限参考全部源帧耗尽而无后继时，进入派生末姿态闭环等待，不再自动采用metadata `hold_motion`或因此终止。等待保留pending模型job，由模型选择后续动作。单槽背压与物理连续交接不作语义重审；retry无次数配额，已开始entry保持至连续边界再切换attempt，世界/手部命令/tracker history不重置。
- [决策与复核解析](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/model_decision.py) 保留实际frame ID、原始采集时间及当前episode/attempt/spec身份，删除`now_s/max_age_s`动作准入参数。单条结论不会复制成多帧证据，unknown不改成true，但不否决模型动作。decision是主结果；review/revision失败分别计数，不连带拒绝合法decision。同包修订按原job身份暂存后才处理retry。单帧即可请求；五tick采集与两秒滚动缓存不变，已提交来源不因缓存淘汰失效。finish只表示模型宣告完成，与独立仿真评估分列。
- [ModelJobHandler](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/model_worker.py) 在 spawned worker 内执行 OutcomeReviewer → OnlinePlanner；需要慢修订时加入 SlowRefiner 和 RevisionScorer。图片仍使用 provider-neutral 图像块。新增 [Responses 适配器](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/responses/client.py) 和 [环境变量工厂](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/vlm_provider.py)，读取用户导出的 BASE_URL/API_KEY/API_MODEL，媒体仅限 demo/robot_rgb。文本、图片、工具和 SSE 的离线协议检查通过。首次真实文本请求曾在 TCP 阶段被拒绝；用户恢复服务并授权重试后，真实文本、官方示范第600帧图片及原生工具调用/结果续接均通过。请求路径通过不证明语义准确或任务完成。
- [只读工具](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/agent_tools.py) 绑定任务、参考元数据、近期证据/尝试摘要、指定 demo 时间段及缓存帧 SAM3 回调；不提供任意路径、代码执行、对象 GT 或硬件命令。现已实现 PTS-based DemoReader、显式图像 ToolResult 和 SAM3 cached RGB-D 工具 factory；实际 SAM3 权重已补齐，单帧RGB推理证据见下文。
- [慢修订](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/model_revision.py) 要求旧/候选版本在同一完整帧批次给出成对评分，不以缺失候选评分为零。程序保守比较后仅在后续 attempt 边界启用，不允许未经请求的 revision 自行生效。
- [运行装配](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/runtime.py) 提供显式 client factory 注入、容量 1 的 model worker 和有界 paced loop。新增 `compose_application / AtlasApplication`，从配置目录装配一个冻结 tracker、双手、快学习及 reference manager；仿真器由外层注入。context 管理训练线程和模型 worker，跨显式 episode 保留 learner/replay，外层仍负责 Isaac 生命周期。控制不等待 API，不宣称硬实时。初始 hold 只在 episode reset 后做一次实际 root 水平位置/heading 对齐，手部插值也仅此时重置；不把姿态匹配或动力学兼容视为已证明。详见 [装配说明](/home/sia_luo/Project/agentic_robotics/docs/runtime_composition.md)。

- 新增 [TaskCompiler 装配](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/task_compilation.py)：显式本地 demo manifest 与真实 source reference → PTS 关键帧 → spawned VlmAgent → validated CompiledTask。早期真实视频解码、工具图像回传和挂起超时检查使用假客户端/轨迹；2026-11-20正式CLI已使用真实配置的模型、官方示范和测量参考完成一次有效编译，详见下文。提示允许官方机器人示范，不强制第一阶段人体重定向。
- 新增 [SAM3 工具](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/sam3_tool.py)：延迟加载本地 checkpoint，对同帧 RGB-D 返回有限实例/可见表面几何，不选择实体或判定接触/支持。几何摘要的假 segmenter 检查通过。随后补齐了权重并通过实际CUDA单帧RGB分割；仍未验证仿真相机的真实RGB-D工具链。
- [Isaac launcher](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/launcher.py) 与 `run_isaac_task()` 包含原场景、相机、Revo2 open/mimic 初态、Arena randomization 和唯一 adapter 步进。用户已授权 EULA 并要求 DISPLAY=:1 原生界面；显示器连接已确认。原任务场景、PhysX与RGB-D已实际初始化；早期身体诊断跌倒且模型请求为0，随后正确关节顺序A11通过200tick有界跟踪。第三次完整任务已有真实模型响应但动作激活为0；取消准入门控后的第四次正式任务实际接纳并激活1个reach动作，在16.30秒跌倒。不能把早期model_requests=0或第三次零激活套到当前结果。各次结果分别见下文，完整任务未成功。
- [BackgroundWorker](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/workers.py) 保留非模型任务可选的父进程deadline/watchdog；模型/SAM3均传`timeout=None`。显式close通过stop事件通知ModelJobHandler，在角色/工具轮次间取消；阻塞I/O保留有界join/terminate/kill兜底，不生成模型使用时限。真实spawn假客户端检查覆盖stop事件传递与挂起退出。

按用户要求，实体关联、抓握、承重支持、释放、退手和稳定完成由多模态模型确认。已有表面测量/几何只是可选辅助，不再扩展手写接触或承重判定器作为框架前提。模型结论仍不等于物理真值，质量和延迟要在真实 API/相机接入后验证。

### 统一身体控制与快系统

- 官方 ScaleBFM M checkpoint 已通过项目 hf CLI 从 `WeishuaiZeng/ScaleBFM` 下载到指定 [pretrained_models](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/pretrained_models)，[配置](/home/sia_luo/Project/agentic_robotics/configs/control/scalebfm.yaml) 已指向实际文件，不再是 null。文件 SHA256 为 `88d5a79946c03ed25503f48b2af71d16290844ef066ca9b6c8fa8dc3837422e3`。
- **实际官方权重 CPU 与 CUDA actor-only 推理已通过**：body29 输出有限、参数冻结、mode 7、raw-action history 和目标公式正确。输入仍为合成状态/参考，不是 Isaac 跟踪或任务成功。
- [ReferenceManager](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/reference_manager.py) 拥有唯一50Hz时钟、整段SE(2)、循环位移累计和future6。实际命名布局、数值衔接与桥接端点检查保留；支撑标签、阶段、后继/stop图不再限定可选参考。同源相邻cut共用世界变换，跨源桥接从当前实际参考端点生成；不清tracker history，也未修改等待参考的累计yaw。
- [TrackingLoop](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/composition.py) 已连接实际状态/TCP、参考、冻结tracker、独立手控制、唯一仿真步进接口和实际c_next。已执行残差可连续吸收到root-local参考偏置；模型选择RETREAT时沿原平滑机制移除，不再要求`object_released=True`许可，也不把阶段名称当作释放观测。
- 模型可指定root-local左右TCP nominal偏移（每手不超过0.15m）；[PlannedTcpOffset](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/reference_editor.py) 用同一参考时钟进行80-tick quintic过渡并作用于future6，非编辑身体link不变。偏移进入nominal n，与学习残差u分离；不是直接IK/关节命令，也不证明碰撞可行或可达。CLOSE/RELEASE允许同时携带合法偏移；25 settled HOLD tick及固定stage/hand搭配限制已删除。
- 快系统包含 ensemble＋固定 prior、actor rollout、共用幅度/速率/双手间距投影、保持实际命令的 relabel、有界内存 replay、训练 worker 及 attempt 边界参数快照。第四次正式仿真任务已记录8次model/4次actor更新、replay64、snapshot2，但执行侧仍采用version0；尚无新训练快照改善任务或真机学习的证据。

### 感知、视频、资产和跨环境接口

- [PerceptionCoordinator](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/perception.py) 配对有界 SAM3 请求与同帧 RGB-D；过期、跨上下文、多实例歧义保持 unknown。原 [表面观测模块](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/observations.py) 保留为可选测量，不是新模型驱动执行链的语义权威。实际SAM3已对官方录制RGB单帧运行；最新原场景检查已取得真实仿真RGB-D，但尚未通过模型请求把该帧送入在线SAM3/语义闭环。
- GVHMR/GMR 离线包装已处理真实时间轴、逐帧 betas→静态形状、AY 参数、licensed shaped pelvis→Z-up、free-root/hinge 名称映射；数值归档为 NPZ＋JSON，不使用 pickle 作为跨环境协议。真实视频恢复和 GMR 推理未执行。
- 正式 `motion slice / catalog` 入口及 [参考准备说明](/home/sia_luo/Project/agentic_robotics/docs/reference_preparation.md) 只切已有50Hz帧，保留原时间、root/脚步及速度。来源/demo/时间/命名布局保持核对；缺失支撑标注仍unknown，不再因support或`allowed_successors`为空拒绝官方参考，也不按模型当前stage重审phase资格。目录直接加载NPZ＋JSON、拒绝覆盖已有输出。配置索引含初始等待hold；正式任务装配将编译得到的官方切片加入内存运行目录，而非要求先补齐stop/exit图。原1135帧源和七段参考在 [reference_motions](/home/sia_luo/Project/agentic_robotics/data/reference_motions)，不是tmp运行依赖。
- IsaacLab、HumanoidArena、cuRobo 来源源码和 G1/Revo2 原始资产已纳入项目。此前“六个 SOMA 候选已纳入”的记录不准确；本轮从用户授权的 NAS 实际复制了九个明确 CSV，核实匹配转换版本的 120 Hz、XYZ＋xyzw＋显式 body29 SDK 顺序和 Z-up 坐标，再用项目 cuRobo 实际 CUDA FK 生成九组 50 Hz、14-link 参考。正式源和元数据在 [NAS 来源目录](/home/sia_luo/Project/agentic_robotics/data/source_motions/nas)，参考在 [reference_motions](/home/sia_luo/Project/agentic_robotics/data/reference_motions)，不依赖 tmp。数据集许可仍未知，不套用转换代码的 MIT 许可；support 全部 unknown、未声明 successors、未加入执行目录。来源见 [source_notes](/home/sia_luo/Project/agentic_robotics/docs/source_notes.md)。[组合 URDF](/home/sia_luo/Project/agentic_robotics/assets/robots/g1_revo2/g1_29dof_revo2.urdf) 有 51 revolute / 10 mimic。生产launcher此前按mimic解析为true生成并运行过 [旧正式机器人USD](/home/sia_luo/Project/agentic_robotics/assets/robots/g1_revo2/g1_29dof_revo2.usd)，当时原场景报告51 joints/82 bodies。用户随后要求直接替换为ScaleBFM官方身体：现已生成并切换到 [ScaleTrack身体＋Revo2正式USD](/home/sia_luo/Project/agentic_robotics/assets/robots/scaletrack_g1_revo2/scaletrack_g1_29dof_revo2.usda)，静态重开报告74刚体/51转动关节/10native mimic/1articulation。新旧证据须区分；静态计数不是PhysX运行或mimic动力学验证，详见下文资产替换记录。
- 因已确认的 Isaac/cuRobo 依赖冲突，新增 [本地 kinematics 进程客户端](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/kinematics_client/process.py) 和 [stdio 服务入口](/home/sia_luo/Project/agentic_robotics/services/kinematics/service.py)。只传有界数值 JSON 和显式 joint/link 名称，复用子进程，支持 FK 分批、固定 pelvis IK、超时/故障关闭；不用外部环境、pickle 或网络端口。调用在离线/分析 worker 中，不能进入 50 Hz 控制 tick。在假 kinematics 传输检查之外，实际 CUDA cuRobo 的 14-link FK、完整 root 平移/旋转、左右腕扰动 seed IK、FK 回算和子进程退出已通过。修复了单腕请求误加载 14-link 目标集的问题，IK 单独选择目标 link 并保留原 YAML 关节锁定，同时显式传入同一个 device_cfg；不改上游。

## 已做的检查与边界（历史记录）

以下记录保留各次实际检查当时的结果；其中unknown不释放、证据过期拒绝、阶段许可等旧断言已由2026-11-23动作接纳修复替代，不代表当前要求。当前定向验证见后文“按用户要求取消模型动作准入门控”。

- 合成接口检查覆盖：队列与真实 reference entry、模型偏移幅度/连续性及 nominal 记账、unknown 不释放、世界保持 retry、模型确认支持→释放→观察释放→退手→后续稳定完成、同批慢修订及下一 attempt 激活。
- 实际 spawned model worker 使用本地假 client 的 RGB-D 传输、review/planner 解析与退出检查通过；未调用 API。
- 新增应用生命周期诊断通过：真实目录读写和训练线程、同一个 learner/tracker 的两个 episode、初始 root SE(2) 对齐、手部 reset、启动失败清理、空 scope 拒绝和训练 drain 超时后停止请求。仿真器/tracker/model 为假实现。相关 composition、model dispatcher、spawned model、fast numerical 检查再次通过；模块 lazy import 与排除 .venv 的自有代码语法检查通过。
- stdio FK/IK 的分批、复用、有限错误返回、清理及按名重排检查通过；这部分求解器是假实现。另行执行了真实 CUDA FK/IK：世界变换最大误差约 5.3e-8 m，左右腕 IK 位置误差约 6.9e-8 / 4.8e-8 m，均经 FK 回算核对姿态。目标来自同一模型的已知可达姿态，seed 对应肘关节偏移 0.1 rad；不是任务级碰撞、稳定支撑或 Revo2 指尖求解证明。
- 原 11 项数值/接口检查已逐项重跑通过；新增真实文件读写、时间切片、目录加载、demo 绑定及非覆盖 CLI 检查通过，轨迹仍为合成数据。新增切片后再次执行 model dispatcher 兼容检查、compileall、CLI help/status 均通过。
- 官方小样本视频已通过新 DemoReader 实际本地解码：230帧、0..4.58秒、7帧PTS选样正确；未调用API。它只用于schema/时钟检查，不作为完整任务示范。
- 正式1135帧源的四个SHA-256（raw NPZ、视频、reference NPZ/JSON）已逐一复算一致，视频actual PTS与参考时间轴一致，measured q29/pelvis与保存参考匹配，14个body名称对应ScaleBFM配置；文件不依赖tmp。CLI新增可选 `--expected-video-sha256`，参数转交检查通过；本轮没有重复GPU FK，也没有把检查称为跟踪成功。
- hardened raw importer 诊断已按模块方式重跑通过。直接运行脚本曾因 `tools` 不在sys.path而失败；从项目根执行 `.venv/bin/python -m tmp.diagnostics.arena_raw_import_check` 即可，不设置全局PYTHONPATH。
- 正式源接入后，TaskCompiler解码/工具图像/挂起超时、runtime生命周期/异常清理、model dispatcher释放→退手→稳定观察/慢修订/retry诊断及自有代码compileall再次通过。这里的模型与物理仍为fake；没有API请求或Isaac执行。源码核查确认dispatcher会将准备后的切片按source ID/demo/phase/interval与编译阶段绑定，不需要把完整源直接登记成执行技能。
- 较早一次 `atlas robot convert-usd ... --headless` 因未授权的 EULA 提示 EOF 而 exit1。用户随后明确授权，本轮使用 `OMNI_KIT_ACCEPT_EULA=Y` 和 `DISPLAY=:1` 实际重启，已越过许可提示；但扩展加载出现 Kit 配置 short-read 与 registry 依赖失败，未生成 USD。该次卡住的转换已主动终止（exit143），未调整驱动或第三方源码。官方 `isaacsim[all,extscache]` 的三项缓存依赖已加入 uv 锁，但同步在 Kit wheel SHA-256 校验失败后退出；EULA 不再是待确认事项。
- 官方 ScaleBFM checkpoint、真实 cuRobo 数值求解、实际视频解码与以上假接口检查是不同证据，不能合并称为端到端仿真验证。
- 新环境安装后，旧 compileall 命令递归进入嵌套 .venv，遇到第三方 chumpy 源码及安装遗留临时文件的语法错误；已把项目语法命令改为排除 .venv，检查自有 src/services/tools 后通过。未改动第三方源码或删除安装遗留文件。stdio 合成诊断需从项目根用 `python -m tmp.diagnostics.kinematics_process_check` 调用，直接文件运行缺少 services 导入路径；模块方式已通过。
- 正式 CLI 已新增 `atlas demo compile` 和 `atlas run`，help/status 实际调用通过。`run_isaac_experiment()` 接入独立调试集和重新初始化的正式实验组；组内复用 application、learner/replay，只继承已经激活的 CompiledTask。内存汇总记录阶段、attempt、actor version、丢弃的学习 transition 与慢修订提出/激活次数，独立物理结果仍标记未评估。新增接口已做离线诊断，真实实验尚未执行。
- 模型上下文现含实测 root XY/heading 和导航候选真实相对位移/转角；只读枚举工具不自动调用 `choose()`，不改变机器人 root。当前未连接同 episode 的可见空间与机器人/持物包络，净空仍为 unknown，不将它描述成已完成随机场景导航。
- 原生模型操作面板与 runtime 已接线；worker 事件队列、单次 drain、内容体积均有界，队列拥堵丢弃展示事件而不阻塞最终结果。无消费者连续发出 10,000 条事件的离线检查通过。本轮修正了默认可见 CLI 没有创建面板的问题，新增独立当前状态标签，更新 episode/attempt/版本/阶段/参考/手部/tick 而不积累逐 tick 历史；外部 progress callback 移至有界队列线程，不在控制线程直接执行。阻塞 callback、状态字段接线和白名单检查通过。后续旧资产原场景检查已实际构造面板、追加场景信息并渲染30秒，但model_requests=0；真实模型事件展示/集成仍未验证，不把合成进度事件称为模型运行。
- 独立复核后修正了调试/正式组在同进程重复启动 Kit 的问题：现在一次仿真器启动，调试 application 关闭并释放 tracker/learner 后再装配正式 application。结果记录 adapter 实际使用的 uint64 随机化种子；调试 episode 占用随机化序号，不能把 main seed 写成 base+index。attempt 摘要新增 episode_id，结果按本集过滤，丢弃 transition 字段明确为累计数。动态假资源检查覆盖单次启动、两份学习状态隔离、已激活修订继承与配置预算贯穿；不是实际 Kit 重启/物理实验结果。
- 导航候选 world endpoint 改为与 `ReferenceManager.schedule()` 共用精确的最终参考帧接续变换，实测 root 与跟踪偏差单独返回；非零源坐标/转角和人为 tracking error 的数值检查通过。NAV_PREGRASP/CARRY 的已选参考在调度前检查已有 carrying/transition/safe-stop 声明，不自动选动作、不新增规划器；live clearance 仍 unknown。
- Responses 工具 continuation 改为绑定具体响应轮次的私有 opaque handle，避免复用 call ID 串到其他轮次；完整历史可在第三轮及后续轮次重放，有界淘汰后明确失败，不悄悄丢 reasoning/function items。未完成响应不能触发工具执行；隐藏 reasoning 不进入公开输出或面板。两轮工具加最终答复、call-ID 复用、缺失 continuation 和严格 SSE terminal 检查通过。SSE EOF 缺空行的审查意见已撤回：未终止事件应被拒绝，不为兼容而放宽完成判定。
- 所有一次性检查在 [tmp/diagnostics](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics)，不建立开发门控或 session/逐 tick 日志树。

## 环境与资源状态

- [根 uv.lock](/home/sia_luo/Project/agentic_robotics/uv.lock) 联合解析各组；本轮 base/perception/simulation 已实际同步：Isaac Sim/kernel 5.1.0.0、IsaacLab 0.48.8 metadata 与 SAM3 0.1.0 import 通过，Torch 2.7.0+cu128。root retarget 留第二阶段。SAM3 runtime `pkg_resources` 缺项用 setuptools<81（80.10.2）处理；hf CLI 的真实失败并非缺 click，而是 Typer 0.29.2 泄漏 `click.exceptions.Exit: 0`，固定 0.20.x 后 help/version exit0。未改 upstream。安装不等于 Isaac 运行。
- [GVHMR 环境](/home/sia_luo/Project/agentic_robotics/tools/gvhmr/uv.lock) 已完成锁定和同步，hmr4d、pytorch3d、Torch 2.3.0+cu121、torchvision 0.18.0+cu121、OpenCV 4.11.0、AV 13.0.0 导入成功。尚未进行真实视频恢复。
- 已确认 `isaacsim-kernel 5.1 → websockets==12` 与 `nvidia-curobo → viser>=1 → websockets>=13.1` 的不可同时满足冲突。虽生产 FK/IK 不用 viser，上游元数据仍声明它；不删改上游依赖，不用互斥 group 交替覆盖。独立 [cuRobo 环境](/home/sia_luo/Project/agentic_robotics/services/kinematics/uv.lock) 已完成锁定、安装与 FK/IK 模块导入（Torch 2.7.0+cu128、viser 1.1.1、websockets 16.1.1）；数值 GPU 求解与导入证据分开记录。
- 初次安装的根分区空间不足及并行复制错误已处理：缓存和 TMPDIR 位于项目 tmp，copy linking，`UV_CONCURRENT_INSTALLS=1` 串行安装及完整重装修复部分安装。缓存保留但环境不依赖缓存软链接。本轮为实际 Isaac 扩展加载补入 `isaacsim[all,extscache]`，锁定成功，追加同步在下载 wheel 校验失败后停止；没有并行修改环境或重复启动安装。
- 官方站点通过用户授权的命令级 `http://127.0.0.1:7897` 代理下载；不关闭 TLS、修改系统代理/SSH 信任或使用非官方镜像。
- SAM3的HF匿名访问曾返回HTTP401；2026-11-19用户随后明确指定ModelScope `facebook/sam3`。已取得固定revision `f8ee5d16d5c30d0e87b1d22cbd358ce97761df56` 的3,450,062,241字节checkpoint，完整SHA-256 `9999e2341ceef5e136daa386eecb55cb414446a00ac2b55eb2dfd2f7c3cf8c9e` 与此前核实的官方HF文件相同。文件保存在 [sam3.pt](/home/sia_luo/Project/agentic_robotics/third_party/sam3/pretrained_models/sam3.pt)，不依赖tmp。ModelScope标注USER_UPLOAD，不能仅凭名称称官方镜像；来源与SAM License见 [source_notes](/home/sia_luo/Project/agentic_robotics/docs/source_notes.md)。无凭据发现、登录或TLS绕过。
- 实际SAM3 CUDA检查通过：RTX5880上加载约16.28秒，官方录制第600帧（12.0秒，640×480）输入phrase `box`，首次推理约1.69秒，返回4个mask候选，Torch峰值分配4,066,229,760字节。没有选择哪个候选是任务箱子，没有虚构depth/相机标定，没有运行Isaac/API。首轮曾因BF16/FP32不一致失败；只在项目adapter采用上游示例要求的BF16 autocast，并将scores/boxes转换float32后转NumPy，重跑exit0。未改第三方源码。这是单帧数值/接口证据，不是吞吐基准、在线RGB-D、语义质量或任务成功。NVML、deprecated API和临时kernel cache目录警告仍出现但未阻止本次推理；没有改驱动/重启。GVHMR/检测器/SMPL-X仍是第二阶段资源。
- 官方 raw 数据 `WilliamWang16/HumanoidArena_raw` 公开非 gated、CC-BY-NC-4.0；revision `fd66c68926abc90c0211ae2076c828a65b7be02d`。已取得230/914/1135帧三个有限候选，按明确名称重排 measured body29，时钟使用实际50Hz视频PTS，不使用不规则 wall timestamp。两条长视频可见夹箱、搬运、上架，不能因手标签全零否定搬箱。选定的 **1135帧/22.70秒源已正式持久化**：原始NPZ、paired video、manifest以及实际CUDA cuRobo完成的14-link FK参考都在data中，不依赖tmp。父线程 `demo inspect` / `motion inspect` 重载通过，source_demo_id已绑定。支撑仍unknown、successors空，未编造phase或可执行技能；释放/退手/稳定仍待模型序列判断。路径与边界见 [机器人示范说明](/home/sia_luo/Project/agentic_robotics/docs/robot_demonstrations.md)。
- 原官方场景 ZIP 在初次下载和计划内续传发生 EOF 后，用户再次明确授权恢复下载。本次 HTTP206 补齐366,060,175字节，最终 **2,683,806,071字节**，1,406条目全部CRC通过，无重复/路径逃逸/软链接条目；已按原布局提取到 [Arena assets](/home/sia_luo/Project/agentic_robotics/third_party/HumanoidArena/isaaclab_twist2_g1/assets)。配置所需warehouse/box/shelf USD均存在；后续实际原场景运行发现若干本地/远程MDL失败，故材质闭包当前并不完全健康。ZIP未发现license/licence/copyright命名文件，不把源码许可当作资产许可。本地全文件SHA-256为`d0a0c6be2e47ac9a3b161ec9ca11a9d67908ef755fe0fd96445404938376447b`，未取得发布者独立checksum。此处“组合机器人USD仍缺、尚未进入原任务物理”是当时历史状态；正式USD与原场景初始化现已通过检查。
- 初次追加`uv sync`因Kit wheel SHA不匹配而exit1。用户新授权后，从NVIDIA官方索引直接下载的匹配wheel完整通过大小和官方SHA校验；用`uv pip install --no-deps --link-mode copy`安装，再`uv sync --offline --locked --group perception --group simulation --no-install-package isaacsim-extscache-kit --inexact --link-mode copy`复用既有SDK/physics缓存，安装与同步均成功。distribution检查确认kit/kit-sdk/physics全部5.1.0.0。保留该同步命令可避免重新进入PyPI stub下载；根锁与正式配置未指向tmp，运行环境不依赖缓存软链接。
- 最后的`uv pip check`仍exit1，唯一报错为Decord平台标签。已核实官方PyPI 0.6.0 wheel文件名`py3-none-manylinux2010_x86_64`与内部`cp36-cp36m-manylinux2010_x86_64`不一致；二进制为x86-64、动态依赖可解析，项目Python3.11实际导入及官方1135帧/50FPS视频首帧解码通过。2026-11-19用户明确允许忽略这一已知上游标签缺陷，不再作为环境阻塞。保留官方锁定artifact，不为消除报错重装Decord或修改WHEEL；检查实际exit1仍如实记录，也不声称依赖检查全通过。
- 安装后实际运行可见`atlas robot convert-usd`，使用DISPLAY=:1及已授权EULA，约30.6秒到达`Simulation App Startup Complete`，约34.1秒关闭并exit0，产生约45MB的USD草稿。但日志仍有8处Kit配置short-read、3处USD schema读取`Operation not permitted`、缺失`omni.mdl.neuraylib`及多处机器人visual reference未解析。草稿保留在[tmp转换目录](/home/sia_luo/Project/agentic_robotics/tmp/conversions/g1_revo2_verified_kit)，未提升为正式机器人资产。没有实际截图确认健康GUI，也未进入原任务物理。Vulkan已枚举并激活RTX5880；NVML警告不能单独解释这些失败。未更改驱动或文件访问限制。详细诊断在[tmp日志](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_convert_verified_kit.log)。
- 用户根环境文件中的 BASE_URL/API_KEY/API_MODEL 经自动export后使用，未打印凭据或替换服务/模型。首次连接拒绝已解除；2026-11-19新授权后，真实text、official-demo image和native function-call/result continuation三项均exit0。首次真实`atlas demo compile`仍exit1并报告unknown；随后一次有界诊断完成5轮真实响应，第5轮仍请求`read_demo_segment`，因4轮工具预算耗尽而停止，明确reason为`tool round budget exhausted`。这不证明示范缺阶段，也没有产生有效CompiledTask；不能把API连通检查当作编译通过。未访问硬件。

### Kit 与离线编译的追加定位（2026-11-19，历史诊断）

- **Kit直接失败链已确认，底层访问机制未完全确认。** [启动日志](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_convert_verified_kit.log#L2-L15)中的8处短读均停在0/4096/8192字节，涉及安装包、扩展缓存和IsaacLab多个目录；随后TOML不完整、MDL模块无法导入。[schema读取](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_convert_verified_kit.log#L274-L290)另有3处明确EPERM，继而schema定义缺失。抽查base.kit、core.nodes、replicator、test.collection及MDL扩展配置的完整大小/哈希与各自已安装wheel RECORD匹配；普通权限/归属正常，ext4可写、剩余129 GiB、inode/内存/文件句柄充足。这不支持持续文件截断、普通权限或资源耗尽，优先怀疑执行环境的文件访问干预；但检查shell为AppArmor unconfined、Seccomp 0、NoNewPrivs 0，没有相应内核审计记录，不能指定是某种sandbox/LSM，也不能排除全部瞬态或reader问题。
- **visual引用仍有独立未决项。** 这些错误在Startup Complete之后的转换期间出现，不是启动读失败的起点。[UrdfConverter](/home/sia_luo/Project/agentic_robotics/third_party/IsaacLab/source/isaaclab/isaaclab/sim/converters/urdf_converter.py#L98-L134)没有把`make_instanceable`传给ImportConfig，因此不能仅凭草稿配置中的true就认定它是原因。读取转换器基类时也遇到EPERM，已停止；未翻转配置试错、修改上游、启动PXR/Sdf触碰被拒绝schema，或换工具/路径绕过。没有新的Kit启动或有效USD证据。
- **编译的两类预算失败已区分。** 先前运行完成5次模型响应后，因第5次仍请求工具而耗尽4轮工具预算，非off-by-one。追加[真实工具trace](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/task_compiler_tool_trace.log)在第2次响应后则直接报`invalid or unauthorized tool result: too many media frames`：初始context已有task_spec/reference_catalog和7张全片概览，模型首轮又读两项元数据并读全片，返回的0/567/1134帧全部已在概览里；下一轮批量请求0–6、6–11、15–19、19–22.7秒四段。每段最多3张，预算按所有历史图像块累计且不去重；7+3+4×3=22是全部接受后的需求，实际在超16帧时中止，并没有把22帧发给服务。第2次请求开始还剩111.1秒，停止原因不是120秒超时、API失败或8MB字节上限。
- **编译问题在工具语义与预算可见性，而非仅轮数太少。** 三个工具原description均为同一句泛化文本，角色提示未说明初始概览/已有元数据、每次3帧和累计16帧/8MB限制；多个调用可处于同一轮，所以只增加max_tool_rounds不能解决图像超限。目前没有按帧身份去重，也没有把剩余媒体预算反馈给模型。语义阶段是否真的齐全尚不能由这些失败判断；不得代填阶段或把unknown改成成功。

- **一次不扩大预算的真实对照支持上述定位，但编译仍失败。** 仅在[tmp诊断包装](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/task_compiler_live_reason.py)中补充已有context/概览、具体工具用途、累计帧/字节/轮数说明；生产代码、角色配置、4轮/120秒/16帧限制均未改变。[对照trace](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/task_compiler_guided_trace.log)显示模型不再读取重复元数据或全片，而是依次请求0.8–3.4、19.4–22.5、3.8–5.8秒三段，第4次响应给出7阶段proposal。请求图像计数7→10→13→16，最终462,267字节；第4次请求仍剩102.27秒，随后返回完整响应，没有预算/超时错误。但最终为`unknown: invalid structured output: hand stage is incompatible with phase`，exit1，没有有效CompiledTask。这一轮只保存了proposal字段/阶段数摘要，未保存具体hand_stage，不能追溯断言哪一阶段或斜杠选项出错；诊断现已增加下一次可用的phase/hand_stage白名单摘要，尚未为此再发API请求。提示的手部选项与校验器允许集合一致，但斜杠写法不够明确；属于下一步输出schema/反馈检查，而不是扩大工具预算的理由。单次对照不是稳定性或语义正确性的证明。

### 历史离线修改与普通终端复现（2026-11-20；在线额度于11-23另行删除）

- 用户明确要求移除离线编译的累计帧数/图像字节数、工具轮数及总时长限制，不是把数字调大或让模型迁就预算。[VlmAgent](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/vlm_agent.py)的task_compiler角色已不再套用这些在线预算，[角色配置](/home/sia_luo/Project/agentic_robotics/configs/agents/task_compiler.yaml)的4轮/45秒字段已删除。在线角色原预算不变；媒体来源、数据格式、模型输出合法性和主动取消仍保留。
- [BackgroundWorker](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/app/workers.py)已支持`timeout=None`，父子两端都不生成或比较截止时间；有限timeout的旧行为及显式关闭/终止保留。[ModelClient端口](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/ports.py)与[Responses适配器](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/responses/client.py)支持`timeout_s=None`，真实传给urllib的也是None，不使用巨值/无穷大。无deadline的活跃历史不再被32个continuation缓存上限截断，有限在线请求仍沿用旧LRU。取消token会在读写边界检查，但不能声称能直接打断已经阻塞的urllib connect/read；强制取消仍由上层关闭worker完成。适配器的响应报文大小检查不是图片累计预算，本轮未改动。
- **早期装配阻塞现已解除。** [公开接口诊断](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/offline_timeout_api_probe.py)此前调用`compile_demonstration(timeout_s=None)`返回`ValueError: invalid compilation budget`，当时装配源码EPERM，CLI仍有120秒默认。随后一次正常Read成功，无换路径、权限变更或缓存恢复；现已完成公开API、两个CLI、父worker及视频probe/decode的None默认接线，并移除离线源帧数/时长、初始/单次读取帧数上限。在线默认不变，不使用无穷大或极大数值；主动取消及调用者显式选择的有限timeout保留。这个文件恢复正常读取不证明其他EPERM已解决。
- 检查已通过：新离线核心fixture完成6次工具调用/7次模型响应，累计35帧、含超过8MB的真实编码PNG，模拟时钟推进超过120秒，仍产生结构合法CompiledTask；在线4轮/16帧/8MB检查和离线媒体授权/取消保持有效。原spawned编译与有限timeout挂起检查、worker watchdog、新None deadline worker检查、Responses多轮/None deadline/超过32轮活跃历史检查以及项目语法检查均通过。模型响应和物理是fake；没有新真实API/Isaac执行或任务成功。
- 用户普通终端运行的[转换日志](/home/sia_luo/Project/agentic_robotics/tmp/conversions/kit-terminal.QA3lAV/convert.log)仍有13处短读（第3–21行）、1处schema EPERM（第3126行）、MDL缺失和RTX Hydra context创建失败（第3390–3391行）。虽然到达Startup Complete（第3396行），随后仍有82处`linkPrim ... not created`，小型USD输出不是有效机器人。进程已退出，日志没有记录shell退出码；不能推断它成功。普通终端未消除读取异常，故撤回“仅代理工具执行层造成”的优先归因；具体文件读取原因仍未知。
- 驱动安装不一致已确认：当前加载NVIDIA内核模块570.172.18；`nvidia-smi`退出18并报告`Driver/library version mismatch`与尝试使用的`NVML library version: 580.178`；动态链接器指向安装的580.178.04 NVML库。Kit也记录NVML mismatch，但Vulkan仍列出激活的RTX5880-Ada-48Q。不能把此事直接等同Isaac5.1版本不兼容，也不能认为它解释了普通配置文件短读/EPERM。未改驱动、重启、读取被拒绝schema或再启动Kit。

### 已收束的环境对照（2026-11-20）

- 用户普通终端的系统调用跟踪与应用日志已分析：[strace 运行](/home/sia_luo/Project/agentic_robotics/tmp/conversions/kit-strace.HIfEqC/convert.log)未复现异常短读或 EPERM；几个此前失败的 schema 在对应 syscall 中完整读取。进程退出 0，但仍有 360 条未解析 visual 引用警告（不是唯一缺失 link 数），最终资产尚未验证。另明确暴露 `isaaclab_tasks` 导入 `h5py` 失败，不能归因驱动。strace 会改变时序，此次不复现不是修复证明，也不证明受拒项目源码恢复访问。
- 用户授权的 `env_isaaclab` 对照：Lab 入口因 Sim 5.0 与实际 Lab 5.1 experience/importer 要求不一致退出 55；原生 Sim 5.0 入口虽然返回 0，但有 7 处短读、3 处 schema EPERM 及多项扩展失败，不能作为健康基准。
- 用户随后要求只做一次 `haic` 启动对照并回到本仓库，不修外部环境。该次原生 Sim 5.1 启动退出 139，[日志](/home/sia_luo/Project/agentic_robotics/tmp/conversions/haic-native-startup.DXUrb4/startup.log)有 7 处短读、明确 segmentation fault，崩溃栈包含 OmniGraph 插件启动路径，未到达 Startup Complete。未加载机器人或执行物理，根因未定位。
- 外部对照已结束；没有修改其依赖/源码，正式实现仍使用项目 uv。后续聚焦项目已确认的依赖缺项、USD 最终结构和原计划，不扩大为外部环境修复或驱动排查。详细历史调查仅保存在 [临时报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/eperm_investigation_20261120.md)。
- 项目 simulation 组已声明 `h5py>=3.11,<4`；使用项目 `uv pip` 从官方 PyPI 单独安装 h5py 3.16.0，真实 HDF5 内存读写通过。NumPy 仍 1.26.0，Torch 仍 2.7.0+cu128，Isaac 及三缓存仍 5.1.0.0，Decord 未重装。但 **uv.lock 尚未更新**：网络恢复后，`uv lock` 读取项目临时缓存中的 isaacsim-replicator 构建元数据返回 EPERM；随后一次正常尝试又在 isaacsim-kernel 的 PKG-INFO 返回 EPERM。锁文件 SHA-256 前后相同，均已停止而未换缓存或绕过。当前依赖声明与锁不同步；不要把本次局部安装称为 locked sync 完成，也不要直接重新执行同步导致已验证 Kit wheel 被重新下载。
- 代理问题已区分：旧服务器端口 7897 拒绝连接，官方 PyPI 直连 DNS 超时；BaoCode 已有的转发实际为 Mac:7897 → 服务器:17897。使用该已有转发后官方 PyPI HTTPS 返回 200，h5py 下载成功。没有改系统代理、创建新转发或更换镜像。
- 360 条 visual 警告实际涉及 15 个空视觉链接（base、IMU/相机/雷达框架及双手指尖框架），每个重复 24 次；这些 URDF 链接本来就无 visual。最终引用从 base 层的链接 visuals 指向 physics 层不存在的 `/visuals/<link>`，不是 360 个缺失物理链接，也不是已证明手部/身体网格缺失。独立 USD bootstrap 在 Stage.Open 返回前因 usdMedia plugInfo JSON 为空失败；没有修复 bootstrap 或把它算成完整结构验证。随后实际使用项目正常 Kit 入口检查既有输出，没有重新下载/转换。
- **停服前的项目 USD 检查未执行成功**：[正常 Kit 入口日志](/home/sia_luo/Project/agentic_robotics/tmp/conversions/project-usd-inspect.AV6rAn/inspect.log)出现 6 处短读、4 处 schema EPERM。`omni.ui` 扩展配置自身短读为 0 字节，随后大量导入失败；[最终 traceback](/home/sia_luo/Project/agentic_robotics/tmp/conversions/project-usd-inspect.AV6rAn/inspect.log#L5130-L5146)显示 AppLauncher 在 `_hide_stop_button()` 导入 toolbar/omni.ui 时失败。只输出 before_startup，没有到达 opening_existing_usd，也没有生成结构报告。进程虽退出 0 且出现 Startup Complete，均不能覆盖该失败。未加载机器人或运行物理，不针对下游报错盲目安装 omni.ui，也不反复启动或删除尚未验证的 USD 引用。
- 补 h5py 后的 `uv pip check` 实际退出 1：207 个包中仍只有 Decord 官方平台标签不兼容；保留用户已接受的原始 artifact，不重装/改标签。

### 正式离线编译已通过（2026-11-20）

- 无预算接线完成后，真实 spawned 检查以假模型和合成视频完成20张初始/38张累计帧、6次工具调用；用户显式有限timeout、运行中取消、预取消不启动worker和在线原限制均保留。这是接口检查，不是真实模型或物理证据。
- 新一轮真实生产CLI首先因`unknown physical predicate`失败。角色原来要求填写谓词却没有列出准确名称，现已补齐代码接受的grasp/support/done枚举；手部字段明确只能选择一个字符串，工具说明使用具体docstring。输出校验没有放宽；错误信息补充阶段、允许值和实际值。
- **随后真实生产`atlas demo compile`退出0，返回经过校验的`CompiledTask`，stderr为空。** 使用用户已配置的准确服务/模型、官方paired robot demo和真实测量/FK源，没有guided诊断包装、替换provider、默认超时或新增媒体限制。[实际结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/live-compile.GZtPBV/compiled.json)是一次性运行记录，不是正式运行依赖。

| 模型返回阶段 | 示范时间（秒） | hand_stage |
|---|---|---|
| reach | 0–2 | preshape |
| contact | 2–4 | close |
| lift | 4–5 | close |
| carry | 5–10 | carry |
| place | 10–21 | carry |
| release | 21–21.98 | release |
| retreat | 21.98–22.70 | open |

所有阶段绑定`arena_twist2_1776605980780576_measured`；`predicate_params={}`沿用后续观测要求，不是宣称这些谓词已为真。阶段边界是模型推断且通过结构/来源校验，并非人工标注精度或仿真成功证明。

- 已用现有正式`atlas motion slice`命令切出七段参考，帧数依次100/100/50/250/550/49/36，共1135帧。它们现已正式保存在 `data/reference_motions/arena_twist2_1776605980780576_measured_{reach,contact,lift,carry,place,release,retreat}.{json,npz}`，不依赖tmp。时间、位置、关节速度和身体线/角速度拼接后与源数组完全相同；四元数因`ReferenceMotion`重复归一化最大差异1.11e-16。首次逐位相等检查因四元数2.78e-17舍入差异失败，定位后仅将诊断中四元数比较改为4个float64 epsilon的绝对容差；生产切片/归一化和原始轨迹未改。
- 这七段虽为正式数值资产，但仍非可执行catalog技能：支撑为unknown、`allowed_successors`为空，未虚构hold/safe-stop。数值摘要也显示carry末帧root速度约0.653 m/s，不能把该切点当作已停止或冻结末帧制造hold。这里只报告参考数值，不据此判断箱子承重/抓握。
- 源ID与执行切片接线本身已存在：dispatcher将模型选择的目录motion ID按`source_reference_id`、demo、phase和精确interval匹配CompiledTask；不需要新协议桥或自动物化层。此前`atlas motion catalog`因空索引退出1是历史状态；当前catalog仅含初始等待hold，实际命令已退出0。
- 新增正式`data/reference_motions/nas_standing_hold_A351_3p52_4p08.{npz,json}`，来自既有正式NAS源的frames 176:204（3.52–4.08秒，共28个实际帧），未覆盖源文件且不依赖tmp。它按名称显式排列到控制body layout，并保留原始速度与root motion。正式JSON的`kinematic_double_support`仅记录轨迹分析：双踝高度0.031688–0.034696米、最大速度0.007563 m/s、坐标跨度≤0.000388米，并记录阈值、方法、假设源地面为0及不确定性；这不是力接触、箱体支撑或承重证据。批准计划允许用轨迹分析准备该等待hold，不要求把force contact作为前置条件。
- 源循环漂移原样保留，每周期约0.000578米/0.00381弧度，故不是严格静止。重复接缝为双踝≤0.001315米、关节≤0.04931弧度、线速度≤0.02568 m/s、角速度≤0.25944 rad/s；现有检查通过280个preview ticks。catalog目前只有这个初始等待hold，导航、操作、持物与stop/transition链仍缺；真实ScaleBFM物理跟踪仍待结果，不能从catalog检查推断通过。
- 定点官方阶段分析保存在`tmp/diagnostics/official-phase-seams`，未改正式数据/配置。六处相邻切点在现有未平滑的端点SE(2)对齐检查下，lift→carry、place→release、release→retreat数值符合现有阈值，另外三处不符合；不是完整可执行图或物理失败证明。在四个指定足端低速邻域内，最长可直接循环的候选仅为源frames[698,710)（13.96–14.20秒，12帧）；这只是数值候选，未登记为carry/支持hold。其余窗口足端稳定不等于全身可直接循环。
- 批准方案§4.6.4明确允许相容支撑状态之间的位置/关节平滑过渡、四元数插值及足端漂移/速度约束；目前代码的端点检查不能替代尚缺的过渡编辑。切片API不生成新帧，不等于全局禁止有来源记录的受约束派生过渡，也不能增加“所有未编辑片段必须天然完全接缝”的前置。真实起步/停止/步态仍需保留，不将任意混合或冻结摆腿当作过渡。mode7的future输入实际是14-body位姿而非参考q/dq/速度，参考q接缝检查是保守约束，不等于actor输入连续性的完整证明。

**官方示范→模型编译→正式数值阶段参考、正式机器人USD、原场景初始化及RGB-D已通过检查；catalog已从空库推进到仅含初始等待hold。导航/操作/持物/停止链、模型控制闭环、ScaleBFM物理跟踪和任务成功仍未通过。**

### 并行修复调查：驱动库选择与系统证据（2026-11-20）

- 新只读检查确认系统同时存在570/580版本NVML；默认NVML、libcuda和PTX JIT软链接指向580，GLX指向570，内核与磁盘模块均570.172.18。用项目Python显式加载现有570 NVML后，初始化、驱动查询、设备计数、关闭全部返回0；只对单次`nvidia-smi`设置匹配NVML的LD_PRELOAD，也正常返回RTX5880-Ada-48Q、570.172.18、49152 MiB。没有修改软链接、系统环境或驱动。这证明NVML默认库选择不一致，但不证明Isaac/图形栈健康，也不解释普通文件EPERM。
- 网上检索到Isaac5.1官方列出的tested Linux driver为580.65.06；vGPU19/R580 guest不能随意配18/R570 manager。当前48Q设备及lxc/kvm混合标记不足以确定全部宿主层级，不能直接要求用户升级guest或重启。相似NVIDIA论坛零字节读取案例发生于Windows，不能照搬清缓存作为本机修复；fanotify公开文档说明读文件可返回EPERM，但没有证据指向本机某一安全产品。直接网页抓取未通过域名/网络校验，结论限于可见检索内容；来源见[本轮调查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_lock_repair_findings_20261120.md)。
- 本轮读取reference_manager源码也出现EPERM，已停止；与此前正常读取并存。用户已亲自执行[只读系统诊断](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/inspect_read_denial_context.py)：sudo下auditctl仍返回EPERM、auditd无本次启动日志。211个可见进程中，tracker-miner-f只有通知事件；corplink-uc的flags0x6是FAN_CLASS_CONTENT|NONBLOCK，mask0x20000是FAN_ACCESS_PERM。其sdev0x1030000a与本地核实的/home设备259:10完全一致，覆盖项目、.venv与uv-cache。这是能解释跨树读取EPERM的最强具体机制线索，但仍缺时间/路径/PID对应的FAN_DENY或产品策略事件，不能宣称已证实拒绝来源。当时尚未获得停服授权，方案是请管理员查Corplink事件/策略；随后用户明确授权并亲自临时停服，实际对照见下一节。没有更改访问规则/权限或迁移目录。
- 该轮停服前调查时根锁仍未改（后续实际更新见下一节）。uv重新解析需要读取已锁定Isaac组件的sdist元数据，并不以安装环境替代完整依赖图；当前pyproject的NVIDIA来源映射与旧锁里的组件PyPI来源也需在修复读取后通过dry-run核对。不能把添加h5py当成只需手写一条锁记录，也不以换cache或sudo运行uv绕过。没有新Isaac启动或物理验证。

### 用户授权停服后的实际复查（2026-11-20）

- 用户明确要求临时停止飞连，并亲自执行 sudo；本轮助手没有 sudo、kill、disable/mask、卸载或改策略。复查 `corplink.service` 为 inactive/dead、MainPID=0。因 unit 使用 KillMode=process，仍有用户态 corplink-uc PID382944（父进程 runuser）；普通权限检查该进程未发现 fanotify fd，不将服务停止等同所有产品进程消失。此前指定时间窗的 Corplink journal 仅有 `dmidecode -t 4` 的 sudo 会话，不是拒绝决策记录。
- 此前被拒的 reference_manager.py 正常 Read 成功；原 `tmp/uv-cache` 的 uv 解析以及三次有明确目的的项目 Kit 检查均不再出现 EPERM/短读。没有改变读取路径、缓存、文件权限或驱动。停服前后的跨 uv/Kit 对照强烈支持飞连读取检查与此前文件访问故障有关；没有捕获具体 FAN_DENY/策略事件，不进一步断言哪个产品策略导致。
- **根依赖锁及保留式同步已完成。** `uv lock --dry-run` 与 `uv lock` 均 exit0，222→223 个包，仅增加 h5py3.16.0 及 root simulation 依赖元数据；现有包版本、来源、artifact 和顶层锁元数据均未变。锁 SHA-256 更新为 `d1f17aed8950bcbb8ae9b0092a31074c41602c450139f4ef8c6e87278e8998f8`。[原锁、完整 diff 与实际命令日志](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/uv-lock-update.20261120-Upd1eK)留在 tmp。既有 Isaac 组件 PyPI/NVIDIA 来源布局未被本次重写。
- 最初 sync dry-run 还想重装 Decord，已按用户接受该官方标签缺陷的要求保留。实际执行 `uv sync --locked --group perception --group simulation --no-install-package isaacsim-extscache-kit --no-install-package decord --inexact --link-mode copy` exit0，只刷新 editable atlas-harness；NumPy1.26.0、Torch2.7.0+cu128、Isaac与缓存5.1.0.0、h5py3.16.0均保持。`uv pip check` 实际仍 exit1：207包中唯一不兼容为 Decord 的平台标签；没有重装/改标签，也没有把 exit1 写成通过。
- 停服后首次正常 AppLauncher 已通过 omni.ui 并到达打开既有 USD，但没有结构报告。给临时检查脚本补上关闭 Kit 前的异常输出后，第二次明确报 `AttributeError: 'Stage' object has no attribute 'GetCompositionErrors'`。这是诊断脚本使用了当前绑定未提供的 API；原先 finally 中的 Kit 关闭使进程返回0而未保留 traceback。第二次外层诊断按报告缺失返回1。没有据此重装 Isaac 或修改上游。
- 修正临时脚本兼容性后，第三次检查 exit0，确实生成[结构报告](/home/sia_luo/Project/agentic_robotics/tmp/conversions/project-usd-structure.A5Nf2X/report.json)，[日志](/home/sia_luo/Project/agentic_robotics/tmp/conversions/project-usd-structure.A5Nf2X/inspect.log#L376)包含 inspection_complete。检查的是此前用户 strace 转换的旧 USD，没有重转换/编辑/晋升资产。82个URDF链接全部存在；所有URDF含visual的链接均有网格；共128个Mesh、51个RevoluteJoint，articulation root为base_link。当前绑定不提供的完整 composition-error 查询保留 null/unknown，不写成0。
- **旧产物的资产检查结果：**15处未解析visual引用均来自本来无visual的base/sensor/fingertip链接；未移除任何引用。源URDF明确有10个mimic关节，旧转换配置的 `convert_mimic_joints_to_normal_joints=false`，但旧组合stage中查到0个Mimic schema。后续已定位并修正解析开关，新转换的十个约束检查见下一节；不能把51个关节存在等同Revo2正确工作。用户要求这15处空visual没有具体运行影响就忽略，不再作为独立阻塞项。
- 最终日志中短读0、EPERM0、MDL缺失0；NVML/NGX/OptiX仍有13条Error，系统570/580混库未改。该次旧USD静态检查当时未运行物理、未加载原任务场景、未验证RGB-D或模型面板，正式机器人USD也仍缺；这些是历史边界，后续正式USD/原场景/RGB-D检查已通过。该次检查时执行catalog仍空，这是历史状态；当前已加入一个初始等待hold，catalog命令退出0。实际 `atlas status` 正常返回，仅代表本地资源状态；本次没有source API环境文件或请求API，不把其中环境变量未导出当成已配置服务丢失。

### 六路手部接口与原生 mimic 修复（2026-11-20）

- 用户确认物理手每手六个独立自由度，按开合/旋转比例控制。现有仿真接口同样是六路：拇指屈曲、拇指对掌、食指、中指、无名指、小指。每手11个旋转关节由6个主动关节和5个distal跟随关节组成，不需要把接口改成11路。软件展开11个目标值不等于给被动关节施加驱动；现有actuator只覆盖metacarpal/proximal，故旧USD缺少mimic是实际的耦合缺口。
- 本地[IsaacLab转换器](/home/sia_luo/Project/agentic_robotics/third_party/IsaacLab/source/isaaclab/isaaclab/sim/converters/urdf_converter.py#L129-L130)把 `convert_mimic_joints_to_normal_joints` 直接传入 `set_parse_mimic`，与字段名字暗示的含义相反。仅修改本项目[转换包装](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/robot_asset.py#L14-L35)为True并纠正注释；没有修改第三方源码、六路比例接口、执行器分组或手工补schema。
- 通过正式 `atlas robot convert-usd --force` 在新临时目录转换，使用项目环境、`DISPLAY=:1`、`headless=False`及已授权EULA。转换与后续检查均exit0，并实际生成[结构报告](/home/sia_luo/Project/agentic_robotics/tmp/conversions/robot-mimic-native.d1e9Oi/report.json#L220)。新USD恰有10个原生 `PhysxMimicJointAPI`：左右手各5个distal；每个reference关系均指向同侧对应proximal。拇指/食指/中指/无名指/小指的gearing分别为-1.0945/-1.131/-1.267/-1.252/-1.271（浮点精度内），offset全0，与URDF方程逐一匹配；未发现follower drive属性。Importer输出的naturalFrequency=25、dampingRatio约0.005尚未做物理响应验证，不将结构中的倍率等同接触下无误差跟随。
- 82个URDF链接全部保留、全部应有visual的链接都有网格，仍为128个Mesh/51个RevoluteJoint。15处已知空visual未清理；按用户要求不作前置修复。当前绑定不支持的完整composition-error查询仍为null/unknown。
- 两份新日志均为短读0、EPERM0、MDL提及0；各有13条NVML/NGX/OptiX错误，图形栈未修。[新产物及日志](/home/sia_luo/Project/agentic_robotics/tmp/conversions/robot-mimic-native.d1e9Oi)仍在tmp，未覆盖旧USD、未晋升正式资产。报告明确 `physics_executed=false`、`task_scene_loaded=false`：已修复并核实schema缺口，尚未验证实际六路命令下的跟随、抓取接触、原场景RGB-D或ATLAS成功。

### 用户确认与当前集成方向（2026-11-20）

用户明确要求跳过单独的手指物理跟随验证，接受官方手资产并直接推进原场景ATLAS集成；这项验证记为按用户要求跳过，不记为已通过。用户亲眼看到此前启动的Isaac Sim原生界面正常显示，确认GUI/显示环境可用；NVML错误按用户要求忽略，不再作为阻塞项。不做驱动或警告清理，只处理后续实际执行错误。

### 原场景实际集成（2026-11-20）

- 生产launcher已自动生成正式 `assets/robots/g1_revo2/g1_29dof_revo2.usd` 与configuration layers，并以正式mimic解析配置加载，不依赖tmp转换稿。第二次原场景检查进程实际exit0；报告为51 joints、82 bodies，实际derived seed为`11400714785074694806`。
- 原生PhysX初始化约436.6秒返回，约477秒取得RGB-D。第一次360秒主超时加15秒终止宽限后exit137，只是超时历史，不能作为死锁证明；没有修改async rendering，也没有简化碰撞或场景，当前证据不能确定等待很长的确切原因。
- RGB为640×480，画面可见红桌上的箱子和机器人双手，像素范围1–253。307,200个depth像素全部为有限正值，范围0.104728–2.310653米；内参`fx=fy=243.2, cx=320, cy=240`。这是原场景/机器人/相机实际初始化证据，不是对象语义或成功判断。
- 原生模型操作面板已构造、追加场景信息并渲染30秒；但报告明确`model_requests=0`、`control_ticks=0`、`sim_time_s=0`。因此尚无真实模型事件接入、ScaleBFM跟踪、控制闭环、搬运或任务成功证据。
- 首次100-tick控制集成尝试再次越过场景初始化，但在`compose_application → reference_catalog`导入新增`reorder_motion_layout`时失败，未进入控制循环、没有生成报告。长初始化期间并行修改依赖造成的新旧模块版本不一致是当前最符合证据的解释；新进程已能正常导入，并通过包含真实1135帧源的名称重排检查。Kit关闭使进程退出0，不代表此次控制通过。临时诊断已将装配纳入异常报告范围，并由外层检查报告、100个实际tick及终态图片；固定代码后的重跑已真实完成3个控制tick（0.06秒），在第4次步进前因`right_elbow_joint`的PD目标超出包装层soft limits而终止；报告`completed=false`，外层正确exit1。已读取终态RGB，最后root高度0.782632米；这不是100tick通过、稳定跟踪或搬箱成功。报告在`tmp/diagnostics/recorded-hold-tracking.rhtdmC/report.json`。官方ScaleTrack并不按0.95软限位裁剪推理PD目标，当前包装层额外拒绝是实际触发的接口差异；随后只读核实官方MJCF、组合URDF与正式USD右肘均为[-1.0472,2.0944]rad、effort25、velocity37rad/s，排除转换限位错误。adapter现从launcher接收明确body29名称，仅对这些冻结策略PD目标保留原样传递；手部位置范围、名称/finite检查及物理关节/执行器限位保留。未裁剪raw action或更改q_target公式。mock-boundary检查覆盖乱序名称、未裁剪目标、手部越界、NaN/Inf、缺失名称和四子步，均通过；项目compileall通过。这些不是物理证据。修正后的原场景重跑实际完成32tick/0.64秒后跌倒并终止；`completed=false`、`model_requests=0`，报告在`tmp/diagnostics/recorded-hold-pd-targets.3u556D/report.json`，终态RGB已实际查看。最低root高度0.437795米、最大root跟踪误差0.635520米；29次body PD调用目标超出位置范围，最大超出3.79125rad（右肘目标5.88565rad），实际测量关节最大越界仅0.000494rad。物理范围约束仍生效，但100tick/稳定跟踪未通过。跌倒根因尚未确定，正在核查actor输入、参考与初始状态坐标一致性；没有盲改增益、裁剪动作、改驱动或连续重启碰运气。
- 跌倒后的CPU合成输入对照已保存在[脚本](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scalebfm_feature_parity.py)和[结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scalebfm_feature_parity.json)。独立转写官方公式与production tracker的proprio最大差3.58e-7、mode7 task输入最大差7.15e-7；prior raw-action history及q_target公式逐值相同。没有发现本次合成输入下的actor特征构造差异；不是Isaac/稳定跟踪/初始参考兼容性/任务成功证据。后续临时控制诊断已实际捕获首帧和最后四帧的有限actor输入/输出快照，不新增生产逐tick日志。静态对照还发现default初始姿态与hold有最大0.58207rad关节差异、约11cm踝部位移差；而URDF/XML FK与记录14body位姿相符，29body USD驱动全为force，不是acceleration。随后仅在临时脚本使用reference-state初始化的受控原场景对照，保留XY/yaw/手/seed/控制器/增益且仍由adapter唯一reset，初始q误差降至4.52e-8rad，但在35tick/0.70秒后仍跌倒：rootz0.413887m、maxrooterror0.650049m、completed=false、model_requests=0；外层exit1。报告、真实runtime actuator参数及有限输入位于[对照目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-reference-reset.CMFlwJ)，start/final RGB已实际查看。这排除了“只消除初始q差异就能解决”的推测，未确定全部跌倒原因。用户本轮明确建议加入跟踪前插值；已接入[启动参考构造](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/core/reference_entry.py)、ReferenceManager transient entry、TrackingLoop/dispatcher/runtime与直接配置。默认2秒/101样本，q/root quintic与SO(3)端点角速度插值后由同一tracker的无状态FK生成14body，测量link-origin速度来自Isaac已完成COM-offset修正的body_link_vel_w，不能再重复转换。entry中间帧support为unknown，仅末帧接原hold参考标注；此默认初态足端位移约0.11381m，明确不是固定支撑脚转移。max q速度0.58968rad/s、max q加速度1.03079rad/s²、max body速度0.13562m/s，CPU数值范围检查通过。future6跨entry末帧/hold1，不重复hold0、不重新SE(2)锚定、不reset history；model请求等entry结束。真实冻结actor在固定假状态下200次CPU调用及接口检查通过，覆盖一次episode reset、非catalog entry、缺测量速度拒绝；没有physics，不是稳定跟踪。随后原场景插值对照实际执行52tick/1.04秒后跌倒，尚未完成2秒entry、post_entry_control_ticks=0；rootz0.442635m、maxrooterror0.616121m、completed=false、startup_entry_completed=false、model_requests=0，外层正确exit1（Kit仍exit0）。[实际报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-smooth-entry.l4OzrC/report.json)及start/final RGB已读取查看；有界输入证实首帧future body位置与native测量逐值相同，首个q_target−测量q最大0.25889rad、RMS0.10110rad。末四帧实际root误差持续增大，不能将后期大raw输出当作初始根因或把单次更长存活时间称为稳定性改善。PD目标最大越界3.63469rad，实际关节最大越界0.000562rad，物理限位仍有效。200tick/完整切入/稳定hold均未通过；不盲目加长插值、改gain或clip后重复启动。
- 原始资产闭包仍不完全健康：本地`M_TrafficCone.mdl`中的`OmniUe4Base_1`无法解析，多个远程packing-table MDL也加载失败。它们与历史short-read/EPERM不是同一问题；本轮不声称全部材质闭包健康，也不为此替换原场景。15项空visual警告和NVML告警继续按用户指示忽略，除非出现具体执行影响。

### 跌倒后的物理接口只读核查（2026-11-20）

- 官方ScaleTrack训练与当前实现均使用IsaacLab/PhysX的`ImplicitActuatorCfg`，5ms物理步长、四子步保持同一位置目标、零速度目标与零前馈力矩；源码层面未发现显式/隐式PD、动作频率、目标传递或已配置延迟的差异。官方MuJoCo部署中的显式PD不能反推训练也使用显式PD。此核查没有新运行物理，也不能证明PhysX内部约束求解/饱和的实际数值响应相同。来源为[官方机器人配置](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleTrack/source/scaletrack/scaletrack/robots/g1_29dof.py#L57)、[项目机器人装配](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/task.py#L124)与[四子步执行](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/adapter.py#L78)。
- 有限输入中的`implicit_actuator_estimated_effort`是在本条actor调用和物理步进之前读取的缓存：通常对应上次执行器更新，首tick则可能是初始化/reset缓冲。它不是本条新`q_target`的响应，也不是PhysX实测驱动力矩或接触力。已在[临时诊断脚本](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_recorded_hold_tracking.py)补充后续输出的采样时序、力矩估计关节顺序及Nm单位；项目解释器`py_compile`通过，历史JSON保持不变。后期估计饱和不能据此确定首次失稳原因。

- **已核实实际组合USD的足底碰撞差异，不再只是XML推测。** 项目正式机器人每脚为4个半径0.005m的ankle-roll球体，并有active ankle-pitch STL凸包；本地官方ScaleTrack配置实际选择的组合USD每脚为7个半径均0.01m的X轴胶囊体，ankle-pitch碰撞scope为空。两边碰撞体都active且collisionEnabled；不是父节点关闭了足底碰撞。官方配套XML右脚个别0.008m半径与实际USD不同，因此结论以组合USD为准。此差异未被修改，也没有被证明是跌倒原因。
- 项目实测tick0的hip/knee/ankle关节角与ScaleTrack nominal一致（-0.312/0.669/-0.363rad）；不能从hip-link世界四元数反推出关节角。项目root初高0.8m沿用Arena，ScaleTrack nominal为0.76m。实际踝部origin约0.078302m；忽略微小旋转时，仅四个足底球的下缘约高于z=0地面0.0433m。额外ankle-pitch凸包是否先接地未知，不能据此宣称机器人完全悬空或把4cm高度差当作根因。自碰撞关闭及地面材质设置沿用Arena，与ScaleTrack不同，但不是已证实的项目故障。
- 只读审查完整结论及来源保存在[临时物理接口报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/frozen_body_physics_audit_20261120.md)。当时提出的一项区分观察是保持场景/控制/资产不变，捕获准确初始collider-floor间距及首段逐物理子步接触力，若接口实际可得再记接触形状；不能从单个net force推断具体碰撞体。4.33cm自由落体估时约94ms，因此只记录首个20ms控制tick不足以覆盖可能首次接地，可考虑120ms/24substep的有界窗口。此观察尚未运行；没有新Kit启动、碰撞/增益/出生高度修改，也没有把诊断接触测量加入模型语义或learner。

### 按用户批准替换为官方 ScaleTrack 身体（2026-11-20）

- 用户要求直接采用ScaleBFM机器人资产，并批准保留Revo2与原Arena场景的具体组合方案。不是仅修改旧足底，也不把旧资产首接触诊断作为前置。旧32/35/52tick跌倒证据保留，根因尚未确定。
- [组合工具](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/isaac_arena/robot_asset.py)引用实际[官方组合USD](/home/sia_luo/Project/agentic_robotics/third_party/ScaleBFM/ScaleTrack/source/scaletrack/scaletrack/assets/robots/g1_29dof/g1_29dof.usda)的default prim，保留PhysX/Sensors variants，不混入源stage额外顶层prim。只从旧正式USD按拓扑复制44个手部links、内部关节、两个fixed mounts及必要几何/材质；匿名session解除所选实例，内存flatten，重映射关系/连接并保留原生schema。两腕各自的fixed-hand visual/collision half_sphere停用，其余官方身体惯性、关节、非手部碰撞保持。新文件不依赖tmp，也不引用整个旧机器人。
- 手部刚体初始变换按官方腕部和现有mount重建；两个fixed mount世界frame一致。保留每手六个主动关节与五个native mimic，按各关节实际轴检查referenceJoint/gearing/offset，无follower drive。结果是**官方身体惯性＋Revo2质量**，未凭估计扣除腕部惯性，不宣称精确替换固定手质量或训练质量等效。
- 真实可见`atlas robot compose-scaletrack-revo2`已生成[新正式USD](/home/sia_luo/Project/agentic_robotics/assets/robots/scaletrack_g1_revo2/scaletrack_g1_29dof_revo2.usda)，不是从tmp草稿复制。随后独立重开[静态报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/scaletrack-compose-native.A1YtTb/structure.json)确认74刚体、51转动关节、104Mesh、10native mimic、1articulation；每脚7个半径0.01m胶囊体，无旧ankle-pitch凸包。完整composition-error枚举不可用，保留null；报告`physics_executed=false`。原生生成日志未见short-read/EPERM/MDL失败，保留已知NVML/NGX/OptiX及donor空visual警告。
- 生成并重开后才切换[正式任务配置](/home/sia_luo/Project/agentic_robotics/configs/tasks/box_transport.yaml)到`asset_source: scaletrack_revo2`。新USD缺失在AppLauncher前明确失败，绝不退回旧URDF转换。旧build/convert接口与原资产保留，第三方未改。CLI help/status、缺资产失败边界与项目compileall通过；status仅报告本地来源/存在性。
- 新来源按官方机器人配置采用self-collision=true、retain_accelerations=false、linear/angular damping=0、max linear/angular velocity=1000、max depenetration velocity=1、solver8/4及重力开启。Arena地面材质/场景、root(-1.6,-5,.8)、body nominal q、body/hand gains与物理限位、冻结actor/history、2秒entry、.005×4保持。因此不是仅改变足底的因果对照。
- 官方`Robot/pelvis`是非刚体容器，真实pelvis/articulation在`Robot/pelvis/pelvis`。contact sensor改为`Robot/pelvis/.*`，相机改挂`Robot/pelvis/torso_link/front_cam`，复用原torso→D435与ROS optical组合变换，不新增动态相机body。TCP继续使用原腕名和Revo2 offsets，cuRobo仍为独立body29模型。静态接线不代替真实传感器、FK和PhysX检查。
- **新资产真实原场景加载与接线已核实，但跟踪仍失败。** 约定的一次200tick smooth-entry运行在59tick/1.18秒跌倒并停止，[真实报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-scaletrack-body.qSZ9bF/report.json)为`completed=false`、`startup_entry_completed=false`、`post_entry_control_ticks=0`、`model_requests=0`。最低root高度0.427521m、最大root跟踪误差0.808390m；未完成2秒entry，更未进入稳定hold或搬箱任务。Kit实际exit0，外层据报告正确exit1；不能用59相对旧52tick推断稳定性改善。
- 运行时实际选择新正式USD，articulation报告51 joints/74 bodies，contact sensor的74个body名称与articulation集合完全一致。唯一articulation在`Robot/pelvis/pelvis`，实读self-collision=true、solver8/4；所有74刚体实读damping0、最大线/角速度1000、depenetration1、retain_accelerations=false。初始named14 FK最大位置误差6.53616e-7m、角误差按当前计算精度为0；这证明初始几何对齐，不证明后续动态跟踪。
- 新torso挂载相机返回640×480 RGB和depth，307200个depth像素全部有限正值。[首帧](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-scaletrack-body.qSZ9bF/start_rgb.png)可见红桌/箱子及Revo2双手，[末帧](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-scaletrack-body.qSZ9bF/final_rgb.png)明显倾斜，两图已实际查看。手部同属该articulation不等于独立mimic动力学测试通过；该独立测试仍按用户要求跳过。
- 保存了实际29路runtime actuator参数、首帧/末四帧有界actor输入输出。49次body PD调用目标超出位置范围，最大超出1.023911rad（右踝pitch目标-1.896581rad），实测关节最大越界0.000711rad；不把未裁剪PD目标本身判作物理限位失效或跌倒根因。与旧资产一样，估算effort采样早于当前actor输出，不能解释为同条新target的实测扭矩。
- 运行前后所记录代码/任务配置哈希一致。日志未见short-read/EPERM或PhysX/articulation/mimic Error行；原场景MDL与NVML/OptiX错误仍存在，未做驱动/材质清理。资产替换已实现并在原场景进入真实控制，但稳定跟踪仍未通过，根因未确定。保留新正式资产和失败证据，不回退旧资产、不盲重试、不调gain/clip/插值时长。

### 完整录像请求与启动失败（2026-11-21）

- 用户要求保存从初始站姿、参考切入到终止的完整视频，并继续定位失稳。已在[临时录像包装](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/isaac_recorded_hold_video.py)加入第三人称960×540和机器人640×480同步50Hz编码，计划包含frame0和每个完成tick的RGB；只读取adapter现有5ms子步，最多800样本，不增加物理步进或生产逐tick日志。真实FFmpeg三帧fixture通过，但不是仿真录像证据。
- **首次录像启动失败，尚无视频。** [此次日志](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-video.sQJfoj/launch.log)在AppLauncher启动阶段记录12处0/4096字节短读，随后USD扩展/类型加载失败；约12秒发生`UsdContext::getNameSv()`原生崩溃，native exit139、外层exit1。Python栈仍在`SimulationApp._start_app`，未进入场景、诊断相机、编码或控制。实际目录没有MP4、report或capture manifest，不能将其称作59tick跌倒复现或完整视频。
- 普通权限检查显示`corplink.service`已重新为active/running/MainPID504120，启动时间2026-11-20 22:17:14 CST。与此前停止服务后的干净读取对比，支持文件读取故障与服务状态的关联，但不证明具体拦截策略或是谁恢复了服务。已给用户`sudo systemctl stop corplink.service`及普通状态核查命令，由用户亲自操作；没有代执行sudo、禁用/重启服务、处理残留进程、绕过访问、重装依赖或再次启动仿真。[故障分析](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-video.sQJfoj/failure_analysis.md)保留具体证据。物理失稳仍未知，需在读取问题解除后采集首接触、root/foot/COM与参考演化；不把NVML或这次启动崩溃解释为跌倒根因。

### 新增手部质量与自碰撞线索（2026-11-21，只读）

- 正式派生USD显式写入Revo2质量每手0.390kg、合计0.780kg；另有10个空tip刚体具备MassAPI和diagonal inertia，但未显式写入mass。不能假定这些tip的PhysX实际质量为零，也不能把0.780kg称为实际全部新增质量。
- 官方XML的30body质量合计33.341142kg，但尚未逐body核对实际官方组合USD的resolved mass/COM/inertia。以XML身体、nominal body q、零手关节、未写mass的tip按零计，条件估算COM前移3.330mm；这不是当前open-hand姿态的实际PhysX重心，也不是跌倒归因。完整假设与计算见[质量/COM审查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/revo2_mass_com_audit_20261121.md)。
- 自碰撞开启与未发现手部显式filteredPairs不等于证明初始重叠；现有数据无接触对、穿透深度或首次接触时间。临时录像包装已补充初始化后named-body实际COM/惯性读取，保留原mass读取；仅语法检查通过，尚无实际运行结果。没有改质量、碰撞过滤、控制参数或启动新仿真。

### 服务停止后的完整录像与实际物理证据（2026-11-21）

- 用户确认再次停止Corplink；普通状态核实inactive/dead/MainPID0、退出08:05:49。随后两次定向录像均无short-read/EPERM：第一份机器人RGB有效，但旁观视角被场景几何遮挡；第二次仅改变非物理相机，并在控制前render-only预览选位，初始状态保持不变。[完整可见录像目录](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/recorded-hold-video-visible.odc255yr)保存全身/双脚与同步机器人RGB。
- 两路各60帧/50fps，PTS精确为0、0.02、…、1.18秒，编码器exit0，无capture errors。全部59控制tick/236物理子步均记录，直到跌倒条件触发；不是终止后继续摔落或完整搬箱成功。第二次记录的全部物理数组与第一次逐值相同，代码/配置hash不变。实际仍59tick/1.18秒跌倒、entry未完成、model_requests0，Kitexit0/外层exit1。原速和0.25x慢放双视角经解码查看后，8文件包已复制到用户Mac下载目录atlas_tracking_video_20261121。
- **resolved质量现已实测。** 官方30body按名称质量合计33.341141529kg，与XML33.341142kg在float32精度内一致。额外44个Revo2 body合计10.780000006kg，其中34个显式有质量body合计0.780000006kg，而10个空tip均实际为1kg，总质量44.121141536kg（manifest float32求和44.121139526kg）。不再把这些tip质量记为未知/零；也没有凭这个发现认定唯一跌倒原因。
- 同一初态去除这10个tip的质量贡献仅作离线反事实计算，重心差为世界X+44.8521mm、Y+0.0111mm、Z−10.5194mm；未改仿真质量。首个5ms子步，两侧wrist-pitch/base净法向接触向量分别等大反向、模约7966.844/7946.999N；强烈兼容内部安装区域碰撞，但无counterpart/shape身份，不能称具体碰撞对已证实。初始足底几何gap43.010mm，左/右踝+Z净法向力首次分别0.075/0.100s，root倾斜5°已在0.050s出现。几何gap不等于solver separation，净法向力不含切向摩擦信息。
- 用户随后要求优先排查MuJoCo/Isaac关节命令顺序，暂不修改质量/碰撞。真实数据自洽检查覆盖59actor/236子步：q/dq名称重排、29→51投影、IsaacLab位置目标buffer和四子步保持均零差；公式重建最大9.48e-8rad。但这是项目内部一致性，不能证明raw checkpoint训练顺序。后续官方训练/导出追踪已定位下面的actor边界错位，不能再把内部零差视为排除顺序问题。

### ScaleBFM actor 关节顺序缺陷与修复（2026-11-21 定位，11-22 修复并完成四组对照）

- 官方训练的q/dq、default pose直接取Isaac原生张量；`JointPositionActionCfg(joint_names=[".*"])`按原生顺序解析，actor输出和raw history保持该顺序。`G1_29DOF_JOINT_NAMES`的MuJoCo/XML深度优先列表只用于动作数据打包，不参与训练观测/动作重排。官方导出保存runtime joint/action names，只有XML FK显式转换顺序；ScaleBridge则按导出名称执行MuJoCo↔actor双向转换。[官方审查报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/official_scalebfm_joint_convention_audit_20261121.md)已撤销初稿把XML顺序当actor顺序的错误推断。
- 定义外部项目/MuJoCo顺序为P、actor的Isaac原生顺序为I。真实新资产51关节中的body29次序支持I；例如零基索引1在I为`right_hip_pitch_joint`，P却为`left_hip_roll_joint`；索引2在I为`waist_yaw_joint`，P为`left_hip_yaw_joint`。raw checkpoint自身没有关节名metadata，也没有另行启动未修改的官方训练环境读取metadata；证据是官方训练/导出源码与保留官方身体的真实原生次序，而非权重文件自描述。
- 旧tracker将P的q/dq历史直接送给I语义actor，并用P的default/scale解释I输出，再把结果标为P。最后按名称发给Isaac的缓冲区虽然正确，接收的数值已经具有错误关节含义。raw-action history原本直接保存未重排actor输出，数值已保持I；P输入/P树的FK也原本正确，不能将这两者误报为独立错误。
- **生产修复已实现。** [控制配置](/home/sia_luo/Project/agentic_robotics/configs/control/scalebfm.yaml#L5-L35)显式列出I并校验29个唯一名称、与P集合相同；[tracker模型边界](/home/sia_luo/Project/agentic_robotics/src/atlas_harness/adapters/scalebfm/tracker.py#L332-L374)将所有历史帧的q-relative/dq列P→I；private default/scale按I构造，raw history仍直接保存raw_I，公开raw/target再I→P。外部state、内部测量缓存、public default/scale、当前FK及reference FK全部保持P，没有将正确的FK改成另一约定。Revo2不进入29D；mode7、named14、权重、历史时间更新和四子步不变，生产没有保留错误顺序开关。
- **离线核验通过。** 独立literal P/I名单、非对称batch3、多次非零raw-history、错误配置拒绝、FK无历史副作用与逐名称目标检查通过。59条历史实测state/future在同一teacher-forced raw_I历史下执行四组真实CPU actor，A11与无hook生产完全一致，A00对历史GPU raw/target最大差3.33786e-6/1.01328e-6，低于显式2e-4容差。项目compileall、CLI、真实官方M CPU/CUDA actor及200次fixture-state entry集成通过。这些不替代以下真实物理证据；旧误用P作为训练期望的feature-parity历史结果未覆盖。

### 原场景输入/输出 2×2 实际对照（2026-11-22）

用户明确批准四组，各一次、串行A00→A10→A01→A11，最多200tick，跌倒立即终止，无组内reset或重试。[本批数据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/joint-order-comparison.q737Gdqm)保留每次实际actor输入、raw_I、公开P输出、原生物理子步和双视角录像。四组保持同seed17（派生11400714785074694806）、nominal初态、正式ScaleTrack-body/Revo2、原场景、44.1211395kg质量、碰撞/增益/限位、冻结权重、2秒entry和.005×4；未修10kg tip质量、未裁剪或混合action。

| 组 | actor q/dq输入 | 输出解释 | 实际结果 | entry / post-entry |
|---|---|---|---|---|
| A00 | 旧P错误 | 旧错误 | 59tick / 1.18s跌倒 | 未完成 / 0 |
| A10 | 正确I | 旧错误 | 26tick / 0.52s跌倒 | 未完成 / 0 |
| A01 | 旧P错误 | 正确I→P | 68tick / 1.36s跌倒 | 未完成 / 0 |
| A11 | 正确I | 正确I→P | **200tick / 4s，无跌倒，到观测上限** | **完成 / 100tick** |

- A11是首个通过的有界smooth-entry/hold真实跟踪：控制tick最低rootz0.752562m，5ms子步最低0.752538m；全程最大root跟踪误差0.0615642m，最大真实倾角0.155398rad，实测关节超物理范围0。PD目标仍可超位置范围，最大0.235862rad；没有为了通过而裁剪raw/PD目标。最大倾角按身体Z轴相对世界Z轴计算，不能用含yaw的总四元数转角代替。
- 四组23项启动hash完全相同且退出后未变；初始q/root、质量、名字、seed、执行器、runtime属性和entry配置均实值一致，非空字段校验通过。native shutdown未执行外围finally，完整性报告由独立外部进程在退出后据native manifest的启动hash复核，包含checkpoint重新hash，明确记录provenance而非冒充native写出。每次实际actor q/dq列、I历史时序、P输出、正确/legacy公式及原生按名称下发目标独立数值校验通过。A00全部物理数组与历史可见录像逐值相同。
- Native四组均exit0，前三组outerexit1忠实记录跌倒，A11outerexit0。无short-read/EPERM/capture错误，双encoder均0；每路分别60/27/69/201帧、50Hz，236/104/272/800物理子步，无额外physicsstep。所有原始及合成视频完整解码，实际画面已检查。A01在末段横向偏移并部分离开固定第三人称镜头，不称全程可见全身；机器人RGB与数值记录仍完整。
- [录像包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/joint-order-comparison.q737Gdqm/video_delivery)包含八个原始视频、四组同步原速与0.25x慢放和查看图。短组终止后明确标注FALL/LAST FRAME HELD并保持最后实录帧，不伪造继续物理。此新包已在服务器生成并检查，尚未确认复制到用户Mac；不要与此前已交付的20261121历史包混淆。
- [最终同步指标报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/joint-order-comparison.q737Gdqm/final_joint_order_analysis_v2.md)及[JSON](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/joint-order-comparison.q737Gdqm/final_joint_order_analysis_v2.json)的all-four与全部校验均通过。比较同一组对的共同时间窗，使用call前同步状态对同call future0（tick0取initial，后续取4*t−1），不将+20ms的post-tick量当同步误差。输出已修正时，加入输入修正（A01→A11，68次共同调用）root RMSE从0.802528降至0.045385m，named14位置RMSE从0.804877降至0.053260m；输入已修正时，加入输出修正（A10→A11，26次）root RMSE从0.266694降至0.045576m。单边修复对另一边仍错误的分支未改善这些共同窗误差。早期v1报告保留其明确标注的post-tick对offset0统计，最终比较采用同步v2，不混用二者。
- **结论边界：** 在本次固定初态，任一侧保持错误均失败，两侧同时修复通过4秒窗；因此位置/速度输入顺序确实是需要修复的问题，但输出解释也必须同步修正，不能归因为“只改q/dq就够了”。单组n=1、固定执行顺序，不宣称统计显著或所有历史失败的唯一根因。四组model_requests均0，4秒后未继续观察；不是长期稳定、完整搬箱、独立手跟随/mimic动力学或高层模型闭环成功，也不能由此证明10kg质量异常和早期接触线索无影响。

## 2026-11-22 首次正式任务入口与录像中止

- 按修订批准计划，官方任务参考直接接受；runtime按本次CompiledTask生成内存阶段切片，unknown足端标签不阻止注册。新增真正`--debug-only`、独立仿真落架几何结果、fast/slow和模型调度计数。模型proposal与真正手部进入分离；同源切段继承非identity世界锚；同ID的HOLD不rewind；最终观察可由模型选择已有真实NAS hold的内存派生`post_release_wait`，不是冻结退手末帧，也不宣称持物恢复能力。相应短接口检查通过，尚不等于物理全流程通过。
- 实际从正式`atlas run`入口启动seed17单集，经新鲜TaskCompiler后进入原场景及真实控制录像。[本次输出](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261122-first)保留原始记录。启动前Corplink为inactive/dead/MainPID0；本次代码/config/资产hash在进程退出后保持一致。
- 实际查看首帧发现第三人称被仓库几何遮挡，因此协调器对自己启动的native子进程发送SIGINT结束这次有缺陷的录像。Kit退出0并跳过Python结束路径，未留下capture manifest、EpisodeResult、实际模型计数或独立几何结果；outer退出1。不能由native0宣称成功，也不能推测具体模型动作或把null当model_requests0。
- 两路MP4随后由外部进程恢复并**全量解码通过**，各2137帧/50Hz，编码时长42.74s，编码PTS0–42.72s。抽查0/100/600/1200/1800/2136帧：机器人视角一直可见红桌和箱体；第三人称样本均遮挡。没有已验证的完整全身任务视频或搬运成功。末尾可能存在未记录的部分子步，因缺capture manifest不能独立核实native最终状态。详见[恢复报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261122-first/recovery_report.json)。原supervisor的video_verification_successful=true来自空manifest列表，非真正视频校验；恢复报告明确纠正，原文件不改写。
- 另一个已定位的封装问题：generic entry错误复用静止startup速度上限；官方reach首帧已有left_wrist_roll速度−17.2006339rad/s和wrist角速度24.5742194rad/s。两秒全局Hermite将这个端点速度延伸至整个桥，额外产生约6.768rad腕部位置过冲。因此不能只提高阈值放行，也不重新验收官方源。正在修生成桥接本身、第三人称实际视角及协作取消；本次未启动十集正式组，没有改源动作、冻结actor映射或物理参数。

## 2026-11-23 跨参考桥接与录像收尾修复

- generic桥接不再调用静止startup的全局Hermite；改为两个20ms局部端点quintic与1.96s静止到静止的中段，root使用SO(3)，named14位姿仍由同一个冻结tracker的无状态FK生成。四个单调位置包络端点按名字检查真实物理关节范围；中段关节速度/加速度使用解析极值，FK连杆导数为采样检查。只检查新生成桥接，不重新审查官方源动作，也不裁剪PD/action。
- 实际official hold→reach构造及ReferenceManager接续检查通过：桥只发frame1..100，末帧精确等于target frame0，再发target frame1，无重复边界帧。旧6.768rad过冲已不再生成；局部腕切线位置跨度0.344013rad，在物理范围内。其解析连续峰值约26.0074rad/s、3388.73rad/s²，明确不受静止startup的2rad/s、8rad/s²限制；这是高速源端点的局部接入构造，**不是动力学跟踪通过**。
- 官方reach首帧连杆速度来自向前差分；反向FK弦与该字段仍相差约0.627891m/s、4.61385rad/s。保留源端点字段并报告差异，不伪称所有连杆离散C1连续。其他切片可有中心差分，target向前弦差异也仅报告，不加官方动作准入门槛。
- startup函数和两秒参数保持；修改前后各200次真实CPU actor／假物理状态检查输出逐字一致。compileall、六项dispatcher假检查、命名物理范围复制/排序/手排除和composition注入检查通过；这些均非新的Isaac证据。
- tmp录像器使用历史可见preview0的eye/target及960×540、18mm/36mm相机，平移跟随机器人；新任务实际视野仍需检查。新增cancel-file→同一Event→真实EpisodeResult返回→编码/manifest收尾，假生命周期检查通过。回调绑定各自episode、锁内冻结结果，八个迟到并发回调检查通过；移除逐帧元数据列表，保留计数和首末。空/缺manifest、缺流或capture错误不能报视频验证成功。上一轮遮挡视频和恢复报告不改写。
- 当时尚未取得第二次任务结果；后续实际运行见下节。十集正式组仍未执行，不改为独立站立验证。

## 2026-11-23 第二次完整debug、录像交付与模型封装阻塞

- [第二次正式debug](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-second)使用seed17、derived11400714785074694806，新鲜TaskCompiler后进入原场景。native退出0、outer退出1，实际15000控制tick/300秒后以`control tick limit reached (15000)`结束，始终OBSERVE。2980次worker job提交全部报错，不等于2980次网络请求；动作激活/拒绝均0，fast更新/replay与slow提出/暂存/激活均0。独立几何评估完成且false。没有报告新的跌倒，但也没有进入任务参考桥接或搬箱；不能将意外空等改称新的独立hold验证。
- 双路完整15001帧/50Hz，PTS0–300秒，时长300.020秒，全部解码通过。没有capture errors、额外physics step或代码/config输入hash变化。本次自然收尾，没有发送SIGINT或触发cancel-file。实际检查8个采样时点：第三人称可见机器人头脚、桌箱，没有上一轮墙体遮挡；机器人视角末尾箱体出画。并非逐帧语义可见性检查。[5文件视频包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-second/video_delivery)含两原片、原速并排版、验证JSON和说明，已实际复制到用户Mac Downloads中的atlas_full_task_debug_20261123_second。
- 历史worker具体错误未保存，不能断言2980次都同因。使用真实正式目录与本轮phase、fixture状态/RGB重建后，明确复现VlmAgent自设32,000字符上限在客户端调用前拒绝：context追加帧元数据前28608字符，其中catalog23220；client_calls=0、progress=[]。原错误随后被ticklimit覆盖。现在显式规划元数据不再传任意导入注释/路径/数组，但保留所有目录条目；它是GT/内部信息隔离，不是迁就字符预算。新增`last_model_error`进入EpisodeResult，不可重试配置/输入错误明确终止，不再反复提交同一不可能成功的job。

## 2026-11-23 删除全部模型用量限制

- 用户明确纠正：直接删除32,000字符以及其余所有模型用量上限，而不是压缩输入或提高数值。现已从VlmAgent、ModelClient、Responses、在线dispatcher/handler/runtime、离线公开API/CLI、DemoReader和SAM3路径删除字符/token/媒体帧字节/轮次/请求时长限额。删除`--compile-timeout`及旧budget参数，不用大数或infinity替代。模型/感知worker提交`timeout=None`，urllib明确`timeout=None`，请求不含`max_output_tokens`，响应JSON/SSE无总字节上限。
- 原生续接以opaque弱引用handle按会话生命周期保留，不再按32条淘汰，也不向公共输出泄露reasoning。DemoReader不再限制源帧数/时长、图像尺寸、单读帧数或probe/decode时长；模型工具显式选择正整数`count`，仅受源区间实际帧数限制。所有任务短语、实体/参考ID、动作理由、SAM3 query文本的任意长度限制已删。SAM3摘要返回全部检测、使用全部有效深度像素，不做12实例/2048点截断。
- 保留来源授权/schema、真实观测新鲜度、箱体支撑→释放规则、物理动作范围、并发背压、内存replay/显示摘要，以及非模型的确定性FK/IK进程IPC防护。按采样时刻保留所有仍新鲜的在线帧，不再固定16帧。单次网络失败上抛，不加入无限自动重试。第三方模型/服务自身容量不被修改。显式取消/应用关闭仍可终止阻塞worker，不能声称urllib阻塞读可在同线程立即取消。
- [定向本地检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/model_usage_removal_check.json)全部通过：42,000字符context/tool result、140累计图像块/62,072,920字节、7次响应；JSON/SSE各8.1MB内容；40轮原生continuation及会话释放后缓存0。真实spawn假客户端用完整正式目录+40,000额外字符/24帧完成review→planner；fatal透传/终止/错误保存、过期证据拒绝通过。离线spawn读取真实官方视频，24初始帧+6次各20帧=144帧，经假模型生成有效七阶段；运行中阻塞客户端的父进程取消通过。SAM3几何fixture70实例×3072有效点和4000字符query通过。初次脚本自身误用session.episode而非episode_id导致fixture失败，修正后上述检查全部通过；没有为此修改生产逻辑。
- 项目compileall、CLI help/status通过，status只报告本地presence，不是任务ready。用精确配置服务/模型执行新生产`atlas demo compile`，**exit0、stderr为空，返回有效七阶段**：[真实结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/no-usage-cap-compile.nqoNll/compiled.json)。本次边界为reach0–2.2、contact2.2–4.58、lift4.58–5.38、carry5.38–10.84、place10.84–20.8、release20.8–21.58、retreat21.58–22.7秒，均源自官方测量参考。它证明修改后的生产编译路径可用，不是在线相机任务决策、SAM3实测或新Isaac物理结果。去限修复完成时尚未启动新Isaac；随后第三次实际全流程结果见下节，十集main仍未运行。

## 2026-11-23 第三次完整debug：真实模型已响应，任务仍未推进

- 用户要求再次执行完整流程，按同一正式入口及临时双路录像包装器启动[第三次debug](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third)。启动前普通检查Corplink为inactive/dead/MainPID0，没有旧Isaac运行；运行中没有编辑代码/config/资产/依赖。新鲜TaskCompiler后进入原场景，seed17、derived11400714785074694806，冻结actor正确映射、两秒startup及原物理参数不变。
- [实际结果](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third/debug/capture_manifest.json#L2812)为15000控制tick/300秒，native0、outer1，success=false、final OBSERVE，原因`control tick limit reached (15000)`。单个pickup attempt失败；独立几何评估完成且false。fast model/actor更新、replay、slow提出/暂存/激活均0，没有任务动作激活或世界保持retry，不是新的跌倒报告或成功的搬运测试。十集正式组未启动。
- 本次计数为39次worker提交、1次model error、37次action rejection、0次activation。与第二次全部本地报错不同，实际保存的有界事件包含OutcomeReviewer/OnlinePlanner的真实request IDs、complete响应和经schema验证的proposal；后段模型反复选择observe，说明箱子不可见、clearance未知。有效proposal不等于已通过父进程实时验证或动作执行，39也不等于网络API调用总数。
- `last_model_error`保存为`RuntimeError: model client failed: ResponsesClientError`，没有HTTP状态或传输原因，不能推定鉴权/限流/断网。最近32条公共事件不是完整job历史，不能把未保存的全部拒绝原因补写为已观测事实。后续只读分析需明确代码路径推断与实际记录的边界。
- 原片两路各15001帧/50Hz，PTS0..300秒，容器时长300.020秒，均已完整解码且stderr空；capture errors=[]、额外physics steps=0、输入hash前后相同。自然到达tick上限收尾，未发送SIGINT或触发CANCEL。首尾图片均实际查看：第三人称头脚、桌子与箱子可见；机器人末帧只见桌边/场景，目标箱已出画。随后完整原速并排版也已全解码通过，三个视频逐帧PTS均严格等于index/50、最大网格误差0。实际抽查0/100/1500/4500/7500/11000/14999/15000帧：第三人称头脚/桌箱都在画面中，机器人220秒样本仍有极小边缘箱体残片，240秒及末段无可辨认箱体；早期箱子明确可见。这是抽查，不是逐帧视野保证。[5文件包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third/video_delivery)已实际复制到用户Mac Downloads中的atlas_full_task_debug_20261123_third。打包脚本首次抽帧因FFmpeg4.4无`-fps_mode`而失败，编码/全解码/PTS此前均已通过；仅改临时抽帧为`-vsync 0`后成功，无重跑Isaac或覆盖原片。
- [只读分析](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-third/failure_analysis.md)确认父进程在串行review/planner均返回后，以当前仿真时间按2秒证据时效重验提交时快照。近期快照前进约6.5–7秒，与返回后过期高度一致，但每次交付时刻/拒绝文本没有保存，不能断言37次均已实证为过期。另一个独立问题是当前observe没有改变视角/建立实测clearance的操作，后段模型反复observe即使被接受也不保证改善信息。这里关于“活体快照刷新/临近执行确认”的原建议已被用户随后明确要求覆盖：取消年龄及本地语义动作门控，不增加二次确认。后续实现见下节；仍不暂停物理、不冻结帧补录像、不改时间戳/用量配额/关节映射/质量/碰撞/gain，尚未再次启动任务。

## 2026-11-23 按用户要求取消模型动作准入门控

- 用户已批准执行该修复，明确接受旧动作并取消本地门控。parser删除年龄参数；dispatcher从接纳、排队、commit到activation不再重审年龄/本地语义；单帧可规划、五tick采集和两秒滚动缓存保留，提交来源不随缓存淘汰失效。没有提高阈值、改时间戳、增加确认请求或恢复模型用量限额。
- reviewer/refiner/scorer的普通调用/格式失败只记辅助错误，planner继续；父进程先验证decision，再按原job上下文独立处理review/revision，最后执行动作。真实媒体授权、来源/context/schema错误及显式取消保留。worker关闭事件已传到handler及VlmAgent，阻塞客户端仍用进程退出兜底。
- 删除抓握/支持/释放/完成谓词前置、25 HOLD tick、stage/hand配对、同reference阶段限制和参考support/successor/safe-stop资格；导航仅提供事实、不替模型choose。CLOSE/RELEASE可带合法平滑TCP偏移。retry删除次数配额、不要求hold，保留世界/当前手命令/history；已开始entry先连续完成再切换attempt。旧固定TaskExecutor未接入生产，也未顺带重写。当时仍沿用metadata terminal hold，且无后继耗尽会失败；**这两项历史行为已由2026-11-24持续末姿态闭环等待修复替代，不能恢复。**
- 结果区分`actions_accepted / actions_activated / actions_rejected`、辅助错误及最后分类错误；`model_declared_finish`和兼容`success`仅表示模型宣告，独立仿真评估另列。新fixture确认模型finish=true与独立geometry=false可同时如实保留。
- **最终定向检查通过：** [汇总报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/action_admission_final_check.json)；[parser/worker报告](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/model_result_admission_check.json)使用真实seq35–38各21帧ID/原时间与合成unknown标签（不是恢复的历史语义），覆盖旧来源、单帧、辅助失败、伪造输入拒绝、spawn关闭信号和阻塞退出。[调度检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/dispatcher_action_admission_check.py)十组通过，包含超过10秒的来源到实际激活、实际参考source推进后重建桥接、背压、observe非运动、0 HOLD tick、带offset释放/退手、12次retry、entry中retry、同包revision与真实执行错误。[runtime检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/runtime_action_admission_check.py)通过。[参考检查](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/action-admission-reference-check/report.json)核对真实目录、unknown支撑/无图、官方reach→contact连续性、等待SE(2)不变和17项stage枚举。
- 现有worker watchdog与启动entry/命名布局诊断复跑通过，后者运行200次真实冻结CPU actor，但状态/物理均为fixture；不是200tick新Isaac证据。自有代码compileall、CLI help/run help/status/catalog通过，CLI无`--max-attempts`。status只报presence；当前诊断shell未导出API变量，且第二阶段GVHMR/SMPL-X资源仍缺，不冒充完整ready。
- 对改动前snapshot逐文件比较：actor/P-I映射、Isaac/手部适配器、learning、机器人/场景配置、startup/通用插值构建器、TCP编辑器、离线编译器及Responses transport均未变。差异空白检查通过。**上述定向修复检查未调用真实API、未启动Isaac/CUDA、未修改源轨迹或等待yaw。** 用户随后要求实际运行，第四次原场景debug与完整双路录像结果见下一节；完整任务仍未成功，不增设独立长hold/手验证前置。

## 2026-11-23 第四次完整debug：模型动作已激活，reach中跌倒

- 用户明确要求“运行原场景全流程并录制完整视频”。[本次输出](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/recording)沿正式`atlas run --debug-only`，seed17、派生11400714785074694806、最多15000tick；真实新鲜编译成功，七阶段reach切片为0–2.3秒。启动前Corplink inactive/dead/MainPID0，无旧Isaac；DISPLAY=:1、EULA和配置服务沿用授权。只运行一集，没有扩为main；控制、P/I映射、冻结ScaleBFM、原场景、物理和等待yaw均未改，监测输入hash前后相同。
- **实际失败结果：815tick / 16.30秒，reason=fall、final BIMANUAL_REACH，native0/outer1。** [EpisodeResult](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/recording/debug/capture_manifest.json#L769-L825)中accepted1、activated1、rejected0，model_errors0、auxiliary_errors0，最后错误均null。模型宣告完成=false，独立geometry评估完成且false。单个pickup attempt因fall失败，没有搬运/放置/释放/退手成功。
- 真实planner明确选择`execute/reach/preshape`，引用frame91/96/101的原始1.82/1.92/2.02秒。保存状态在tick636报告跨参考entry，tick736报告官方reach/preshape，tick815跌倒；约12.72/14.72/16.30秒是录像定位，不是精确5ms子步边界。状态每五loop采样，不能推算确切reach零帧或用来源至激活差值充当API时延。可以确认旧来源没有阻止实际执行，通用entry实际交接到了任务参考，失败不再是本次零激活/证据过期拒绝。
- worker提交2次，不等于API调用数。第一job的reviewer/planner均有真实完成响应；第二job的reviewer已开始但终止前没有完成记录。快学习增量model_updates8、actor_updates4、replay64、snapshot_version2；adopted_actor_version0。训练计数在dispatch后读取，不能证明所有更新在跌倒前发生；新快照没有被执行侧采用，冻结ScaleBFM未训练。slow提出/暂存/激活均0、retry0，不把后台训练当成改善效果或完整机制通过。
- 双路原片及原速并排版各816帧/50fps，PTS0..16.30秒、容器16.32秒；三者全解码exit0、stderr空，每帧PTS=index/50、最大误差0。capture errors空、额外physics step0，没有CANCEL/SIGINT。首尾PNG及12个时刻已实际查看：第三人称样本包含机器人/桌/箱和最终翻倒，机器人早期箱子明确可见、末帧已翻转。是抽样视野，不是逐帧接触保证；没有裁剪模型等待/失败，也未冻结末帧补满300秒。[五文件录像包](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/video_delivery)已复制到Mac Downloads中的atlas_full_task_debug_20261123_fourth，三个Mac视频SHA-256全部匹配；[交付凭据](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/delivery_receipt.json)。
- [结果分析](/home/sia_luo/Project/agentic_robotics/tmp/diagnostics/full-task-debug-20261123-fourth/failure_analysis.md)区分真实事件与缺失诊断。日志没有short-read/EPERM/Traceback或PhysX/articulation/mimic Error匹配；已知NVML、NGX/OptiX、场景MDL仍存在，不是已证实跌倒原因。本次没有保存完整参考/actor输入/PD目标/接触数值序列，不能仅从翻倒画面指定根因。运行后只做录像后处理与文档记录，没有新物理启动或生产修补。后续针对当前reach失稳定位，不恢复门控、不回滚正确映射、不盲调物理或增设独立hold前置。

## 剩余工程工作

用户已批准实验计划并授权 EULA 接受，准备工作正在执行，不需要重复批准同一计划。

1. 旧正式机器人USD、原任务场景、51 joints/82 bodies及实测RGB-D已经生产launcher检查通过；新官方身体＋Revo2正式USD也已生成、静态重开并切换配置，其74刚体静态计数不与旧82 bodies运行证据混用。不再把“生成正式USD”或“场景从未初始化”列为当前阻塞。直接推进参考与闭环控制，不再为启动性能单独重启检查；保留已观察到的长启动时间。原始材质闭包问题仅在出现具体执行/感知影响时处理，不猜测慢因，不把材质日志清零、15项空visual或NVML告警恢复为前置条件。
2. 离线去限接线及一次真实生产CLI编译已完成，详见上文七阶段结果；不是待修预算或API连通问题。后续保留无默认总时长/累计媒体/工具轮数限制、来源与输出校验、可取消能力；不代填阶段、不把unknown改为成功、不更换服务/模型、不另建协议桥。
3. 七段正式阶段参考已落地并覆盖全部1135帧，配置基础catalog有一个初始等待hold。2026-11-22用户明确接受官方HumanoidArena数据为可用参考，取消足端support、低运动/循环筛查和完整stop/exit图重新验收前置。正式runtime已新增按本次真实CompiledTask和正式全源映射构建内存阶段catalog的接线，保留unknown，不伪造contact；配置基础catalog与runtime任务catalog应区分。继续修本项目调度/过渡/等待封装，不以源动作资格审查拖延实际任务。Dex3原始手指/二值动作不直接驱动Revo2；官方参考可用不等于当前箱体抓握/支持/释放已确认，仍由模型依据实际观测判断。
4. 将已取得的原场景同帧RGB-D真正接入可选几何/SAM3工具与模型事件链。历史3tick目标拒绝、32/35/52tick旧资产跌倒和59tick新资产跌倒均保留，不改写成成功。2026-11-22已完成actor关节顺序生产修复及四组实际对照，A11首次通过200tick/4s（2sentry＋100tick hold），其他三组仍跌倒；短程身体跟踪阻塞取得实际突破，不再记为“从未完成entry/200tick”。但长时和不同动作链的稳定性尚未验证，model_requests仍0；用户随后明确要求保持正确映射，现有验证足以转入ATLAS全流程，不把延长hold/独立底座或手跟随测试作为前置。下一步沿正式入口验证真实参考链、模型/RGB-D、fast/slow与世界保持retry，针对具体端到端阻塞修通，不盲调质量/碰撞/gain或重复错误顺序组。不把有界hold通过称为独立手跟随/抓握/完整ATLAS成功。
5. 完整运行一个独立调试episode，再用新application/learner和初始CompiledTask运行十个连续episode，记录实际fast/slow、世界保持retry、支持→释放→退手→稳定观察结果。没有触发的机制、独立物理结果未评估和失败均分别报告。没有真机部署授权。
