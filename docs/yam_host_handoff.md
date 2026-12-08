# YAM 新主机交接 · 2026-12-08

从 `main` 接手。目标是用两只 YAM Ultra 2、linear_4310 夹爪和两台腕部 D405 完成同一个双臂任务，采集 **50 条合格示教**，用 Flash ALOHA 训练一个新策略，再在同一任务上做闭环推理。

**当前接力点是新机硬件验收。** 新主机已部署。旧机已跑通手动双臂示教、双腕 RGB 录制、发布、读取和轨迹回放；当时使用 USB2 和放宽的时序阈值。新机 USB3 带载结果、50 条正式数据、YAM 训练 checkpoint 和自主任务成功率都待产出。[旧机验证范围](validation/2026-11-25-yam.md)

## 第一天：跑通新主机

1. 在 Linux 桌面终端克隆仓库，记录版本。按[安装与设备映射指南](yam_quickstart.md)第 1、2 节安装系统依赖和 uv，再运行以下仓库脚本。数采环境是 `.venv-yam`。

   ```bash
   git clone https://github.com/Hzzzzs/flash-aloha_YAM.git
   cd flash-aloha_YAM
   git rev-parse HEAD
   bash scripts/setup_yam.sh
   bash scripts/check_yam.sh
   ```

2. 用 `lsusb -t` 分别确认**两台 D405 所在设备行**均为 5000M 或更高；再核对两路彩色节点及其左右画面。将映射填入本机的 `config/yam-local.env`。两个 USB-CAN 独立检查左右身份，`can_left` 和 `can_right` 均须 UP、1 Mbit/s。同一套臂换电脑沿用电机已有零位；若重力支撑有异常，先对照[重力诊断](yam_gravity_tests.md)。已知右臂大幅前伸时可能下坠，先将协作区布置在两臂都可稳定到达的范围内。

3. 从仓库根目录启动相机测试。用本机磁盘的独立目录留存每轮记录，之后在每个新终端重新载入这些环境设置。下例显式开启正式时序阈值，帧龄是画面相对本次状态采样的延迟，偏差是两路画面的时间差。

   ```bash
   source config/yam-local.env
   export FLASH_ALOHA_DATA_DIR="$HOME/yam-runs/commissioning/data"
   export FLASH_ALOHA_LOG_DIR="$HOME/yam-runs/commissioning/logs"
   export CAMERA_MAX_AGE_MS=80 CAMERA_MAX_SKEW_MS=50
   bash scripts/collect_yam.sh --camera-only --duration 60
   ```

   验收双路 RGB 均为 640×480，整分钟约 1800 行、实测约 30 Hz。查看本次会话的 rate.json、原始 manifest 和相机日志，核对帧引用、丢帧和超时。链路显示 USB3 后仍要通过此带载检查。

4. 操作员托稳双臂、给夹爪标定留出空间，再运行 `bash scripts/collect_yam.sh --duration 60`。手动开闭夹爪。按 `1` 开始/停止，复位物体并让开路径后按 `r`，双臂会主动移到首帧；再按 `1` 回放，回到菜单按 `1` 保存。用终端打印的发布路径执行 `.venv-yam/bin/python scripts/inspect_yam_episode.py <实际episode路径>`。连续做 3 次完整流程，逐轮记录成功、失败及原因；三轮均能保存、读取、回放后进入正式采集。早停允许少于 1800 行。

## 首个任务与 50 条数据

建议选 **左手递软块、右手接过并放入浅盒**。在桌面标记左侧拾取区、中央交接区和右侧盒位。选两只夹爪可分别夹住一端、腕部画面能看到接触点的物块。左臂拾起并送到中央，右臂抓稳后左臂松开，右臂把物块放进盒中并松开。成功标准为物块经双臂交接后留在盒内、双爪已释放、全程无人工重摆或掉落。先用调试轮确认这个任务在当前握把、相机视角和工作范围内可重复完成。

- 正式开录前把上述两个存储环境变量分别切换到新的 `$HOME/yam-runs/handoff50/data` 和 `$HOME/yam-runs/handoff50/logs`。保持相机顺序、起始姿态、夹爪控制方式和 80/50 ms 阈值一致。若选择[松手张开或助力](yam_gripper_friction.md)，先在调试轮验证接力时机，固定两侧参数并随数据归档。
- 每轮录一条完整动作，完成后及时停录。分 5 批，每批留 10 条合格示教；在标记区内小幅改变起始位置，每批覆盖这些变化。掉落、漏交接、错画面、身份颠倒、时序超限或未发布均不计入 50。留存失败原因，单列回放结果。
- 建一份**本地**清单，每条记批次、初始位置、session、发布路径、任务结果、实测 Hz、帧龄/偏差、检查结果和数据划分。现有手动入口写入的 task_name 是 `hand_guided_check`；用独立目录和清单标识正式任务。每条执行 inspect，首/中/末图像抽查以外还要查看完整交接过程，确认左右相机方向和成功标签。
- 数据集根下同时保存 `yam_bimanual_30hz/data/<session>/` 和 `episode_XXXXX.zarr/`。后者引用前者的视频和状态；换盘后用原生 Episode 读取复查。备份数据、日志与清单到实验存储，GitHub 只维护代码与说明。

## 用 Flash ALOHA 训练第一个 ACT 策略

首条复现路线选仓库原生双臂 ACT。采满 50 条前，先用少量新机数据验证训练加载和一步参数更新，避免采完才发现训练输入不匹配。

1. **建 YAM 任务配置**。从 [bimanual.yaml](../src/config/tasks/bimanual.yaml) 派生 `src/config/tasks/yam_handoff.yaml`，将任务名设为 `yam_handoff`。在 [task_config.py](../src/config/task_config.py) 增加 YAM 类型及双臂配置校验。现有解析器只接受 ARX。用 `robot.type: yam`、两侧型号 `yam_ultra_2`、30 Hz、按顺序 `video_left, video_right`。观测采用 qpos，监督目标为同一行绝对 action，两者都是 14 维（左六关节 rad + 开度 0–1，再右侧同序）。训练使用管线已有的图像颜色转换、尺寸和归一化。[数据读取契约](raw_training.md)
2. **建训练环境与配方**。单独使用仓库的 `pyproject.toml`、`uv.lock` 和训练环境 `.venv`，从仓库根运行 `uv sync --frozen --extra dev` 建立训练环境，用 `.venv/bin/python -c "import torch; print(torch.cuda.is_available(), torch.cuda.is_bf16_supported())"` 检查 CUDA 与 bf16 支持。从 [bimanual_act.yaml](../src/config/training/bimanual_act.yaml) 派生 `yam_handoff_act.yaml` 并关联新任务；以 30 步约 1 秒作为首轮动作块长度。按显存选择 batch size，记录配置、种子、训练步数、数据清单及 Git 提交。这里的“从头”指不加载已有机器人策略 checkpoint；原生训练器要求视觉骨干用 ImageNet 权重初始化。[训练器说明](../src/config/training/README.md)
3. **锁定划分**。建议 45 条训练、5 条验证，以完整 episode 为单位，固定并保存实际 session 名单。当前 loader 在主目录按排序后的 episode 路径切分，可设置 `data.train_ratio: 0.9`；默认值 1.0 会用全部数据训练。检查发现的路径与清单一一对应，并将训练配方的 `data.stats_dir` 指向只含上述 45 条训练 episode 的目录，核对实际统计路径。原生读取器会递归发现 raw，避免把调试集和正式集放在同一个训练根目录。[训练数据实现](../src/policy/training_utils.py)
4. **训练验收**。先检查双路图像、14 维输入/目标、时间顺序和归一化，再跑一个 batch 的前向、反向和优化器更新。以下命令供上述新配置完成后使用：

   ```bash
   .venv/bin/python scripts/config/check_training_config.py --training-config yam_handoff_act
   .venv/bin/python scripts/policy/imitate_episodes_train.py --training-config yam_handoff_act
   ```

   正式训练后归档 checkpoint、`all_configs.json`、归一化统计、训练/验证 loss 和复现命令；从干净进程重载 checkpoint 并对保留 episode 预测动作。关节误差按角度、夹爪按开度百分点分别统计。

## 从离线预测到双臂闭环

[现有 direct 推理入口](../src/inference/inference_direct.py) 会校验 ARX 类型、创建 L5 控制器并回零。**YAM 实机推理入口是待实现项**。复用 [YAM 后端](../src/hardware/backends/yam.py) 和 [标准观测](../src/contracts/standard_capture.py)，按 checkpoint 中的相机顺序、图像预处理、归一化与 30 Hz 动作契约消费预测。接入已有的命令过期保护、反馈健康检查与阻尼退出。[推理契约](collection_inference_contracts.md)

先做离线推理，再做只读实时观测的预测检查，核对左右顺序、关节单位、夹爪范围、首个目标与实测姿态的差距，以及一个动作块的推理耗时。通过后才由现场操作员启动实机闭环。建议用未参与训练的初始摆放做 10 次自主交接，逐次记录交接、落盒、掉落和人工干预。报告成功数/总次数，同时给出数据版本、checkpoint 和推理设置。**训练 loss、轨迹回放和自主任务成功率各自单独报告。**
