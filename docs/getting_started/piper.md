# PEAR 接入双臂 AgileX Piper

适用范围为 Linux 工作站、两台固件 `S-V1.8-8` 的 Piper 从臂、AGX 平行夹爪和三台 RealSense。PEAR 的 station 环境直接运行 SDK，无需启动 ROS。当前接入已经过软件仿真和虚拟 CAN 测试。实机还需核验线缆、底座几何、急停、伺服行为、三路相机和独立定位精度。

## 在已配置的工作站启动

**直接运行会使能双臂、打开夹爪并回零。** 确认夹爪空载、路径和线缆净空、人员在范围外、急停有人值守后执行。

```bash
# 在 PEAR 仓库根目录执行
./start-piper
```

脚本自动使用本目录的 `piper_station.yaml` 和 `.station/envs/station`，不需要激活环境、启动另一个终端或手动执行 Home。在当前终端查看驱动、恢复、Home 和 GUI 的启动消息。回零成功后打开终端打印的登录地址。执行 `./start-piper --status` 只读查看服务，不触发使能或运动。

新服务监测时，`unowned` 表示该臂已使能，服务还没有接管它。启动命令取得控制权后，会复用 CAN/J 模式下六轴和夹爪全部使能的手臂。仅一侧已使能时，程序只使能另一侧。接管以实时反馈为准，不继承上次进程的目标。仅启动监测服务或查询状态不会发出运动指令。若上次运行中断，先排查原因并确认工作区安全，避免其他控制器同时发指令。

如果启动停在 `Recovering left arm` 或 `Recovering right arm`，先看前台输出。肩腕间距报错中的 `model gap` 根据报错当时的关节读数计算，不能据此确认实物接触。后续状态查询显示的是查询时的位置。

**按 Ctrl+C 退出时不会发送失能指令，电机可能仍带力矩。** 前台会请求停止运动、释放控制权并关闭 GUI。若硬件服务由本次启动创建，前台退出时（包括启动失败）会一并结束该服务，释放 CAN 连接和设备锁，不检查电机使能状态。服务退出后监测结束，`OFFLINE` 只表示服务不可用，无法据此确认电机失能。启动前已有的服务继续运行。Ctrl+Z 会被脚本忽略，避免 GUI 挂起后继续占用端口。

本机的配置和测量表保存在仓库根目录，任务记录在 `.station/runs/piper/tasks/`，环境、历史记录和现场配置均不提交到 Git。全新工作站先按下文安装、配置。

**Home 是两臂各六轴全零、夹爪全开。** 接管后先保持实测位置。可以在控制台确认 Home，或在显式启动时一次批准恢复、使能和回零。任务可以从任意已稳定的 `READY` 位姿开始。模型首帧使用实测关节位置和夹爪开度。

**释放控制权后电机可能仍带电。** 独立进程持有两条 CAN 和锁。仅关闭浏览器、模型超时、暂停或任务结束时，硬件服务继续运行。工作站掉电、服务崩溃、USB 故障或 [SocketCAN bus-off](https://docs.kernel.org/networking/can.html) 仍能中断通信。通信中断时软件无法保证制动或维持力矩。界面上的停止是软件请求，现场需要独立于工作站的急停和安全支撑。

## 录像与复盘

PiPER 默认启用 `compact_recordings: true`。每段仍保存三路 640×480、30 帧/秒的相机录像和逐帧时间线。相机录像与纯动作视频采用 H.264 CRF 25 有损压缩。单段和跨段合并都只在有运动时生成 `motion.mp4`，不再自动生成 `full.mp4`。没有运动的片段仍保留相机录像。

如需恢复原有录制方式，在站点 YAML 顶层设置 `compact_recordings: false`。设置在下次启动控制台后对新录制的片段生效。

### 导出复盘

在仓库根目录运行以下命令。需要 Python 3.10 或更高版本和带 libx264 的 FFmpeg。请指定一个新目录。

```bash
python3 scripts/piper_report.py runs/piper-review
```

脚本默认读取 `.station/runs/piper/tasks/`，也可用 `--tasks` 指定其他任务目录。它导出所有已保存且有轮次记录的片段，优先使用已有的 `full.mp4`，否则从三路相机录像合成视频。没有轮次或缺少必要视频的片段会被跳过。原始任务目录保持不变。

打开 `runs/piper-review/index.html` 即可离线回放，也可将同名 ZIP 解压后打开。分享前请核对视频、任务指令和 `turns.csv` 中的执行记录。

## 安装与离线验证

在 PEAR 仓库根目录使用干净的终端。避免混入其他 Python、ROS 和动态库路径。已有 station 环境可跳过创建环境的命令。后面的变量适用于同一终端。

```bash
export WORK_DIR="$PWD/.station"
unset PYTHONPATH LD_LIBRARY_PATH
bash scripts/install.sh station
export PATH="$WORK_DIR/envs/station/bin:$PATH"
PIPER=pear/deploy/station/control/robots/piper
SIM="$PIPER/simulated.yaml"
```

纯仿真无需安装 pyAgxArm。实机接入另运行以下安装脚本。脚本从 [pyAgxArm 固定提交](https://github.com/agilexrobotics/pyAgxArm/tree/d90e234ba8e408cfa964b38aa9120b3131fc9f85) 建立独立工作副本，应用 [固件 FPS 和反馈帧快照补丁](../../scripts/install/piper/pyagxarm-firmware-fps.patch)，只在 station 虚拟环境安装 SDK。可把 `PIPER_SDK_REMOTE` 指向含该提交的本地 Git 仓库。安装末尾会用 SDK 自带的模拟从臂在内存总线上测试收发、错误传播及过期反馈。

```bash
bash scripts/install/piper/install.sh
```

真实服务在打开总线前检查 SDK 是否可导入并具备反馈帧快照补丁，连接后核对两臂实测固件版本。旧环境需要重新执行上述安装脚本并重启服务，确保反馈帧和时间戳一起更新。标准安装不修改内核参数、系统依赖和网络接口。

### 模拟验收

[模拟配置](../../pear/deploy/station/control/robots/piper/simulated.yaml) 提供理想关节跟踪、合成图像和示例碰撞几何。以下命令全部使用这个文件。启动相同配置的服务两次会返回已有进程信息。

```bash
pear-station piper check --config "$SIM"
pear-station piper workspace-check --config "$SIM"
pear-station piper snapshot --config "$SIM" --frames 10
pear-station piper service start --config "$SIM"
pear-station piper preflight --config "$SIM"
pear-station piper pose --config "$SIM"
pear-station piper home --config "$SIM" --yes
pear-station piper service status --config "$SIM"
pear-station gui --config "$SIM"
```

在浏览器确认页眉显示 `TEST MODE · SIMULATED`，再试接管、Home 审核、暂停与释放。相机和 Home 可以独立测试。若要执行模型任务，请配置已有的模型服务。示例使用本机 `http://127.0.0.1:8000/v1` 和示例模型名 `served`，需与实际服务一致。脚本模型测试无需推理服务。

先在网页释放控制权，再结束 GUI 进程。显式关闭模拟服务后可以切换到实机配置。

```bash
pear-station piper service stop --config "$SIM" --confirm
python -m pytest -q tests/deploy/station/test_piper_*_in_station.py
```

测试使用临时 Unix 套接字和独立规划进程。可用 `python -m pytest -n 4 --dist=loadfile -q tests/deploy/station` 运行全套 station 回归。浏览器测试还需要该套件支持的浏览器。本仓库的真实模型测试单独启用。

## 查看双臂逆运动学

接管后，工作区相机下方的 **Inverse kinematics** 面板用AgileX 官方 URDF 模型显示实测姿态和夹爪开度。模型请求移动时，橙色十字标记工具末端目标，绿色半透明模型显示通过路径检查的 IK 解。右侧按工作站坐标系显示末端位置和目标位置（厘米），以及实测值与目标之间的位置误差（毫米）和姿态误差（度）。

红色十字表示不可达目标或路径碰撞。查看面板下方的规划拒绝原因和对应轮次。模型重试时，上一次的结果保留到新动作到达。纯夹爪动作只显示实测姿态。

拖动旋转视角，右键拖动平移。滚轮可滚动页面查看下方任务记录，按住 Ctrl 或 ⌘ 再滚动可缩放模型。可选择 **Top**、**Front** 或 **Reset** 切换视角。这些操作只改变显示。模型显示标准夹爪，未绘制额外的相机支架、线缆或碰撞包络。浏览器需要 WebGL 2 才能显示三维场景。

## 站点配置

复制[站点模板](../../pear/deploy/station/control/robots/piper/station.example.yaml)到自己的工作目录。只需复制一次。请勿把模拟几何直接用在工作台上。

```bash
SITE="$PWD/piper_station.yaml"
cp -n "$PIPER/station.example.yaml" "$SITE"
pear-station piper check --config "$SITE"
pear-station piper cameras
```

`check` 读取系统清单，列出 SDK 检查结果和 `motion_blockers`。它不创建 SDK 机械臂。`cameras` 独立枚举实际连接的 RealSense，相机没有接好时可先做几何和驱动验证。

| 设置 | 如何核验 |
| --- | --- |
| `arms.left/right.channel`、`adapter_serial`、`adapter_bus_info` | 示例 `fl`、`fr` 需要与实物核对。优先用两只 USB-CAN 适配器的唯一序列号，按字符串保存。若无唯一序列号，保留 `adapter_serial: null`，把 `check` 返回的完整 `bus_info` 填入 `adapter_bus_info`，包含末尾的接口编号，例如 `1-11.3.1:1.0`。二者都填时必须都匹配。USB 路径只能识别插口，移动接线后须重新核实左右角色。两路均须已配置为 1 Mbps、UP、ERROR-ACTIVE。 |
| `geometry.base_spacing_m` | 两个安装面等高、朝向平行，沿共享 Y 轴量两底座中心距。左侧取正，右侧取负。安装方向、横向以外的偏移或高度不满足假设时先修正几何模型。 |
| `geometry.workspace_z_min_m` | 共享原点在两底座安装面的中点，+X 向前、+Y 向左、+Z 向上。填写相对安装面的台面高度加所需净空，单位米。 |
| `geometry.collision_margin_m` | 本站在 `piper_station.yaml` 中设为 0.002 m（2 mm），用于恢复目标、到位交接、Home 和正常运行时的碰撞检查。未覆盖时机型默认值为 0.003 m。 |
| `geometry.wrist_boxes` | 可按侧选填 `left`、`right`。留空 `{}` 时不检查腕相机、接头和支架与周围物体的碰撞。相机采集和机械臂本体检查照常运行。每侧一个 `[cx, cy, cz, sx, sy, sz]`。前三项为包围盒中心，后三项为正的完整边长，单位米。原点在 link6 法兰，坐标轴随夹爪安装角旋转。包含相机、支架和伸出部件。 |
| `geometry.obstacles` | 每个固定障碍物一个同格式包围盒，使用共享坐标系。覆盖夹具、突出物和可能干涉的支架。 |
| `tcp_z_offset_m`、`flange_roll_offset_rad` | 默认抓取中心位于 link6 的 +Z 方向 142.5 mm。安装补偿是绕法兰 Z 轴转动。改装后需重新核对 TCP、夹爪外形、腕部相机及提示词中的起始朝向。 |
| `joint_offsets` | 按 `q_station = q_sdk + offset` 标定，发送时减回。配置会核对几何和 SDK 的共同可用范围。默认零偏，禁止用它掩盖不一致的机械零点。 |
| `gripper_max_m`、`gripper_force_n` | 默认 0.1 m、1 N。力参数是 SDK 设定，需用实物验证夹持力和反馈特性。 |
| `cameras` | 三路序列号均须核实。覆盖列表时保留完整三项。左腕、俯视、右腕角色为 `left`、`top`、`right`。可设 30/60 FPS，手动增益需要手动曝光。先顺时针旋转 `rotate_deg`，再按旋转后图像裁剪 `crop`。 |
| `models.served.client` | 填模型服务的实际地址和模型名。模型会收到任务说明、相机图像和实测末端状态，只连接获准使用的推理服务。 |

除站点文件外，控制参数见[机型默认值](../../pear/deploy/station/control/robots/piper/config.yaml)。同一服务上的控制客户端需拥有相同的 `control` 和 `robot` 配置。安装尺寸和其他站点参数都在服务启动时读取。更改后需按下文的停机条件退出旧服务，再启动新服务。

### 用毫米记录安装尺寸

几何标定用于确定共享坐标原点和检查机械干涉。它不会改动控制器的编码器零点，也不需要先让机械臂到达 Home。靠近测量前，先确保手臂有可靠支撑并已隔离意外启动风险。不得将手或工具插入肩部和腕部之间。可优先使用安装图纸。

1. 确认两臂底座等高、朝向平行、前后齐平。测量两根第一轴的中心距。两边采用同一安装板和孔位时，可测对应螺孔的中心距。
2. 以底座安装面为 0，向上为正。桌面低 10 mm 时填 `table_z_mm: -10`。将要求的净空另填 `clearance_mm`。例如净空 20 mm 时，保护面在安装面上方 10 mm。这个值决定了可以接近桌面的程度。
3. 腕相机尺寸选填。省略 `wrist_bounds_mm` 或将某侧设为 `null`，标定工具会保留站点已有的包围盒。腕相机随夹爪运动。以每侧 J6 的法兰端面中心为原点，沿指向指尖、夹爪开合和垂直于这两者的方向量到相机、接头、支架及其他凸出件的最远点。按局部坐标填写 `[xmin,xmax,ymin,ymax,zmin,zmax]`。标准夹爪水平朝前时，+X 朝下、+Y 朝左指、+Z 朝指尖。可以用确认覆盖实物的稍大范围，过大会拒绝一部分姿态。线缆可能摆动，要另行确认走线。
4. 固定障碍物用相同的六个边界值，改用两底座中点为原点的共享坐标系。工具会保留站点文件中的既有障碍物，再加入新测量的障碍物。

复制[毫米记录表](../../pear/deploy/station/control/robots/piper/measurements.example.yaml)并补齐数据。命令仅做本地转换和全零 Home 碰撞检查。省略 `--output` 只显示计算结果。指定输出时，在原配置旁创建一个新文件，若已存在则拒绝覆盖。

```bash
SURVEY="$PWD/piper_measurements.yaml"
CANDIDATE="$WORK_DIR/piper_measured.yaml"
cp -n "$PIPER/measurements.example.yaml" "$SURVEY"
# 填好 SURVEY 后执行
pear-station piper calibrate --config "$SITE" --measurements "$SURVEY" --output "$CANDIDATE"
pear-station piper workspace-check --config "$CANDIDATE"
```

复核测量值和现场净空。若旧服务正在运行，先按[释放控制与停机](#释放控制与停机)使用原配置停机，确认已退出。再用通过检查的新配置启动监测服务。也可以直接编辑站点 YAML，重新执行 `workspace-check` 后用该文件启动。

```bash
SITE="$CANDIDATE"
pear-station piper service start --config "$SITE"
pear-station piper preflight --config "$SITE"
```

## 实机分级验收

### 先检查，不启动运动

确认使用的是 Piper 工作站，工作区已隔离，有人现场值守并能操作硬件急停。停止其他从臂发布端、示教、回放和 ROS 驱动。先核对左右映射、支撑和物理限位。PEAR 不负责激活、重命名或重启 CAN 接口。

```bash
pear-station piper check --config "$SITE"
pear-station piper workspace-check --config "$SITE"
pear-station piper snapshot --config "$SITE" --frames 90
pear-station piper accuracy-check --side left --config "$SITE"
pear-station piper accuracy-check --side right --config "$SITE"
```

- 清单中 `motion_blockers` 应为空。核对相机采样数和跳号，打开 `snapshot` 返回的 `index`，检查转向、裁剪与左右腕标签。俯视图上方对应 +X，左边对应 +Y。腕部朝下且 yaw 约 1.57 时也按这个方向核对。遮挡、镜像或相机透视偏差需要实际处理。
- `workspace-check` 只做离线探测。它从两侧零位分别验证抬升、向前上方伸展、侧移、降臂和旋转。零位 J2、J3 位于边界，腕部存在奇异性。部分增量预期不可达。先检查 Home 无碰撞，抬升等首步可以规划，拒绝原因符合现场条件。
- 六点 `accuracy-check` 未带 `--yes` 时只生成离线目标。首次接管前应审查完整路径，包括回程。包围盒模型没有感知未知物体、软线缆、操作者或被抓物，也无法预测实际跟踪误差。不能用碰撞检查代替现场净空确认。
- 若六点全部可达，只有末点直接回 Home 会碰到固定支架，可在离线验收中明确指定 `--return-via 2` 等路径点。数字为 1 到 5，表示回程先复访该测点，再回到起点。`return_targets` 按序列出要经过的目标。六个测点和各段回程都要通过相同碰撞检查，回程不重复计分。未指定路径点时保持原来的直接回程。

### 由服务接管总线

```bash
pear-station piper service start --config "$SITE"
pear-station piper service status --config "$SITE"
pear-station piper preflight --config "$SITE"
pear-station piper pose --config "$SITE" --watch
```

服务以固定顺序获得 PEAR 设备锁及与 piper-aio 共用的 `/tmp/piper-aio-<channel>.lock`，检查接口身份、速率、总线状态和现有接收者。锁只约束遵守同一协议的进程。启动时允许发固件查询，禁止自动切换运动模式或使能。预检和位姿查看只通过服务读反馈。用 Ctrl+C 退出位姿查看。

运行期间每 5 秒用一次 `ip` 查询两条 CAN 接口。若查询超时或解析失败，`can.<side>.monitor_error` 会显示原因，接口状态和统计沿用上次有效结果。已确认的接口故障仍会阻止控制。反馈包龄和发送错误继续在读写时检查。

监测阶段 `can.<side>.tx_by_id` 可以逐个核对 SDK 发送帧类别，`0x4AF` 为固件查询。接口总计数还应与启动前对比。`preflight` 分开报告驱动健康、`motion_blockers` 和 `at_model_home`。越界导致无法保持当前位姿时，会列出涉及的关节和边界，切勿用强制归零或改零偏来掩盖。缺少底座中心距时，`pose` 的 `model` 为 null，`tcp_in_each_base` 给出每臂相对自身底座的 TCP，单位为米和弧度。此时两臂的 Y 值不能直接作差。

首次接管前确认 `backend=socketcan`、`control_claimed=false`、`fault` 为空。状态为 `MONITORING` 时，启动命令可以接管 `unowned` 的手臂。遇到 `partial`、`unknown` 或 `LINK_LOST` 时，先核对现场和反馈。

- 接管已使能且在正常范围内的手臂时，服务使用实测关节和开度作为保持目标，跳过模式切换、使能和初始夹爪指令。后续 Home 仍会打开夹爪并回零。
- 普通使能前检查双臂至少 0.1 秒的反馈，每侧至少 3 个不同样本。未使能侧仍检查静止漂移（关节 0.1°、归一化开度 0.005）。已使能侧按普通保持容差检查。两侧都已使能时直接接管。
- 每次使能后核对新的 CAN/J 反馈，最多等待 3 秒。若还有下一侧要使能，先确认刚使能侧的电机速度连续 0.15 秒在阈值内（默认 0.06 rad/s）。最后一侧确认使能后，由控制环统一等待双臂稳定。使能后的保持容差使用 `position_tolerance` 和 `gripper_tolerance`，默认 0.02 rad 和归一化开度 0.015（100 mm 行程时为 1.5 mm）。
- 默认 Home 的六轴目标都是 0，夹爪张开。Home 关节插值速度上限为 0.30 rad/s。该值仅适用于归位轨迹，使能瞬间的固件响应需单独评估。自然下垂导致 J2、J3 超出可保持范围时，常规 PEAR 接管会拒绝启动。不要改写零偏或放宽关节限位来消除报错。
- 50 Hz 控制环在服务进程中运行。常规运动的 J4–J6 默认限速为 0.9 rad/s，跟踪误差上限为 0.15 rad。SDK 使用关节位置模式，Ruckig 限制的是发送的轨迹。实际速度、停距、关节跟踪和保持力仍须在本机测量。
- 每次读取分别检查三组关节角、每轴电机和驱动器、控制器与夹爪包。默认最大包龄为 100 ms。夹爪使用独立的新鲜样本窗口。驱动在每次写入前再次检查状态，命令不变时不会周期性重发可能引发使能的夹爪帧。

### 先回零，再进入 PEAR

使用 `piper start` 进入控制台。普通 `service start`、后台服务重启或打开已有网页都不会触发回零。如果需要查看已有服务的启动预览，可检查 `motion_blockers`、`recover_sides` 和双臂目标。预览无需运动控制权。

```bash
pear-station piper start --config "$SITE"
```

**以下命令会使能双臂、打开夹爪并运动。** 仅在完成标定、确认夹爪空载、路径和线缆净空、人员退出且急停有人值守后使用。已有 GUI 运行时，该入口拒绝重复启动。

```bash
pear-station piper start --config "$SITE" --yes
```

启动时复用匹配的硬件服务。若没有服务，执行命令会先启动监测。程序用同一份反馈预检双臂。两侧都有折叠偏差时，服务在一次请求中同时恢复双臂。仅一侧需要恢复时只恢复该侧。所有恢复目标都达到后，服务进入双臂保持，再用最新反馈重新规划和执行 Home。任何一步失败都不会进入控制台或自动重试。若已发出使能或动作，失败后仍可能带力矩，需从服务状态核对两侧电机。

回零初检和开爪后的复检都会核对实测位置及整条指令轨迹。J2 从正角度回零、J3 从负角度回零时，若起点实测值朝零位方向偏差不超过 0.1°，规划器不再把这点偏差叠加到零位以外。目标仍是 0 rad，其他关节和普通模型动作的限位不变。

动作提交前，如果控制环处于 HOLD、反馈新鲜但暂时未稳定，程序按控制周期等待稳态窗口，默认最多 3 秒。服务端复检时仅在确认尚未下发的情况下返回可等待的状态。反馈过期、控制权变化、取消、驱动故障和通信中断都会中止提交，程序不会自动重发结果未知的动作。

到位后程序释放命令控制权，检查同一服务仍在保持、两臂实测均在 Home 容差内、两爪全开，再启动 Web 控制台。可加 `--detach` 让控制台在后台运行。模型等待用户下达任务。启动命令不会自动提交任务。若只需单独诊断某侧，可使用下节的 `recover-rest`。

### 下垂起点的只读诊断

只读预览使用服务当前反馈，输出选定侧的原始位置、候选目标和阻塞原因。前六项用弧度，末项为归一化开度。`unmodeled_wrist_cameras` 列出未建模的相机侧别，不阻塞启动。程序会在候选目标位置检查本体、夹爪、双臂间距、桌面和已配置障碍物。预览不获取控制权，不发送电机帧，也不能代替执行时的检查。

```bash
pear-station piper recover-rest --side left --config "$SITE"
pear-station piper recover-rest --side right --config "$SITE"
pear-station piper recover-rest --side both --config "$SITE"
```

- J2 下限和 J3 上限的折叠端点在常规接管时允许最多 0.1° 偏差，`recover-rest` 允许最多 3°。其余关节边界采用 `feedback_position_tolerance`（默认 0.02 rad）。仅由实测值生成的保持目标会在容差内截到合法边界，保留原始反馈，运动指令仍须满足关节限位。恢复时夹爪保持实测开度，该操作不执行 Home。
- J2 或 J3 的折叠偏差触发恢复。原目标通过检查时保持 J5。只有恢复侧目标的肩座与腕部俯仰关节（`pitch`）间距不足时，程序才尝试把 J5 向零位调整，按 0.5° 递增，最多 4°，并为 J5 到位容差留出余量。J5 与其他关节共用一次固定目标。每臂目标的第五项是 J5 目标角（rad）。启动预览的 `recovery_targets` 和双臂预览的 `target` 都按 `left`、`right` 列出目标。
- `--side both` 要求两侧都需要恢复。服务先验证两臂的联合目标。对未使能的臂先预装目标，再连续向两条总线发送使能或已使能侧的目标，不等待第一侧到位。两条 CAN 总线之间存在发送时差，无法保证电机同时起动。两侧必须在同一轮反馈中均到位才会完成交接。中途中断不能撤回已经发送的指令。
- **折叠恢复只在目标和实测到位交接时检查碰撞。** 程序跳过恢复起点、插值路径、两臂不同进度的组合及运动中的反馈碰撞检查，包括 J5 调整过程。即使预检通过，软件也无法据此确认途中有足够间距。
- 恢复侧的目标和实际交接位置必须满足普通碰撞余量（本站为 2 mm）。单臂恢复时，仍折叠的另一侧只豁免肩座与 `pitch` 的间距检查。两侧的肩座与法兰（`flange`）仍须满足间距要求。普通接管和 Home 仍检查起点。
- 包围盒重叠时，程序用[原厂网格生成的分片凸包](../../pear/deploy/station/control/robots/piper/description/README.md)复核同臂外壳间距。若发现机械卡阻或异常接触，请按[厂家手册的安全要求](https://cdn.robotshop.com/rbm/815d1a40-62cd-43a6-8dad-e05323e8953a/8/8c19397c-f1ab-4891-97e7-50fc64a8ef24/ac127c74_piper-quick-start-user-manual-en%281%29.pdf#page=2)处理。
- 加上 `--yes` 会使所选侧运动。仅限完成几何标定、两臂静止、人员退出、急停可用、路径与线缆净空、夹爪空载且现场批准时使用。服务在首次建立常规控制环之前接受该请求。对未使能侧，先预装关节目标，单次使能，确认驱动状态后重发同一关节目标。对已使能侧，调用一次关节恢复指令，SDK 会随目标发送 CAN/J 模式帧，不再发送使能或夹爪指令。单侧恢复时，另一侧不发指令。
- 折叠恢复不等待双臂静止，也不因关节速度读数超过 1 rad/s 而中止。运动中仍检查控制权、通信、驱动状态、关节范围和位置跟踪。恢复到位和另一侧已恢复后的保持都使用普通关节和夹爪容差。J2、J3 须回到普通保持允许的范围。达到条件即完成该侧恢复，最长等待 5 秒。进入普通控制环和 Home 的稳定性检查仍然生效。
- 折叠恢复中断后不会重发动作。若硬件服务仍在运行、无控制者、无 CAN 发送故障，且两臂已在外部失能、反馈连续静止 0.5 秒后，此类中断自动解除，服务只恢复监测。其他故障保留。已发出的指令可能仍有效。单独执行恢复命令后，仍需另行批准 Home。使用上节的一次启动命令时，Home 已包含在本次批准中。
- 安装脚本用 `verify_pair.py --rest` 在两条内存总线上验证双臂同时恢复和后续接管。理想跟踪仿真不复现重力下垂和使能瞬间的位移。

### 逐项批准运动

下列命令会使能或运动。一次只执行一项，确认前一项符合预期后再进行下一项。任何异常立即停止，按现场安全规程处置。首次试验先确认另一侧不会干涉。测试夹爪时用固定的合适试件，人员远离夹点。

| 验收项 | 示例命令 | 检查结果 |
| --- | --- | --- |
| 首次单侧点动 | `pear-station piper smoke --side left --config "$SITE" --yes` | 所选侧 J1 小幅往返，另一侧不下发运动目标。检查方向、幅度和返回误差，再测 right。 |
| 夹爪 | `pear-station piper gripper-check left close --config "$SITE" --yes` | 空夹应为 `closed_without_confirmed_object`，遇阻应为 `resistance_detected_not_grasp_success`。用 open 恢复张开。左右分别测试。 |
| 双臂回零 | `pear-station piper home --config "$SITE" --yes` | 先放妥物体。Home 会开爪，复查直接返回的轨迹，再按低速限制归位。检查两臂 `reached` 与 `gripper_open`。 |
| 六点停位 | `pear-station piper accuracy-check --side left --config "$SITE" --yes` | 离线预览从 Home 出发。执行时按稳定后的保持目标重新规划，仅所选臂遍历六点并返回起点。再测 right。 |
| 控制台 | `pear-station gui --config "$SITE"` | 接管、审核 Home、完成、暂停、停止、复位和释放。核对首帧与开始任务时的实际位姿一致。 |

夹爪开度在控制器内归一化为 0–1，给模型的宽度为厘米。正数打开、负数关闭、零保持。闭合后在非闭端稳定可报告遇阻。重复闭合时，若开度仍与上次遇阻位置一致，或保持目标已接近零且力反馈持续为正并达到阈值，无需再次产生位移。新鲜稳定窗口默认 0.25 s，力阈值比默认为 0。验证力反馈后可设 `gripper_contact_effort_ratio`。遇阻只说明闭合受限，抓取成功仍需通过观察确认。完全没有响应会超时进入故障。

`accuracy-check` 输出的 `encoder_tracking_error_mm` 由编码器正运动学计算。外部定位精度另行验收。把六个停位的独立测量结果按相同顺序保存为 JSON 数组，每行是共享坐标系中的 `[x, y, z]`，单位米。单独执行以下命令，检查 `external_accuracy_passed`、`median_mm` 和 `max_mm`。通过门槛为中位数不超过 3 mm、最大值不超过 6 mm。缺少外测数据时结果为 `null`。

```bash
pear-station piper accuracy-check --side left --config "$SITE" --measurements measured-left.json
```

若需要给外部测量系统留出采样时间，在带 `--yes` 的六点命令上加 `--dwell-s 3`。每个点到达后额外停留 3 秒，返回的 `settled_unix_s` 和 `departing_unix_s` 标记这个窗口。事前核对测量系统的时钟和坐标系。移动中途停止、回程失败或停留期间失去稳定保持时，本轮作废。

### 释放控制与停机

使用 `./start-piper` 时可直接按 Ctrl+C 结束前台和本次创建的硬件服务。以下步骤适用于独立启动或由前台复用的常驻服务。

1. 放妥物体，停止操作，确认双臂已静止。网页中选择 **Release control** 并确认。命令行运动工具结束后自动归还控制权。
2. 检查 `control_claimed=false`。正常释放后服务 `id` 不变，双臂可仍为 `enabled`。此时可以关闭 GUI。继续使用当前站点时保留服务。
3. 确需关闭硬件服务时，先按设备手册和现场规程安全支撑双臂、在外部完成失能，让反馈保持可读。确认两侧都显示 `disabled` 后才执行最后一条命令。`service stop --confirm` 不等待外部失能，也不会发送失能指令。两侧是否已失能由操作员核实。

```bash
pear-station piper service status --config "$SITE"
pear-station piper service stop --config "$SITE" --confirm
```

服务在有控制客户端或控制环正在运动、制动时拒绝 `service stop` 请求。双臂状态未知或部分使能时不要执行该命令。电源已切断且没有反馈时也不能把电机显示为已失能。先按现场规程隔离、支撑并确认硬件状态，由现场负责人处理。不要用杀进程、拔 USB、重启接口或删除锁文件作为停止运动的办法。

## 故障与恢复

### 修改站点配置后出现 `Service configuration mismatch`

服务保留启动时的配置。修改租约时长、关节速度百分比、夹爪力、TCP 偏移或法兰旋转补偿后需要重启服务。带 `--config` 的 `status` 和 `stop` 会比较配置内容，文件路径相同也可能不匹配。此时停机请求没有发出，使用 `&&` 串联的启动命令也没有执行。

使用默认套接字时，可先运行 `pear-station piper service status`，核对进程、两侧 CAN 设备、控制权和电机状态。若已配置自定义套接字，使用原配置和启动时的覆盖参数定位服务。确认控制权已释放、双臂静止且均显示 `disabled` 后，用原配置停机，再用新配置启动。默认套接字也支持省略停机命令的 `--config`。

如果唯一变化是从 +10 mm 改为 −10 mm，可以只在停机命令中临时指定旧值。该参数用于核对旧配置，不会写回文件。

```bash
pear-station piper service stop --config "$SITE" --confirm robot.geometry.workspace_z_min_m=0.010 &&
  sleep 2 &&
  pear-station piper service start --config "$SITE" &&
  pear-station piper service status --config "$SITE"
```

| 现象 | 处理 |
| --- | --- |
| `control_claimed=true` 且无法接管 | 检查现有 GUI 或命令行客户端。正常退出会立即归还。客户端崩溃后，服务发现连接关闭或租约到期会请求停止。默认租约 0.5 秒，和实际制动时间分开计算。 |
| `interrupted rest recovery` | 已使能但未完成接管的一侧显示 `unowned`。排查中断原因，按现场规程处理。两臂失能且静止后，服务可恢复监测，不自动启动运动。 |
| `FAULT` 且反馈有效 | 先确认现场安全并排除原因。位置跟踪超限时，服务尝试保持所选机械臂的实测关节位置并保留夹爪指令。用控制台的恢复操作重新验证健康与静止，确认稳定后另行决定下一步。 |
| `LINK_LOST`、`unknown`、`UNAVAILABLE` | 把力矩和保持状态视为未知。按现场规程处置，检查供电、适配器、线束、错误计数及各包年龄。服务不重启网络、不自动重连或补发旧动作。恢复反馈后仍需显式恢复。 |
| `tx_fault`、部分发送或使能中断 | 保持现场隔离。已写入的帧无法回滚。服务阻止继续写入或接管。排除问题并按停机条件结束该服务后重新预检。 |
| 反复 `out_of_reach` | 用 `pose` 核对实测角度和工具方向，用 `workspace-check` 检查首步。核对台面、障碍物和腕部外形。零位通常可先上抬，原地大角度下翻可能无解。 |

服务默认套接字位于 `$XDG_RUNTIME_DIR/pear-piper/service.sock`，未设置运行目录时使用 `/tmp/pear-piper-<uid>/service.sock`。也可配置 `robot.hardware_service.socket_path`，父目录应当只允许当前用户访问。日志 `piper-service.log` 在同一目录。日志、`service status` 的服务标识、配置摘要、固件、总线统计、最旧反馈年龄、看门狗年龄和控制周期可一起用于复盘。运动期间两次控制循环的间隔超过 `control.state_timeout_s` 时，服务会在检测到停顿后进入故障。

### 连续性验收建议

- `pear-station piper service status --config "$SITE" --watch-s 28800 > "$WORK_DIR/piper-status-$(date +%s).jsonl"` 在前台保持一条只读连接，每 5 秒和结束时各写一条记录。连接丢失会结束本次观察，需核对最后一条的 `elapsed_s` 是否达到计划时长。`idle_feedback_outages` 统计首次接管前服务检测到的连续反馈异常次数，含初始等待反馈。采样之间的短暂异常还需核对服务日志与适配器错误计数。
- 在真实工作站先做只读长时间观察。可按班次安排 8 小时，保存开始、结束与异常时的状态。核对两路身份、错误计数、反馈年龄和服务 `id`。
- 在模拟配置验证异常退出与租约超时。实机只在安全条件和现场规程允许时验证客户端的正常交接、暂停、受控停止和恢复。可记录 20 次客户端重开和 30 次网页接管与释放。检查服务进程未换、控制权唯一、旧任务未重放。
- 用脚本模型验证 100 轮闭环后，再按站点审批范围连接实际模型。记录整轮拒绝、首帧、关节跟踪、相机帧龄和故障。将外部六点精度和实际抓取结果单独归档。上述次数是建议的观察规模，不代表现场已经通过。

## 动作与运动学

模型沿用 `bimanual_pose` 的四段 JSON、位置与宽度的厘米单位、角度的弧度单位和舍入规则。[环境提示词](../../pear/deploy/station/control/robots/piper/prompts/bimanual_pose.md)说明起始方向、工作空间和 IK 反馈。首帧使用两臂当前实测关节和开度。默认安装、基座间距 0.60 m 时，零位的两侧抓取中心分别约为 `[19.8, +30.0, 22.6]` 和 `[19.8, -30.0, 22.6]` cm，固定轴 XYZ 姿态约为 `[-1.66, 0, 1.57]` rad。机械臂略向上指。

- 两侧复用同一份[几何模型](../../pear/deploy/station/control/robots/piper/description/README.md)。标准安装的工具坐标轴依次对应 link6 的 +Y、+X、−Z，旋转矩阵为 `R_link6 @ [[0,1,0],[1,0,0],[0,0,-1]]`。
- 两臂的 IK 和关节运动共用[配置中的位置限位](../../pear/deploy/station/control/robots/piper/config.yaml#L36)。零偏为零时，默认取 SDK 和 URDF 的交集，J1 至 J6 依次约为 ±150°、0° 至 180°、−170° 至 0°、±100°、±70°、±120°。J6 在 SDK 中为 ±170°，在本站 URDF 中为 ±120°。
- 规划进程用 Pinocchio 做正运动学和雅可比计算，用 SciPy 做关节限位内的最小二乘求解。把增量加到未舍入的实测位置和固定轴 XYZ 角。默认位置残差限 0.5 mm，姿态残差限 0.005 rad。
- 默认严格执行模型请求的完整位姿（`robot.geometry.max_tilt_adjustment_rad: 0.0`）。角度增量为零表示保持当前朝向。任一侧无解时，双臂和夹爪均不执行本轮动作，由模型根据反馈重新决策。
- 只有显式配置正的 `max_tilt_adjustment_rad` 才允许带平移的动作在严格求解失败后自动调整 roll 和 pitch。纯旋转始终严格求解。启用后，发生调整的已完成动作会在记录和反馈中增加 `ik_adjustments`，列出请求姿态、规划姿态和调整角。反馈中的 `measured_rpy_rad` 来自实测关节。
- 高位接近时，过早竖直朝下容易触及 J5 上限。标准安装、yaw 接近 1.57 时，可先斜向下约 45°，目标 roll 约为 −0.79、pitch 接近 0。例如从实测 roll −1.66 出发，前伸时可尝试 roll 增量 +0.87。下降时再结合物体和桌面净空逐步调整倾角。
- 无解时，反馈指出最接近目标的候选解触及的限位。规划器优先尝试保持 XYZ、调整倾角，也会试算缩短的增量。只有按原观测重新求解并通过双臂完整路径碰撞检查后，才在模型反馈和执行记录中给出 `suggested_action`。它是完整的四段增量动作，两个夹爪的 width 均为 0。建议不会自动执行。采用前仍需根据最新观测核对姿态、持物和现场障碍物，重新提交时会再次规划。
- 逆解、限位或轨迹碰撞检查失败时，两臂和两爪整轮拒绝。规划器检查完整 Ruckig 路径的三维碰撞。服务校验轨迹限位、目标点和运行中的实测与指令位置。停止时直接按运动限制制动，不预先复查整条制动轨迹。电机故障、通信故障等执行中断无法保证两条独立总线同步停止或撤销已发动作。
- 单独传入关节序列时，每行依次为左侧六轴与开度、右侧六轴与开度。开度须保持当前指令，改变开度应走独立夹爪操作。
