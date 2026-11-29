# 系统接口手册

从仓库的 `src/` 目录运行以下命令或导入 Python 模块。`MHS` 是动作入口。`vision` 给出测量结果，`move.imu` 给出惯性状态，`listen_speak` 负责收发语音。首次部署和实车标定分别见[部署指南](DEPLOY_RASPBERRY_PI.md)、[小车标定](move/CALIBRATION.md)和[机械臂标定](arm/CALIBRATION.md)。

## 1. 坐标导航和任务分派

~~~python
from pathlib import Path
import MHS

cfg = Path.home() / ".config/smart-robotic-arm/navigation/nav.json"
with MHS.open_navigation(cfg) as nav:
    a = nav.go_to_dock("A")
    print(a.field_x_m, a.field_y_m, a.error_m)
    b = MHS.dispatch(("B", "arrive"), navigator=nav)
    # 在同一个启动系中，前往距原点前方 0.40 m、左方 0.10 m 的坐标
    point = nav.go_to(0.40, 0.10)
~~~

这里的目标是**车心在地面上的投影**。`start` 系原点是本次启动静止时的车心，+X 沿当时车头，+Y 向左。车辆转向后启动系仍固定在地面。`field` 系以标定地图为准，图示原点为场地左下角，+X 向右、+Y 向上。两者都用米，正航向为逆时针。

| 调用 | 参数、行为和返回 |
| --- | --- |
| `MHS.open_navigation(config, *, uno_port=None, imu_port=None, front_source=None)` | 上下文管理器。`config` 是导航 JSON 文件路径。`uno_port` 默认为 `UNO_PORT` 或 `/dev/rfcomm0`；`imu_port` 默认为 `IMU_PORT`，115200 波特；`front_source` 默认为 `FRONT_CAM`，接受实时相机编号或 V4L2 节点。打开串口后先停车，读取静止 IMU 并确认前摄产生新帧，再进入 Uno 四向保护模式。打开本身不会驱动车轮。一次上下文内顺序执行多个目标，共用启动零点。 |
| `nav.go_to_dock(name)` | `name` 为 `field.json` 中已测量的停靠点键，输入转为大写。A、B、C、D 的值是场地系米坐标。返回 `Arrival`。 |
| `nav.go_to(x_m, y_m, *, frame="start")` | `x_m/y_m` 是**目标位置**，不是相对当前位置的增量。`frame="field"` 直接输入地图位置。惯性粗走后按 IMU 实测左转满一圈，在不同朝向识别墙标，然后停车取新帧、短步微调。越界、定位失败或阻挡均不会返回到达结果。 |
| `MHS.go_to(x_m, y_m, *, config, frame="start", uno_port=None, imu_port=None, front_source=None)` | 单目标快捷函数，参数同上。每次调用都会重新建立启动原点；多段行程请使用同一个 `nav`。 |
| `nav.shared_link()` | 上下文管理器。两次导航之间独占复用 Uno，例如向已停车的机械臂工位发关节指令。进入、退出均检查导航保护。与 `go_to` 并发使用会抛出 `RuntimeError`。 |
| `MHS.dispatch(command, *, navigator=None, arm_config=None, link=None)` | `command=(target, action)`。`(None,None)` 返回 `None`。`("A","arrive")` 等字母调用给定 `navigator`，返回 `Arrival`。`("4","arrive")` 等格号调用机械臂，须给实测 `ArmConfig`，返回两关节角。格号操作要求车已停在机械臂的标定工位。可传同一 `link`；提供 `navigator` 时自动复用其连接。未知目标或动作报 `ValueError`。 |
| `move.navigation.reset_navigation_lock(*, uno_port=None)` | 人工确认四面已畅通后调用。停车握手并请求解锁，成功返回 `None`。不会重发原任务或驱动车轮。 |

地图坐标变换可以离线调用。`move.nav_config.NavigationConfig.load(path)` 解析相对配置路径、实测速率和 `Control` 参数；`Origin(x_m,y_m,yaw_rad)` 表示启动系原点在场地中的位姿。`origin.to_field(x,y)` 和 `origin.to_start(x,y)` 分别将米坐标从启动系转换至场地系及反向转换。`Origin.match(x_field,y_field,yaw_field,odom)` 由同一时刻的场地观测和 IMU `State` 配准两系，航向输入均为弧度。[控制参数逐项定义](move/CALIBRATION.md#6-调整控制参数)

`Arrival` 包含 `goal_field_m=(x,y)`、末帧视觉车心 `field_x_m/field_y_m`、场地航向 `field_yaw_rad`、同一点在启动系的 `start_x_m/start_y_m`、末帧到目标的距离 `error_m` 和最终确认中使用过的 `tag_ids`。只有全部连续确认帧都在 `tolerance_m` 内才返回。CLI 将这些字段输出为 JSON。实物误差还受标尺、镜头和车心标定误差影响。

### 实时采集接口

直接集成采集层时从 `move.nav_sensors` 导入以下函数。`stamp`、`deadline` 都是本机 `time.monotonic()` 时间轴上的**绝对秒数**。例如等待两秒传 `deadline=time.monotonic()+2`。摄像头使用主机完成取帧的时间，IMU 使用主机收到串口数据并扣除同批后续字节传输时间的时间。导航由同一进程读取二者。

| 接口 | 调用与结果 |
| --- | --- |
| `open_imu(port,calibration_s,mount_yaw_deg)` | `with open_imu(...) as imu` 打开 115200 串口并做静止校准。`imu.snapshot()` 返回 `(State,AHRS 累计有符号转角弧度)`，累计转角不受视觉修改航向的影响；`imu.snapshot_gyro()` 返回同样的状态，但转角来自陀螺仪竖直分量积分，不被磁力计拉偏。`imu.at(stamp,deadline)` 等待并插值得到曝光时刻状态。超过采样与历史时限会抛 `TimeoutError`。 |
| `imu.moving()`、`imu.settle(seconds,deadline)`、`imu.correct(stamp,x,y,yaw)` | 分别从下一个采样起解除零速约束、在制动后等待沉降再开始零速约束（返回沉降截止时刻）、用启动系米坐标与弧度校正历史。`correct` 成功返回 `None`，过期或重复观测抛 `TimeoutError`。 |
| `open_front(source,mount)` | `with open_front(...) as camera` 持续获取实时前摄新帧，`source` 为相机号或设备路径，`mount` 为这台相机的 `Mount`。`camera.after(stamp,deadline)` 返回 `(新时间,已去畸变帧)`，`camera.check_live()` 检查采集故障或过期。 |

### 命令行

~~~bash
python -m move.navigation --config "$CFG/navigation/nav.json" --dock A B C D
python -m move.navigation --config "$CFG/navigation/nav.json" --xy 1.05 0.95 --frame field
python -m move.navigation --config "$CFG/navigation/nav.json" --xy 0.40 0.10 --frame start
python -m move.navigation --reset-lock --uno-port "$UNO_PORT"
~~~

`--dock`、`--xy`、`--board`、`--reset-lock` 四选一。`--uno-port`、`--imu-port`、`--front-source` 可覆盖设备环境变量。默认 `--frame start` 只解释 `--xy`。每条独立 CLI 命令均新建会话；已知起点模式应在配置给定的起姿开机。`--dock A B C D` 在一次会话中执行，首个失败就退出。`MotionBlocked` 是 `OSError` 子类，含第一个阻挡方向；超时为 `TimeoutError`，无法形成定位共识、无进展为 `RuntimeError`，标定或坐标错误为 `ValueError`。见[地图、运动参数、容差和恢复流程](move/CALIBRATION.md)。

`nav.go_to_board(top_config=..., top_source=...)` 读取 `nav.json` 的 `board_approach` 参数，绕到预靠点并朝向棋盘作业侧，最后返回下视相机确认的 `Arrival`。CLI 使用 `--board --top-config ... --top-source ...`，可用 `TOP_CAM` 提供默认设备。进入工位后可通过 `nav.shared_link()` 顺序操作机械臂。

## 2. 手动底盘、测距与共享串口

| 接口 | 调用约定 |
| --- | --- |
| `MHS.open_uno(port=DEFAULT_PORT)` | `with MHS.open_uno() as link: ...`。以 9600、8N1 独占打开 Uno 串行端点，重发 `STOP` 至 `OK STOP`，退出时关闭。`DEFAULT_PORT` 在导入时读取 `UNO_PORT`，缺省为 `/dev/rfcomm0`。 |
| `MHS.move(action, duration_ms=1000, *, port=DEFAULT_PORT, link=None, guarded=False)` | `action` 见下表。`duration_ms` 为 1–65535 的整数毫秒，`stop` 忽略时长。`link` 可传已握手连接，否则自行打开 `port`。成功停车后返回 `None`。`guarded=True` 用于已处于 `NAV BEGIN` 的会话，向固件发送带导航前缀的动作。 |
| `move.encode_command(action, duration_ms=1000)` | 只做动作和时长校验，返回带换行的 ASCII `bytes`，例如 `b"GO 250\n"`。 |
| `move.sonar.scan(link)` | 停车时扫描四个预设七位地址，返回实际应答的 `list[int]`。顺序为前 0x6C、后 0x72、左 0x6F、右 0x6A。 |
| `move.sonar.read(link)` | 返回 `front/back/left/right` 字典，每项形如 `{"address":"0x6C","mm":412}`。缺测和过期时 `mm=None`，没有有效距离不表示方向畅通。 |
| `uno.stop_wheels(link)`、`uno.wait_reply(link, expected, seconds=1, *, fields=False)` | 前者发停车指令并等待确认。后者等待 `expected` 字节串；普通成功返回 `None`，`fields=True` 时接受同前缀和空格分隔的字段并返回完整行。阻挡、意外回执、超时均抛出异常。 |

| 动作名 | 含义 |
| --- | --- |
| `go`、`back`、`left`、`right` | 车体系前进、后退、左移、右移 |
| `forward-left`、`forward-right`、`back-left`、`back-right` | 向相应两方向斜移 |
| `rotate-left`、`rotate-right` | 原地左旋、右旋 |
| `turn-right-left-wheels`、`turn-right-front-wheels` | 分别以左侧轮、前轮执行原固件的右转动作 |
| `m1`、`m2`、`m3`、`m4` | 对应扩展板电机座单轮正转 |
| `stop` | 四轮停车。保持舵机已有输出，保留导航锁存 |

从 `src` 运行 `python -m move [ACTION] [--ms 毫秒] [--port 端口] [--dry-run] [--avoid on|off]`。`--dry-run` 只打印指令；只给 `--avoid` 时可切换固件避障开关。`python -m move.go_one_second` 实际请求前进 1000 ms。`python -m move.sonar scan` 扫描，`python -m move.sonar read [--watch] [--port 端口]` 读取；`--watch` 每 0.25 秒打印一次。`sh bt_link.sh bind [MAC或模块名]` 建立蓝牙串口节点，`status` 查状态，`release` 释放绑定。可设 `BT_NAME`、`BT_DEV`、`BT_CHANNEL`，默认分别为 `sjtu013`、`rfcomm0`、`1`。[底盘协议和接线](move/README.md) · [蓝牙配置](BLUETOOTH_WORKFLOW.md)

### Uno 线上协议

每条指令是以换行结束的 ASCII。动作大写，时长是十进制毫秒。新导航必须使用包含 `NAV` 命令的完整 `move` 固件。

| 请求 | 正常响应 | 说明 |
| --- | --- | --- |
| `STOP` | `OK STOP` | 所有模式均可停车，停车不解锁。 |
| `GO 250` 等手动动作 | `OK MOVE`，自然到时 `DONE` | 手动模式按动作所需方向检查；已锁存时所有车轮动作被拒绝。 |
| `SONAR`、`SONAR SCAN` | `SONAR 0x6C=... ...`、`SCAN ...` | 快照中 `NA` 为无有效回波。地址扫描仅在停车时执行。 |
| `AVOID ON`、`AVOID OFF` | `OK AVOID ON`、`OK AVOID OFF` | 运行时切换避障判停，`OFF` 供架空点动或位移验收使用；重新上电恢复为开启。 |
| `ARM 肩脉宽 肘脉宽` | `OK ARM` | 微秒整数。缺标定返回 `ERR ARM CALIBRATION`，越界返回 `ERR ARM`，两路都通过才更新。 |
| `NAV BEGIN`、`NAV CHECK` | `OK NAV BEGIN`、`OK NAV CHECK` | 前者在停车时布防，后者确认保护仍在。整段会话含停车等待期间均检查四面。 |
| `NAV MOVE GO 200` 等 | `OK MOVE` 后 `DONE`，或阻挡错误 | 仅接受已布防会话，Uno 复位后收到旧动作会回复 `ERR NAV INACTIVE`。 |
| `NAV END`、`NAV RESET` | `OK NAV END`、`OK NAV RESET` | END 退出正常会话，不能清除锁存。RESET 在停车且四路有效畅通时解除锁存并回到手动待命。 |

`ERR OBSTACLE FRONT 240` 表示该探头读到 240 mm；`ERR SONAR FRONT` 表示缺测或过期。运动中触发时固件先停车，再返回错误，本动作没有 `DONE`。导航保护期间锁存首次原因，原处等待或重连都不会自行继续。普通手动模式仍保留按方向退离的用法。`ERR BUSY` 表示命令与当前动作冲突；`ERR ACTION/DURATION/LINE` 分别表示动作、时长或输入行无效。

## 3. 机械臂

| Python 接口 | 参数和结果 |
| --- | --- |
| `ArmConfig.load(path)`、`ArmConfig(geometry, shoulder, elbow)`（均在 `arm`） | 从 JSON 加载或以对象构造。`geometry` 为 `Geometry`，两轴为 `ServoCalibration`，均有默认值。默认机械端点留空，驱动前须实测。 |
| `MHS.arm(cell, *, config=ArmConfig(), port=DEFAULT_PORT, link=None, previous=(0,0))` | `cell` 为 0–8 的整数或单字符格号，从左下起逐行编号。`previous` 为上次肩／肘角（度）用于选择最近可行逆解。发送指令并返回已接受的 `(肩角,肘角)`；到位由视觉测量。 |
| `arm.set_joints(angles, *, config=ArmConfig(), port=DEFAULT_PORT, link=None)`、`arm.joint_command(angles, config)` | `angles=(肩角,肘角)`，单位度。前者按实测限位下发并等待确认，成功返回 `None`。后者只生成 `ARM ...\n` 字节。 |
| `cfg.axes()`、`cfg.joint_limits()`、`cfg.solve(x_mm,y_mm,previous=(0,0),geometry=None)` | 依次返回每轴的标定和图纸角限、两轴可用角度区间、给定平面目标的两关节角。`geometry` 可替换本次停靠工位的基座。不可达抛 `ValueError`。 |
| `cfg.write_firmware_limits(path)` | 从同一标定生成 Uno 的 `arm_limits.h`，两轴均有效后替换文件。随后编译并上传才能改变板上限位。 |
| `ServoCalibration.pulse_limits(design_limit=inf)`、`angle_limits(design_limit)`、`pulse(angle_deg, design_limit=inf)` | 将实物行程、两端余量、图纸角限和电气限位求交，分别返回整数微秒区间、角度区间、一个合规整数脉宽。各字段的物理定义和测法见标定手册。 |
| `arm.cell_center(cell)`、`forward(shoulder_deg,elbow_deg,geometry=Geometry())`、`inverse(x_mm,y_mm,geometry=Geometry(),previous=(0,0),*,joint_limits=None)` | 前两者返回图纸框架坐标（毫米）。逆解返回两关节角，可选 `joint_limits` 为两轴各自的 `(最小角,最大角)`。`vision.arm.target_xy(cell)` 返回棋盘左下为零的毫米坐标，图纸中的棋盘左下为 `(50,50)`。 |

CLI 为 `python -m arm`，`--cell 格号`、`--joints 肩角 肘角`、`--export-limits 头文件` 三选一。用 `--config 文件` 加载实测 JSON，`--port` 选 Uno 端口，`--dry-run` 只计算。带载使用前先完成[关节与顶摄标定](arm/CALIBRATION.md)。

`Geometry` 的 `upper_mm/forearm_mm` 是两段平面长度；`base_x_mm/base_y_mm/base_yaw_deg` 是同一工位中肩轴的位置和基座朝向；`shoulder_limit_deg/elbow_limit_deg` 是两轴图纸对称角度上限。每个 `ServoCalibration` 单独填写 `zero_us`（几何零角截距）、`us_per_degree`（有符号斜率）、`min_us/max_us`（可用电气边界）、`angle_at_max_deg`（最大机械位置的几何角）、`retreat_sign`（从该位置退回时角度变化的符号）、`margin_deg`（两端分别留出的余量）。

## 4. 视觉与场地地图

CLI 按 `python -m 模块名` 调用。视觉输入 `--source` 可为十进制相机编号、V4L2 节点、图片或录像；真正下发动作时要求实时设备。`--config` 是对应镜头的标定，`--field` 是场地地图。JSON 行中的 `t` 是实时取帧的单调时刻（秒），录像使用录像时间，单张图片为零。`pose: null` 表示本帧没有合格观测。

| 模块 | 参数与输出 |
| --- | --- |
| `vision.scan` | 位置参数 `top` 或 `front`，必填 `--source`，可选 `--config`、`--field`、正整数 `--frames`。输出标签家族、ID、中心及四角像素。顶摄还输出 `board_tags_used`、`board_rms_px`。 |
| `vision.front` | `--source`、`--config front.json`、`--field field.json` 必填，`--frames N` 可限帧。使用镜头内外参和墙标实测三维位置。输出 `pose.x_m/y_m/yaw_rad/tag_ids/rms_px`，适合独立标定前摄及作为绝对观测。 |
| `vision.arm` | `--cell 0..8` 必填，`--source` 默认 `0`，`--config` 可选。`measurement` 含 `tip_mm, target_mm, error_mm, tags_used, rms_px`，`arrived` 按连续两秒判定。 |
| `vision.align` | `--save-mount 输出JSON --base X毫米 Y毫米 朝向度` 标定基座，或 `--cell 格号 --arm-config 关节JSON --port 端口` 实时闭环。两种模式都使用 `--source`、`--config`；前者可用静态图，后者会驱动舵机。 |
| `vision.servo` | `--cells 0..8`（可多个）；`--start 肩µs 肘µs`：预置位模式下可选（缺省每格先用 `CELL_SEEDS`、没有预置位的格沿用上一格终点），`--closed` 模式下必填，表示当前臂脉宽。`--closed` 不摆预置位、全程视觉闭环，适合九宫格相对车体位置变了（车没回到标定位姿）的情况；配套 `--probe`（60）/`--probe-max`（240）/`--approach-mm`（默认 0，关闭末段退让）/`--hold`（3），`--tolerance` 两种模式缺省都是 4.0 mm（实测有效重复精度），`--max-steps` 缺省 6 / 18（跨格长距离需要 30 以上）。`--source` 默认 `0`，`--config` 可选，`--probe-sign` 指定探测方向（撞脉宽窗口自动反向），`--targets 目标JSON` 指定每格目标（缺省在起点量印刷数字质心），`--shoulder`/`--elbow` 收窄脉宽窗口，`--raw` 用未压缩 YUYV，`--release` 结束时 `ARM OFF`。棋盘用印刷角标单应，末端优先取可解码标签的四角中心，解不出时退到黑框四边形中心（同组多帧按首帧就近锁定候选，避免在两个相近黑框间跳）；连续多帧看不到末端就停在当前位（不盲动）；Uno 回执超时或蓝牙串口异常（`SerialException`）时停在最后一次确认位，批量模式停止继续送格；运行结束后按格输出 `Placement` JSON（含 `note`）。 |
| `vision.drive` | `--cells 0..8`（可多个）；臂固定 `--arm 肩µs 肘µs`（默认 360 1570）。`--probe`（默认 200 ms）/`--probe-sign`（前进、左移）/`--gain`（默认 0.8）/`--max-step`（默认 300 ms）/`--tolerance`（默认 5 mm）/`--max-steps`（默认 10）控制车体闭环；其余同 `vision.servo`（`--source`/`--config`/`--targets`/`--raw`/`--release`）。动车前自动 `AVOID OFF`、结束恢复 `AVOID ON`。分别前进、左移探测车体雅可比，每步只走残差较大的轴并阻尼下发 `GO/BACK/LEFT/RIGHT`；指尖按上一位置像素就近锁定、位移与预测比对，看不到末端、观测不符、`OK MOVE` 超时或避障拦车即停车（超时会补发 `STOP`），按格输出 `DriveResult` JSON。 |
| `vision.place` | 统一入口：`--cells 0..8`（可多个）、`--method auto/arm/drive`（auto：0、3、6、7、8 走臂，其余走车体）、`--targets`、`--raw`、`--release`、`--arm 肩 肘`（车体固定脉宽）。臂参数沿用 `--probe/--probe-sign/--tolerance/--max-steps/--shoulder/--elbow`，车体参数为 `--drive-probe/--drive-sign/--drive-gain/--drive-step/--drive-tolerance/--drive-steps`（默认 200 ms/0.8/300 ms/5 mm/10）。本批含车体闭环时整批关闭避障、结束恢复。逐格输出 `CellResult` JSON（`method` 标明实际路径）。 |
| `vision.reposition` | `--source`、`--config`、`--reference 参考JSON`（缺省 `vision/board_reference.json`）、`--probe`（默认 200 ms）、`--gain`（0.8）、`--max-step`（300 ms）、`--tolerance`（4 px）、`--tolerance-deg`（1°）、`--max-steps`（16）、`--raw`、`--dry-run`（只测偏差，不动车）、`--save-frame 路径`（找不到角标时存下最后一帧）。分别前进/左移/左转探测底盘雅可比，最小二乘求三轴修正后合并执行，用四个 printed5 角标把车微调回标定 0/3/6/7/8 时的顶摄位姿。动车自动 `AVOID OFF`、结束恢复；看不到角标、与参考相差过大、观测与预测不符、回执超时或避障拦车都停车返回 `note`（连续看不到角标时 `note` 会列出最近一帧实际检测到的标签，便于区分“棋盘不在视野”与曝光问题），输出 `RepositionResult` JSON。程序自开的链路用 `ReconnectLink`：回执超时会重开 `/dev/rfcomm0`、重新 STOP 握手并按当前视觉重测后继续，最多 `link_recoveries`（缺省 2）次；`AVOID ON` 恢复失败也会重连重试一次。 |
| `vision.robot` | `--source` 默认 `0`，`--config` 为顶摄车心标定，`--field` 为场地配置。`--calibrate X米 Y米 朝向度 --save-mount 文件` 成对使用，保存已知姿态下车心投影。平时输出 `pose`；加 `--cell N` 同帧输出 `arm`。 |

主要可组合的视觉接口如下。`tags` 为 `{(family,id): 像素角点[4,2]}`，角点按码图左上、右上、右下、左下排列。`size=(宽,高)`。

| Python 接口 | 用途 |
| --- | --- |
| `vision.camera.Mount.load(path=None)`、`mount.save(path)`、`mount.rectify(frame)`、`frames(source,mount)`、`live_source(source)` | 加载／保存 JSON，检查分辨率、去畸变；帧生成器依次给出 `(t,frame)`，`live_source` 判断实时来源。`image_size,camera_matrix,distortion` 属于镜头；`height_mm,nadir_px,tip_height_mm,tip_offset_mm,tip_family,tip_id` 用于顶摄末端；`arm_base_px,arm_x_px,robot_center_px,robot_forward_px` 为标定得到的投影点；`front_xyz_mm,front_ypr_deg` 属于前摄安装外参。 |
| `vision.tags.Detector(families=("36h11","36h10"), *, board=True).detect(frame)` | 返回 `tags`。`board=True` 启用印刷棋盘补识别；前摄墙标使用 `board=False`。`vision.scan.inspect(tags,role,field)` 生成对应角色的扫描记录。 |
| `vision.printed.printed_code(bits)`、`recover_neighbors(gray,tags)` | 前者接收 80×80 的黑白 0/1 候选块，返回 `(编号,四分之一圈旋转次数)` 或 `None`。后者在灰度图上利用已解出的两、三个实物棋盘角标查找其余角标，原地补入 `tags`。 |
| `vision.field.Field.load(path=None)`、`field.floor_layout()`、`field.wall_ids()`、`field.wall_layout()` | 场地可设置 `bounds_m,docks_m,wall_family,wall_tags`。下视还可配置 `board_origin_mm,board_yaw_deg,floor_tags`；旧地图可用 `wall_heights_mm,height_tolerance_mm`。布局函数返回地标二维角点、墙标 ID 集合、各墙标的三维中心／向右轴／边长。 |
| `vision.front.FrontLocalizer(mount,field,*,max_rms_px=2.5,max_ground_mm=80,max_tilt_deg=12).measure(frame)` | 输入已去畸变的前摄帧。用重投影均方根、车心地面高度残差和车体倾斜角排除平面歧义。返回 `FrontFix` 或 `None`。单位见参数后缀。独立 CLI 和导航默认使用表中的质量门限。 |
| `vision.board.square(x,y,side,yaw_deg=0)`、`project(matrix,points)`、`fit_plane(tags,layout=BOARD_LAYOUT,min_tags=2,tolerance_px=3)`、`axes(plane,origin_px,x_px)` | 生成方形角点、用单应投影、多标签拟合平面、由两个投影点求平面原点与朝向（度）。成功的 `Plane` 含 `to_pixel,to_world,tags_used,rms_px`，拟合失败返回 `None`。 |
| `vision.field.locate_floor(tags,mount,field)`、`wall_plane(tags,mount,field)`、`wall_views(tags,K,layout,family)` | 前者返回地面变换和来源 `floor/wall`，缺测为 `(None,None)`。第二个接口具有下视方向约束。`wall_views` 为两种相机共用的几何候选生成器，依次给出标签键、场地到相机旋转和平移、场地中的光心（毫米）、像素重投影误差。 |
| `vision.robot.calibrate(mount,plane,size,x_m,y_m,yaw_deg)`、`pose_from_plane(plane,source,mount)` | 在已知工位写入 `mount` 的车心与车前点；后者返回 `Pose(x_m,y_m,yaw_rad,source,tags_used,rms_px)` 或 `None`。 |
| `vision.arm.target_xy(cell)`、`measure(tags,plane,size,cell,mount)`、`Hold(seconds=2,max_gap=.5).update(t,observation)` | 计算棋盘格心，返回一次末端测量或 `None`，累计误差严格小于 6.7 mm 的连续观测。漏帧、时间倒退或帧间隔超过允许值会重新计时。 |
| `vision.align.observations(source,mount,cell)`、`align(cell,samples,send,mount,config,settle_s=.6,max_steps=10,timeout_s=20)` | 前者产出 `(t,plane,measurement)`；后者通过 `send((肩角,肘角))` 实施校正。参数依次控制沉降等待秒数、最大修正次数和观测超时。成功返回最后一次 `Measurement`，失败抛异常。 |
| `vision.servo.digit_targets(frame, view, cells=range(9))`、`CELL_SEEDS`、`place_cells(cells, *, start=None, source, mount=None, port=DEFAULT_PORT, link=None, detector=None, config=ServoConfig(), targets=None, release=False, log=print)`、`Servo(link, source, mount, *, detector, config, log)`、`Servo.measure_targets(cells)`、`Servo.place(cell, start=None, target=None)` | `digit_targets` 把印刷数字的质心配到格号，返回 `{格号: (x_mm,y_mm)}`；`place_cells` 的 `targets` 与 `Servo.targets` 用这份数据当每格目标，缺省时才退回几何格心。`CELL_SEEDS` 是 11-23 实测的每格预置脉宽 `{格号: (肩µs,肘µs)}`，`place` 先摆到预置位再闭环；`start` 只给没有预置位的格兜底。`Servo` 复用一次相机流和串口；`place` 先实测 2×2 雅可比再牛顿迭代，返回 `Placement(cell, ok, error_mm, shoulder_us, elbow_us, moves, rms_px, note)`。`ServoConfig` 的 `probe_us/max_step_us/tolerance_mm/settle_s/max_steps/refresh_steps/retries/shoulder_us/elbow_us` 控制探测、迭代和脉宽窗口（缺省 360–640 / 500–2500 µs）。连续多帧看不到末端标签时抛 `TagNotVisible` 并在 `place` 内停下，返回 `ok=False` 与 `note`，臂停在当前位不自动断电。 |
| `ClosedConfig`、`Servo.place_closed(cell, *, start, target=None, config=ClosedConfig())`、`place_closed_cells(cells, *, start=None, source, mount=None, port=DEFAULT_PORT, link=None, detector=None, config=ClosedConfig(), targets=None, release=False, log=print)` | 全闭环入格，不摆 `CELL_SEEDS`，从当前已知脉宽 `start` 直接视觉伺服，适合九宫格相对车体位置变了的情况。`place_closed` 每轴自适应探测（`probe_us` 60→`probe_max_us` 240，撞窗口换向，测完回基准位）、多帧中位数观测（`samples`/`max_spread_mm`）、阻尼最小二乘（`gain`/`max_move_mm`/`max_step_us`/`final_step_us`），`approach_mm` 缺省 0（关闭；目标贴近可达边缘时退让会恶化杠杆），开启时从目标外侧单向接近（`approach_tolerance_mm`/`approach_steps`）；到位后连续 `hold_frames` 次复核（`tolerance_mm` 缺省 4.0 mm），停滞与脉宽限位都会提前停止并写 `note`。观测时首帧选定末端候选后，后续帧按 `near` 贴住同一候选，避免黑框回退在相近两个候选间跳。`place_closed_cells` 首格必须给 `start`（固件读不回脉宽），后续沿用上一格终点；某格回执超时或串口异常（`SerialException`，`OSError` 子类）表示臂实际位置不确定，停在最后一次确认位并停止继续送格。返回与 `Placement` 相同结构的 JSON。 |
| `vision.drive.DRIVE_PULSES`、`DriveConfig`、`Driver(servo, *, config=DriveConfig(), pulses=DRIVE_PULSES, log=print)`、`Driver.place(cell, target=None)`、`drive_cells(cells, *, source, mount=None, port=DEFAULT_PORT, link=None, detector=None, servo_config=ServoConfig(), config=DriveConfig(), targets=None, pulses=DRIVE_PULSES, release=False, log=print)` | 臂固定在 `DRIVE_PULSES`（默认 `(360,1570)`），用底盘前进/平移闭环入格。`DriveConfig` 的 `probe_ms/probe_sign/max_step_ms/tolerance_mm/settle_s/max_steps/refresh_steps` 控制探测与迭代。`Driver.place` 返回 `DriveResult(cell, ok, error_mm, pulses, moves, rms_px, note)`；连续多帧看不到标签或固件报 `MotionBlocked` 时停车返回 `ok=False`。 |
| `vision.reposition.Reference.load(path)`、`RepositionConfig`、`RepositionResult`、`Repositioner(servo, reference, *, config=RepositionConfig(), log=print)`、`Repositioner.run()`/`measure()`、`reposition(*, source, mount=None, port=DEFAULT_PORT, link=None, detector=None, reference=None, config=RepositionConfig(), log=print)` | 参考位姿 JSON 含 `image_size` 与四个 printed5 的参考像素中心。`RepositionConfig` 的 `probe_ms/gain/max_step_ms/min_step_ms/tolerance_px/tolerance_deg/settle_s/max_steps/refresh_steps/retries/min_tags/max_start_px/link_recoveries/save_frame` 控制探测、迭代、停止门限与掉链重连/失败存帧。`run()` 返回 `RepositionResult(ok, rms_px, rotation_deg, moves, tags, note)`；`measure()` 只返回当前角标中心与偏差字典、不动车。`reposition` 自己打开串口与相机流，动车期间关闭避障、结束恢复。 |
| `vision.place.ARM_CELLS`、`METHODS`、`CellResult`、`place_cells(cells, *, method="auto", source, mount=None, port=DEFAULT_PORT, link=None, detector=None, servo_config=ServoConfig(), drive_config=DriveConfig(), targets=None, pulses=DRIVE_PULSES, release=False, log=print)` | 入格总入口。`method="auto"` 时可达格（`ARM_CELLS`，即 `CELL_SEEDS` 的键）用 `Servo.place`，其余用 `Driver.place`；显式 `arm`/`drive` 强制单一路径。共用一次串口与相机流，返回 `CellResult(cell, ok, method, error_mm, pulses, moves, rms_px, note)` 列表。 |

## 5. IMU 采集、融合与回放

~~~bash
python -m move.imu --port "$IMU_PORT" --origin 0 0 0 --mount-yaw 0 --record "$DATA/run-raw.csv"
python -m move.imu --replay "$DATA/run-raw.csv" --fixes "$DATA/poses.jsonl"
~~~

`--port` 与 `--replay` 必选其一。`--record` 写入新的原始样本 CSV。`--origin X米 Y米 朝向度` 默认全零，`--mount-yaw` 是 IMU +X 相对车头的逆时针角度。`--calibration-seconds` 默认 2，期间保持静止。`--stationary` 持续施加零速约束，适用于固定台架。`--vision-stdin` 接收同一主机同时采集的 `{"t":...,"pose":...}` JSON 行；`--fixes` 为回放同一时基的观测文件。这两项互斥。输出 `t,x_m,y_m,yaw_rad,vx_mps,vy_mps,vision_fixed`。导航会话自己占用 IMU 端口，独立采集程序应先退出。

| Python 接口 | 数据与参数 |
| --- | --- |
| `move.imu.sensor.Decoder().feed(data,received_at)` | `data` 是串口字节，`received_at` 为同机单调秒。产出配对的 `Sample(t,accel_g,gyro_rad_s,quat)`，四元数按 `w,x,y,z`，原始加速度用 g，角速度用 rad/s。 |
| `serial_samples(link)`、`read_csv(stream)`、`record_samples(samples,stream)`（在 `move.imu.sensor`） | 串口或 CSV 转样本迭代器；第三个原样转发样本并写 CSV。CSV 表头为 `time_s ax_g ay_g az_g gx_rad_s gy_rad_s gz_rad_s qw qx qy qz`。`euler_quaternion(roll,pitch,yaw)` 用弧度转相同顺序的四元数。 |
| `move.imu.Tracker(stationary_samples, *, x_m=0,y_m=0,yaw_rad=0,mount_yaw_rad=0)` | 用静止样本估计零偏与方向。Python 的两个角参数用弧度。`state` 为 `State(t,x_m,y_m,yaw_rad,vx_mps,vy_mps)`。 |
| `tracker.update(sample,stationary=False)`、`state_at(t)`、`correct(t,x_m,y_m,yaw_rad)` | 更新并返回状态；在最近一秒历史上插值，历史外返回 `None`；按观测时刻对齐绝对位姿并保留之后的相对运动，接受返回 `True`，过期／重复观测返回 `False`。`rotate(x,y,a)` 按弧度旋转平面向量，`wrap(yaw)` 归一化航向，`attitude(q)` 返回传感器到导航系的旋转矩阵。 |

## 6. 语音

~~~python
from listen_speak import listen, speak, say_event
command = listen(timeout=8)
if command[0] is not None:
    say_event("start", number=command[0])
~~~

| 接口 | 参数、结果及副作用 |
| --- | --- |
| `MHS.listen(timeout=None)`、`listen_speak.listen(timeout=None)` | `timeout` 是等待开始说话的秒数，缺省取配置。检查模型配置和网络后录音、本地转写、在线分类。正常返回 `("0"/"3"/"6"/"7"/"8","arrive")`，空指令或不可用时返回 `(None,None)` 并按情况播报。语音分类只接受这五个可达格号，说 1/2/4/5 按识别失败处理；“零”被听成“林/林浩”时会在送大模型前自动修正。字母停靠指令可从调用方直接交给 `MHS.dispatch`。 |
| `listen_speak.asr.listen(timeout=None)` | 只录音与离线识别，返回无空格文本或空字符串。`listen_speak.llm.classify(text)` 单独解析文字，失败可抛 `LLMNotConfigured`、`LLMOffline` 或 `LLMParseError`。`llm.is_online()` 检查服务可达性。 |
| `MHS.say(text,offline=False)`、`listen_speak.speak(text,offline=False)` | 同步播放文本，优先使用缓存；在线可用 edge-tts，离线尝试 Piper，再回退 espeak-ng。成功返回 `True`，底层播放失败可抛异常。 |
| `listen_speak.say_event(event,offline=False,**params)` | 模板名 `start/arrive` 传 `number`，`fail` 传 `reason`，`complete/empty/offline` 无需参数；总控用的 `wake/moving/arrived/cell/no_command` 见下节。对有效模板，播放成功返回 `True`，失败返回 `False`。`listen_speak.tts.prewarm()` 预生成固定提示音。 |
| `listen_speak.wait_for_wake(timeout=None)` | 反复录音直到文本包含 `config.WAKE_WORDS`（默认“小伙小伙”），听到返回 `True`。`timeout` 是每轮等待开口的秒数。 |
| `listen_speak.collect(timeout=None)` | 唤醒后收集口令。反复调用 `asr.listen(timeout)`：某轮 `timeout` 秒内没人声就结束并返回已收集文本；听到一句后重新给满 `timeout` 秒。`timeout` 缺省为 `config.COMMAND_WINDOW_S`（7 s）。 |
| `listen_speak.understand(text)` | 只做 `classify(text)` 并把 `LLMError`（未配置/离线/格式错/接口报错）折叠成 `(None,None)`，不录音、不播报；失败原因会打印为 `大模型未处理口令：<原因>`。空文本直接返回 `(None,None)`。 |

独立入口有 `python -m listen_speak.asr`、`python -m listen_speak.llm "口令"`、`python -m listen_speak.tts [--prewarm]`。需要完整识别时在已配置进程调用 `listen()`。音频设备、Vosk/Piper 模型与密钥的配置见[语音模块](listen_speak/README.md)。

## 7. 总控

`python -m task` 从 `src/` 运行，串起唤醒、口令解析、南侧路线与闭环入格。启动后只开语音识别；听到唤醒词之前不做 Apriltag 检测，也不驱动车和臂。避障在入口处 `AVOID OFF`，退出时恢复 `AVOID ON`（重新上电本来也会恢复）。

| 参数 | 缺省与含义 |
| --- | --- |
| `--dry-run` | 只打印唤醒词、口令窗口、路线距离、相机与密钥状态，不碰硬件。 |
| `--wake-timeout S` | 每轮等用户开口的秒数，缺省 `LISTEN_TIMEOUT`（8 s）。 |
| `--window-s S` | 唤醒后每轮最多等多久开口，缺省 7 s；一识别出文字就立即交大模型。 |
| `--echo-guard-s S` | 播报问候后先等多久再开录音，缺省 0.6 s。 |
| `--east-cm / --north-cm / --turn-deg` | 南侧路线参数，缺省 73 / 43.5 / 85.5，前摄测距闭环，同 `move.south_route_tag`。 |
| `--tolerance-cm` | 直行位移容差，缺省 1.5 cm。 |
| `--chunk-ms`、`--deadband-deg`、`--ms-per-deg`、`--yaw-scale` | 测距闭环单段点动上限 400 ms、航向死区 1.5°、修正 45 ms/°、陀螺比例 1。 |
| `--front-source`、`--front-config`、`--field`、`--side-mm` | 前摄编号（缺省 `FRONT_CAM` 或 `0`）、内参 JSON（缺省实测 `front-centered.json`）、场地墙标文件（缺省 `move/calibration/field.json`）、墙标边长（缺省取场地文件）。 |
| `--record`、`--tag-before/--tag-after/--tag-end` | 可选旁路记录：复用路线前摄，在左转前、左转后、北行结束各测一次墙标距离写入 JSONL。 |
| `--imu-port`、`--calibration-s`、`--port` | 缺省 `/dev/ttyUSB0`、2 s、`UNO_PORT` 或 `/dev/rfcomm0`。 |
| `--method` | `auto`（缺省）/ `arm` / `drive`，转发给 `vision.place`。 |
| `--top-source` | 顶摄编号或端点，缺省读环境变量 `TOP_CAM`，否则 `2`。 |
| `--config`、`--no-raw`、`--targets`、`--arm 肩µs 肘µs`、`--release` | 同 `vision.place`；缺省 YUYV、臂固定脉宽 `360 1570`。 |

流程与退出码：

1. `wait_for_wake()` → 播报“您好，有什么事，很高兴为您服务” → 反复 `recognize(窗口秒数)` 逐句监听。
2. 识别出文字就立即 `understand()` 解析；没解析出格号时播报“没有听到指令，请再说一遍”，在同一次唤醒里继续听，不要求再说唤醒词；只有噪声、没识别出文字的轮次直接跳过。
3. 播报“开始移动” → 打开前摄 `TagRanger` + `open_imu` + `move.south_route_tag.drive_to_board()`；
   东行、北行都按前摄 PnP 测距闭环，航向用陀螺保持，停在板子南边。
4. 播报“已抵达地点” → `vision.place.place_cells([cell], method=...)`。
5. 到位播报“已抵达{cell}号位”并退出（返回 0）；未到位播报“任务结束”并返回 1。
6. `Ctrl-C` 返回 130；链路/IMU/相机异常返回 1。未设置 `DEEPSEEK_API_KEY` 时在碰硬件前返回 2。

现场摆放、常见故障与验收清单见 [总控流程](TASK.md)。
