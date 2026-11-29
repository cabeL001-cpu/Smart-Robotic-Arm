## 项目题目：银立方 + MHS 自动实验室机器人

- 硬件：银立方麦克纳姆四轮底盘上加装两自由度机械臂，构成具身实验机器人。
- 目标：实现 MHS 基本能力——能听（`MHS.listen`）、能说（`MHS.say`）、能走（`MHS.move` / `MHS.open_navigation`）、能做（`MHS.arm` 与视觉闭环入格）、能验（顶摄/前摄视觉测量）。
- 最终演示入口：`src/task.py`；可复用的任务级 API：`src/MHS.py`。

## 主要模块与当前实现

### 1. 树莓派与 Uno

树莓派负责语音、视觉、导航和任务编排，通过 HC-05 蓝牙串口（本车 `/dev/rfcomm0`，9600 8N1）向 Arduino Uno 发送 ASCII 命令。Uno 驱动四轮和两台舵机，并轮询四向超声。

- 所有 Python 命令都在 `src/` 目录下运行。
- 串口封装在 `src/uno.py`：独占打开、`STOP` 握手、回执超时和断线重连。
- 最终演示从 `src/task.py` 启动：`python -m task`；`python -m task --dry-run` 只打印参数。
- `src/MHS.py` 提供 `listen`、`say`、`move`、`arm`、`open_uno`、`open_navigation`、`dispatch`，供非演示流程或分段调试复用。

### 2. 底盘与 Uno 固件

底盘为四个麦克纳姆轮，Uno 只执行定速、定时动作；运动中的航向保持和测距闭环由树莓派完成。

- 固件在 `src/move/move.ino`，电机动作参数在 `src/move/move_func.ino`，舵机控制在 `src/move/arm_control.ino`，限位在 `src/move/arm_limits.h`。
- `src/move` 同时是 Arduino 草图目录，目录名不能改；`sonar.cpp/.h` 与上述 `.ino` 一起编译。
- 手动动作：`python -m move go --ms 250`、`python -m move stop`、`python -m move.sonar scan/read`。

### 3. 机械臂

机械臂不执行抓取，只把末端送到九宫格格心；两自由度、平面内转动，肩接 D13、肘接 D10，均为 MG995。

- 运动学与限位：`src/arm/`；顶摄闭环：`src/vision/servo.py`。
- `vision.servo` 以印刷数字质心为格目标，用顶摄测指尖并做雅可比迭代；`vision.drive` 固定臂姿态、用底盘微调够不到的格；`vision.place` 是总入口。
- 当前 `vision.place` 的臂路径先摆到 `CELL_SEEDS` 预置位，再由顶摄闭环微调；严格不依赖预置位的全闭环在 `vision.servo --closed`（需要已知当前脉宽）。
- 0/3/6/7/8 为当前实测臂可达格；1/2/4/5 需要车体闭环或重新标定。0 格末端被大臂遮挡时顶摄可能无法闭环，现场按 `docs/vision/README.md` 处理。

### 4. 视觉与定位

树莓派连接两台随车相机，两路分别取流、分别标定：

- 顶摄（C270，常用 `TOP_CAM=2`，1280×720）：识别实物棋盘四个印刷 5×5 角标与末端 36h10/100，兼容旧版 36h11 棋盘；`vision.servo`、`vision.place`、`vision.drive` 用它做臂/车闭环。
- 前摄（C170，常用 `FRONT_CAM=0`，640×480 MJPG）：识别围挡 AprilTag 1–4，`vision.scan front` 输出标签编号与像素位置；`move.tag_route.TagRanger` 用 PnP 距离做定距闭环。
- IMU 走 USB 串口（本车 `/dev/ttyUSB0`，115200）。航向**只用 YbImu 陀螺积分**，不使用磁力计或 AHRS 航向；启动时静止 2 s 标定零偏。
- `move.navigation` 提供启动零点坐标导航：IMU 粗定位 + 前摄整圈扫描 + 停车后视觉微调，支持 A/B/C/D 与任意坐标；`move.south_route_tag` 是最终演示使用的南侧测距闭环路线。

### 5. 语言接受、处理与识别

语音模块已实现，代码在 `src/listen_speak/`，说明在 `docs/listen_speak/README.md`。

- 唤醒词默认“小伙小伙”；Vosk 离线识别，DeepSeek 解析成 `(格号, 动作)`；播报优先 Piper，失败回退 Edge TTS / espeak-ng。
- 语音目前只返回 `("0"/"3"/"6"/"7"/"8", "arrive")` 或 `(None, None)`；1/2/4/5 按识别失败处理。A–D 不由语音分类产生，可由上层调用 `MHS.dispatch(("A", "arrive"), navigator=nav)`。
- 密钥只通过环境变量 `DEEPSEEK_API_KEY` 提供，**不要写进仓库任何文件**。

### 6. 避障

车身前、后、左、右各一个 SR09 超声，地址分别为 `0x6C`、`0x72`、`0x6F`、`0x6A`。

- Uno 在动作前按方向检查；距离小于 300 mm、缺测或回波过期时切断四轮并返回 `ERR OBSTACLE` / `ERR SONAR`。
- `AVOID ON|OFF` 运行时切换，重新上电恢复 ON。
- `task.py` 在入口主动 `AVOID OFF`，退出时恢复；单独调试可 `python -m move --avoid off`。

## 当前演示流程与边界

- 场地起点：车心 `(0.17, 0.17) m`，车头朝 +X（东），启动时前摄能看到东侧墙标 3；北行后前摄朝北看墙标 1。
- 流程：唤醒 → 口令解析格号 → 东行 73 cm（前摄测距闭环）→ 左转 85.5° → 北行 43.5 cm（前摄测距闭环）→ 顶摄闭环入格 → 播报退出。
- 语音口令只接受 0/3/6/7/8；1/2/4/5 要求重说，A–D 不在此入口。
- 路线闭环的是“到墙标距离 + 航向”，不做横向纠偏和停靠后的姿态微调；最终位置受起点摆放和转向精度影响。
- 入格臂路径使用 `CELL_SEEDS` 预置位作为起点；若车没停回标定位姿或棋盘被移动，改用 `vision.servo --closed` 或直接调用 `vision.drive`，不要默认预置位仍然有效。

## 测试方法

无硬件时：

```bash
cd src
python -m move go --ms 250 --dry-run
python -m task --dry-run
```

树莓派实车：

```bash
cd ~/Smart-Robotic-Arm/src
source ~/.venvs/smart-robotic-arm/bin/activate
export DEEPSEEK_API_KEY=...
export UNO_PORT=/dev/rfcomm0
python -m task
```

单独验收：

```bash
python -m move stop
python -m move.sonar scan
python -m move.south_route_tag --dry-run
python -m vision.servo --source 0 --dry-run
```

详细参数、标定与故障处理见 `docs/`，总入口见 `docs/INDEX.md`。

## 编程规范

- 必须遵循以下内容。
- 杜绝防护性编程；编码要易于阅读、维护，使用合格的变量名与完善的中文注释。
- 源码放在 `src/`，文档放在 `docs/`。按模块分目录：代码在 `src/{move,arm,vision,listen_speak}`，对应文档在 `docs/{move,arm,vision,listen_speak}`；图片放 `docs/images/`，测试夹具放各模块的 `fixtures/`。
- 同步维护四个模块的文档与一份系统（模块整合）文档；文档简洁介绍原理，详细说明使用方法。
- `MHS.py` 与 `task.py` 是任务入口；新增功能优先保持现有模块接口，避免把演示流程逻辑塞进底层驱动。
- 注意命名规范，文件名应简洁明了。
- 不把相机内参、API Key、机器专用路径等环境相关内容硬编码进仓库；运行时通过参数或环境变量传入。
- 编程中遇到任何问题、需要更多额外信息，应该向用户提问。
