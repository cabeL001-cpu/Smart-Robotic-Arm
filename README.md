# Smart-Robotic-Arm · 银立方实验机器人

树莓派通过 HC-05 蓝牙控制 Uno。Uno 驱动麦克纳姆四轮底盘、两台 MG995 舵机并轮询四个 SR09 避障探头。
小车启动零点出发，通过前摄像头扫描Apriltag测距，通过IMU测量角度，据此闭环走到目标地点。
小车通过顶摄像头识别九宫格中9个格子的位置，闭环操作机械臂，将其末端放到指定的九个格子中的一个。
小车的超声波模块检测到附近有障碍物时，小车即停下锁定。

演示流程的入口是 `src/task.py`，[详见对应文档](docs/TASK.md)。

## 项目数据流

```mermaid
flowchart LR
    subgraph USER["人机交互"]
        CALL["程序 / 命令行调用"]
        CMD["语音口令"]
        AUDIO["麦克风 / 扬声器"]
    end

    subgraph PI["树莓派 · Python 3（所有 Python 命令从 src/ 运行）"]
        MHS["MHS.py<br/>任务 API"]
        VOICE["listen_speak<br/>识别 · 意图解析 · 播报"]
        NAV["move.navigation<br/>IMU 粗定位<br/>前摄墙标扫描<br/>视觉微调"]
        VIS["vision<br/>顶摄棋盘/末端测量<br/>前摄 PnP<br/>臂/车闭环入格"]
        IMU["move.imu<br/>平面位移与航向"]
        ARM["arm<br/>两轴逆解"]
    end

    subgraph SENSE["随车传感器"]
        TOPCAM["顶摄 USB<br/>印刷 5×5 / 36h10"]
        FRONTCAM["前摄 USB<br/>36h11 墙标 1–4"]
        YBIMU["YbImu USB 串口"]
    end

    subgraph ACT["执行链路"]
        LINK["HC-05 SPP<br/>/dev/rfcomm0 @ 9600"]
        UNO["Arduino Uno<br/>move 固件"]
        WHEEL["麦克纳姆四轮"]
        SERVO["MG995 肩 D13 / 肘 D10"]
        SONAR["4× SR09 超声"]
    end

    CALL --> MHS
    CMD --> VOICE
    AUDIO -->|麦克风| VOICE
    VOICE -->|扬声器| AUDIO
    VOICE -->|"识别结果 (目标, 动作)"| MHS
    MHS --> NAV
    MHS --> VIS
    MHS --> ARM
    NAV --> IMU
    NAV --> VIS
    TOPCAM -->|USB| VIS
    FRONTCAM -->|USB| NAV
    YBIMU -->|USB 串口| IMU
    MHS -->|"move / stop"| LINK
    NAV -->|四向锁停| LINK
    VIS -->|底盘微调| LINK
    ARM -->|关节角| LINK
    LINK --> UNO
    UNO --> WHEEL
    UNO --> SERVO
    UNO --> SONAR
```


## 文件结构

```
    Smart-Robotic-Arm/
    ├── README.md        总览：架构图、简介、快速开始
    ├── AGENTS.md        项目背景与编程规范
    ├── src/             全部源码（Python + Arduino）
    └── docs/            全部文档与索引（INDEX.md）

```

完整文档与代码清单见 [文档与代码索引](docs/INDEX.md)。

## 简介


### 1. 树莓派与 Uno 板通信

树莓派通过 HC-05 蓝牙串口向 Uno 发一行 ASCII 命令，操作小车与机械臂；
如发送 `ARM 肩脉宽 肘脉宽` 使机械臂移动，发送 `GO 250` 驱动小车

### 2. 小车闭环移动

`move.heading` 把长直行切成短段，每段停车用 YbImu 陀螺积分测航向，偏差超过死区就原地小脉冲转回；转向同样用陀螺仪闭环。
`move.south_route_tag` 再用前摄 AprilTag 的 PnP 距离做定距闭环。

### 3. 机械臂闭环移动

机械臂两自由度、平面内转动。`arm` 模块做逆解和限位检查；`vision.servo` 用顶摄看末端标签或印刷角标，按指尖像素误差做雅可比迭代，把末端送到九宫格格心。

### 4. 避障模块

车身四周各一个 SR09 超声。Uno 在运动前按方向检查，距离小于 300 mm 或探头无有效回波就切断四轮并返回回 `ERR OBSTACLE` / `ERR SONAR`。
可用 `AVOID ON|OFF` 开关此模块。

### 5. 语音模块

`listen_speak` 用 Vosk 离线小模型做中文识别，唤醒词是“小伙小伙”；识别文本交给 DeepSeek api 解析成 `(格号, 动作)`返回并用扬声器播报。

## 快速开始

### 1. 无硬件测试

任意装有 Python 3 的电脑都可运行，只使用标准库：

```sh
cd src
python -m move go --ms 250 --dry-run
```

终端应打印 `GO 250`。这一步不打开串口，也不驱动车轮。

### 2. 树莓派安装依赖

首次接线、系统准备和 Uno 烧录见[树莓派部署指南](docs/DEPLOY_RASPBERRY_PI.md)。系统与接线就绪后，在树莓派克隆仓库并安装底盘、视觉依赖：

```bash
git clone https://github.com/cabeL001-cpu/Smart-Robotic-Arm.git "$HOME/Smart-Robotic-Arm"
cd "$HOME/Smart-Robotic-Arm/src"
python3 -m venv "$HOME/.venvs/smart-robotic-arm"
source "$HOME/.venvs/smart-robotic-arm/bin/activate"
python -m pip install -r move/requirements.txt -r vision/requirements.txt
python -m move go --ms 250 --dry-run
```

需要语音时再安装 `-r listen_speak/requirements.txt`，模型与麦克风配置见[语音模块说明](docs/listen_speak/README.md)。离线单测与样例图像检查见部署指南的「离线自检」。

### 3. 连接实车

先完成 [HC-05 配对](docs/BLUETOOTH_WORKFLOW.md)，再绑定串口。以下命令都在 `src/` 下运行：

```bash
sh bt_link.sh bind sjtu013
python -m move stop
python -m move.sonar scan
```

`move stop` 应打印「Uno 已确认停车。」，`sonar scan` 应依次列出前、后、左、右四个探头地址。开动前先完成[小车标定](docs/move/CALIBRATION.md)和[机械臂标定](docs/arm/CALIBRATION.md)。

> 实车动作前架空四轮并确认场地畅通。Uno 与树莓派通过 USB 相连时不要驱动舵机；机械臂舵机必须由车载主电源供电。
