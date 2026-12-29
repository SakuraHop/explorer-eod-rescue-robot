<div align="center">

# 探索者：排爆反恐救援机器人

### Explorer EOD, Counter-Terrorism and Rescue Robot

面向复杂赛场任务的全自主移动机器人，集成四轮驱动底盘、五自由度机械臂、嵌入式运动控制、多视觉协同识别与自研 PCB。

**2025 年广东省工科大学生实验综合技能竞赛 · 省一等奖**

[项目概览](#项目概览) · [系统架构](#系统架构) · [技术方案](#技术方案) · [快速开始](#快速开始) · [工程资料](#工程资料) · [实物展示](#实物展示)

<img src="media/photos/side-view.jpg" alt="探索者排爆反恐救援机器人侧视图" width="760">

</div>

---

## 项目概览

“探索者”是团队自主设计、制作并完成整车联调的排爆反恐救援机器人。机器人以 `STM32F407VET6` 为实时控制核心，配合 OpenMV 与 K230 视觉模块，在无无线通信、全自主运行的条件下完成二维码任务解析、稳定行驶、越障、目标识别、机械臂抓取、激光打靶和目标救援。

项目不是单一功能模块的拼接，而是一套完整的“**感知 - 决策 - 控制 - 执行**”机器人系统：

- **感知层**：二维码识别、LAB 颜色分割、三类目标检测、编码器里程解算、陀螺仪航向反馈；
- **决策层**：根据二维码生成比赛任务，按任务阶段调度排爆、反恐和救援动作；
- **控制层**：航向角/角速度串级 PID、编码器测速与累计里程、分段运动控制、越障状态判断；
- **执行层**：四轮驱动底盘、五自由度机械臂、柔性夹爪、可转动视觉云台和红色激光装置；
- **工程实现**：自研主控板、机械臂供电板、OpenMV 串口转接板，以及完整机械结构模型。

仓库完整收录本项目的主控源码、Keil 工程、双 OpenMV 视觉脚本、K230 视觉部署文件、EasyEDA PCB 工程、SolidWorks 模型、设计报告、实物照片和演示视频。

## 竞赛任务

赛题要求机器人在 `3500 mm × 3500 mm` 场地内完全自主运行，通过二维码获取随机任务，并依次完成越障、排爆、反恐和救援。机器人最大外形尺寸不得超过 `250 mm × 250 mm × 300 mm`。

二维码由三位数字组成：

| 位数 | 任务含义 | 编码规则 |
| --- | --- | --- |
| 第 1 位 | 排爆物颜色 | `1` 红色、`2` 绿色、`3` 蓝色 |
| 第 2 位 | 反恐靶颜色 | `1` 红色、`2` 绿色、`3` 蓝色 |
| 第 3 位 | 救援目标形状 | `1` 圆柱、`2` 圆锥/圆台、`3` 腰鼓 |

例如二维码 `211` 表示：抓取绿色模拟爆炸物、击中红色反恐靶、救援圆柱形目标。

完整赛题见 [`docs/competition/problem-statement.pdf`](docs/competition/problem-statement.pdf)。

## 项目功能

| 功能模块 | 实现方式 | 对应资料 |
| --- | --- | --- |
| 二维码任务解析 | 前端 OpenMV 调用二维码解码接口，将三位任务码封装后发送给 STM32 | [`前端摄像头.py`](vision/openmv/前端摄像头.py) |
| 红/绿/蓝目标识别 | 双 OpenMV 分工：前端输出三色目标 X 坐标，机械臂端输出三色目标 X/Y 坐标 | [`vision/openmv`](vision/openmv) |
| 人质类别识别 | K230 运行三分类量化检测模型，识别圆柱、圆锥和腰鼓并输出目标中心 | [`vision/k230/hostage-detection`](vision/k230/hostage-detection) |
| 直线与转向控制 | HWT101 航向角/角速度反馈，外环角度 PID 与内环角速度 PID 调整底盘输出 | [`hwt101.c`](firmware/stm32f407/bsp/hwt101/hwt101.c) |
| 里程与分段运动控制 | GMR 编码器测速，结合轮径、编码器精度和减速比换算累计路程，并按任务阶段的距离阈值控制运行 | [`encoder.c`](firmware/stm32f407/bsp/encoder/encoder.c) |
| 减速带越障 | 速度状态触发越障控制，结合航向归位、后退复检和里程重置降低累计误差 | [`main.c`](firmware/stm32f407/app/main.c) |
| 排爆抓取 | 视觉定位目标，步进电机控制机械臂基座，舵机调整姿态，柔性夹爪完成抓取 | [`Robotarm.c`](firmware/stm32f407/bsp/Robotarm/Robotarm.c) |
| 反恐打靶 | 识别指定颜色靶标，舵机调整瞄准方向，三极管开关控制 650 nm 红色激光 | [`laser.c`](firmware/stm32f407/bsp/laser/laser.c) |
| 救援搬运 | K230 输出指定类别的位置，机械臂抓取并将目标带回安全区 | [`K230 部署说明`](vision/k230/hostage-detection/README.md) |
| 人机交互与自检 | OLED 显示状态与数据，按键选择整车/单项测试，蜂鸣器进行状态提示 | [`bsp`](firmware/stm32f407/bsp) |

## 系统架构

```mermaid
flowchart LR
    subgraph perception[感知层]
        front[OpenMV 前端视觉<br/>二维码 / 反恐靶]
        arm_cam[OpenMV 机械臂视觉<br/>排爆物 X/Y 定位]
        k230[K230 视觉协处理器<br/>圆柱 / 圆锥 / 腰鼓]
        imu[HWT101<br/>航向角 / 角速度]
        enc[双路 GMR 编码器<br/>速度 / 路程]
        adc[电压检测]
    end

    subgraph controller[决策与控制层]
        stm[STM32F407VET6]
        task[任务阶段状态机]
        motion[运动控制<br/>角度环 / 角速度环 / 里程分段]
        arm[机械臂动作控制<br/>步进位置 + 舵机增量调节]
    end

    subgraph actuator[执行层]
        drive[TB6612FNG × 2<br/>四轮直流电机]
        manipulator[五自由度机械臂<br/>步进电机 + 4 路舵机]
        laser[650 nm 激光瞄准]
        ui[OLED / 按键 / 蜂鸣器]
    end

    front -->|UART3 / USART2<br/>6 字节帧| stm
    arm_cam -->|UART3 / USART1<br/>9 字节帧| stm
    k230 -->|UART2 / USART6<br/>9 字节帧| stm
    imu -->|UART| stm
    enc -->|TIM Encoder| stm
    adc -->|ADC| stm

    stm --> task
    task --> motion
    task --> arm
    motion --> drive
    arm --> manipulator
    task --> laser
    stm --> ui
```

系统以 STM32 为任务中枢。视觉端只输出任务码、类别和目标坐标，实时运动控制、阶段切换和执行机构管理均在主控端完成，使视觉识别与底盘控制保持清晰边界。

## 技术方案

### 1. STM32 主控与任务调度

主控程序位于 [`firmware/stm32f407/app/main.c`](firmware/stm32f407/app/main.c)。系统启动后依次初始化：

- ADC 电压采样；
- 四路电机 PWM 与方向控制；
- 机械臂舵机、夹爪舵机和瞄准舵机；
- 双路编码器；
- HWT101 航向传感器；
- OpenMV、K230、步进电机等串口通道；
- OLED、按键、蜂鸣器和激光输出；
- 传感器采样、底盘控制和舵机动作定时器。

`robot_step()` 处理任务状态和轮速指令。菜单 0 执行完整路线，菜单 1 和 2 分别调试扫码和越障，菜单 3 到 5 用于机构与指示器检查。

关键周期任务：

| 周期任务 | 主要职责 |
| --- | --- |
| `TIM7` 1 ms | 交替采样两路 ADC，读取编码器并累计行驶距离 |
| `TIM6` 1 ms | 执行航向角/角速度串级控制并更新底盘电机输出 |
| `TIM3` 1 ms | 对机械臂、夹爪和瞄准舵机进行渐进式位置更新 |
| `TIM2` 100 ms | 按各阶段的等待次数推进任务，达到计数后停表 |
| UART 中断 | 接收 OpenMV、K230 和 HWT101 数据，解析固定帧格式 |

### 2. 底盘运动控制

机器人采用四轮驱动结构，电机由两块 `TB6612FNG` 驱动。主控输出四路 PWM，并分别控制每个电机的方向。

运动控制由三类信息共同构成：

1. **航向角外环**：比较 HWT101 当前航向角与目标角度，计算目标角速度；
2. **角速度内环**：比较实际角速度与目标角速度，生成姿态修正量；
3. **编码器里程反馈**：通过轮子直径、编码器精度与减速比换算速度和累计路程，主流程依据里程阈值完成分段行驶、减速和停止。

在减速带区域，程序结合轮速变化判断接触状态。控制方案通过前轮接触完成航向归位，并在越障后执行后退复检与路程基准重置，减少轮胎打滑和累计里程误差对后续任务的影响。

### 3. 混合视觉系统

视觉部分采用“传统视觉 + 端侧神经网络”的组合方案：简单、确定性强的任务交给 OpenMV，形状分类任务交给 K230。

#### OpenMV：二维码与颜色识别

OpenMV 视觉系统由两台摄像头组成，分别安装在前端瞄准机构和机械臂末端。两台设备均使用 `QVGA + RGB565` 图像格式，并关闭自动增益与自动白平衡；结合可调补光灯，降低比赛现场光照变化对 LAB 阈值分割的影响。

**前端瞄准 OpenMV** 使用 [`前端摄像头.py`](vision/openmv/前端摄像头.py)：

- 默认调用 `find_qrcodes()` 识别三位任务二维码；
- 接收 `0x01` 后切换到颜色识别，接收 `0x00` 后返回扫码模式。
- 在 LAB 色域中检测红、绿、蓝色块，选择像素面积最大的连通区域；
- 通过 `A3 B3 DATA_1 DATA_2 DATA_3 C3` 发送二维码任务码或三色目标中心 X 坐标。

**机械臂末端 OpenMV** 使用 [`识别靶心坐标.py`](vision/openmv/识别靶心坐标.py)：

- 在机械臂视场内检测红、绿、蓝排爆物；
- 分别输出三种颜色目标的中心 X/Y 坐标；
- 通过 `A3 B3 RED_X GREEN_X BLUE_X RED_Y GREEN_Y BLUE_Y C3` 发送给 STM32 `USART1`；
- STM32 主流程使用目标 X 坐标判断横向对准状态，并使用对应 Y 坐标进行机械臂姿态补偿。

两台 OpenMV 都在完成三色测量后再绘制标记。现有协议使用单字节坐标，超过 255 的坐标会饱和到 255，未检测到目标的对应字段为 0。

#### K230：三类救援目标识别

K230 部署包使用 `320 × 320` 推理输入，模型类别为：

- `cylinder`：圆柱；
- `cone`：圆锥/圆台；
- `waist drum`：腰鼓。

推理程序完成图像预处理、KPU 推理、目标框后处理和中心点计算，再以固定顺序向 STM32 发送三类目标的中心 X 坐标。模型、配置和完整部署脚本均已包含在仓库中。

### 4. 五自由度机械臂与柔性夹爪

机械臂由一个 42 步进电机和四个 180° 舵机构成：

- 步进电机驱动基座水平旋转；
- 舵机控制大臂、中臂、小臂与夹爪；
- 末端安装视觉模块和可调补光灯；
- 柔性鱼鳍式夹爪表面增加橡胶/硅胶防滑层，提高对不同形状目标的适应能力。

STM32 通过串口向步进驱动器发送位置、速度和加速度命令；舵机由硬件定时器产生 PWM。机械臂动作采用渐进式脉宽更新，并依据视觉目标位置对抓取姿态进行补偿，避免舵机瞬间跳变造成机械冲击。

### 5. 自研电控与 PCB

项目包含三块 EasyEDA 工程：

| PCB | 主要功能 | 工程文件 |
| --- | --- | --- |
| 机器人主控板 | STM32 核心板、电机驱动、传感器、视觉串口、OLED、按键、蜂鸣器、激光及步进电机接口 | [`机器人主控板.epro`](hardware/pcb/easyeda/机器人主控板%20.epro) |
| 机械臂电源供电板 | 机械臂独立降压、电源分配与电压检测 | [`机械臂电源供电板.epro`](hardware/pcb/easyeda/机械臂电源供电板.epro) |
| OpenMV 串口通信转接板 | OpenMV 供电与串口通信转接 | [`openmv串口通信转接板.epro`](hardware/pcb/easyeda/openmv串口通信转接板.epro) |

整车使用 `12.6 V` 锂电池供电，`MP1584EN` 降压模块提供 `5 V` 电源；主控板集成电压检测、双 TB6612FNG 电机驱动、HWT101、OpenMV/K230 通信和执行机构接口，降低现场飞线数量并方便模块化维护。

### 6. 分层机械结构

机器人采用底盘层与功能层组合的分层结构：

- 底盘层安装四个电机和 85 mm 越野轮胎；
- 二层板集中布置电池、主控 PCB、机械臂、视觉模块和激光瞄准装置；
- 机械臂位于车体后部，视觉与瞄准机构位于前部，兼顾重心和作业空间；
- 螺丝、铜柱和结构件形成主要承力框架，方便比赛阶段拆装维护。

设计报告中的整车尺寸为 `245.6 mm × 171.6 mm × 296.4 mm`，满足赛题 `250 mm × 250 mm × 300 mm` 的外形限制。

机械结构源文件位于 [`hardware/mechanical`](hardware/mechanical)，包含车体底板、二层板、机械臂各段和柔性夹爪装配体。

## 通信协议

视觉模块与 STM32 使用带帧头和帧尾的二进制协议，避免直接传输字符串带来的解析歧义。当前系统包含两套 OpenMV 协议，以及一套 K230 目标检测协议。

### OpenMV 前端瞄准端 → STM32

- 发送脚本：[`vision/openmv/前端摄像头.py`](vision/openmv/前端摄像头.py)
- 波特率：`115200`
- OpenMV：`UART3`
- STM32：`USART2`
- 帧长度：6 字节

```text
A3 B3 DATA_1 DATA_2 DATA_3 C3
```

| 工作模式 | `DATA_1` | `DATA_2` | `DATA_3` |
| --- | --- | --- | --- |
| 二维码模式 | 排爆物颜色码 | 反恐靶颜色码 | 救援目标形状码 |
| 颜色模式 | 红色目标 X | 绿色目标 X | 蓝色目标 X |

STM32 在 `USART2_IRQHandler()` 中接收并校验该帧；当任务码被正确识别后，主流程在排爆和反恐阶段按任务颜色使用对应坐标。

### OpenMV 机械臂端 → STM32

- 发送脚本：[`vision/openmv/识别靶心坐标.py`](vision/openmv/识别靶心坐标.py)
- 波特率：`115200`
- OpenMV：`UART3`
- STM32：`USART1`
- 帧长度：9 字节

```text
A3 B3 RED_X GREEN_X BLUE_X RED_Y GREEN_Y BLUE_Y C3
```

主控在 `bsp/uart/bsp_uart.c` 的 `USART1_IRQHandler()` 接收该帧。`latest[ARM_CAMERA].value[0..2]` 依次为红、绿、蓝的 X，`value[3..5]` 为同序 Y。主控按选中的颜色读取同一帧的 X/Y，用于对准和姿态补偿。

### K230 → STM32

- 波特率：`115200`
- K230：`UART2`，Pin 11 为 TX，Pin 12 为 RX
- STM32：`USART6`
- 帧长度：9 字节
- 多字节数据：小端序 `uint16`

```text
A3 B3 CYLINDER_X_L CYLINDER_X_H
      CONE_X_L     CONE_X_H
      WAIST_X_L    WAIST_X_H C3
```

STM32 校验帧头、帧尾并按小端序解析三路 X。K230 对每类选取最高置信度的框，按 1920 像素宽度换算坐标。无目标时发送全零坐标。

协议实现可查阅以下文件。

- [`vision/openmv/README.md`](vision/openmv/README.md)
- [`vision/k230/hostage-detection/README.md`](vision/k230/hostage-detection/README.md)
- [STM32 串口接收](firmware/stm32f407/bsp/uart/bsp_uart.c) 和[帧解析](firmware/stm32f407/app/vision_protocol.h)

## 完整任务流程

```mermaid
flowchart TD
    boot[系统初始化与传感器校准] --> qr[直行并识别二维码]
    qr --> move1[锁定三位任务码后转向]
    move1 --> obstacle[检测减速带并进入越障模式]
    obstacle --> relocalize[航向归位 / 后退复检 / 路程重置]
    relocalize --> eod[排爆区识别指定颜色目标]
    eod --> grasp1[机械臂定位、抓取并放入排爆桶]
    grasp1 --> target[反恐区识别指定颜色靶标]
    target --> laser[调整瞄准舵机并触发激光]
    laser --> rescue[救援区识别指定形状目标]
    rescue --> grasp2[抓取目标并搬运至安全区]
    grasp2 --> finish[完成任务]
```

## 硬件配置

| 类别 | 选型 / 设计 |
| --- | --- |
| 主控 | STM32F407VET6 |
| 底盘 | 四轮驱动、85 mm 越野轮胎 |
| 电机 | MG513 直流减速电机，带 GMR 编码器 |
| 电机驱动 | TB6612FNG × 2 |
| 航向传感器 | HWT101 单 Z 轴陀螺仪 |
| 视觉模块 | OpenMV × 2、K230 视觉协处理器 |
| 机械臂 | 42 步进电机 + 4 路 180° 舵机，五自由度 |
| 夹爪 | 柔性鱼鳍式夹爪，防滑接触面 |
| 激光装置 | 650 nm、10 mW 红色激光，三极管开关控制 |
| 供电 | 12.6 V 锂电池，MP1584EN 降压至 5 V |
| 人机交互 | OLED、按键、蜂鸣器 |
| 电压检测 | LM358P 检测电路 + STM32 ADC |
| 整车尺寸 | 245.6 mm × 171.6 mm × 296.4 mm |

## 仓库结构

```text
.
├─ firmware/
│  └─ stm32f407/
│     ├─ app/                   # 整车任务流程与中断控制
│     ├─ board/                 # 板级初始化与基础延时
│     ├─ bsp/                   # 电机、编码器、机械臂、姿态、串口等驱动
│     ├─ module/                # STM32 中断与外设配置
│     ├─ libraries/             # STM32F4 标准外设库与 CMSIS
│     └─ project/MDK(V5)/       # Keil MDK 5 工程
├─ vision/
│  ├─ openmv/                   # 双 OpenMV：前端瞄准 + 机械臂末端定位
│  └─ k230/hostage-detection/   # K230 三类目标检测与模型
├─ hardware/
│  ├─ pcb/
│  │  ├─ easyeda/               # 三块 EasyEDA PCB 工程
│  │  └─ images/                # PCB 展示图片
│  └─ mechanical/               # SolidWorks 零件与装配体
├─ tools/build_keil.py          # Windows 全量构建脚本
├─ tests/                      # 主机回归测试
├─ docs/
│  ├─ competition/              # 赛题原文
│  ├─ reports/                  # 控制系统与结构设计报告
│  └─ BUILD.md                  # STM32 工程构建说明
├─ media/
│  ├─ photos/                   # 整车、底盘与机械臂照片
│  └─ demo.mp4                  # 比赛功能演示视频
└─ README.md
```

## 快速开始

### 1. 获取工程

```bash
git clone https://github.com/SakuraHop/explorer-eod-rescue-robot.git
cd explorer-eod-rescue-robot
```

### 2. 构建 STM32 主控程序

用 Keil MDK 5、Arm Compiler 5 和 STM32F4 Device Pack 构建 `STM32F407VE`。可直接打开 [Keil 工程](firmware/stm32f407/project/MDK%28V5%29/Project.uvprojx) 执行 **Rebuild**，也可在 Windows 仓库根目录运行第一条命令。第二条命令使用本机 GCC 运行主机测试。

```powershell
python tools/build_keil.py
python -B -m unittest discover -s tests -v
```

脚本将固件和日志写入 `.audit/keil/`。本工程已用 ARMCC 5.06 update 6 编译并链接通过。主机测试覆盖 27 种二维码组合及 35 个阶段。工具版本、上电动作和验证范围见[构建与联调](docs/BUILD.md)。

### 3. 部署双 OpenMV 脚本

#### 前端瞄准 OpenMV

使用 [`vision/openmv/前端摄像头.py`](vision/openmv/前端摄像头.py)：

1. 使用 OpenMV IDE 打开脚本；
2. 按照实际镜头方向确认 `vflip` 与 `hmirror`；
3. 在比赛现场重新标定红、绿、蓝 LAB 阈值和补光亮度；
4. 将 `UART3 TX/RX` 与 STM32 `USART2` 对应引脚交叉连接，并与主控共地；
5. 上电默认扫码。主控发 `0x01` 进入颜色模式，发 `0x00` 返回扫码。

#### 机械臂末端 OpenMV

使用 [`vision/openmv/识别靶心坐标.py`](vision/openmv/识别靶心坐标.py)：

1. 使用 OpenMV IDE 打开脚本并烧录到机械臂末端摄像头；
2. 根据机械臂安装方向确认翻转参数和目标 ROI；
3. 在现场重新标定 LAB 阈值、面积阈值和补光亮度；
4. 将 `UART3 TX/RX` 与 STM32 `USART1` 对应引脚交叉连接，并与主控共地；
5. 确认串口监视器中的帧长度为 9 字节，帧格式为 `A3 B3 X_X_X Y_Y_Y C3`。

两台 OpenMV 均使用 `115200 8N1`。实际部署时，前端摄像头和机械臂摄像头应连接到主控的不同串口，不能将两路 TX 直接并联。

### 4. 部署 K230 模型

将下列目录完整复制到 K230：

```text
vision/k230/hostage-detection/mp_deployment_source/
```

设备端目录应为：

```text
/sdcard/mp_deployment_source/
├─ deploy_config.json
└─ best_AnchorBaseDet_can2_5_s_20250930174631.kmodel
```

随后使用与设备固件匹配的 CanMV/K230 IDE 运行：

```text
vision/k230/hostage-detection/工科赛人质完整代码.py
```

### 5. 查看 PCB 与机械模型

- EasyEDA PCB：[`hardware/pcb/easyeda`](hardware/pcb/easyeda)
- PCB 图片：[`hardware/pcb/images`](hardware/pcb/images)
- SolidWorks 模型：[`hardware/mechanical`](hardware/mechanical)

## 工程资料

| 资料 | 在线查看 | 原始文件 |
| --- | --- | --- |
| 赛项命题 | [`PDF`](docs/competition/problem-statement.pdf) | [`DOC`](docs/competition/problem-statement.doc) |
| 控制系统设计报告 | [`PDF`](docs/reports/control-system-report.pdf) | [`DOC`](docs/reports/control-system-report.doc) |
| 结构设计报告 | [`PDF`](docs/reports/structural-design-report.pdf) | [`DOC`](docs/reports/structural-design-report.doc) |
| STM32 构建说明 | [`docs/BUILD.md`](docs/BUILD.md) | - |
| OpenMV 部署说明 | [`vision/openmv/README.md`](vision/openmv/README.md) | - |
| K230 部署说明 | [`vision/k230/hostage-detection/README.md`](vision/k230/hostage-detection/README.md) | - |
| 演示视频 | [`media/demo.mp4`](media/demo.mp4) · [`media/competition-run.mp4`](media/competition-run.mp4) | MP4 |

## 实物展示

<table>
  <tr>
    <td align="center"><img src="media/photos/top-view.jpg" alt="整车俯视图" width="420"><br><b>整车俯视图</b></td>
    <td align="center"><img src="media/photos/side-view.jpg" alt="整车侧视图" width="420"><br><b>整车侧视图</b></td>
  </tr>
  <tr>
    <td align="center"><img src="media/photos/chassis.jpg" alt="底盘与电控系统" width="420"><br><b>底盘与电控系统</b></td>
    <td align="center"><img src="media/photos/robot-arm.jpg" alt="机械臂与柔性夹爪" width="420"><br><b>机械臂与柔性夹爪</b></td>
  </tr>
</table>

### 演示视频

#### 1. 整机功能演示（1 分 05 秒）

https://github.com/user-attachments/assets/d4bee6ef-0b9b-4688-b25f-041281fc7876

#### 2. 赛场完整实跑录像（2 分 31 秒）

https://github.com/user-attachments/assets/7941dfd3-66c9-404a-b63b-8233cb37e2e5

> 如需下载原视频文件，见 [`media/demo.mp4`](media/demo.mp4) 与 [`media/competition-run.mp4`](media/competition-run.mp4)。

## 项目成果

- **竞赛名称**：2025 年广东省工科大学生实验综合技能竞赛；
- **赛项名称**：反恐排爆救援机器人；
- **项目名称**：探索者；
- **竞赛成绩**：**广东省一等奖**；
- **完成内容**：机械结构、电控系统、嵌入式固件、视觉识别、PCB、模型部署与整车联调。

这个项目记录了团队从赛题分析、方案设计、器件选型、结构加工、PCB 设计、算法实现到现场联调的完整工程过程。仓库中的每一部分资料都对应机器人上的真实模块，可用于学习多传感器移动机器人、嵌入式闭环控制、端侧视觉部署和机电系统集成。

## 致谢

感谢团队所有成员在机械、电控、视觉、算法、加工装配和现场调试中的共同投入，也感谢指导教师和赛事组织方提供的专业指导与实践平台。
