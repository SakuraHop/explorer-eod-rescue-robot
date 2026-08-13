# 探索者：排爆反恐救援机器人

本仓库完整整理并开源团队参加 2025 年广东省工科大学生实验综合技能竞赛的「反恐排爆救援机器人」作品。

> **项目荣誉：广东省一等奖**
>
> **项目归属：本项目为团队原创参赛作品，仓库包含主控程序、视觉程序、PCB、机械模型、设计报告、实物照片和演示视频。**

## 项目概览

机器人采用四轮驱动底盘与五自由度机械臂，以 `STM32F407VET6` 为主控，配合 OpenMV、K230 / MaixCAM 等视觉模块完成二维码、颜色与目标识别，并执行越障、排爆、反恐和救援任务。

根据现有源码和报告，系统包含：

- STM32F407 主控与 Keil MDK 工程；
- 四轮电机驱动、编码器反馈、蜂鸣器、按键和 OLED；
- 机械臂步进电机 / 舵机控制与柔性夹爪；
- HWT101 姿态传感器串口接口；
- OpenMV、K230 / MaixCAM 视觉通信接口；
- K230 人质/目标识别部署代码、配置和 `.kmodel`；
- OpenMV 二维码和红/绿/蓝色块识别脚本；
- 红色激光瞄准机构；
- 三块 EasyEDA PCB 工程；
- SolidWorks 机械结构零件与装配体；
- 设计报告、赛题文档、实物照片和演示视频。

![机器人俯视图](media/photos/top-view.jpg)

## 仓库结构

```text
.
├─ firmware/
│  └─ stm32f407/              # STM32F407VET6 主控源码和 Keil 工程
├─ hardware/
│  ├─ pcb/
│  │  ├─ easyeda/             # EasyEDA 工程文件
│  │  └─ images/              # PCB 丝印/展示图片
│  └─ mechanical/             # SolidWorks 零件和装配体
├─ vision/
│  ├─ k230/hostage-detection/ # K230 人质/目标识别部署代码和模型
│  ├─ openmv/                 # OpenMV 二维码/颜色识别脚本
│  └─ README.md               # 视觉端来源、协议和缺失边界
├─ docs/
│  ├─ reports/                # 结构设计报告、控制系统报告
│  └─ competition/            # 比赛命题文档
├─ media/
│  ├─ photos/                 # 实物照片
│  └─ demo.mp4                # 演示视频
├─ README.md
└─ .gitignore
```

## 快速开始

### 1. 查看硬件资料

- EasyEDA 工程：[`hardware/pcb/easyeda`](hardware/pcb/easyeda)
- SolidWorks 模型：[`hardware/mechanical`](hardware/mechanical)
- 实物照片：[`media/photos`](media/photos)

### 2. 打开 STM32 工程

使用 Keil MDK 5 打开：

[`firmware/stm32f407/project/MDK(V5)/Project.uvprojx`](firmware/stm32f407/project/MDK%28V5%29/Project.uvprojx)

目标器件为 `STM32F407VE`。工程目录保留了可复现的 `Project.uvprojx`；Keil 用户状态文件和编译产物已排除，避免提交本机调试状态和生成文件。

详细构建说明见 [`docs/BUILD.md`](docs/BUILD.md)。

### 3. 部署视觉模块

- K230：进入 [`vision/k230/hostage-detection`](vision/k230/hostage-detection)，将其中的 `mp_deployment_source` 整个目录复制到 K230 的 `/sdcard/` 下，再运行 `工科赛人质完整代码.py`。
- OpenMV：进入 [`vision/openmv`](vision/openmv)，二维码单功能脚本为 `识别二维码01.py`；二维码与红/绿/蓝色块合并脚本为 `zhenghe.py`。

具体串口、帧格式和类别映射见两个视觉模块目录内的 README。

### 4. 了解比赛任务

- 赛题原文：[`problem-statement.pdf`](docs/competition/problem-statement.pdf)（同时保留 [`problem-statement.doc`](docs/competition/problem-statement.doc)）
- 结构设计报告：[`structural-design-report.pdf`](docs/reports/structural-design-report.pdf)（同时保留 [`structural-design-report.doc`](docs/reports/structural-design-report.doc)）
- 控制系统报告：[`control-system-report.pdf`](docs/reports/control-system-report.pdf)（同时保留 [`control-system-report.doc`](docs/reports/control-system-report.doc)）

### 5. 查看演示资料

- [机器人俯视图](media/photos/top-view.jpg)
- [机器人侧视图](media/photos/side-view.jpg)
- [小车部分](media/photos/chassis.jpg)
- [机械臂部分](media/photos/robot-arm.jpg)
- [演示视频](media/demo.mp4)

## 任务流程（按现有资料整理）

1. 读取赛场二维码，获得排爆物颜色、反恐靶颜色和救援目标形状；
2. 通过视觉与运动控制完成越障；
3. 识别指定颜色的模拟爆炸物并抓取到排爆桶；
4. 对指定颜色靶标进行激光瞄准；
5. 识别指定形状的模拟人质并搬运回返回区。

具体策略、参数和现场标定以源码及设计报告为准。仓库整理过程中没有把未验证的性能指标写成结论。


## 工程说明

- 原始工程包中的 `视觉源码` 目录为空；本仓库已将团队独立保存的 K230 / OpenMV 视觉部署代码补充到 `vision/`。
- STM32 主控工程使用 Keil MDK 5，目标器件为 `STM32F407VE`。
- K230、OpenMV 与 STM32 之间的接口和数据格式说明已随各模块整理。

## 团队与荣誉

本项目由团队共同完成，涵盖机械结构、电控系统、PCB、嵌入式程序、视觉识别与整车联调，并在 2025 年广东省工科大学生实验综合技能竞赛中获得**省一等奖**。
