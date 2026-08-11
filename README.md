# 探索者：排爆反恐救援机器人

2025 年广东省工科大学生实验综合技能竞赛「反恐排爆救援机器人」项目开源整理仓库。

> **项目荣誉：省级一等奖**（队伍名称、成员和证书信息待补充）。
>
> 本仓库内容来自团队提供的“探索者（2025 工科赛全部开源）”工程包。原始压缩包中的视觉源码目录为空，详见[已知缺失与边界](#已知缺失与边界)。

## 项目概览

机器人采用四轮驱动底盘与五自由度机械臂，以 `STM32F407VET6` 为主控，配合 OpenMV、K230 / MaixCAM 等视觉模块完成二维码、颜色与目标识别，并执行越障、排爆、反恐和救援任务。

根据现有源码和报告，系统包含：

- STM32F407 主控与 Keil MDK 工程；
- 四轮电机驱动、编码器反馈、蜂鸣器、按键和 OLED；
- 机械臂步进电机 / 舵机控制与柔性夹爪；
- HWT101 姿态传感器串口接口；
- OpenMV、K230 / MaixCAM 视觉通信接口；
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
├─ vision/                    # 视觉端说明；原始包未提供视觉源码
├─ docs/
│  ├─ reports/                # 结构设计报告、控制系统报告
│  └─ competition/            # 比赛命题文档
├─ media/
│  ├─ photos/                 # 实物照片
│  └─ demo.mp4                # 演示视频
├─ README.md
├─ NOTICE.md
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

### 3. 了解比赛任务

- 赛题原文：[`problem-statement.pdf`](docs/competition/problem-statement.pdf)（同时保留 [`problem-statement.doc`](docs/competition/problem-statement.doc)）
- 结构设计报告：[`structural-design-report.pdf`](docs/reports/structural-design-report.pdf)（同时保留 [`structural-design-report.doc`](docs/reports/structural-design-report.doc)）
- 控制系统报告：[`control-system-report.pdf`](docs/reports/control-system-report.pdf)（同时保留 [`control-system-report.doc`](docs/reports/control-system-report.doc)）

### 4. 查看演示资料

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

## 已知缺失与边界

- 原始压缩包中的 `视觉源码` 目录为空，因此本仓库没有伪造或推测视觉端实现；目前只保留 STM32 侧的视觉通信接口和说明。
- 本地没有检测到 Keil `UV4.exe`，因此当前只完成工程文件、相对路径和源码完整性检查，**不宣称本机已经成功完成 Keil 编译**。
- 原始工程包含 ST/CMSIS 等第三方库，相关原始许可证随源码保留；第三方库授权范围不等同于团队自有代码的授权范围。
- 仓库当前未添加正式开源许可证。发布前请团队确认代码、PCB、模型、报告和媒体素材的授权方式，再补充 `LICENSE`。
- 如需完全公开，建议队伍发布前再次核对成员、学校、联系方式和未公开赛务信息。

## 致谢

感谢队伍成员共同完成机械结构、电控、PCB、视觉接口和现场调试工作。队伍名称、成员名单、指导教师和联系方式可在确认后补充。
