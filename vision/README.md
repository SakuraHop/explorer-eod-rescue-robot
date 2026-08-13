# 视觉系统

本目录包含机器人的两类视觉单元：

- `openmv/`：两台 OpenMV，分别承担前端瞄准视觉和机械臂末端排爆物定位；
- `k230/hostage-detection/`：运行三分类目标检测模型，识别圆柱、圆锥/圆台和腰鼓。

## 双 OpenMV 分工

| 设备 | 安装位置 | 主要任务 | 主控串口 | 发送帧 |
| --- | --- | --- | --- | --- |
| 前端瞄准 OpenMV | 车体前端可转动瞄准机构 | 二维码识别、反恐靶颜色识别 | `USART2` | 6 字节 |
| 机械臂末端 OpenMV | 机械臂末端视觉支架 | 红/绿/蓝排爆物 X/Y 定位 | `USART1` | 9 字节 |

### 前端摄像头：`openmv/前端摄像头.py`

脚本默认进入二维码模式，使用 `find_qrcodes()` 获取三位任务码；收到主控发送的单字节 `0x01` 后切换至颜色识别模式。颜色模式选择同色目标中像素面积最大的连通区域，并发送三种颜色的中心 X 坐标。

发送格式：

```text
A3 B3 DATA_1 DATA_2 DATA_3 C3
```

- 二维码模式：`DATA_1..3` 为排爆物颜色、反恐靶颜色、救援目标形状；
- 颜色模式：`DATA_1..3` 为红、绿、蓝目标的中心 X 坐标。

### 机械臂末端：`openmv/识别靶心坐标.py`

脚本检测机械臂视场内的红、绿、蓝目标，并输出三种颜色的中心 X/Y 坐标。为匹配 STM32 `USART1_IRQHandler()` 已有的 9 字节接收结构，仓库中的发送段采用以下格式：

```text
A3 B3 RED_X GREEN_X BLUE_X RED_Y GREEN_Y BLUE_Y C3
```

主控端对应关系为：

| 帧字段 | STM32 变量 | 用途 |
| --- | --- | --- |
| `RED_X` / `RED_Y` | `OpenMV_data4` / `OpenMV_data7` | 红色排爆物定位与姿态补偿 |
| `GREEN_X` / `GREEN_Y` | `OpenMV_data5` / `OpenMV_data8` | 绿色排爆物定位与姿态补偿 |
| `BLUE_X` / `BLUE_Y` | `OpenMV_data6` / `OpenMV_data9` | 蓝色排爆物定位与姿态补偿 |

未检测到目标时，相应坐标保持为 `0`。

## K230

K230 部署包位于 [`k230/hostage-detection`](k230/hostage-detection)，包括推理脚本、配置文件和量化模型。其输出协议与 OpenMV 不同，使用小端序的三路 `uint16` 中心 X 坐标，具体见该目录的 README。

## 部署提示

- 两台 OpenMV 均使用 `UART3`、`115200 8N1`；
- 两路 OpenMV 必须分别连接 STM32 的 `USART2` 和 `USART1`，不可将两路 TX 并联；
- `vflip`、`hmirror`、LAB 阈值、ROI 和面积阈值需要结合实际镜头安装和赛场光照重新标定；
- 当前电脑未连接 OpenMV 真机，因此本仓库完成的是源码、协议和工程结构核对，尚不替代现场图像与串口联调。
