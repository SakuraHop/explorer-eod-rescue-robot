# K230 人质/目标识别部署

本目录是从独立 K230 视觉工程中恢复出的可部署文件集，通过 USART6 与 STM32F407 主控通信。

## 文件

```text
hostage-detection/
├─ 工科赛人质完整代码.py
├─ mp_deployment_source/
│  ├─ deploy_config.json
│  └─ best_AnchorBaseDet_can2_5_s_20250930174631.kmodel
└─ README.md
```

## 部署方法

将 `mp_deployment_source/` 整个目录复制到 K230 的 TF 卡或文件系统根目录，使设备路径为：

```text
/sdcard/mp_deployment_source/
/sdcard/mp_deployment_source/deploy_config.json
/sdcard/mp_deployment_source/best_AnchorBaseDet_can2_5_s_20250930174631.kmodel
```

然后使用与 K230 固件匹配的 CanMV/K230 IDE 打开并运行 `工科赛人质完整代码.py`。

## K230 串口配置

- UART：`UART2`
- 波特率：`115200`
- FPIOA Pin 11：`UART2_TXD`
- FPIOA Pin 12：`UART2_RXD`

K230 脚本通过 UART2 向 STM32 发送 9 字节小端数据帧：

```text
A3 B3 [cylinder_x: uint16 little-endian]
      [cone_x: uint16 little-endian]
      [waist_drum_x: uint16 little-endian] C3
```

对应 Python 格式为：

```python
struct.pack("<2B3H1B", HEADER1, HEADER2, cylinder_x, cone_x, waist_drum_x, FOOTER)
```

主控在 `firmware/stm32f407/bsp/uart/bsp_uart.c` 的 `USART6_IRQHandler()` 解析 9 字节帧。`latest[RESCUE].value[0..2]` 对应 `cylinder`、`cone`、`waist drum`。

每帧每类选置信度最高的有效框。坐标按 1920 像素宽度换算，与实际显示屏宽度无关。未检测到的类别用 0 表示。画面没有任何目标时也会发送一帧全零坐标，主控可据此区分未检测和链路中断。

## 模型配置

- 芯片：K230
- 推理输入：`320 × 320`
- 模型类型：`AnchorBaseDet`
- `nncase`：`2.9.0`
- 置信度阈值：`0.4`
- NMS 阈值：`0.5`
- 类别：`waist drum`、`cone`、`cylinder`
- 脚本发送顺序：`cylinder`、`cone`、`waist drum`

这里的“人质模型”是部署包目录名；当前 `deploy_config.json` 中的三个检测类别为上述三个目标类别。仓库保留了原始配置和模型文件，没有重新训练或修改模型。

## 主机检查

[回归测试](../../../docs/BUILD.md)读取部署配置、检查模型路径，并用实际打包函数和 STM32 接收代码验证帧顺序、端序、空帧和多框筛选。部署脚本有更新，模型和配置沿用仓库原件。

## 尚未验证

- 当前电脑未完成 K230 真机推理验证；
- 当前设备固件、CanMV 运行时和传感器尚未完成现场联调验证；
- 未对模型在比赛场地上的准确率或实时帧率作出承诺。
