# 视觉端说明

仓库原始压缩包中的 `视觉源码` 目录为空，但已从独立工程中恢复出与主控通信直接相关的视觉部署文件：

- [`k230/hostage-detection`](k230/hostage-detection)
  - `工科赛人质完整代码.py`
  - `mp_deployment_source/deploy_config.json`
  - `mp_deployment_source/best_AnchorBaseDet_can2_5_s_20250930174631.kmodel`
- [`openmv`](openmv)
  - `识别二维码01.py`
  - `zhenghe.py`（二维码 + 红/绿/蓝色块合并脚本）

K230 模块使用 `UART2` 以 `115200` 波特率发送三路目标中心 X 坐标，STM32F407 侧由 `USART6` 接收；OpenMV 脚本使用 `UART3`，与 STM32 侧 `USART2` 的二维码/颜色数据接口对应。各模块的部署和协议细节见目录内 README。

当前仍缺少或未从原始压缩包恢复的视觉材料包括：

- OpenMV 端循迹、靶心等其他辅助脚本的现场使用说明；
- 其他 K230 / MaixCAM 视觉任务的源码和模型；
- 现场串口抓包、标定参数和真机测试记录。

因此，仓库现在可以明确称为“补充了 K230 人质/目标识别和 OpenMV 二维码/颜色识别部署模块”，但不把所有视觉任务描述为已完整开源。
