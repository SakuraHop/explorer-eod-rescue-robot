# STM32F407 主控固件

本目录保留原 Keil 工程的内部相对路径，避免破坏 `Project.uvprojx` 中的源文件引用。

## 工程入口

- Keil 工程：`project/MDK(V5)/Project.uvprojx`
- 主程序：`app/main.c`
- 板级初始化：`board/`
- 外设驱动：`bsp/`
- 中断与芯片配置：`module/`
- ST/CMSIS 第三方库：`libraries/`

`app/vision_protocol.h` 定义帧解析、时效检查和任务码规则。三路相机的中断入口在 `bsp/uart/bsp_uart.c`，主循环在 `app/main.c` 中读取同一时刻的快照。

从仓库根目录运行 `python tools/build_keil.py` 即可重建固件，或用 µVision 直接打开工程。依赖、主机回归测试、接线和上机检查见[构建与联调](../../docs/BUILD.md)。
