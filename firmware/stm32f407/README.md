# STM32F407 主控固件

本目录保留原 Keil 工程的内部相对路径，避免破坏 `Project.uvprojx` 中的源文件引用。

## 工程入口

- Keil 工程：`project/MDK(V5)/Project.uvprojx`
- 主程序：`app/main.c`
- 板级初始化：`board/`
- 外设驱动：`bsp/`
- 中断与芯片配置：`module/`
- ST/CMSIS 第三方库：`libraries/`

团队自有 `.c/.h` 文件在仓库整理时由 GBK 转成 UTF-8，代码内容和工程相对路径未做功能性改写。

当前整理环境没有可用的 Keil `UV4.exe`，因此还需在安装 Keil MDK 5 的电脑上执行一次真实 `Rebuild`。
