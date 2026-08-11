# 构建说明

## 工程信息

- MCU：`STM32F407VE`
- IDE：Keil MDK 5
- 工程文件：`firmware/stm32f407/project/MDK(V5)/Project.uvprojx`
- 工程目标：`Project`
- 输出目录：Keil 工程内的 `Objects/`
- Listing 目录：Keil 工程内的 `Listings/`

## 构建步骤

1. 安装 Keil MDK 5 和与项目匹配的 STM32F4 Device Pack。
2. 打开 `Project.uvprojx`。
3. 检查工程中的头文件路径、源文件分组和芯片型号 `STM32F407VE`。
4. 执行 `Rebuild`。
5. 需要烧录时，根据实际调试器和开发板连接方式选择 Debug 工具，并确认生成的 `Project.hex`。

## 本次整理的验证边界

本次整理已检查：

- `Project.uvprojx` 可以解析；
- 工程目标为 `STM32F407VE`；
- 工程文件引用使用项目内相对路径；
- Keil 用户状态文件和编译产物未提交。

本机整理环境未发现 `UV4.exe`，因此没有把“成功编译”写成已验证事实。拿到安装 Keil 的环境后，应执行一次 `Rebuild`，并记录芯片 Pack、编译器版本、warning/error 数量和生成物。
