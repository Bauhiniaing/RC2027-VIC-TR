# RC2027-TR

基于达妙 H723VGT6 系统板的 ROBOCON 2027 主赛道 TR 搬运车项目（STM32H723VGT6，CubeMX + CMake + VS Code）。

## 文档

| 文档 | 内容 |
|---|---|
| [硬件接口整理.md](硬件接口整理.md) | 所有外设接口、引脚、总线 ID、接的设备、中断和接线注意事项 |
| [使用说明.md](使用说明.md) | 功能状态、代码结构、各电机/机构/遥控器/陀螺仪/屏幕的用法和踩坑 |
| [CMake+DAPLink烧录说明.md](CMake+DAPLink烧录说明.md) | 编译后用 DAPLink（pyOCD）或 J-Link 烧录 |

## 快速开始

1. CubeMX 打开 `H7_TR.ioc` 改外设 → GENERATE CODE
2. VS Code 底部 **Build**（F7）编译
3. `Ctrl+Shift+P` → **Tasks: Run Task** → **Flash (DAPLink)** 烧录
4. 板子接电池或 24V 供电（只插 USB 时 CAN 能收不能发），插 USB 看虚拟串口输出

业务代码：公共骨架在 `User/app/app_main.c`，P1 分支（机械臂/屏幕/测试）在 `User/app/app_p1.c`，P2 分支（舵轮底盘）在 `User/app/app_chassis.c`。
