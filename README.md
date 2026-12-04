# 智能物流搬运机器人（工创赛）

中国大学生工程实践与创新能力大赛「智能+」赛道 · 智能搬运赛项的参赛工程。

本仓库是项目工作区，**实际工程在 [`ESoftware/`](ESoftware/)**，本文件只做入口索引；结构、依赖、编码规矩、命名约定这些内容以工程内的文档为准，不在这里重复。

## 硬件与软件栈

| 项 | 内容 |
| :-- | :-- |
| 主控 | STM32F407VET6（Cortex-M4F，168 MHz） |
| 执行器 | 底盘 4 路步进 + 机械臂 5 路步进（STEP/DIR/EN，硬件 PWM 出脉冲） |
| 反馈 | 增量式编码器（定时器编码器模式）、串口 IMU、5 路机械臂限位开关 |
| 通信 | 3 路串口：上位机（VOFA+ 上报 / 命令）、视觉模块、IMU |
| 构建 | CMake + Ninja + arm-none-eabi-gcc，CubeMX 生成底层，业务层 C++17 |
| 运行时 | FreeRTOS（CMSIS-RTOS V2），单控制任务，10 ms 绝对节拍 |

## 快速开始

```bash
cd ESoftware

# 配置 + 构建（首次会自动生成 CMakeCache）
cmake --preset Debug
cmake --build --preset Debug

# 产物
build/Debug/Motor520.elf
```

烧写用 `ESoftware/dap.cfg`（CMSIS-DAP + SWD，4 MHz）：

```bash
openocd -f dap.cfg -c "program build/Debug/Motor520.elf verify reset exit"
```

当前规模：36 个用户文件 / 2889 非空行（约 40% 是 Doxygen 注释）；`.text 28724`、`.data 16`、`.bss 21808` —— FLASH 占用 5.48%，RAM 16.65%。

## 目录

```
.
├── ESoftware/            工程本体（CubeMX 工程根，用 CLion / VS Code 直接打开这个目录）
│   ├── Core/             CubeMX 生成的 main.c、FreeRTOS 初始化、中断入口（C）
│   ├── Drivers/          ST 官方 HAL（只读，不要改）
│   ├── Middlewares/      FreeRTOS 内核（只读，不要改）
│   ├── BSP/              板级驱动：stepper / encoder / uart / gpio / imu / display
│   ├── Instance/         板级装配：board.cpp 是全工程唯一写死定时器与引脚的文件
│   ├── Algorithm/        纯算法：麦轮正逆解、里程计、PID（零硬件依赖，可在 PC 上单测）
│   ├── Application/      业务：底盘、机械臂、任务状态机、视觉、命令路由、组合根
│   ├── Tool/             VOFA+ JustFloat 上报
│   └── docs/             架构说明
├── build/                构建输出（已忽略）
└── README.md             本文件
```

## 文档索引

| 想知道什么 | 看哪里 |
| :-- | :-- |
| 每层职责、依赖规则、编码规矩、命名含义、上位机协议、构建与调试 | [`ESoftware/README.md`](ESoftware/README.md)（857 行，团队开发主文档） |
| 架构图、逐文件职责、运行时数据流、完成度、后续路线 | [`ESoftware/docs/项目结构.md`](ESoftware/docs/项目结构.md) |

## 当前进度（一句话版）

BSP、Algorithm、Instance 三层已实现；Application 层是**骨架**——`Chassis` 的斜率限制、正解、位姿模式、下发四个函数还是空的，`Arm::MoveJoint`、`Mission::BuildPlan`、`Vision::Parse` 也还没写。

所以现在**上电不会走起来**，而且会在第一次 `Board_Init()` 里 HardFault：`board.cpp` 里还有 13 个对象没接线（把定时器填成 `nullptr`），这是有意的设计——宁可启动就崩，也不要用假引脚骗过编译。详见工程 README 第 0 节与第 11 节。

## 多人协作

- **改代码前先编译**：`cmake --build --preset Debug` 必须 0 error；改过的文件跑一次 `clang-format -i`（配置在 `ESoftware/.clang-format`，Allman / 4 空格 / 120 列）。
- **接口是契约**：`Application/Inc/*.hpp`、`BSP/Inc/*.hpp` 里的函数签名改动会影响所有人，先沟通。
- **不要提交**：`build/`、`cmake-build-*/`、`*.log`、`.codex/`（已在 `ESoftware/.gitignore` 里排除）。
