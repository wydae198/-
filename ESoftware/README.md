# Motor520 — 工创赛智能物流搬运机器人

STM32F407VET6 控制框架。CubeMX 生成底层（HAL + FreeRTOS，C），业务层 C++17，
两者通过一个纯 C 头文件桥接。

**当前状态：框架态。** 分层、接口、装配、调度、协议都已就位并编译通过；
应用层的控制律（`ApplyLimits`、`WriteWheels`、`MoveJoint`、`PoseTable`…）留了 `TODO`。
烧进去能跑通数据流，但车还不会动。

| 项 | 值 |
| :-- | :-- |
| 用户代码 | 36 个文件 / 2889 行（非空行，约 40% 是 Doxygen 注释） |
| 占用 | `.text 28724` / `.data 16` / `.bss 21808`，FLASH 5.48%、RAM 16.65% |
| 工具链 | `arm-none-eabi-gcc`，CMake Preset `Debug`（`-Og -g3`）/ `Release`（`-O2 -g0`） |
| 节拍 | 单个 10 ms 控制任务，任务状态机按 5 分频（20 Hz） |
| 告警 | `-Wall -Wextra` 零告警（生成代码除外） |
| 格式 | `.clang-format` 是唯一排版事实源 |

---

## 目录

- [0. 新队友第一小时](#0-新队友第一小时)
- [1. 项目结构](#1-项目结构)
- [2. 依赖关系](#2-依赖关系)
- [3. 各部分功能](#3-各部分功能)
- [4. 必须遵守的规矩](#4-必须遵守的规矩)
- [5. 命名详解](#5-命名详解)
- [6. 运行时数据流](#6-运行时数据流)
- [7. 上位机协议](#7-上位机协议)
- [8. 构建、格式化、调试](#8-构建格式化调试)
- [9. 参数表](#9-参数表)
- [10. 换硬件改哪里](#10-换硬件改哪里)
- [11. 当前进度与待办](#11-当前进度与待办)
- [12. 待决策](#12-待决策)
- [13. 多人协作](#13-多人协作)

---

## 0. 新队友第一小时

```bash
cmake --preset Debug            # 配置（只需一次）
cmake --build --preset Debug    # 编译
```

然后按顺序读四个文件，一共约 400 行：

| 顺序 | 文件 | 看完你能回答 |
| :-- | :-- | :-- |
| 1 | `Instance/Inc/board.hpp` | 板子上有几个轮子、几个关节、几路串口，分别叫什么名字 |
| 2 | `Application/Inc/chassis.hpp` 的类声明 | 底盘对外提供哪几个动作 |
| 3 | `Application/Src/app_runtime.cpp` | 一拍之内按什么顺序发生什么 |
| 4 | `Application/Inc/command.hpp` | 上位机怎么调这个车 |

**三件最容易踩的事：**

1. 现在烧进去会 **HardFault**。因为 `Instance/Src/board.cpp` 里有 **13 个对象还没接线**（2 路串口、3 个轮子步进、3 个编码器、5 个关节），它们的定时器句柄是 `nullptr`。
   这是**有意的**——宁可启动就崩，也不要加判空把问题藏到运行时。CubeMX 配好一个就换掉一个。
2. `Core/`、`Drivers/`、`Middlewares/` 是生成代码，**只在 `USER CODE BEGIN/END` 之间写字**。
3. 加 `.cpp` 不用改 `CMakeLists.txt`（目录 GLOB），但**改完必须编译一次**，别提交编译不过的代码。

---

## 1. 项目结构

```
Motor520/
├── Core/             CubeMX 生成：main.c / freertos.c / tim.c / usart.c / dma.c
├── Drivers/          ST HAL 与 CMSIS（只读）
├── Middlewares/      FreeRTOS 源码（只读）
├── cmake/            CubeMX 生成的工具链文件（会被重新生成覆盖，别改）
│
├── BSP/              外设驱动。只认「定时器句柄 / 引脚」，不认「第几个轮子」
├── Instance/         板级装配。这块板子上到底有什么、接在哪
├── Algorithm/        纯算法。零硬件依赖，可以搬到 PC 上单测
├── Application/      业务层：底盘、机械臂、任务、视觉、上位机协议
├── Tool/             调试工具。只依赖 BSP
│
├── docs/             设计文档
│   └── 项目结构.md    架构、依赖、完成度、路线（比本文件详细）
├── CMakeLists.txt / CMakePresets.json
├── .clang-format / .clangd / dap.cfg
└── README.md
```

### 1.1 每个文件做什么

**`BSP/` — 外设驱动（12 文件 / 876 行）**

| 文件 | 类 | 一句话 | 状态 |
| :-- | :-- | :-- | :-- |
| `bsp_stepper.hpp/.cpp` | `Stepper` | STEP/DIR/EN 三口，改频率即改转速 | 完整 |
| `bsp_encoder.hpp/.cpp` | `Encoder` | 读-清零法测速 + 16 位回绕吸收 + 一阶低通 | 完整 |
| `bsp_uart.hpp/.cpp` | `Uart` | DMA + 空闲中断收帧，丢进队列 | 完整 |
| `bsp_gpio.hpp/.cpp` | `DigitalIn` / `DigitalOut` | 极性在构造时决定 | 完整 |
| `bsp_imu.hpp/.cpp` | `Imu` | 11 字节欧拉角帧：缓冲 → 同步 → 和校验 → 解析 | 完整 |
| `bsp_display.hpp/.cpp` | `Display` | 任务码显示 | **缺面板驱动** |

**`Instance/` — 板级装配（3 文件 / 191 行）**

| 文件 | 一句话 |
| :-- | :-- |
| `board_config.hpp` | 只有 `kWheelCount = 4` / `kJointCount = 5`，给上层拿数量用 |
| `board.hpp` | 所有 `g_*` 的 `extern` + 轮子/关节索引常量 + `Board_Init()` |
| `board.cpp` | **装配表**：每个对象接哪个定时器/引脚 + 串口中断分发 |

**`Algorithm/` — 纯算法（6 文件 / 416 行）**

| 文件 | 一句话 | 状态 |
| :-- | :-- | :-- |
| `kinematics.hpp/.cpp` | 麦轮正/逆运动学 | 完整 |
| `odometer.hpp/.cpp` | 积分中值法航迹推算 | 完整 |
| `pid.hpp/.cpp` | 位置式 / 增量式双模式 PID | 完整，**未接线** |

**`Application/` — 业务层（13 文件 / 1353 行）**

| 文件 | 一句话 | 状态 |
| :-- | :-- | :-- |
| `app_config.hpp` | 全部上层参数（节拍、尺寸、限速、容差） | 完整 |
| `app_runtime.h` | **纯 C** 两个函数声明，Core 层唯一入口 | 完整 |
| `app_runtime.cpp` | 组合根：建队列、装配对象、主循环 | 完整 |
| `chassis.hpp/.cpp` | 底盘：速度/位姿 → 四轮，里程计，失步检测 | **骨架** |
| `arm.hpp/.cpp` | 机械臂：5 关节插值 + 位姿表 + 回零 | **骨架** |
| `mission.hpp/.cpp` | 任务码 → 步骤表 → 状态机执行 | **骨架** |
| `vision.hpp/.cpp` | 视觉字节流 → 结构化目标 + 任务码 | **骨架** |
| `command.hpp/.cpp` | 上位机 8 个命令字的解析与分发 | 完整 |

**`Tool/` — 调试（2 文件 / 53 行）**

| 文件 | 一句话 |
| :-- | :-- |
| `vofa_plot.hpp/.cpp` | VOFA+ JustFloat 上报，1~8 通道 |

---

## 2. 依赖关系

### 2.1 分层

```
        Core (C)                 ← CubeMX 生成，只认下面那一个纯 C 头
          │  app_runtime.h
          ▼
    Application (C++17)          ← 业务：底盘 / 机械臂 / 任务 / 视觉 / 协议
      │      │      │
      │      │      └──────────▶ Algorithm (C++)    零硬件依赖
      │      ▼
      │   Instance (C++)         ← 装配：谁接在哪个定时器/引脚
      │      │
      ├──────┴──────▶ BSP (C++)  ← 驱动：只认句柄与引脚
      │                  │
      │                  ▼
      │              HAL / CMSIS
      └──────▶ Tool (C++) ──▶ BSP
```

**依赖只能向下。** 五条硬规则：

| # | 规则 | 违反的样子 |
| :-- | :-- | :-- |
| 1 | `app_runtime.h` 必须保持**纯 C** | 里面出现 `class`、`namespace`、C++ 头 |
| 2 | **具体硬件编号只允许出现在 `Instance/Src/board.cpp`** | BSP 头里出现 `&htim2` / `GPIOA` / `GPIO_PIN_4` |
| 3 | `Algorithm` 与 `Tool` 不得反向依赖 `Application` | `pid.hpp` include 了 `chassis.hpp` |
| 4 | 数量只在 `board_config.hpp` 定义一次 | 某处又写了个 `4` |
| 5 | **`Application` 可以驱动 BSP 对象，但看不见硬件标识符** | `chassis.cpp` 里出现 `htim` / `HAL_TIM_*` |

> 规则 5 的判据是「**这一层知不知道硬件细节**」，不是「有没有 include BSP 头」。
> `Chassis` 持有 `Stepper*` 并调 `SetSpeed()` 是允许且必要的；
> 一旦它自己算起了 PSC/ARR，就是分层破坏。

### 2.2 精确的 include 关系

看代码时按这张表判断"我这一层能看见什么"（省略了 `<cstdint>` 这类不影响分层的标准头）：

| 文件 | include 了什么 | 说明 |
| :-- | :-- | :-- |
| `kinematics.hpp`、`pid.hpp` | 无 | 纯算法，连 `<cmath>` 都在 .cpp 里 |
| `odometer.hpp` | `kinematics.hpp` | 要 `Velocity` |
| `bsp_display.hpp` | `<cstdint>` | 连 HAL 都不需要 |
| `bsp_stepper.hpp`、`bsp_encoder.hpp`、`bsp_gpio.hpp` | `stm32f4xx_hal.h` | 只要类型名 |
| `bsp_uart.hpp` | `stm32f4xx_hal.h`、`cmsis_os2.h` | 队列 ID |
| `bsp_imu.hpp` | `bsp_uart.hpp`、`cmsis_os2.h` | 复用它定义的 `Uart::Frame` |
| `board_config.hpp` | `<cstdint>` | 只有两个数字 |
| `board.hpp` | `board_config.hpp` + 6 个 BSP 头 + `cmsis_os2.h` | 装配表 |
| `board.cpp` | `board.hpp`、`usart.h`、`tim.h` | **全工程唯一碰 CubeMX 外设头的地方** |
| `arm.hpp` | `board_config.hpp`、`bsp_gpio.hpp`、`bsp_stepper.hpp` | 注意是 config 不是 board |
| `chassis.hpp` | `app_config.hpp`、`board_config.hpp`、`bsp_encoder.hpp`、`bsp_stepper.hpp`、`kinematics.hpp`、`odometer.hpp` | 同上 |
| `mission.hpp` | `arm.hpp`、`chassis.hpp`、`vision.hpp` | 同层横向 include 允许 |
| `vision.hpp` | `app_config.hpp`、`bsp_uart.hpp`、`cmsis_os2.h` | |
| `command.hpp` | `arm.hpp`、`chassis.hpp`、`mission.hpp`、`bsp_uart.hpp` | |
| `vofa_plot.hpp` | `bsp_uart.hpp` | |
| `Core/Src/freertos.c` | `FreeRTOS.h`、`task.h`、`cmsis_os2.h`、`main.h`、`app_runtime.h` | **唯一的 C → C++ 边** |

### 2.3 C 与 C++ 的桥

```
Core/Src/freertos.c  (C)
   │  #include "app_runtime.h"        ← 纯 C 声明，零 C++ 依赖
   ▼
App_Init() / App_ControlTaskLoop()
   │  ← 定义在 app_runtime.cpp，链接属性从声明继承，符号未修饰
   ▼
Application/Src/app_runtime.cpp  (C++)
   │  static Chassis s_chassis{g_stepper, g_encoder};
   │  static Arm     s_arm{g_arm_joint, g_arm_limit};
   │  static Mission s_mission{s_chassis, s_arm, s_vision};
   ▼
Chassis / Arm / Mission / Vision / CommandRouter
```

- `app_runtime.h` 只有 2 个函数声明，没有 `class`、没有 `namespace`。
- `Chassis`、`Arm`、`Stepper` 这些类型对 Core 层**完全不可见**，改它们的头不会触发 `freertos.c` 重编译。
- 定义处**不要**重复写 `extern "C"`——链接属性从声明继承。
- HAL 的 `HAL_UARTEx_RxEventCallback` 是 C 链接弱函数，在 `board.cpp` 里用 `extern "C"` 覆盖，
  按 `huart` 遍历 `g_uarts[]` 找到对应实例，转发给它的 `OnRxEvent()`。**全工程唯一一处分发。**

---

## 3. 各部分功能

### 3.1 `Algorithm/` — 纯算法

| 类型 | 接口 | 要点 |
| :-- | :-- | :-- |
| `Velocity{vx, vy, omega}` | — | 单位 mm/s、mm/s、rad/s |
| `WheelSpeed{lf, rf, lb, rb}` | — | 四轮线速度，单位 mm/s |
| `MecanumKinematics` | `Inverse(Velocity)`、`Forward(WheelSpeed)` | 逆解 `lf = vx - vy - (a+b)ω` 等四式；**vy 符号取决于辊子 X 型/O 型，反了四个式子一起取反** |
| `Pose{x, y, theta}` | — | mm、mm、rad |
| `Odometer` | `Update(Velocity, dt_s)`、`Get()`、`Reset(Pose)` | 积分中值法，先旋转再积分 |
| `PID` | `Calculate(target, current, dt_s)`、`SetGains()`、`SetMode()` | `Mode::Positional` / `Mode::Incremental`，**目前无调用者** |

### 3.2 `Instance/` — 装配

- 提供 `g_stepper[4]`、`g_encoder[4]`、`g_arm_joint[5]`、`g_arm_limit[5]`、`g_uart`/`g_vision_uart`/`g_imu_uart`、`g_uarts[3]`、`g_imu`、`g_display`。
- `Board_Init(cmd_queue, vision_queue, imu_queue)` 打开所有外设并绑定队列，必须在 `App_Init()` 里、对象构造完之后调。
- **换板子只改这一层**，上层一行不动。

### 3.3 `BSP/` — 驱动

| 类 | 关键接口 | 你要知道的 |
| :-- | :-- | :-- |
| `Stepper` | `Init`、`SetSpeed(rpm)`、`Stop`、`Enable(bool)` | 转速 = 脉冲频率 `f = |rpm|/60 × steps_per_rev`；改频率要重算 PSC/ARR 并写 `EGR=UG` 让新 PSC 立刻生效 |
| `Encoder` | `Init`、`Update(dt_s)`、`GetRpm`、`Reset` | 读-清零法：`delta = (int16_t)CNT; CNT = 0`，反转自然得负值 |
| `Uart` | `Init(queue)`、`Service`、`Send`、`OnRxEvent` | `Service()` 只做重挂兜底，正常时是空操作 |
| `DigitalIn` | `Read()` | `active_low` 在构造时决定，业务侧只看到「有效/无效」 |
| `DigitalOut` | `Set(bool)`、`Get()` | |
| `Imu` | `Init(queue)`、`Update`、`Get()`、`IsOnline()` | JY61P `0x55 0x53` 帧；`IsOnline()` 判「距上次解析成功」是否超过 `kImuTimeoutMs` |
| `Display` | `Init`、`Clear`、`ShowText`、`ShowTaskCode` | 面板型号未定，全是 TODO |

### 3.4 `Application/` — 业务

| 类 | 对外接口 | 内部状态 |
| :-- | :-- | :-- |
| `Chassis` | `Init`、`Update(dt_s)`、`SetVelocity`、`SetTargetPose`、`Stop`、`SetLimits`、`IsAtTarget`、`IsStalled`、`GetTarget/GetActual/GetPose`、`ResetPose` | `target_` / `applied_` / `actual_` 三个速度，`pose_mode_` 决定走哪条路 |
| `Arm` | `Init`、`Update(dt_s)`、`Goto(ArmPose)`、`Gripper(deg)`、`IsSettled`、`GetTargetPose` | `target_deg_[5]` / `current_deg_[5]` |
| `Mission` | `Init`、`Update`、`Start`、`GetState`、`GetStepIndex` | `plan_[8]` + `step_index_` + `state_` |
| `Vision` | `Init(queue)`、`Update`、`GetTarget`、`GetTaskCode(buf, size)`、`IsOnline` | `target_` + `task_code_[9]` |
| `CommandRouter` | `Init(queue)`、`Poll` | 无自有状态，只转发 |

**`Mission` 的设计要点**：它只决定「下一步去哪、做什么」，真正的运动由 `Chassis`/`Arm` 各自完成，
`Mission` 通过 `IsAtTarget()` / `IsSettled()` 观察它们是否完成。
所有「一次性动作」放在 `Enter()` 里，`Update()` 里只判断「该不该换状态」——避免每拍重复下发指令。

---

## 4. 必须遵守的规矩

### 4.1 分层

见 [2.1](#21-分层) 的五条硬规则。补充三条：

- `BSP` 不得认识「轮子」「关节」这类业务概念——它只认「一个步进」「一个编码器」。
- `Algorithm` 里不许出现 `HAL_*`、`htim`、`GPIO_*`，否则它就不能在 PC 上单测了。
- 新加一个外设：BSP 写驱动 → `board.cpp` 装配 → 上层只拿引用。

### 4.2 类型与常量

| 规矩 | 说明 |
| :-- | :-- |
| 数值一律 `constexpr` | 全工程 `.cpp` 里 `#define` 数量为 0 |
| 宏只留给预处理器必须介入的地方 | HAL 寄存器宏（`__HAL_TIM_SET_AUTORELOAD`）、`TIM_EGR_UG` 这类寄存器定义常量、`GPIOA`~`GPIOE`（`reinterpret_cast` 地址不能 constexpr） |
| 实现在 `.cpp`，只把要共享的放头文件 | `kMaxAutoReload` 这种只在本文件用的不要写进 `.hpp` |
| 内联只给单行取值/转发 | `GetRpm()`、`GetPose()`；有分支、多步计算、调 HAL 的一律放 `.cpp` |
| 字面量带后缀 | `0U`、`0.0f`，不要裸 `0` |
| 无符号数不要混 `int` | 循环变量用 `uint8_t`/`uint32_t`，避免隐式转换告警 |
| 不写 `using namespace` | 包括在 `.cpp` 里 |

### 4.3 校验的边界

**只校验外部输入和硬件返回码；不校验自己刚算出来的值，也不校验编译期已知的量。**

| 该校验 | 不该校验 |
| :-- | :-- |
| 串口收到的帧长、命令字 | `n <= kUartFrameBytes`（HAL 不可能超） |
| `osMessageQueuePut` 的返回码 | 构造函数收到的 `&htim2` 是否为空 |
| `HAL_*` 的 `HAL_OK`/`HAL_BUSY` | `dt_s > 0`（编译期常量 0.01） |
| 视觉帧的 `CRC16` | `rpm` 是否在 ±1000（调用方已限幅） |

反过来，**该加的**别省：`Arm::Gripper(degree)` 目前没有行程钳位，超程会撞限位。

### 4.4 注释

- 文件头 `/** @file @brief */`，每个函数 `/** @brief @param @return */`。
- 函数**体内**的实现步骤用 `/* */`（实测 `.cpp` 里行首 `//` 数量 = 0，`//` 只出现在 `#endif` 之后）。
- 注释解释**为什么**，不解释"做了什么"（代码本身已经说了）。
- `@todo` 必须写清输入输出和坑，不接受「此处待补充」。
- 文档里只解释含义，不抄数值（数值以代码为准）。

### 4.5 并发与中断

- `.ioc` 里**永远只留一个任务** `motorTask`。应用层的任务用 `osThreadNew` 在 `App_Init()` 里建，CubeMX 重新生成不会丢。
- 控制任务**禁止阻塞**：不许 `osDelay`、不许等信号量、不许等 Flash 擦写。
- 跨任务只走**命令队列**，不直接调 `SetTargetPose()`（`Pose` 是 3 个 float，不是原子的）。
- ISR 优先级**必须 ≥ 5**（`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`），小于会在 `osMessageQueuePut` 里断言。
- ISR 里只做「搬运 + 投递」，不做解析、不做浮点运算。

### 4.6 生成代码

- `Core/`、`Drivers/`、`Middlewares/`、`cmake/` 只在 `USER CODE BEGIN/END` 之间写字。
- `MX_*_Init()` 函数体内**没有** USER CODE 段，改那里一定会被覆盖。需要定制就在 `main()` 的 USER CODE 段里自己调一次。
- 例：`HAL_RCC_DeInit()` 就在 `main()` 的 `/* USER CODE BEGIN Init */` 里，不在 `SystemClock_Config()` 里。

### 4.7 单点事实源

| 事实 | 唯一位置 |
| :-- | :-- |
| 有几个轮子/关节 | `Instance/Inc/board_config.hpp` |
| 每个对象接哪个定时器/引脚 | `Instance/Src/board.cpp` |
| 上层参数（节拍、尺寸、限速、容差） | `Application/Inc/app_config.hpp` |
| 上位机协议 | `Application/Inc/command.hpp` 的文件头注释 |
| 排版 | `.clang-format` |

**不要在多处写同一个数字。** 需要就引用常量。

### 4.8 提交前检查

```bash
cmake --build --preset Debug     # 必须 0 error
clang-format -i <改过的文件>       # 排版交给工具，不要手对空格
```

外加三条人工检查：

1. 新增的 `#include` 有没有破坏 [2.2](#22-精确的-include-关系) 的依赖表？
2. 新增的数字有没有命名？有没有写进 `app_config.hpp` 而不是散在 `.cpp` 里？
3. 有没有为了"让它别崩"而加判空？（见 [4.3](#43-校验的边界)）

---

## 5. 命名详解

### 5.1 三层结构

所有标识符按 `前缀 + 主体 + 后缀` 读：

```
g_  stepper                     全局对象
k   ControlPeriod   Ms          编译期常量 + 单位
    target          rpm_        含义 + 单位 + 成员标记
```

| 位置 | 规则 | 例 |
| :-- | :-- | :-- |
| 文件 | `snake_case`，BSP 加 `bsp_` | `bsp_stepper.cpp`、`board_config.hpp` |
| 类 / 结构体 / 枚举 | `PascalCase` | `MecanumKinematics`、`MissionStep` |
| 函数 / 方法 | `PascalCase` | `SetVelocity()`、`OnRxEvent()` |
| 成员变量 | `snake_case` + **尾下划线** | `target_rpm_`、`stall_frames_` |
| 常量 | `k` 前缀 + `PascalCase` | `kWheelCount`、`kControlPeriodMs` |
| 全局对象 | `g_` 前缀 | `g_stepper`、`g_uart` |
| 文件内静态 | `s_` 前缀 | `s_chassis`、`s_cmd_queue` |
| 宏 | 全大写 | `MOTOR_TIM`、`UART_INSTANCE` |
| include guard | `__` + 文件名大写 | `__CHASSIS_HPP` |
| 局部变量 / 参数 | `snake_case`，无前缀 | `dt_s`、`target` |

**为什么 `k` 不是 `c`**：`c` 会跟 C 语言、`char` 前缀混淆；`k` 是 konstant（constant 的变体），来自 Google C++ 风格。
**为什么成员要尾下划线**：这样构造函数参数可以同名（`kp_(kp)`），且一眼看出「这是状态，不是局部变量」。

### 5.2 后缀 = 单位（最重要的一条）

**单位一律写进名字。** 看到没带单位的浮点变量就当它有 bug。

| 后缀 | 单位 | 例 |
| :-- | :-- | :-- |
| `_Ms` | 毫秒 | `kControlPeriodMs`、`kVisionTimeoutMs` |
| `_S` / `_s` | 秒 | `kControlPeriodS`、`dt_s` |
| `_Mm` | 毫米 | `kWheelHalfWheelbaseMm`、`x_mm` |
| `_MmPerS` | 毫米/秒 | `kChassisVelMaxMmPerS` |
| `_MmPerS2` | 毫米/秒² | `kChassisAccelMmPerS2` |
| `_RadPerS` | 弧度/秒 | `kChassisOmegaMaxRadPerS` |
| `_RadPerS2` | 弧度/秒² | `kChassisAngAccelRadPerS2` |
| `_Deg` | 度 | `kJointToleranceDeg`、`target_deg_` |
| `_DegPerS` | 度/秒 | `kJointSlewDegPerS` |
| `_Mdeg` | 千分之一度 | `yaw_mdeg`（用整型存角度，省一次浮点） |
| `_Hz` | 赫兹 | `step_clock_hz_` |
| `_rpm` / `_Rpm` | 转/分 | `target_rpm_`、`GetRpm()` |
| `_Ticks` | 定时器计数 | `pulse_ticks`、`programmed_ticks_` |
| `_Frames` | 拍数 | `stall_frames_` |
| `_Count` / `_Len` / `_Bytes` / `_Chars` | 个数 / 长度 | `kWheelCount`、`plan_len_`、`kUartFrameBytes` |

> **调度用毫秒，算法用秒。** `osDelayUntil` 吃 tick（ms），`Ki` 的量纲是 1/s、`Kd` 是 s，
> 所以算法侧一律用 `_S`。两者换算只在 `kControlPeriodS` 一处做。

### 5.3 动词 = 意图

| 动词 | 含义 | 谁在用 |
| :-- | :-- | :-- |
| `Init()` | 一次性初始化外设/状态。**不许阻塞** | 所有类 |
| `Update(dt_s)` | 每拍推进一步 | `Chassis`、`Arm`、`Mission`、`Vision`、`Imu`、`Encoder` |
| `Set*()` | 下一条指令，不保证立即生效 | `SetVelocity`、`SetTargetPose`、`SetSpeed`、`SetGains` |
| `Get*()` | 只读取值，`const` + 内联 | `GetRpm`、`GetPose`、`GetTarget` |
| `Is*()` | 返回 `bool` 的查询 | `IsAtTarget`、`IsSettled`、`IsOnline`、`IsStalled` |
| `Reset*()` | 强制改写状态，**不是**初始化 | `ResetPose`、`Encoder::Reset` |
| `Stop()` | 立即停车并清标志 | `Chassis`、`Stepper` |
| `Enable(bool)` | 驱动器使能（`Stepper` 是低有效） | `Stepper` |
| `Poll()` | 把队列**抽干**逐条执行 | `CommandRouter` |
| `Service()` | 通道自愈，正常时是空操作 | `Uart` |
| `Sample*()` | 读硬件，只做采样 | `Chassis::SampleWheels` |
| `Apply*()` | 把策略落成具体数值 | `Chassis::ApplyLimits` |
| `Program*()` | 写硬件寄存器 | `Stepper::ProgramPulse` |
| `Write*()` | 把数值下发到所有执行器 | `Chassis::WriteWheels` |
| `Enter()` | 状态机进入某状态时的**一次性**动作 | `Mission::Enter` |
| `Goto()` | 走到某个**预设**位姿 | `Arm::Goto` |
| `Build*()` | 构造一个数据结构 | `Mission::BuildPlan` |
| `Parse()` | 协议字节 → 结构体 | `CommandRouter::Parse`、`Imu::Parse` |
| `Send*()` | 输出到外部 | `Uart::Send`、`SendTelemetry` |
| `On*()` | 事件回调 | `Uart::OnRxEvent` |

**`Update` 和 `Set` 的区别**：`Set` 只是记下目标，`Update` 才真正推进。所以 `SetVelocity()` 之后轮子不会立刻转，
要等下一个 `Update()`。

### 5.4 全局对象（`g_`，定义在 `board.cpp`）

| 名字 | 类型 | 是什么 |
| :-- | :-- | :-- |
| `g_stepper[4]` | `Stepper` | 底盘四个轮子的步进，索引见 `kWheel*` |
| `g_encoder[4]` | `Encoder` | 底盘四个轮子的编码器，索引与 `g_stepper` 一一对应 |
| `g_arm_joint[5]` | `Stepper` | 机械臂五个关节，索引见 `kJoint*` |
| `g_arm_limit[5]` | `DigitalIn` | 五个关节的限位开关，低有效 |
| `g_uart` | `Uart` | 上位机串口（USART1）：收命令、发波形 |
| `g_vision_uart` | `Uart` | 视觉模块串口（待定） |
| `g_imu_uart` | `Uart` | 姿态模块串口（待定） |
| `g_uarts[3]` | `Uart* const` | 上面三路的指针表。**中断分发和控制循环共用这一张表** |
| `g_imu` | `Imu` | 姿态模块对象（不是串口） |
| `g_display` | `Display` | 车载显示屏 |

> `g_imu_uart` 是**串口**，`g_imu` 是**设备**。两个不同的东西，别混。

### 5.5 文件内静态（`s_`，定义在 `app_runtime.cpp`）

| 名字 | 类型 | 是什么 |
| :-- | :-- | :-- |
| `s_cmd_queue` | `osMessageQueueId_t` | 上位机命令队列，元素是 `Uart::Frame` |
| `s_vision_queue` | `osMessageQueueId_t` | 视觉帧队列 |
| `s_imu_queue` | `osMessageQueueId_t` | 姿态帧队列 |
| `s_chassis` | `Chassis` | 唯一底盘实例 |
| `s_arm` | `Arm` | 唯一机械臂实例 |
| `s_vision` | `Vision` | 唯一视觉实例 |
| `s_mission` | `Mission` | 唯一任务状态机 |
| `s_router` | `CommandRouter` | 命令分发器 |
| `s_telemetry[6]` | `float` | VOFA+ 上报缓冲 |
| `s_shown_code[9]` | `char` | 已显示过的任务码，用于去重 |

### 5.6 常量

**上层参数（`app_config.hpp`）**

| 名字 | 含义 |
| :-- | :-- |
| `kControlPeriodMs` / `kControlPeriodS` | 控制拍 10 ms / 0.01 s。**节拍与 `dt` 的唯一来源** |
| `kMissionPeriodMs` / `kMissionDivider` | 任务状态机 50 ms，靠 5 分频实现 |
| `kCmdQueueDepth` / `kVisionQueueDepth` / `kImuQueueDepth` | 三个队列的深度（8 / 4 / 4） |
| `kWheelHalfWheelbaseMm` | 半轴距 a：车体中心到前/后轴，**必须实测标定** |
| `kWheelHalfTrackMm` | 半轮距 b：车体中心到左/右轮，**必须实测标定** |
| `kChassisVelMaxMmPerS` / `kChassisOmegaMaxRadPerS` | 线速度 / 角速度上限 |
| `kChassisAccelMmPerS2` / `kChassisAngAccelRadPerS2` | 线/角加速上限，折成每拍增量；**给大了步进会失步** |
| `kStallSpeedRatio` / `kStallFrames` | 实际速度低于指令的这个比例、且连续这么多拍 → 判失步 |
| `kJointSlewDegPerS` | 关节角速度上限，同时是插值每拍的最大步长 |
| `kJointToleranceDeg` | 关节到位容差（死区）。没有它会在目标附近反复微调 |
| `kGripOpenDeg` / `kGripCloseDeg` | 夹爪开 / 合角度 |
| `kTaskCodeMaxLen` / `kVisionTimeoutMs` | 任务码最大字符数 / 视觉掉线判定 |

**板级事实（`board.cpp`，注意它们不在 `app_config.hpp`）**

| 名字 | 含义 |
| :-- | :-- |
| `kTimApb1ClockHz` / `kTimApb2ClockHz` | 定时器计数时钟 84 MHz / 168 MHz（APB1 定时器、APB2 定时器） |
| `kEncoderCountsPerRev` | 编码器一圈计数 = 线数 × 倍频 × 减速比 = 11 × 4 × 30 |
| `kEncoderLpfAlpha` | 一阶低通系数，越小越平滑越滞后 |
| `kStepperStepsPerRev` | 步进一圈脉冲 = 整步 × 细分 = 200 × 16 |

**BSP / 接口约束**

| 名字 | 所在 | 含义 |
| :-- | :-- | :-- |
| `kUartFrameBytes` | `bsp_uart.hpp` | 单帧最大字节数 32 |
| `kUartCount` | `board.hpp` | 板上串口数 3 |
| `kImuFrameBytes` / `kImuParseBytes` / `kImuTimeoutMs` | `bsp_imu.hpp` | 单帧 11 字节 / 跨包缓冲 64 字节 / 掉线判定 500 ms |
| `kVofaMaxChannels` / `kVofaFrameTailBytes` | `vofa_plot.hpp` | 最多 8 通道 / 帧尾 4 字节 |
| `kPlanMaxLen` | `mission.hpp` | 一次任务最多 8 步 |
| `kWheelCount` / `kJointCount` | `board_config.hpp` | 4 / 5。**数量只在这里定义** |
| `kWheelLeftFront` … `kWheelRightBack` | `board.hpp` | 轮子索引 0~3，紧挨数组声明 |
| `kJointBase` … `kJointGripper` | `arm.hpp` | 关节索引 0~4（0 底座、1 大臂、2 小臂、3 腕、4 夹爪） |

### 5.7 类成员逐个解释

**`Stepper`** — 一个步进电机

| 成员 | 含义 |
| :-- | :-- |
| `pulse_tim_` / `pulse_channel_` | 出 STEP 脉冲的定时器与通道 |
| `step_clock_hz_` | 该定时器的计数时钟。**构造时传入，不能查时钟树**（全局构造在 `SystemClock_Config()` 之前） |
| `dir_port_` / `dir_pin_` | 方向脚，高 = 正转 |
| `en_port_` / `en_pin_` | 使能脚，**低有效** |
| `steps_per_rev_` | 一圈脉冲数（整步 × 细分） |
| `target_rpm_` | 最近一次下发的目标转速 |
| `programmed_ticks_` | 已写进硬件的「每脉冲计数」，**周期没变就跳过重写**（避免 `EGR=UG` 截断当前脉冲） |

**`Encoder`** — 一个编码器

| 成员 | 含义 |
| :-- | :-- |
| `htim_` | 工作在编码器模式的定时器 |
| `counts_per_rev_` | 一圈计数（含倍频与减速比） |
| `lpf_alpha_` | 一阶低通系数 |
| `rpm_` | 滤波后的转速 |

**`Uart`** — 一路串口

| 成员 | 含义 |
| :-- | :-- |
| `huart_` | HAL 句柄 |
| `rx_queue_` | 收到帧后投递到哪 |
| `rx_buf_` | DMA 落点缓冲（`OnRxEvent` 从这儿 `memcpy` 出去） |

**`Chassis`** — 底盘（三个速度最容易搞混）

| 成员 | 含义 |
| :-- | :-- |
| `target_` | 上层**要的**（`CommandRouter` 或 `Mission` 给的目标） |
| `applied_` | 斜率限制后**真正下发的**。`WriteWheels()` 逆解的就是它 |
| `actual_` | 编码器**测得的**。只用于失步判断和遥测 |
| `pose_target_` | 位置模式的目标位姿 |
| `pose_mode_` | `true` = 位置模式，`false` = 速度模式。**由最后调的那个 `Set*` 决定** |
| `at_target_` | 位置模式是否已到位 |
| `vel_max_` / `omega_max_` | 运行时可改的速度上限（对应 `SetLimits()`） |
| `stall_frames_` / `stalled_` | 连续跟不上的拍数 / 失步标志 |
| `kinematics_` / `odometer_` | 麦轮换算 / 位姿积分器 |

```
target_  ──ApplyLimits(dt)──▶  applied_  ──Inverse──▶  四轮 ──▶ 步进
  ▲                                │
  │                                └──odometer_.Update()──▶ 位姿
  │
actual_  ◀──Forward──  四轮 ◀──SampleWheels── 编码器
```

**`Arm`** — 机械臂

| 成员 | 含义 |
| :-- | :-- |
| `joint_` / `limit_` | 指向板级关节数组 / 限位数组首元素 |
| `target_deg_` | 五个关节的**目标**角度，度。由 `Goto()` 从位姿表写入 |
| `current_deg_` | **软件推算**的当前角度（步进没有编码器，只能算） |
| `pose_` | 最近一次 `Goto()` 请求的位姿，**不是实测位姿** |
| `settled_` | 五个关节是否全部到位 |

> ⚠️ 现在 `MoveJoint()` 和 `PoseTable()` 还是 TODO，所以 `settled_` **恒为 `true`**。
> 谁写 `while (!arm.IsSettled())` 都会一次不等直接穿过。实现这两个函数时一并解决。

**`Mission`** — 任务状态机

| 成员 | 含义 |
| :-- | :-- |
| `plan_[kPlanMaxLen]` | 本次任务的步骤表，每步是 `{zone, action}` |
| `plan_len_` | 步骤表实际长度（0 表示没计划） |
| `step_index_` | 当前执行到第几步 |
| `state_` | `Idle` / `Navigating` / `Manipulating` / `Returning` / `Done` / `Fault` |

**`Vision`** — 视觉

| 成员 | 含义 |
| :-- | :-- |
| `target_` | 最近一次物料识别结果（坐标、颜色、形状、是否有效） |
| `task_code_[9]` | 任务码 ASCII，结尾补 0 |
| `last_rx_tick_` | 最近一次**有效帧**的系统 tick（不是最后一次收到字节） |

**`PID`** — 记号约定（配位置式/增量式两套公式）

| 成员 | 含义 |
| :-- | :-- |
| `kp_` / `ki_` / `kd_` | 三个增益。`ki_` 量纲 1/s，`kd_` 量纲 s |
| `output_limit_` | 输出限幅（对称） |
| `integral_limit_` | 积分限幅，仅位置式使用（抗积分饱和） |
| `mode_` | `Positional` / `Incremental` |
| `integral_` | 位置式的积分累计 |
| `output_prev_` | 增量式的 `u[k-1]` |
| `error_prev1_` / `error_prev2_` | `e[k-1]` / `e[k-2]`。**1 是上一拍，2 是上上拍**，不是「第 1 个误差」 |

### 5.8 六组最容易混的名字

| 对比 | 区别 |
| :-- | :-- |
| `Chassis::target_` vs `Stepper::target_rpm_` | 前者是车体速度（`vx/vy/ω`），后者是**单轮**转速。前者经运动学才变成后者 |
| `target_` vs `applied_` vs `actual_` | 要的 / 限速后下发的 / 测得的。见上面的流程图 |
| `Arm::pose_` vs `Chassis::pose_target_` | 前者是「臂的哪个预设位姿」（枚举），后者是「车要开到的坐标」（`Pose`） |
| `settled_` vs `at_target_` | 前者是机械臂到位，后者是底盘到位 |
| `error_prev1_` vs `error_prev2_` | 上一拍 / 上上拍 |
| `g_imu_uart` vs `g_imu` | 串口对象 / 设备对象 |

### 5.9 命名里反复出现的词

| 词 | 含义 |
| :-- | :-- |
| `slew` | 斜率限制。`slew_rpm_` = 限速后的转速，`kJointSlewDegPerS` = 每秒最多变多少度 |
| `stall` | 失步/堵转。指令速度明显高于实测速度且持续多拍 |
| `limit` | 限幅值（不是"限制动作"）。`output_limit_`、`integral_limit_` |
| `frame` | 一帧字节。`Uart::Frame` |
| `tick` | FreeRTOS 系统节拍，1 tick = 1 ms（`configTICK_RATE_HZ 1000`） |
| `lpf` | 一阶低通滤波 |
| `pose` | 位姿（位置 + 朝向） |
| `plan` | 任务步骤表 |
| `target` | 「想要达到的」，不是「已经达到的」 |

---

## 6. 运行时数据流

**控制任务**（CubeMX 生成的 `motorTask`，`osPriorityAboveNormal`，10 ms）

```
App_ControlTaskLoop()
   ├─ for port in g_uarts: port->Service()   通道自愈，正常时是空操作
   ├─ s_router.Poll()                        取帧 → 解析 → 分发到 Chassis / Arm / Mission
   ├─ s_vision.Update()                      抽干视觉队列 → 更新 Target / 任务码
   ├─ if (tick % 5 == 0) s_mission.Update()  任务状态机，20 Hz
   ├─ s_chassis.Update(0.01f)                采样 → 反算 → 限速 → 下发
   ├─ s_arm.Update(0.01f)                    关节插值 → 下发
   ├─ g_imu.Update()                         抽干 IMU 队列
   ├─ UpdateDisplay()                        任务码推屏（内容没变就跳过）
   ├─ SendTelemetry()                        VOFA+ 6 通道
   └─ osDelayUntil(wake_tick += 10)          绝对节拍，周期不漂移
```

**启动顺序**（`App_Init()`，在 `osKernelStart()` **之前**跑，所以不许阻塞）

```
1. osMessageQueueNew × 3            建三个队列
2. Board_Init(...)                  打开外设 + 绑定队列
3. s_vision.Init() / s_router.Init()   绑定队列
4. s_chassis.Init() / s_arm.Init()   启动 PWM、放开驱动器
5. s_mission.Init()                 进 Idle
```

> 第 4 步不能写「等限位回零」——那时调度器还没跑，`osDelay` 会死等。
> 回零要做成 `Arm::Update()` 里的一个状态。

**串口接收**走独立中断，不占控制任务：

```
UART RX (DMA + IDLE) → HAL_UARTEx_RxEventCallback（中断，~5 µs）
   → board.cpp 按句柄认回串口 → Uart::OnRxEvent → osMessageQueuePut（满则丢）
   → 下一拍 Service()/Update() 取走
```

---

## 7. 上位机协议

串口：USART1，115200-8-N-1。

**下发（PC → 板）**：1 字节命令字 + 若干小端 float，无帧头无校验。

| 命令字 | 参数 | 帧长 | 含义 |
| :-- | :-- | --: | :-- |
| `0x01` | 3 × float：vx, vy, ω | 13 | 车体速度 mm/s、mm/s、rad/s |
| `0x02` | 3 × float：x, y, θ | 13 | 走到指定位姿（位置模式） |
| `0x03` | 无 | 1 | 立即停车 |
| `0x04` | 无 | 1 | 按视觉已识别的任务码开始执行 |
| `0x05` | 1 × float：位姿序号 | 5 | 机械臂去某个 `ArmPose` |
| `0x06` | 1 × float：角度 | 5 | 夹爪开合 |
| `0x07` | 2 × float：x, y | 9 | 重置里程计原点 |
| `0x08` | 2 × float：v, ω | 9 | 运行时改速度上限 |

示例（串口助手直接发十六进制）：

```
01 00 00 96 43 00 00 00 00 00 00 00 00    → vx = 300 mm/s，不横移不转
03                                        → 停车
```

> **帧长必须精确匹配**：`Parse()` 会按命令字核对 `(len - 1) == 参数个数 × 4`，不等就丢帧。

**上传（板 → PC）**：VOFA+ **JustFloat**，6 通道，每帧 28 字节。

| 通道 | 内容 |
| :-- | :-- |
| CH0~2 | 目标 vx / vy / ω |
| CH3~5 | 实测 vx / vy / ω |

VOFA+ 里数据格式选 **JustFloat**、元素个数填 **6**。

---

## 8. 构建、格式化、调试

```bash
cmake --preset Debug          # 配置（只需一次）
cmake --build --preset Debug  # 编译
```

产物 `build/Debug/Motor520.elf`，附 `.map` 与 `compile_commands.json`（clangd 靠它跳转）。

| 配置 | 选项 | 什么时候用 |
| :-- | :-- | :-- |
| Debug | `-Og -g3` | 日常开发、单步调试 |
| Release | `-O2 -g0` | 测极限性能、出比赛版本 |

> 优化等级写在**根 `CMakeLists.txt`**。`cmake/gcc-arm-none-eabi.cmake` 由 CubeMX 生成，改了会被覆盖。

其它约定：

- 源文件由 `file(GLOB_RECURSE ... CONFIGURE_DEPENDS)` 收集，**新增 `.cpp` 不用改脚本**。
- `add_executable(${CMAKE_PROJECT_NAME})` 必须保持**无参**。若 IDE 往里塞源文件，删掉。
- C++ 裁剪：`-fno-exceptions -fno-rtti -fno-threadsafe-statics`。

### 格式化

```bash
clang-format -i Application/**/*.cpp Application/**/*.hpp Algorithm/**/*.cpp \
  Algorithm/**/*.hpp BSP/**/*.cpp BSP/**/*.hpp Instance/**/*.cpp Instance/**/*.hpp Tool/**/*.cpp
```

**只格式化这五个目录。** `Core/`、`Drivers/`、`Middlewares/` 是生成代码，动了会跟下次生成打架。

要点：Allman 大括号、4 空格、120 列、指针贴类型、构造初始化列表一行一个、成员尾注释成列对齐。

> 数据表（`board.cpp` 的装配表）**不要用尾注释**——对齐会把行顶过 120 列被折行，表就散了。标签写行首。

### 调试

- `dap.cfg` 是 OpenOCD 的 CMSIS-DAP 配置，Launched 时用 `Motor520.elf`。
- HardFault 时先看 `Error_Handler()` 的调用栈；`HAL_*` 返回 `HAL_ERROR` 的位置往往是线索。
- 波形用 VOFA+，串口选 JustFloat，6 通道。

---

## 9. 参数表

上层参数在 `Application/Inc/app_config.hpp`，板级事实在 `Instance/Src/board.cpp`。

| 项 | 值 | 位置 |
| :-- | :-- | :-- |
| `kControlPeriodMs` / `kMissionPeriodMs` | 10 / 50 | app_config.hpp |
| `kWheelHalfWheelbaseMm` / `kWheelHalfTrackMm` | 75 / 75 | app_config.hpp。**必须实测** |
| `kChassisVelMaxMmPerS` / `kChassisOmegaMaxRadPerS` | 600 / 3.0 | app_config.hpp |
| `kChassisAccelMmPerS2` | 800 | app_config.hpp。给大了步进会失步 |
| `kJointSlewDegPerS` / `kJointToleranceDeg` | 90 / 0.5 | app_config.hpp |
| `kEncoderCountsPerRev` | 11 × 4 × 30 | board.cpp。线数 × 倍频 × 减速比 |
| `kEncoderLpfAlpha` | 0.3 | board.cpp |
| `kStepperStepsPerRev` | 200 × 16 | board.cpp。整步 × 细分 |
| `kUartFrameBytes` | 32 | bsp_uart.hpp |
| `kVofaMaxChannels` | 8 | vofa_plot.hpp |

---

## 10. 换硬件改哪里

| 变更 | 改动位置 |
| :-- | :-- |
| 换引脚、换定时器 | `Instance/Src/board.cpp` 的数组初始化 |
| 加第 5 个轮子 | `board_config.hpp` 的 `kWheelCount` + `board.hpp` 加索引 + `board.cpp` 加一项 |
| 加 1 个关节 | `board_config.hpp` 的 `kJointCount` + `board.cpp` 加一项 + `arm.cpp` 位姿表每行加一列 |
| 换减速比 / 编码器线数 | `board.cpp` 的 `kEncoderCountsPerRev` |
| 换驱动器细分 | `board.cpp` 的 `kStepperStepsPerRev` |
| 换串口 | `board.cpp` 的 `Uart g_xxx_uart{&huartX}` + `g_uarts[]` |
| 换 MCU 型号（F4 → F1 / GD32） | 只改 `BSP/Src/*.cpp`，上层不动 |

`BSP` 的驱动类都是普通类，天然支持多实例；**只有 `board.cpp` 知道有几个**。

---

## 11. 当前进度与待办

**已实现（可直接跑）**

- 单任务调度 + `osDelayUntil` 绝对节拍
- 三路串口的多实例收发与帧队列；中断分发在 `board.cpp`
- 上位机 8 个命令字全部接通
- BSP 全部外设（除 `Display`）
- Algorithm 全部实现（麦轮正逆解、里程计）
- VOFA+ 6 通道上报

**TODO（框架就位，逻辑待填）**

| 位置 | 待填内容 |
| :-- | :-- |
| `Application/Src/chassis.cpp` | 轮速正解（`UpdateActual`）、斜率限制（`ApplyLimits`）、位姿模式（`UpdatePoseMode`）、下发（`WriteWheels`）、失步判断 |
| `Application/Src/arm.cpp` | 限位回零（**必须做成 `Update()` 里的状态**）、关节插值（`MoveJoint`）、位姿表数值（`PoseTable`） |
| `Application/Src/mission.cpp` | 任务码解析（`BuildPlan`）、分区位姿表（`ZonePose`）、`ArmPoseFor` |
| `Application/Src/vision.cpp` | 视觉帧解析（`0xAA 0x55 | TYPE | LEN | PAYLOAD | CRC16`） |
| `BSP/Src/bsp_display.cpp` | 只差面板驱动本身（型号未定） |

**已知问题**

1. **CubeMX 还没配的定时器**：`board.cpp` 里 13 个对象还没接线（见 [0 节](#0-新队友第一小时)）。配好之前上电在 `Board_Init()` 里 HardFault——有意的，别加判空。
2. **步进开环，底盘没有速度 PID**。`Algorithm/pid.cpp` 保留但未接线。
3. **路径规划还没有**。`Chassis` 只会直线走向目标位姿。
4. **下发协议无帧头无校验**。现场干扰大时建议加 CRC16。
5. **`configCHECK_FOR_STACK_OVERFLOW` 未开启**。
6. `Error_Handler()` 是裸死循环，故障时无可观测信息。
7. **IMU 解析了但没人用**：`Imu::Get()` 零调用，航向修正待做。
8. **`Arm::settled_` 恒为 true**（`MoveJoint` 是空函数），上层别依赖它。

---

## 12. 待决策

| # | 问题 | 影响 |
| :-- | :-- | :-- |
| 1 | 定时器预算：需 13 个（9 路 PWM + 4 编码器），F407VE 只有 12 个能出 PWM | 决定 `board.cpp` 怎么填。推荐「9 路硬件 PWM + 2 路编码器 + 里程计用指令速度」 |
| 2 | 底盘要不要闭环（用编码器校正失步） | 决定 `pid.cpp` 留不留 |
| 3 | `bsp_display` 用什么面板（SSD1306 / TM1637 / 74HC595） | 决定驱动怎么写；SSD1306 全屏刷新 22 ms，须单独开任务 |
| 4 | `Arm::Goto()` 是否连夹爪一起覆盖 | 决定位姿表到 4 列还是 5 列 |

---

## 13. 多人协作

**版本控制**：工程已纳入 Git 管理。两个人同时改一个文件仍是最大的风险，所以约定两条：

1. **按依赖边界分工**，不要按文件数平均分——同一层的两个文件经常挂在同一条编译依赖链上（见 [2.2](#22-精确的-include-关系)）。
2. **头文件改动先沟通**：`Application/Inc/*.hpp`、`BSP/Inc/*.hpp` 里的函数签名是所有人的契约，改一处会波及队友。

**分工建议**（按依赖关系切，不要按文件切）：

| 人 | 负责 | 主要文件 |
| :-- | :-- | :-- |
| A | 底盘 + 运动学 | `chassis.cpp`、`kinematics.cpp`、`odometer.cpp` |
| B | 机械臂 + 视觉 | `arm.cpp`、`vision.cpp`、`bsp_imu.cpp` |
| C | 任务流程 + 上层 | `mission.cpp`、`command.cpp`、`app_runtime.cpp` |

**提交前必做**：

```bash
cmake --build --preset Debug   # 0 error
clang-format -i <改过的文件>     # 排版交给工具，不要手对空格
```

**不要提交**：

| 类别 | 具体 |
| :-- | :-- |
| 构建目录 | `build/`、`build*/`、`cmake-build-*/` |
| 编译中间文件 | `*.o`、`*.obj`、`*.d`、`*.elf`、`*.bin`、`*.hex`、`*.map`、`*.su` |
| 日志 | `*.log`，含 CLion 崩溃留下的 `hs_err_pid*.log` / `replay_pid*.log` |
| 工具与 IDE | `.codex/`、`.idea/`、`.settings/`、`.vscode/`、`.cache/` |

这些规则都在 `.gitignore` 里。新增构建目录或工具目录时补一行，用 `git check-ignore -v <路径>` 验证规则是否生效；**不要**把 `Core/`、`Drivers/`、`Middlewares/`、`cmake/stm32cubemx/`、`Motor520.ioc`、`.mxproject` 忽略掉，缺了它们工程配置不起来。
