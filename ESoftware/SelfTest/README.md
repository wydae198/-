# SelfTest —— 上板自检固件

烧到真实板子上，用真实硬件跑断言，结果从 USART1 打印出来。**不是主机单元测试。**

## 它验什么

算法层能在 PC 上跑，但那样验不到最贵的东西：定时器有没有出脉冲、DIR 极性对不对、
编码器读回来的数是不是 10 rpm、哪个关节根本不转。自检固件验的正是这一层。

四个阶段：纯算法自证 → 限位电平 → **逐个部位驱动** → 串口通路。

## 怎么编

自检固件和正式固件是同一份源码、同一个 CMake 目标、同一个构建目录，只差一个开关。改 `CMakeLists.txt` 里这一行，然后直接重新编译：

```cmake
set(SELFTEST OFF)   # 改成 ON 就是自检固件
```

```powershell
cmake --build --preset Debug     # 两种模式产物都是 build/Debug/Motor520.elf
```

CMake 发现 `CMakeLists.txt` 变化会自动重新 configure，只重编 `app_runtime.cpp` 一个 TU 再链接，实测 1.5 秒。没有 `-D` 参数，也不需要 `build/SelfTest` 这样的第二个目录。

| `SELFTEST` | FLASH | 行为 |
| :-- | --: | :-- |
| `OFF`（正式） | 28,728 B | 底盘 / 机械臂 / 任务流程 |
| `ON`（自检） | 31,252 B | 上电自检 → 打报告 → 停机 |

> 文件里用的是普通变量 `set()`，不是 `option()`。`option()` 只在缓存为空时生效，已经 configure 过的目录会一直沿用旧缓存——改文件里的 ON/OFF 会毫无反应。

## 上电后会发生什么

1. `App_Init()` 走自检分支：建一个队列、初始化 USART1、初始化**已接线**的执行器，
   **不碰** `Board_Init()`（它现在会去初始化两路 null 串口，正式固件本来就崩在那）；
2. 内核启动后，`App_ControlTaskLoop()` 第一件事是跑用例、打印报告，然后停机；
3. 串口 115200 8N1，会看到：

```
  SELFTEST begin
---- algorithm
  inverse lf=100.0
  inverse rf=100.0
  roundtrip vx=100.0
  roundtrip omega=0.8
  odometer x=1000.0
  odometer y=0.0
  spin theta=0.5
algorithm PASS
---- gpio
  limit bits=0
  按一下限位再看这一行,对应位翻转才算接对
gpio PASS
---- motion
  >> wheel lf forward
  wheel lf fwd=10.0
  >> wheel lf reverse
  wheel lf rev=-9.9
  skip wheel rf (no timer)
  skip wheel lb (no timer)
  skip wheel rb (no timer)
  skip joint base (no timer)
  skip joint shoulder (no timer)
  skip joint elbow (no timer)
  skip joint wrist (no timer)
  skip joint gripper (no timer)
motion PASS
---- uart
  rx frames=0
  loopback off, 短接 TX-RX 并把 kSelftestUartLoopback 置 true 才能验接收
uart PASS
SELFTEST pass=4 fail=0 skip=8
```

`>>` 那一行是给**人**看的：它出现在驱动之前，看到就知道现在该盯哪根轴。每个部位
正转 1.5 s、反转 1.5 s，所以整条自检跑完约 9 个部位 × 3 s ≈ 27 秒（已接线越多越久）。

`skip` 表示这一路**还没接线**，不是"测过了没问题"。接线之后自动变成实测，不需要
回来改自检代码。

## 四组用例在验什么

| 组 | 文件 | 验什么 | 失败通常意味着 |
| :-- | :-- | :-- | :-- |
| algorithm | `test_algorithm.cpp` | 麦轮逆解、正解往返、里程计积分 | 算法抄错，与硬件无关 |
| gpio | `test_gpio.cpp` | 五个限位开关的当前电平（**只报告不断言**） | 限位没接或极性反 |
| motion | `test_motion.cpp` | 每个已接线部位正反各转一次；轮子另用编码器验证方向与转速 | 见下表 |
| uart | `test_uart.cpp` | 发送 DMA 收尾正常；回环时验接收 | 串口或 DMA 配置 |

`motion` 对轮子的四条断言分别对应四种故障：

| 现象 | 断言的错 | 含义 |
| :-- | :-- | :-- |
| `fwd=0.0` | `fwd: no pulse` | 没脉冲：EN 没使能、驱动器没供电、STEP 脚没接对 |
| `fwd=-10.0` | `fwd: no pulse` 通过但方向反 | DIR 极性接反 |
| `fwd=2.5` | `fwd: rpm out of range` | 减速比 / 编码器线数 / 细分数三者之一标定错 |
| `rev=0.0` | `rev: no pulse` | DIR 那一路没接线 |

关节没有编码器，**不产生断言**：它到底走没走，只能靠人看 `>>` 那一行后面的动作。

## 改什么、在哪改

全部可调参数在 `Inc/self_test_config.hpp`：

- `kSelftestWheelMotorRpm` / `kSelftestWheelRpm` / `kSelftestRpmTolerance` —— 轮子转速与容差；
- `kSelftestJointMotorRpm` —— 关节转速，故意取小，避免顶到机械限位；
- `kSelftestMotionMs` —— 每个方向转多久；
- `kSelftestUartLoopback` —— 短接 TX-RX 之后置 true，才能验接收通路。

要加/改被测部位，改 `Src/test_motion.cpp` 顶部的 `kWheels[]` / `kJoints[]` 两张表——
名字、实例指针都在一起。**接线状态不在这两张表里**：`board.cpp` 里是 `nullptr` 就是
没接，自检用 `Stepper::IsReady()` 自动判出来。

加一组新用例：在 `Src/` 下写一个 `bool Test_Xxx(void)`，在 `self_test.cpp` 的
`kCases[]` 里加一行即可，不用动任何其它文件。
