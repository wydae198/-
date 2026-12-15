# Application 目录导读（先看这里）

这个目录是机器人的“业务层”。**分 5 个区，每个区只负责一件事：**

```
Application/
├── app_config.hpp / app_runtime.h / app_runtime.cpp   ← 总参数 + 总入口 + 主循环
├── Inc/common/       公共词汇（MaterialColor、MaterialShape）
├── Inc/device/       设备层（底盘 Chassis、机械臂 Arm、视觉 Vision、显示 DisplayService）
├── Inc/mission/      任务层（读码 → 解析 → 25 步计划 → 执行 → 计分 → 显示）
├── Inc/command/      命令层（上位机协议 CommandRouter）
└── Src/              与 Inc/ 对应的实现文件（同名成对）
```

## 30 秒看懂谁调用谁

```
app_runtime.cpp（创建对象 + 每 10ms 推一拍）
  ├─ CommandRouter     上位机命令入口
  ├─ Mission           导演：Idle → ReadingQr → Executing → Done / Fault
  │    ├─ StepExecutor 演员：一次做一步（导航到站 + 做动作）
  │    │    ├─ Chassis / Arm / Vision（设备能力）
  │    │    └─ station_map（站点坐标表）
  │    ├─ task_code_parser（任务码 → TaskSpec）
  │    ├─ task_planner（TaskSpec → 25 步计划）
  │    ├─ mission_stats（计分）
  │    └─ DisplayService（显示任务码/结果）
  └─ Chassis / Arm / Vision / DisplayService（每拍 Update）
```

**规则：箭头只能从上往下。** 设备层不认识比赛规则，任务层不直接操作硬件细节。

## 我想改 X，看哪里？

| 我想改 | 只改这个文件 |
|:-------|:-------------|
| 物料颜色/形状定义 | `Inc/common/material.hpp` |
| 任务码怎么解析 | `Src/mission/task_code_parser.cpp` 的 `task_code::Parse()`（当前空函数） |
| 一场比赛 25 步怎么排、码垛规则 | `Src/mission/task_planner.cpp` 的 `task_planner::BuildPlan()`（当前空函数） |
| 某个站点停在哪 | `Src/mission/station_map.cpp` 的 `station_map::PoseFor()`（当前空函数） |
| 读码/抓/放/码垛动作 | `Src/mission/step_executor.cpp` 的 5 个 `UpdateXxx()`（当前空函数） |
| 比赛阶段/失败后怎么办 | `Src/mission/mission.cpp` |
| 屏幕怎么显示、怎么去重 | `Src/device/display_service.cpp` |
| 底盘怎么动 | `Src/device/chassis.cpp` |
| 机械臂怎么动 | `Src/device/arm.cpp` |
| 视觉帧怎么解析 | `Src/device/vision.cpp` |
| 上位机命令字/分发 | `Src/command/command_router.cpp` |
| 对象怎么装配、主循环顺序 | `Src/app_runtime.cpp` |

## 当前留空的函数（按顺序填）

1. `Src/mission/task_code_parser.cpp` → `task_code::Parse`
2. `Src/mission/task_planner.cpp` → `task_planner::BuildPlan`
3. `Src/mission/station_map.cpp` → `station_map::PoseFor`
4. `Src/mission/step_executor.cpp` → `UpdateReadTaskCode`、`UpdatePickFromMaterial`、`UpdatePlaceAtCoarse`、`UpdatePickFromCoarse`、`UpdatePlaceAtTemp`
5. `BSP/Src/bsp_display.cpp` → 面板驱动

每个空函数上方都写清了“输入、要做什么、什么时候返回 `Running` / `Succeeded` / `Failed`”，照着补全即可。

更详细的说明（目录、依赖、调度时间线、比赛流程）见：[docs/业务层架构.md](../docs/业务层架构.md)。
