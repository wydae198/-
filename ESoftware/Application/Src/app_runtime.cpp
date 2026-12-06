/**
 * @file    app_runtime.cpp
 * @brief   组合根 + 控制任务循环。整个工程的「装配图」在这里。
 *
 * 这个文件只做三件事：
 *   1. 创建队列，把板级实例装配成底盘 / 机械臂 / 任务层；
 *   2. 提供一个控制任务循环，按固定节拍把各层推进一拍；
 *   3. 把遥测发出去、把任务码显示出来。
 *
 * 业务逻辑一律不写在这里——它只负责「谁调谁」。
 */

#include "app_runtime.h"

#include <cstring>

#include "app_config.hpp"
#include "arm.hpp"
#include "board.hpp"
#include "chassis.hpp"
#include "command.hpp"
#include "mission.hpp"
#include "self_test.hpp"
#include "vofa_plot.hpp"
#include "vision.hpp"

#include "cmsis_os2.h"

/* ============================ 全局装配 ============================ */
/* 顺序：板级实例（board.cpp）→ 设备组合（底盘 / 臂）→ 任务层。
 * 这里只做「谁依赖谁」的接线，不放任何业务逻辑。 */

static Chassis s_chassis{g_stepper, g_encoder};             /**< 四轮底盘 */
static Arm s_arm{g_arm_joint, g_arm_limit};                 /**< 五轴机械臂 */
static Vision s_vision;                                     /**< 视觉解析 */
static Mission s_mission{s_chassis, s_arm, s_vision};       /**< 任务状态机 */
static CommandRouter s_router{s_chassis, s_arm, s_mission}; /**< 命令分发 */

/* ============================ 内部函数 ============================ */

#if !APP_SELFTEST
/* 遥测和显示只服务于业务循环；自检模式跑完报告就停，不需要它们，
 * 放进来会让「0 warning」变成两条 -Wunused-function。 */

/* VOFA+ 通道顺序：目标 vx / vy / omega，实际 vx / vy / omega */
constexpr uint8_t kTelemetryChannels = 6U;
static float s_telemetry[kTelemetryChannels] = {};

/**
 * @brief 把底盘的目标速度和实际速度打包成 VOFA+ 帧发出去。
 */
static void SendTelemetry(void)
{
    const Velocity target = s_chassis.GetTarget();
    const Velocity actual = s_chassis.GetActual();

    s_telemetry[0] = target.vx;
    s_telemetry[1] = target.vy;
    s_telemetry[2] = target.omega;
    s_telemetry[3] = actual.vx;
    s_telemetry[4] = actual.vy;
    s_telemetry[5] = actual.omega;

    Vofa_SendFloats(g_uart, s_telemetry, kTelemetryChannels);
}

/**
 * @brief 把任务码刷到显示装置上。
 *
 * 显示装置唯一的拥有者，同时也是「要不要重刷」的判断者：面板每刷一次都要占用
 * 总线，而本函数每拍都会被调用，所以内容没变就不下发给驱动。
 */
static void UpdateDisplay(void)
{
    static char s_shown_code[kTaskCodeMaxLen + 1U] = {};
    char task_code[kTaskCodeMaxLen + 1U] = {};

    if (!s_vision.GetTaskCode(task_code, sizeof(task_code)))
    {
        return;
    }

    if (std::strcmp(task_code, s_shown_code) == 0)
    {
        return;
    }

    std::memcpy(s_shown_code, task_code, sizeof(s_shown_code));
    g_display.ShowTaskCode(task_code);
}
#endif

/* ============================ 对外入口 ============================ */

/**
 * @brief 创建队列、装配硬件、初始化各层对象。
 *
 * @note 在 `osKernelStart()` 之前调用一次，因此里面不能有任何阻塞等待。
 */
extern "C" void App_Init(void)
{
#if APP_SELFTEST
    /* 自检模式：只初始化被测试的那几个外设。不走 Board_Init()——它会把视觉串口和
     * IMU 串口一起初始化，而 board.cpp 里这两路现在是 nullptr，正式固件本来就
     * 崩在这一步，自检固件必须先绕开它，否则一个用例都跑不到。 */
    SelfTest_Init();
#else
    /* 三个队列只在初始化时用一次：句柄由 Board_Init 和各自的对象收下，
     * 这里不留成员，省掉三个「只在自检模式下未使用」的静态变量。 */
    const osMessageQueueId_t cmd_queue = osMessageQueueNew(kCmdQueueDepth, sizeof(Uart::Frame), nullptr);
    const osMessageQueueId_t vision_queue = osMessageQueueNew(kVisionQueueDepth, sizeof(Uart::Frame), nullptr);
    const osMessageQueueId_t imu_queue = osMessageQueueNew(kImuQueueDepth, sizeof(Uart::Frame), nullptr);

    Board_Init(cmd_queue, vision_queue, imu_queue);

    s_vision.Init(vision_queue);
    s_router.Init(cmd_queue);

    s_chassis.Init();
    s_arm.Init();
    s_mission.Init();
#endif
}

/**
 * @brief 控制任务的循环体，固定节拍推进。
 *
 * 顺序有讲究：先收命令再干活，否则本拍刚下发的命令要到下一拍才生效；
 * 串口自愈放在最前面，尽量早地把掉线的接收重新挂上。
 */
extern "C" void App_ControlTaskLoop(void)
{
#if APP_SELFTEST
    /* 自检模式：内核已经起来了，osDelay 可用。跑完所有用例、打印报告后停机，
     * 不再进入下面的控制循环——底盘和机械臂在自检模式下没有被初始化。 */
    SelfTest_Run();
    SelfTest_App();
#else

    uint32_t wake_tick = osKernelGetTickCount();
    uint32_t tick = 0U;

    for (;;)
    {
        for (Uart* port : g_uarts)
        {
            port->Service();
        }

        s_router.Poll();
        s_vision.Update();

        /* 任务状态机比控制慢，按拍分频。它和底盘在同一个任务里，
         * 所以直接改 Chassis / Arm 的目标不会产生跨任务竞争 */
        if ((tick % kMissionDivider) == 0U)
        {
            s_mission.Update();
        }

        s_chassis.Update(kControlPeriodS);
        s_arm.Update(kControlPeriodS);

        g_imu.Update();
        UpdateDisplay();
        SendTelemetry();

        wake_tick += kControlPeriodMs;
        osDelayUntil(wake_tick);
        ++tick;
    }
#endif
}

