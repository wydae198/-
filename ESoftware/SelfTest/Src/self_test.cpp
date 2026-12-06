/**
 * @file    self_test.cpp
 * @brief   自检固件的装配与执行。
 *
 * 这里只做三件事：初始化参与者、按表跑用例、停机。用例本身在四个
 * test_*.cpp 里，各自独立，加一组用例只是往 kCases 里加一行。
 */

#include "self_test.hpp"

#include "board.hpp"
#include "bsp_uart.hpp"
#include "cmsis_os2.h"
#include "self_test_config.hpp"
#include "test_report.hpp"

#include "pid.hpp"

osMessageQueueId_t g_selftest_targetSpeed_rx_queue = nullptr;
osMessageQueueId_t g_selftest_pid_rx_queue = nullptr;

/** 一组用例：名字用于报告，函数返回 true 表示本组全过。 */
struct TestCase
{
    const char* name;
    bool (*run)(void);
};

/** 用例表。顺序即执行顺序，algorithm 放最前面：它不碰硬件，先证明工具链和算法是对的。 */
static const TestCase kCases[] = {
    {"algorithm", Test_Algorithm},
    {"gpio", Test_Gpio},
    {"motion", Test_Motion},
    {"uart", Test_Uart},
};

constexpr uint8_t kCaseCount = static_cast<uint8_t>(sizeof(kCases) / sizeof(kCases[0]));

void SelfTest_Init(void)
{
    g_selftest_targetSpeed_rx_queue = osMessageQueueNew(kSelftestQueueDepth, sizeof(Uart::Frame), nullptr);

    g_uart.Init(g_selftest_targetSpeed_rx_queue);

    /* 执行器由 motion 用例的设备表自己初始化：它知道哪些部位接了线，
     * 这里不再重复一份索引表。 */
    Test_MotionInit();
}

void SelfTest_Run(void)
{
    Report_NoteText("SELFTEST begin");

    uint32_t pass = 0U;
    uint32_t fail = 0U;

    for (uint8_t i = 0U; i < kCaseCount; ++i)
    {
        Report_CaseBegin(kCases[i].name);

        /* 用例内部通过 Report_Check 记录断言；它自己返回的 ok 是冗余的兜底，
         * 两者都成立才算这组通过。 */
        const bool self_ok = kCases[i].run();
        const bool report_ok = Report_CaseEnd(kCases[i].name);

        if (self_ok && report_ok)
        {
            ++pass;
        }
        else
        {
            ++fail;
        }
    }

    Report_Summary(pass, fail);
}
void SelfTest_App(void)
{
    static uint32_t Runtime = osKernelGetSysTimerCount();
    static float s_lt_rpm = 0.0f;
    static PID s_Position(1.0f,0.1f,1.0f,100.0f,100.0f,PID::Mode::Incremental);
    static PID s_Speed(1.0f,0.1f,1.0f,100.0f,100.0f,PID::Mode::Incremental);
    static float s_currentSpeed = 0.0f;
    static float s_rawSpeed;
    static float s_targetSpeed;
    static float s_targetPosition;
    while (true)
    {
        while (g_selftest_targetSpeed_rx_queue != nullptr)
        {
            osMessageQueueGet(g_selftest_targetSpeed_rx_queue,&s_targetPosition,nullptr,0);
            s_rawSpeed = s_Position.Calculate(s_targetPosition,s_currentSpeed,10);
        }
        g_stepper[kWheelLeftFront].SetSpeed(s_lt_rpm);
        g_stepper[kWheelLeftFront].Enable(true);
        Runtime += 10;
        osDelayUntil(Runtime);
    }
}
