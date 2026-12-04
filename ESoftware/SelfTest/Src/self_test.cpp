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

osMessageQueueId_t g_selftest_rx_queue = nullptr;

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
    g_selftest_rx_queue = osMessageQueueNew(kSelftestQueueDepth, sizeof(Uart::Frame), nullptr);
    g_uart.Init(g_selftest_rx_queue);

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

void SelfTest_Halt(void)
{
    for (;;)
    {
        osDelay(1000U);
    }
}
