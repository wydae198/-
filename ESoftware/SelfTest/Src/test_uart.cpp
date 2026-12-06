/**
 * @file    test_uart.cpp
 * @brief   uart 用例：验证发送通路收尾正常，并按配置决定要不要验回环。
 *
 * 有一个绕不开的事实：这份报告本身就是通过 g_uart 发出来的。如果串口连第一个
 * 字节都发不出去，屏幕上什么都不会有，这时"测试失败"和"根本没跑"看起来一样。
 * 所以判据只能是间接的——发送 DMA 能回到 READY，说明 HAL 认为这一帧确实发完了。
 *
 * 接收通路默认不断言：除非把上位机的 TX 与 RX 短接，否则不会有任何帧回来，
 * 断言"收到帧"必然失败。把 kSelftestUartLoopback 置 true 才启用硬断言。
 */

#include "self_test.hpp"

#include "board.hpp"
#include "bsp_uart.hpp"
#include "cmsis_os2.h"
#include "self_test_config.hpp"
#include "test_report.hpp"

/**
 * @brief 等发送 DMA 回到空闲。
 * @return 在 kSelftestTxTimeoutMs 内回到 READY 返回 true
 */
static bool WaitTxIdle(void)
{
    const uint32_t deadline = osKernelGetTickCount() + kSelftestTxTimeoutMs;

    while (g_uart.Handle()->gState != HAL_UART_STATE_READY)
    {
        if (static_cast<int32_t>(osKernelGetTickCount() - deadline) >= 0)
        {
            return false;
        }

        osDelay(1U);
    }

    return true;
}

/**
 * @brief 在给定时间内统计接收队列里的帧数。
 * @param duration_ms 观察时长
 * @return 收到的帧数
 */
static uint32_t CountFrames(uint32_t duration_ms)
{
    uint32_t frames = 0U;
    const uint32_t deadline = osKernelGetTickCount() + duration_ms;

    while (static_cast<int32_t>(osKernelGetTickCount() - deadline) < 0)
    {
        Uart::Frame frame{};

        if (osMessageQueueGet(g_selftest_targetSpeed_rx_queue, &frame, nullptr, 0U) == osOK)
        {
            ++frames;
        }

        osDelay(1U);
    }

    return frames;
}

bool Test_Uart(void)
{
    bool ok = Report_Check(WaitTxIdle(), "tx: DMA did not return to READY");

    if (kSelftestUartLoopback)
    {
        const uint16_t length = static_cast<uint16_t>(sizeof(kSelftestLoopbackText) - 1U);
        g_uart.Send(reinterpret_cast<const uint8_t*>(kSelftestLoopbackText), length);
    }

    const uint32_t frames = CountFrames(kSelftestRxWaitMs);
    Report_Note("rx frames", static_cast<int32_t>(frames));

    if (kSelftestUartLoopback)
    {
        ok &= Report_Check(frames > 0U, "loopback: nothing back, check TX-RX short or baud rate");
    }
    else
    {
        Report_NoteText("loopback off, 短接 TX-RX 并把 kSelftestUartLoopback 置 true 才能验接收");
    }

    return ok;
}
