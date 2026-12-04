/**
 * @file    test_report.cpp
 * @brief   自检报告的拼装与发送。
 */

#include "test_report.hpp"

#include "board.hpp"
#include "bsp_uart.hpp"
#include "cmsis_os2.h"
#include "self_test_config.hpp"

/** 正在拼装的行。 */
static char s_line[kReportLineBytes];

/** s_line 里已经填了多少字节。 */
static uint16_t s_len;

/** 本组用例已经失败的条数，Report_CaseBegin() 清零。 */
static uint32_t s_failures;

/** 所有组累计跳过的部位数，只增不清。 */
static uint32_t s_skips;

/** 留给行尾 CRLF 的字节数，拼正文时不能用掉。 */
constexpr uint16_t kLineTailBytes = 2U;

/**
 * @brief 等上一帧 DMA 发完。
 *
 * Uart::Send 走的是 HAL_UART_Transmit_DMA，上一帧没结束时新帧会拿到 HAL_BUSY
 * 被直接丢弃。报告宁可慢一点，也不能丢行——丢了就看不出哪组用例没跑。
 */
static void WaitTxReady(void)
{
    const uint32_t deadline = osKernelGetTickCount() + kSelftestTxTimeoutMs;

    while (g_uart.Handle()->gState != HAL_UART_STATE_READY)
    {
        if (static_cast<int32_t>(osKernelGetTickCount() - deadline) >= 0)
        {
            return;
        }

        osDelay(1U);
    }
}

/** @brief 在行尾补 CRLF 并发送出去，然后清空行缓冲。 */
static void SendLine(void)
{
    if (s_len == 0U)
    {
        return;
    }

    s_line[s_len++] = '\r';
    s_line[s_len++] = '\n';

    WaitTxReady();
    g_uart.Send(reinterpret_cast<const uint8_t*>(s_line), s_len);

    s_len = 0U;
}

/** @brief 追加一个字符，超出容量就丢弃。 */
static void AppendChar(char value)
{
    if (s_len < (kReportLineBytes - kLineTailBytes))
    {
        s_line[s_len++] = value;
    }
}

/** @brief 追加一段文本。 */
static void AppendText(const char* text)
{
    while (*text != '\0')
    {
        AppendChar(*text);
        ++text;
    }
}

/** @brief 追加一个有符号整数。 */
static void AppendInt(int32_t value)
{
    char digits[12];
    uint8_t count = 0U;

    if (value < 0)
    {
        AppendChar('-');
    }

    uint32_t magnitude = (value < 0) ? static_cast<uint32_t>(-value) : static_cast<uint32_t>(value);

    do
    {
        digits[count++] = static_cast<char>('0' + (magnitude % 10U));
        magnitude /= 10U;
    } while (magnitude != 0U);

    while (count > 0U)
    {
        --count;
        AppendChar(digits[count]);
    }
}

/**
 * @brief 追加一个保留一位小数的浮点数。
 *
 * 不用 printf 的 %f：它会把整个浮点格式化库（几 KB）拉进固件，而报告里只需要
 * 一位小数。按十倍放大取整再插小数点，够用且不依赖任何库。
 */
static void AppendFloat1(float value)
{
    const int32_t scaled = static_cast<int32_t>(value * 10.0f + ((value >= 0.0f) ? 0.5f : -0.5f));

    AppendInt(scaled / 10);

    int32_t fraction = scaled % 10;
    if (fraction < 0)
    {
        fraction = -fraction;
    }

    AppendChar('.');
    AppendChar(static_cast<char>('0' + fraction));
}

void Report_CaseBegin(const char* name)
{
    s_failures = 0U;
    s_len = 0U;

    AppendText("---- ");
    AppendText(name);
    SendLine();
}

bool Report_CaseEnd(const char* name)
{
    const bool passed = (s_failures == 0U);

    s_len = 0U;
    AppendText(name);
    AppendText(passed ? " PASS" : " FAIL");
    SendLine();

    return passed;
}

bool Report_Check(bool ok, const char* what)
{
    if (!ok)
    {
        ++s_failures;

        s_len = 0U;
        AppendText("  FAIL: ");
        AppendText(what);
        SendLine();
    }

    return ok;
}

bool Report_CheckNamed(const char* name, bool ok, const char* what)
{
    if (!ok)
    {
        ++s_failures;

        s_len = 0U;
        AppendText("  FAIL ");
        AppendText(name);
        AppendText(": ");
        AppendText(what);
        SendLine();
    }

    return ok;
}

void Report_Value(const char* name, const char* label, float value)
{
    s_len = 0U;
    AppendText("  ");
    AppendText(name);
    AppendChar(' ');
    AppendText(label);
    AppendChar('=');
    AppendFloat1(value);
    SendLine();
}

void Report_Move(const char* name, bool forward)
{
    s_len = 0U;
    AppendText("  >> ");
    AppendText(name);
    AppendText(forward ? " forward" : " reverse");
    SendLine();
}

void Report_Skip(const char* name, const char* reason)
{
    ++s_skips;

    s_len = 0U;
    AppendText("  skip ");
    AppendText(name);
    AppendText(" (");
    AppendText(reason);
    AppendText(")");
    SendLine();
}

void Report_Note(const char* label, int32_t value)
{
    s_len = 0U;
    AppendText("  ");
    AppendText(label);
    AppendChar('=');
    AppendInt(value);
    SendLine();
}

void Report_NoteFloat1(const char* label, float value)
{
    s_len = 0U;
    AppendText("  ");
    AppendText(label);
    AppendChar('=');
    AppendFloat1(value);
    SendLine();
}

void Report_NoteText(const char* text)
{
    s_len = 0U;
    AppendText("  ");
    AppendText(text);
    SendLine();
}

uint32_t Report_Failures(void)
{
    return s_failures;
}

uint32_t Report_Skips(void)
{
    return s_skips;
}

void Report_Summary(uint32_t pass, uint32_t fail)
{
    s_len = 0U;
    AppendText("SELFTEST pass=");
    AppendInt(static_cast<int32_t>(pass));
    AppendText(" fail=");
    AppendInt(static_cast<int32_t>(fail));
    AppendText(" skip=");
    AppendInt(static_cast<int32_t>(s_skips));
    SendLine();
}
