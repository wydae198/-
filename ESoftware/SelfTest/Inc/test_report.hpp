/**
 * @file    test_report.hpp
 * @brief   自检结果的串口输出。
 *
 * 不用 printf：裸机上 printf 需要半主机或重定向 _write，会引入一大堆没用的
 * 库代码，而且默认走阻塞逐个字节发送。这里自己拼字符串，走现成的
 * Uart::Send（DMA），一行一帧。
 *
 * 输出格式固定，方便肉眼扫，也方便上位机按行匹配：
 * @code
 *   ---- motion
 *     >> wheel lf forward
 *     wheel lf fwd=10.0
 *     >> wheel lf reverse
 *     wheel lf rev=-9.8
 *     skip wheel rf (no timer)
 *   motion PASS
 *   SELFTEST pass=4 fail=0 skip=8
 * @endcode
 */

#ifndef __TEST_REPORT_HPP
#define __TEST_REPORT_HPP

#include <cstdint>

/** 一行报告的最大字节数，含换行。超出的部分被截断。 */
constexpr uint16_t kReportLineBytes = 96U;

/**
 * @brief 开始一组用例，打印标题并清零本组的失败计数。
 * @param name 组名，例如 "motion"
 */
void Report_CaseBegin(const char* name);

/**
 * @brief 结束一组用例，按本组是否有失败打印 PASS / FAIL。
 * @return 本组全过返回 true，本组有 skip 但仍全过也返回 true
 */
bool Report_CaseEnd(const char* name);

/**
 * @brief 记录一条断言。
 * @param ok      断言是否成立
 * @param what    断言的人类可读描述，失败时原样打印
 * @return 原样返回 ok，便于 `ok &= Report_Check(...)` 串联
 */
bool Report_Check(bool ok, const char* what);

/**
 * @brief 记录一条带部位名的断言，让失败行自己说明是哪个部位。
 * @param name    部位名，例如 "wheel lf"
 * @param ok      断言是否成立
 * @param what    断言描述
 * @return 原样返回 ok
 */
bool Report_CheckNamed(const char* name, bool ok, const char* what);

/**
 * @brief 打印一条带部位名的观测值，例如 `  wheel lf fwd=10.0`。
 * @param name  部位名
 * @param label 观测值名，例如 "fwd"
 * @param value 数值，保留一位小数
 */
void Report_Value(const char* name, const char* label, float value);

/**
 * @brief 提示「现在该看哪个部位动」，例如 `  >> wheel lf forward`。
 *
 * 驱动和断言之间隔着 1.5 秒，人要靠这一行知道该盯哪儿。
 *
 * @param name    部位名
 * @param forward true 为正向，false 为反向
 */
void Report_Move(const char* name, bool forward);

/**
 * @brief 报告一个没有测的部位，例如 `  skip wheel rf (no timer)`。
 *
 * skip 不计入失败，但单独计数：它说明这块板子上还有部位没接线，
 * 而不是「测过了没问题」。
 *
 * @param name   部位名
 * @param reason 跳过原因
 */
void Report_Skip(const char* name, const char* reason);

/**
 * @brief 打印一条整数形式的观测值，不断言。
 * @param label 名称，例如 "limit bits"
 * @param value 数值
 */
void Report_Note(const char* label, int32_t value);

/**
 * @brief 打印一条一位小数形式的观测值，不断言。
 * @param label 名称，例如 "rpm"
 * @param value 数值
 */
void Report_NoteFloat1(const char* label, float value);

/**
 * @brief 打印一条纯文本，不断言。
 * @param text 文本
 */
void Report_NoteText(const char* text);

/** @brief 本组已经发生的失败条数。 */
uint32_t Report_Failures(void);

/** @brief 到目前为止所有组跳过的部位数。 */
uint32_t Report_Skips(void);

/**
 * @brief 打印总成绩，例如 `SELFTEST pass=4 fail=0 skip=8`。
 * @param pass 通过的用例数
 * @param fail 失败的用例数
 */
void Report_Summary(uint32_t pass, uint32_t fail);

#endif // __TEST_REPORT_HPP
