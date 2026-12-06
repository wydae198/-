/**
 * @file    radar_test_report.hpp
 * @brief   雷达主机单测的报告输出。
 *
 * 对齐工程 SelfTest/Inc/test_report.hpp 的 API 与输出格式：
 * @code
 *   ---- protocol
 *   protocol PASS
 *   ---- scan
 *   scan PASS
 *   RADARTEST pass=3 fail=0 checks=67
 * @endcode
 *
 * 与板载版的区别只在输出目标：SelfTest 走 Uart::Send(DMA)，这里在 PC 上用
 * printf，不依赖 HAL / CMSIS。断言写法与分组结构完全一致，便于对照。
 */
#ifndef __RADAR_TEST_REPORT_HPP
#define __RADAR_TEST_REPORT_HPP

#include <cstdint>

/** @brief 开始一组用例：清零本组失败数，打印标题。 */
void Report_CaseBegin(const char* name);

/** @brief 结束一组用例，打印 PASS / FAIL；本组无失败返回 true。 */
bool Report_CaseEnd(const char* name);

/** @brief 记录一条断言，只打印失败行；原样返回 ok。 */
bool Report_Check(bool ok, const char* what);

/** @brief 记录一条带对象名的断言，失败行自带对象名；原样返回 ok。 */
bool Report_CheckNamed(const char* name, bool ok, const char* what);

/** @brief 打印一条整数观测值，不断言。 */
void Report_NoteInt(const char* label, int32_t value);

/** @brief 打印一条格式化文本，不断言（坐标表用）。 */
void Report_NoteFmt(const char* fmt, ...);

/** @brief 本组已失败的断言数。 */
uint32_t Report_Failures(void);

/** @brief 到目前为止累计的断言数。 */
uint32_t Report_Checks(void);

/** @brief 打印总成绩。 */
void Report_Summary(uint32_t pass, uint32_t fail);

#endif // __RADAR_TEST_REPORT_HPP
