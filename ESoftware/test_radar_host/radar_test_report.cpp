/**
 * @file    radar_test_report.cpp
 * @brief   雷达主机单测报告的拼装与输出。
 */

#include "radar_test_report.hpp"

#include <cstdarg>
#include <cstdio>

/** 本组已失败的断言数，Report_CaseBegin() 清零。 */
static uint32_t s_failures = 0U;

/** 累计断言数，只增不清。 */
static uint32_t s_checks = 0U;

void Report_CaseBegin(const char* name)
{
    s_failures = 0U;
    std::printf("---- %s\n", name);
}

bool Report_CaseEnd(const char* name)
{
    const bool passed = (s_failures == 0U);
    std::printf("%s %s\n", name, passed ? "PASS" : "FAIL");
    return passed;
}

bool Report_Check(bool ok, const char* what)
{
    ++s_checks;
    if (!ok)
    {
        ++s_failures;
        std::printf("  FAIL: %s\n", what);
    }
    return ok;
}

bool Report_CheckNamed(const char* name, bool ok, const char* what)
{
    ++s_checks;
    if (!ok)
    {
        ++s_failures;
        std::printf("  FAIL %s: %s\n", name, what);
    }
    return ok;
}

void Report_NoteInt(const char* label, int32_t value)
{
    std::printf("  %s=%ld\n", label, static_cast<long>(value));
}

void Report_NoteFmt(const char* fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    std::vprintf(fmt, args);
    va_end(args);
}

uint32_t Report_Failures(void)
{
    return s_failures;
}

uint32_t Report_Checks(void)
{
    return s_checks;
}

void Report_Summary(uint32_t pass, uint32_t fail)
{
    std::printf("RADARTEST pass=%lu fail=%lu checks=%lu\n", static_cast<unsigned long>(pass),
                static_cast<unsigned long>(fail), static_cast<unsigned long>(s_checks));
}
