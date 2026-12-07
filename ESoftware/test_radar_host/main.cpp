/**
 * @file    main.cpp
 * @brief   雷达主机单测入口：仿 SelfTest/Src/self_test.cpp 的用例表结构。
 *
 * 这里只做三件事：列出用例表、按顺序跑、打总成绩。用例本身在四个
 * test_*.cpp 里，各自独立；加一组用例只是往 kCases 里加一行。
 *
 * 编译（在 ESoftware 目录）：
 *   g++ -std=c++17 -IAlgorithm/Inc -IApplication/Inc \
 *       test_radar_host/main.cpp test_radar_host/test_protocol.cpp \
 *       test_radar_host/test_client.cpp test_radar_host/test_scan_coordinates.cpp \
 *       test_radar_host/test_radar_range.cpp test_radar_host/radar_test_report.cpp \
 *       Algorithm/Src/link_protocol.cpp Algorithm/Src/radar_range.cpp \
 *       Application/Src/radar_client.cpp Application/Src/radar_events.cpp \
 *       Application/Src/radar_scan_probe.cpp -o /tmp/test_radar_host
 *   /tmp/test_radar_host
 */
#include "radar_test_report.hpp"

#include <cstdint>
#include <cstdio>

/* 四组用例的入口，实现分别在 test_protocol.cpp / test_client.cpp / test_scan_coordinates.cpp / test_radar_range.cpp */
bool Test_Protocol(void);
bool Test_Client(void);
bool Test_ScanCoordinates(void);
bool Test_Range(void);

/** 一组用例：名字用于报告，函数返回 true 表示本组全过。 */
struct TestCase
{
    const char* name;
    bool (*run)(void);
};

/** 用例表。顺序即执行顺序，protocol 放最前：它不碰状态机，先证明字节层是对的。 */
static const TestCase kCases[] = {
    {"protocol", Test_Protocol},
    {"client", Test_Client},
    {"scan", Test_ScanCoordinates},
    {"range", Test_Range},
};

constexpr uint8_t kCaseCount = static_cast<uint8_t>(sizeof(kCases) / sizeof(kCases[0]));

int main()
{
    std::printf("RADARTEST begin\n");

    uint32_t pass = 0U;
    uint32_t fail = 0U;

    for (uint8_t i = 0U; i < kCaseCount; ++i)
    {
        Report_CaseBegin(kCases[i].name);

        // 用例内部通过 Report_Check 记录断言；它返回的 ok 是冗余兜底，
        // 两者都成立才算这组通过。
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
    return fail == 0U ? 0 : 1;
}
