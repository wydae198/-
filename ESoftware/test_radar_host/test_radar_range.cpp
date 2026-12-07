/**
 * @file    test_radar_range.cpp
 * @brief   测距用例：验证坐标 → 距离 / 方位角换算，以及探针输出的距离表。
 *
 * 覆盖三个方向：
 *   1. 直线距离：直角边、负坐标、原点、超范围远点；
 *   2. 方位角：四个象限 + 正后方；
 *   3. 探针整表：喂一轮完整扫描，检查 dist / bearing / in / SUMMARY 是否
 *      与手工计算的期望值一致——这是「固定范围内物体离雷达多远」的验收点。
 */
#include "radar_test_fixture.hpp"
#include "radar_range.hpp"
#include "radar_scan_probe.hpp"
#include "radar_test_report.hpp"

#include <cstdio>
#include <cstring>

/** @brief 探针输出的落点，供 strstr 断言。 */
static char s_capture[4096] = {};

/** @brief 探针打印函数：把整块文本抄进静态缓冲。 */
static void CapturePrint(const char* text)
{
    (void)std::snprintf(s_capture, sizeof(s_capture), "%s", text);
}

/** @brief 事件快照用的时钟源，固定 0 即可，本组不测新鲜度。 */
static uint32_t ZeroNowMs(void)
{
    return 0U;
}

/** 用例 1：直线距离。 */
static void TestDistance()
{
    Report_Check(RadarDistanceMm(0, 0) == 0U, "原点距离 0");
    Report_Check(RadarDistanceMm(0, 1000) == 1000U, "正前方 1000 mm");
    Report_Check(RadarDistanceMm(1000, 0) == 1000U, "正右方 1000 mm");
    Report_Check(RadarDistanceMm(3000, 4000) == 5000U, "3-4-5 直角边");
    Report_Check(RadarDistanceMm(-3000, 4000) == 5000U, "负 X 不影响距离");
    Report_Check(RadarDistanceMm(120, 360) == 379U, "120/360 四舍五入 379");
    Report_Check(RadarDistanceMm(-80, 1500) == 1502U, "负坐标 1502");
    Report_Check(RadarDistanceMm(2350, 2380) == 3345U, "远点 3345");
}

/** 用例 2：方位角。+Y 为 0，+X 为 +90，正后方 ±180。 */
static void TestBearing()
{
    Report_Check(RadarBearingDeg(0, 1000) == 0, "正前方 0 度");
    Report_Check(RadarBearingDeg(1000, 0) == 90, "正右方 +90 度");
    Report_Check(RadarBearingDeg(-1000, 0) == -90, "正左方 -90 度");
    Report_Check(RadarBearingDeg(0, -1000) == 180, "正后方 180 度");
    Report_Check(RadarBearingDeg(1000, 1000) == 45, "右前 45 度");
    Report_Check(RadarBearingDeg(-1000, 1000) == -45, "左前 -45 度");
    Report_Check(RadarBearingDeg(0, 0) == 0, "原点方位角归 0");
}

/** 用例 3：范围判定，闭区间两端都算在内。 */
static void TestRange()
{
    const RadarRange range{100U, 3000U};
    Report_Check(!RadarInRange(99U, range), "99 mm 低于下限");
    Report_Check(RadarInRange(100U, range), "100 mm 命中下限");
    Report_Check(RadarInRange(3000U, range), "3000 mm 命中上限");
    Report_Check(!RadarInRange(3001U, range), "3001 mm 超出上限");

    const RadarPolar near_target = RadarToPolar(120, 360, range);
    Report_Check(near_target.in_range_, "379 mm 在范围内");
    Report_Check(near_target.distance_mm_ == 379U, "RadarToPolar 距离一致");
    Report_Check(near_target.bearing_deg_ == 18, "RadarToPolar 方位角一致");

    const RadarPolar far_target = RadarToPolar(2350, 2380, range);
    Report_Check(!far_target.in_range_, "3345 mm 超出上限");
}

/**
 * 用例 4：探针整表输出。
 *
 * 走完 HELLO → READY → SCAN_ONCE → ACK + RESULT + GRID + STATUS，
 * 探针应打印三行障碍（含 dist / bearing / in）和一行 SUMMARY。
 */
static void TestProbeTable()
{
    FakePort port;
    RadarEventSink sink;
    RadarClient client(sink, port);
    sink.Init(0U, ZeroNowMs);
    BringUpToReady(port, client);
    Report_Check(client.IsReady(), "握手后进入 READY");

    RadarScanProbe probe;
    probe.Init(client, sink, CapturePrint, RadarRange{100U, 3000U}, 1U);

    probe.Poll(); // READY 且未提交 → 请求 SCAN_ONCE
    FlushTx(client);
    Report_Check(client.IsBusy(), "探针已提交扫描");

    const uint8_t ack[2] = {0x07U, 0U};
    PushEvent(port, LinkMessageType::kEvtAck, ack, sizeof(ack));
    client.Poll();

    RadarObstacle expected[3];
    MakeExpectedObstacles(expected);

    constexpr uint32_t kSequence = 0x00001234U;
    uint8_t result_payload[8U + 3U * 8U]{};
    BuildResultPayload(result_payload, kSequence, expected, 3U);
    PushEvent(port, LinkMessageType::kEvtResult, result_payload, sizeof(result_payload));
    client.Poll();

    const uint8_t grid_ids[3] = {7U, 12U, kRadarGridOutside};
    uint8_t grid_payload[5U + 3U]{};
    const uint16_t grid_len = BuildGridPayload(grid_payload, kSequence, grid_ids, 3U);
    PushEvent(port, LinkMessageType::kEvtObstacleGrid, grid_payload, grid_len);
    client.Poll();

    const uint8_t status[5] = {4U, 1U, 0U, 14U, 0U};
    PushEvent(port, LinkMessageType::kEvtStatus, status, sizeof(status));
    client.Poll();

    probe.Poll(); // 序号变化 → 打印
    Report_Check(probe.IsCompleted(), "达到扫描次数后探针完成");
    Report_Check(s_capture[0] != '\0', "探针有输出");

    Report_Check(std::strstr(s_capture, "RANGE 100..3000 mm") != nullptr, "表头打印探测范围");
    Report_Check(std::strstr(s_capture, "dist=379mm bearing=+18deg in=1") != nullptr, "近目标距离与方位角正确");
    Report_Check(std::strstr(s_capture, "dist=1502mm bearing=-3deg in=1") != nullptr, "左侧目标方位角为负");
    Report_Check(std::strstr(s_capture, "dist=3345mm bearing=+45deg in=0") != nullptr, "远目标标记范围外");
    Report_Check(std::strstr(s_capture, "SUMMARY in_range=2 nearest=379mm") != nullptr, "汇总为 2 个目标、最近 379 mm");

    // 只扫一次的探针不应重复提交。
    probe.Poll();
    Report_Check(probe.IsCompleted(), "完成后保持完成态");

    // 次数 0 表示不限，不应自动完成。
    RadarScanProbe infinite;
    infinite.Init(client, sink, nullptr, RadarRange{100U, 3000U}, 0U);
    Report_Check(!infinite.IsCompleted(), "次数 0 表示不限，不自动完成");

    Report_NoteFmt("%s", s_capture);
}

bool Test_Range(void)
{
    TestDistance();
    TestBearing();
    TestRange();
    TestProbeTable();
    return Report_Failures() == 0U;
}
