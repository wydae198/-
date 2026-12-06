/**
 * @file    test_client.cpp
 * @brief   客户端用例：握手状态机与事件快照新鲜度。
 */
#include "radar_test_fixture.hpp"
#include "radar_test_report.hpp"

static uint32_t g_test_now_ms = 0U;

static uint32_t TestNowMs(void)
{
    return g_test_now_ms;
}

/** Init → 假端口收 HELLO → 建链推进。 */
static void TestClientLink()
{
    FakePort port;
    EventSink events;
    RadarClient client(events, port);
    client.Init(1U);

    Report_Check(!client.IsReady(), "Init 后未 READY");
    Report_Check(client.GetState().link_state_ == RadarLinkState::kWaitHello, "Init 后进入 WAIT_HELLO");

    // Poll 一次应发出一条 HELLO（未连接时快速握手）。
    client.Poll();
    Report_Check(port.tx_count == 1U, "未连接时 Poll 发起 HELLO");

    // 构造合法 HELLO 事件帧（13 字节载荷）并喂入。
    uint8_t hello[13]{};
    hello[0] = 37U; // firmware major
    hello[2] = kProtocolVersion;
    hello[3] = 1U; // zone 1
    PutI16(&hello[4], 0);
    PutI16(&hello[6], 2400);
    PutU16(&hello[11], 100U);
    PushEvent(port, LinkMessageType::kEvtHello, hello, sizeof(hello));
    client.Poll();

    Report_Check(events.hello == 1, "收到 HELLO 回调");
    Report_Check(client.GetState().connected_, "HELLO 后 connected");
}

/** 结果快照 + 时间戳 + 新鲜度闸门。 */
static void TestEventSink()
{
    g_test_now_ms = 1000U;

    RadarEventSink sink;
    sink.Init(g_test_now_ms, TestNowMs);
    Report_Check(!sink.IsFresh(g_test_now_ms, 500U), "无结果时判过期");
    Report_Check(sink.GetAgeMs(g_test_now_ms) == UINT32_MAX, "无结果时年龄为最大值");

    RadarObstacleResult result{};
    result.obstacle_count_ = 3U;
    g_test_now_ms = 1200U;
    sink.OnObstacles(result);

    Report_Check(sink.IsFresh(1500U, 500U), "新结果在有效期内");
    Report_Check(!sink.IsFresh(1801U, 500U), "超过有效期判过期");
    Report_Check(sink.GetAgeMs(1800U) == 600U, "年龄用无符号差值计算");
    Report_Check(sink.GetObstacles().obstacle_count_ == 3U, "结果整份落地");

    RadarError error{};
    error.kind_ = RadarErrorKind::kUart;
    sink.OnError(error);
    Report_Check(sink.GetErrorCount() == 1U, "错误计数递增");
    Report_Check(sink.GetLastError().kind_ == RadarErrorKind::kUart, "最近错误落地");
}

bool Test_Client(void)
{
    TestClientLink();
    TestEventSink();
    return Report_Failures() == 0U;
}
