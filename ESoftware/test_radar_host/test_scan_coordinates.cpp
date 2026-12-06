/**
 * @file    test_scan_coordinates.cpp
 * @brief   坐标用例：仿照例程 demos/demo_scan_once.c 的完整流程，
 *          用假端口喂入手工构造的 RESULT / GRID / STATUS 帧，验证上报的
 *          障碍坐标、方格编号、命中圈数、置信度是否逐字节正确。
 *
 * 覆盖三个方向：
 *   1. 上行（雷达 → 上位机）：RESULT + GRID 重组后的坐标解析；
 *   2. 事务完成条件：ACK + GRID + RESULT + STATUS(locked) 缺一不可；
 *   3. 下行（上位机 → 雷达）：SET_POSE / SAVE_POSE 发出的位姿坐标编码。
 */
#include "radar_test_fixture.hpp"
#include "radar_test_report.hpp"

#include <cstdio>

/**
 * 用例 1：一次完整 14 圈扫描。RESULT 先到、GRID 后到（验证顺序无关），
 * 断言合并后的坐标逐字段正确。
 */
static void TestScanCoordinates()
{
    FakePort port;
    EventSink events;
    RadarClient client(events, port);
    BringUpToReady(port, client);
    Report_Check(client.IsReady(), "握手后进入 READY");

    Report_Check(client.RequestScanOnce() == RadarRequestResult::kAccepted, "SCAN_ONCE 请求入队");
    FlushTx(client);
    Report_Check(client.IsBusy(), "扫描事务在途");

    const uint8_t ack[2] = {0x07U, 0U};
    PushEvent(port, LinkMessageType::kEvtAck, ack, sizeof(ack));
    client.Poll();
    Report_Check(client.IsBusy(), "ACK 后事务仍在途");
    Report_Check(events.obstacles == 0, "ACK 不提前发布坐标");

    RadarObstacle expected[3];
    MakeExpectedObstacles(expected);

    constexpr uint32_t kSequence = 0x00001234U;
    uint8_t result_payload[8U + 3U * 8U]{};
    BuildResultPayload(result_payload, kSequence, expected, 3U);
    PushEvent(port, LinkMessageType::kEvtResult, result_payload, sizeof(result_payload));
    client.Poll();
    Report_Check(events.obstacles == 0, "只有 RESULT、缺 GRID 时不发布");

    const uint8_t grid_ids[3] = {7U, 12U, kRadarGridOutside};
    uint8_t grid_payload[5U + 3U]{};
    const uint16_t grid_len = BuildGridPayload(grid_payload, kSequence, grid_ids, 3U);
    PushEvent(port, LinkMessageType::kEvtObstacleGrid, grid_payload, grid_len);
    client.Poll();

    Report_Check(events.obstacles == 1, "GRID 到齐后发布一次障碍结果");
    const RadarObstacleResult& got = events.last_obstacles;
    Report_Check(got.scan_sequence_ == kSequence, "扫描序号一致");
    Report_Check(got.obstacle_count_ == 3U, "障碍数量 3");
    Report_Check(got.locked_ && (got.frame_count_ == 14U), "14 圈锁定结果");
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        char name[48];
        (void)std::snprintf(name, sizeof(name), "障碍%u x 坐标", static_cast<unsigned int>(i));
        Report_Check(got.obstacles_[i].x_mm_ == expected[i].x_mm_, name);
        (void)std::snprintf(name, sizeof(name), "障碍%u y 坐标", static_cast<unsigned int>(i));
        Report_Check(got.obstacles_[i].y_mm_ == expected[i].y_mm_, name);
        (void)std::snprintf(name, sizeof(name), "障碍%u 方格编号", static_cast<unsigned int>(i));
        Report_Check(got.obstacles_[i].grid_id_ == grid_ids[i], name);
        (void)std::snprintf(name, sizeof(name), "障碍%u 命中圈数", static_cast<unsigned int>(i));
        Report_Check(got.obstacles_[i].frame_hits_ == expected[i].frame_hits_, name);
        (void)std::snprintf(name, sizeof(name), "障碍%u 置信度", static_cast<unsigned int>(i));
        Report_Check(got.obstacles_[i].confidence_percent_ == expected[i].confidence_percent_, name);
        (void)std::snprintf(name, sizeof(name), "障碍%u 点数", static_cast<unsigned int>(i));
        Report_Check(got.obstacles_[i].point_count_ == expected[i].point_count_, name);
    }
    Report_Check(got.obstacles_[2].grid_id_ == kRadarGridOutside, "区域外障碍保留 0xFF 方格");

    // STATUS=4（结果锁定）到齐后，事务结束。
    const uint8_t status[5] = {4U, 1U, 0U, 14U, 0U};
    PushEvent(port, LinkMessageType::kEvtStatus, status, sizeof(status));
    client.Poll();
    Report_Check(!client.IsBusy(), "ACK+GRID+RESULT+LOCKED 后事务完成");

    // 打印坐标表，便于人工核对（与例程 OBSTACLES 行同格式）。
    Report_NoteFmt("  OBSTACLES sequence=%lu count=%u frames=%u locked=%u overflow=%u\n",
                   static_cast<unsigned long>(got.scan_sequence_), got.obstacle_count_, got.frame_count_,
                   got.locked_ ? 1U : 0U, got.overflow_ ? 1U : 0U);
    for (uint8_t i = 0U; i < got.obstacle_count_; ++i)
    {
        Report_NoteFmt("    %u: x=%d y=%d grid=%u hits=%u confidence=%u points=%u\n", static_cast<unsigned int>(i),
                       got.obstacles_[i].x_mm_, got.obstacles_[i].y_mm_, got.obstacles_[i].grid_id_,
                       got.obstacles_[i].frame_hits_, got.obstacles_[i].confidence_percent_,
                       got.obstacles_[i].point_count_);
    }
}

/** 用例 2：GRID 与 RESULT 的序号不一致时必须丢弃，不能把旧障碍当成本次结果。 */
static void TestSequenceMismatch()
{
    FakePort port;
    EventSink events;
    RadarClient client(events, port);
    BringUpToReady(port, client);

    Report_Check(client.RequestScanOnce() == RadarRequestResult::kAccepted, "再次请求扫描");
    FlushTx(client);

    RadarObstacle expected[3];
    MakeExpectedObstacles(expected);
    uint8_t result_payload[8U + 3U * 8U]{};
    BuildResultPayload(result_payload, 0x00001234U, expected, 3U);
    PushEvent(port, LinkMessageType::kEvtResult, result_payload, sizeof(result_payload));
    client.Poll();

    // GRID 用另一个序号：不应发布。
    const uint8_t grid_ids[3] = {7U, 12U, 3U};
    uint8_t grid_payload[5U + 3U]{};
    uint16_t grid_len = BuildGridPayload(grid_payload, 0x00005678U, grid_ids, 3U);
    PushEvent(port, LinkMessageType::kEvtObstacleGrid, grid_payload, grid_len);
    client.Poll();
    Report_Check(events.obstacles == 0, "序号不一致不发布坐标");

    // 同序号的 GRID 补到后正常发布。
    grid_len = BuildGridPayload(grid_payload, 0x00001234U, grid_ids, 3U);
    PushEvent(port, LinkMessageType::kEvtObstacleGrid, grid_payload, grid_len);
    client.Poll();
    Report_Check(events.obstacles == 1, "补到同序号 GRID 后发布");
}

/** 用例 3：数量不一致（RESULT 3 个、GRID 2 个）时报错并丢弃，不发布半份数据。 */
static void TestCountMismatch()
{
    FakePort port;
    EventSink events;
    RadarClient client(events, port);
    BringUpToReady(port, client);

    Report_Check(client.RequestScanOnce() == RadarRequestResult::kAccepted, "再次请求扫描");
    FlushTx(client);

    RadarObstacle expected[3];
    MakeExpectedObstacles(expected);
    uint8_t result_payload[8U + 3U * 8U]{};
    BuildResultPayload(result_payload, 0x00001234U, expected, 3U);
    PushEvent(port, LinkMessageType::kEvtResult, result_payload, sizeof(result_payload));
    client.Poll();

    const uint8_t grid_ids[2] = {7U, 12U};
    uint8_t grid_payload[5U + 2U]{};
    const uint16_t grid_len = BuildGridPayload(grid_payload, 0x00001234U, grid_ids, 2U);
    PushEvent(port, LinkMessageType::kEvtObstacleGrid, grid_payload, grid_len);
    client.Poll();

    Report_Check(events.obstacles == 0, "数量不一致不发布坐标");
    Report_Check(events.errors > 0, "数量不一致上报 kBadEvent");
    Report_Check(events.last_error.kind_ == RadarErrorKind::kBadEvent, "错误类别为 kBadEvent");
}

/** 用例 4：下行位姿编码。SET_POSE 载荷应是 [zone, x_lo, x_hi, y_lo, y_hi, h_lo, h_hi]。 */
static void TestPoseEncoding()
{
    FakePort port;
    EventSink events;
    RadarClient client(events, port);
    BringUpToReady(port, client);

    RadarPose pose;
    pose.zone_ = RadarZone::kZone1;
    pose.x_mm_ = 120;
    pose.y_mm_ = 2050;
    pose.heading_q6_ = 5760U; // 90 度 ×64

    Report_Check(client.RequestSetPose(pose) == RadarRequestResult::kAccepted, "SET_POSE 请求入队");
    FlushTx(client);

    // 最后一帧就是 SET_POSE 的 COBS 编码（含结尾 0），用解码器还原载荷。
    LinkDecoder decoder;
    decoder.Init();
    LinkMessage decoded{};
    auto cb = [](const LinkMessage& m, void* ctx) { *static_cast<LinkMessage*>(ctx) = m; };
    decoder.Feed(port.last_tx, port.last_tx_len, cb, &decoded);

    Report_Check(decoded.type == LinkMessageType::kCmdSetPose, "解出 SET_POSE 命令");
    Report_Check(decoded.payload_length == 7U, "位姿载荷 7 字节");
    Report_Check(decoded.payload[0] == 1U, "区域号 1 编码正确");
    Report_Check(static_cast<uint8_t>(decoded.payload[1]) == 120U && decoded.payload[2] == 0U, "x=120 小端编码正确");
    const uint16_t y = static_cast<uint16_t>(decoded.payload[3]) | static_cast<uint16_t>(decoded.payload[4] << 8);
    Report_Check(y == 2050U, "y=2050 小端编码正确");
    const uint16_t heading = static_cast<uint16_t>(decoded.payload[5]) | static_cast<uint16_t>(decoded.payload[6] << 8);
    Report_Check(heading == 5760U, "heading_q6=5760 小端编码正确");
}

bool Test_ScanCoordinates(void)
{
    TestScanCoordinates();
    TestSequenceMismatch();
    TestCountMismatch();
    TestPoseEncoding();
    return Report_Failures() == 0U;
}
