/**
 * @file    radar_test_fixture.hpp
 * @brief   雷达主机单测共用的假端口、事件收集器与帧构造工具。
 *
 * 原来两份独立 test 文件各维护一套 FakePort / 帧构造代码，这里合成一处：
 * 用例文件只关心「喂什么帧、断言什么」。全部为 inline，允许多翻译单元 include。
 */
#ifndef __RADAR_TEST_FIXTURE_HPP
#define __RADAR_TEST_FIXTURE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "link_protocol.hpp"
#include "radar_client.hpp"
#include "radar_events.hpp"

/* ============================ 假端口 ============================ */

/** 内存端口：发送帧留存，接收由测试写入环形缓冲并推进写指针。 */
class FakePort : public IRadarPort
{
public:
    uint32_t now_ms = 0U;          /**< 假 tick，GetTickMs() 返回它 */
    uint8_t tx_bytes[512]{};       /**< 累计发送字节，便于回看发送时序 */
    uint16_t tx_len = 0U;          /**< tx_bytes 已用长度 */
    uint16_t tx_count = 0U;        /**< 发送次数 */
    uint8_t last_tx[256]{};        /**< 最近一帧的原始字节 */
    uint16_t last_tx_len = 0U;     /**< 最近一帧长度 */
    bool receive_active = true;    /**< 接收是否处于活动态 */
    bool start_receive_ok = true;  /**< 注入失败用例用 */
    bool start_transmit_ok = true; /**< 注入失败用例用 */
    bool tx_busy_aborted = false;  /**< 是否调用过 AbortTransmit */
    uint16_t write_pos = 0U;       /**< DMA 写指针 */

    uint32_t GetTickMs() const override { return now_ms; }

    void AbortTransmit() override { tx_busy_aborted = true; }

    uint16_t GetReceivePosition(uint16_t) const override { return write_pos; }

    bool ReceiveIsActive() const override { return receive_active; }

    bool StartReceive(uint8_t* buffer, uint16_t) override
    {
        rx_buffer_ = buffer;
        receive_active = start_receive_ok;
        write_pos = 0U;
        return start_receive_ok;
    }

    bool StartTransmit(const uint8_t* data, uint16_t size) override
    {
        if (!start_transmit_ok || static_cast<std::size_t>(size) > sizeof(last_tx))
        {
            return false;
        }

        std::memcpy(last_tx, data, size);
        last_tx_len = size;
        if (static_cast<std::size_t>(tx_len) + size <= sizeof(tx_bytes))
        {
            std::memcpy(&tx_bytes[tx_len], data, size);
            tx_len = static_cast<uint16_t>(tx_len + size);
        }
        ++tx_count;
        return true;
    }

    uint32_t EnterCritical() override { return 0U; }

    void ExitCritical(uint32_t) override {}

    /** @brief 模拟硬件收到一帧：写入 DMA 环形缓冲的当前写指针处。 */
    void PushFrame(const uint8_t* bytes, uint16_t len)
    {
        if (rx_buffer_ == nullptr)
        {
            return;
        }
        for (uint16_t i = 0U; i < len; ++i)
        {
            rx_buffer_[(write_pos + i) % kRadarRxDmaSize] = bytes[i];
        }
        write_pos = static_cast<uint16_t>((write_pos + len) % kRadarRxDmaSize);
    }

private:
    uint8_t* rx_buffer_ = nullptr; /**< StartReceive 传入的 DMA 落点 */
};

/** 事件收集器：统计各回调次数，并留存最近一次障碍结果与错误。 */
class EventSink : public RadarEventsNull
{
public:
    int hello = 0;
    int state = 0;
    int obstacles = 0;
    int grid = 0;
    int path = 0;
    int errors = 0;
    RadarObstacleResult last_obstacles{};
    RadarError last_error{};

    void OnHello(const RadarHello&) override { ++hello; }

    void OnState(const RadarState&) override { ++state; }

    void OnObstacles(const RadarObstacleResult& data) override
    {
        last_obstacles = data;
        ++obstacles;
    }

    void OnGrid(const RadarGridResult&) override { ++grid; }

    void OnPath(const RadarPathResult&) override { ++path; }

    void OnError(const RadarError& data) override
    {
        last_error = data;
        ++errors;
    }
};

/* ============================ 帧构造工具 ============================ */

/** @brief 把 hex 文本的两个字符转成一个字节。 */
inline uint8_t Hex(const char* s)
{
    uint8_t v = 0U;
    for (int i = 0; i < 2; ++i)
    {
        const char c = s[i];
        const uint8_t d =
            (c >= '0' && c <= '9') ? static_cast<uint8_t>(c - '0') : static_cast<uint8_t>((c | 0x20) - 'a' + 10);
        v = static_cast<uint8_t>((v << 4) | d);
    }
    return v;
}

/** @brief 写入小端 int16。 */
inline void PutI16(uint8_t* p, int16_t value)
{
    const uint16_t raw = static_cast<uint16_t>(value);
    p[0] = static_cast<uint8_t>(raw);
    p[1] = static_cast<uint8_t>(raw >> 8);
}

/** @brief 写入小端 uint16。 */
inline void PutU16(uint8_t* p, uint16_t value)
{
    p[0] = static_cast<uint8_t>(value);
    p[1] = static_cast<uint8_t>(value >> 8);
}

/** @brief 写入小端 uint32。 */
inline void PutU32(uint8_t* p, uint32_t value)
{
    p[0] = static_cast<uint8_t>(value);
    p[1] = static_cast<uint8_t>(value >> 8);
    p[2] = static_cast<uint8_t>(value >> 16);
    p[3] = static_cast<uint8_t>(value >> 24);
}

/** @brief 编码一帧并推入假端口，node=1（本节点），seq=0。 */
inline void PushEvent(FakePort& port, LinkMessageType type, const uint8_t* payload, uint16_t len)
{
    uint8_t frame[64]{};
    const std::size_t n = EncodeMessage(1U, type, 0U, payload, len, frame, sizeof(frame));
    port.PushFrame(frame, static_cast<uint16_t>(n));
}

/** @brief 让客户端把已入队的帧发出去：置 TX 完成标志后再 Poll 一拍。 */
inline void FlushTx(RadarClient& client)
{
    client.OnTxComplete();
    client.Poll();
}

/**
 * @brief 走完 HELLO → 选区确认（HELLO 自带 zone=1）→ 读 Flash → READY。
 *
 * HELLO 载荷 13 字节：[0]主版本 [1]次版本 [2]协议版本 [3]zone
 * [4..5]x [6..7]y [8..9]heading [10]running [11..12]max_scan_points。
 */
inline void BringUpToReady(FakePort& port, RadarClient& client)
{
    client.Init(1U);
    client.Poll();
    FlushTx(client); // 发出 HELLO

    uint8_t hello[13]{};
    hello[0] = 37U; // firmware major
    hello[1] = 0U;  // firmware minor
    hello[2] = kProtocolVersion;
    hello[3] = 1U; // zone 1
    PutI16(&hello[4], 0);
    PutI16(&hello[6], 2400);
    PutU16(&hello[11], 100U);
    PushEvent(port, LinkMessageType::kEvtHello, hello, sizeof(hello));
    client.Poll(); // connected + startup_read_pending，发出 GET_PERSISTED_STATE
    FlushTx(client);

    uint8_t ack[2] = {0x13U, 0U}; // GET_PERSISTED_STATE 成功
    PushEvent(port, LinkMessageType::kEvtAck, ack, sizeof(ack));
    client.Poll();

    uint8_t persisted[33]{}; // source_zone=1，无方格结果
    persisted[6] = 1U;
    PushEvent(port, LinkMessageType::kEvtPersistedState, persisted, sizeof(persisted));
    client.Poll(); // FinishTransaction → kReady
    FlushTx(client);
}

/** @brief 构造 RESULT 帧载荷：8 字节头 + 每障碍 8 字节。 */
inline void BuildResultPayload(uint8_t* p, uint32_t sequence, const RadarObstacle* items, uint8_t count)
{
    PutU32(&p[0], sequence);
    p[4] = 14U; // frame_count：14 圈
    p[5] = 1U;  // locked
    p[6] = 0U;  // overflow
    p[7] = count;
    for (uint8_t i = 0U; i < count; ++i)
    {
        uint8_t* item = &p[8U + static_cast<uint16_t>(i) * 8U];
        PutI16(&item[0], items[i].x_mm_);
        PutI16(&item[2], items[i].y_mm_);
        item[4] = items[i].frame_hits_;
        item[5] = items[i].confidence_percent_;
        PutU16(&item[6], items[i].point_count_);
    }
}

/** @brief 构造 GRID 帧载荷：4 字节序号 + 1 字节数量 + grid_ids，返回载荷长度。 */
inline uint16_t BuildGridPayload(uint8_t* p, uint32_t sequence, const uint8_t* ids, uint8_t count)
{
    PutU32(&p[0], sequence);
    p[4] = count;
    std::memcpy(&p[5], ids, count);
    return static_cast<uint16_t>(5U + count);
}

/** @brief 构造三个测试障碍：含负坐标与区域外方格。 */
inline void MakeExpectedObstacles(RadarObstacle* expected)
{
    expected[0].x_mm_ = 120;
    expected[0].y_mm_ = 360;
    expected[0].frame_hits_ = 14U;
    expected[0].confidence_percent_ = 90U;
    expected[0].point_count_ = 25U;

    expected[1].x_mm_ = -80;
    expected[1].y_mm_ = 1500;
    expected[1].frame_hits_ = 10U;
    expected[1].confidence_percent_ = 75U;
    expected[1].point_count_ = 18U;

    expected[2].x_mm_ = 2350;
    expected[2].y_mm_ = 2380;
    expected[2].frame_hits_ = 8U;
    expected[2].confidence_percent_ = 60U;
    expected[2].point_count_ = 12U;
}

#endif // __RADAR_TEST_FIXTURE_HPP
