/**
 * @file    test_protocol.cpp
 * @brief   协议层用例：固定向量、CRC/COBS 往返、流式解码恢复。
 *
 * 不碰客户端状态机，只验字节级语义没有在 C → C++ 移植中走样。
 */
#include "radar_test_fixture.hpp"
#include "radar_test_report.hpp"

/** 文档 §10 三条固定向量：验编码与小端序、CRC 完全一致。 */
static void TestFixedVectors()
{
    struct Vec
    {
        const char* name;
        uint8_t node;
        LinkMessageType type;
        uint16_t seq;
        const uint8_t* payload;
        uint16_t payload_len;
        const char* hex;
        int hex_bytes;
    };

    const char* v1 = "06 4C 52 06 01 01 01 01 01 03 AD F8 00";
    const char* v2 = "07 4C 52 06 01 05 01 02 01 04 02 95 78 00";
    const char* v3 = "04 4C 52 06 03 04 02 01 01 03 32 73 00";

    // SELECT_ZONE 载荷是 1 字节 zone=2；STOP 广播载荷为 0。
    const uint8_t p2[1] = {0x02U};

    const Vec vecs[3] = {
        {"HELLO", 1U, LinkMessageType::kCmdHello, 0U, nullptr, 0U, v1, 13},
        {"SELECT_ZONE", 1U, LinkMessageType::kCmdSelectZone, 1U, p2, 1U, v2, 14},
        {"STOP 广播", 0U, LinkMessageType::kCmdStop, 2U, nullptr, 0U, v3, 13},
    };

    for (const Vec& v : vecs)
    {
        uint8_t out[64]{};
        const std::size_t len = EncodeMessage(v.node, v.type, v.seq, v.payload, v.payload_len, out, sizeof(out));
        Report_Check(len == static_cast<std::size_t>(v.hex_bytes), v.name);
        for (int i = 0; i < v.hex_bytes; ++i)
        {
            const uint8_t expect = Hex(v.hex + i * 3);
            if (out[i] != expect)
            {
                Report_CheckNamed(v.name, false, "字节内容不符");
            }
        }
    }
}

/** COBS 往返 + CRC 标准向量。 */
static void TestCodec()
{
    const uint8_t msg[] = "123456789";
    Report_Check(Crc16Ccitt(msg, 9) == 0x29B1U, "CRC16-CCITT 标准向量 0x29B1");

    const uint8_t raw[] = {0x01U, 0x02U, 0x00U, 0x03U, 0x04U, 0x00U, 0x05U};
    uint8_t enc[32]{};
    uint8_t dec[32]{};
    const std::size_t elen = CobsEncode(raw, sizeof(raw), enc, sizeof(enc));
    const std::size_t dlen = CobsDecode(enc, elen, dec, sizeof(dec));
    Report_Check(dlen == sizeof(raw), "COBS 解码长度");
    Report_Check(dlen == sizeof(raw) && std::memcmp(raw, dec, dlen) == 0, "COBS 往返一致");
}

/** 流式解码：逐字节、垃圾前缀、坏 CRC 后恢复。 */
static void TestDecoder()
{
    const char* v = "07 4C 52 06 01 05 01 02 01 04 02 95 78 00";
    uint8_t frame[14]{};
    for (int i = 0; i < 14; ++i)
    {
        frame[i] = Hex(v + i * 3);
    }

    int got = 0;
    LinkDecoder decoder;
    decoder.Init();
    auto cb = [](const LinkMessage& m, void* ctx)
    {
        (void)m;
        ++(*static_cast<int*>(ctx));
    };

    // 垃圾前缀（含 0 分隔，模拟线上噪声后重新同步）+ 逐字节喂入 + 连续两帧
    const uint8_t junk[4] = {0xAAU, 0xBBU, 0xCCU, 0x00U};
    decoder.Feed(junk, sizeof(junk), cb, &got);
    for (int i = 0; i < 14; ++i)
    {
        decoder.Feed(&frame[i], 1U, cb, &got);
    }
    decoder.Feed(frame, sizeof(frame), cb, &got);
    Report_Check(got == 2, "垃圾前缀后逐字节解出 2 帧");
    Report_Check(decoder.good_frames() == 2U, "good_frames 计数");

    // 坏 CRC：改一个载荷字节，不应回调，且下一好帧可恢复。
    uint8_t bad[14];
    std::memcpy(bad, frame, sizeof(bad));
    bad[7] ^= 0xFFU;
    int got2 = 0;
    LinkDecoder d2;
    d2.Init();
    d2.Feed(bad, sizeof(bad), cb, &got2);
    Report_Check(got2 == 0, "坏 CRC 帧被丢弃");
    d2.Feed(frame, sizeof(frame), cb, &got2);
    Report_Check(got2 == 1, "坏帧后的好帧可恢复");
}

bool Test_Protocol(void)
{
    TestFixedVectors();
    TestCodec();
    TestDecoder();
    return Report_Failures() == 0U;
}
