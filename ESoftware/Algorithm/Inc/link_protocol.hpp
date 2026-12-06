/**
 * @file    link_protocol.hpp
 * @brief   雷达链路协议 v6：CRC16-CCITT / COBS / 组帧 / 流式解码。
 *
 * 来源：26 赛季雷达例程 `protocol/link_protocol.c`，按 README §5 命名规范改名。
 * 本文件只做字节变换，不依赖任何 HAL / BSP / RTOS，可在主机编译单测（R3）。
 *
 * 帧结构（共 11 + payload 字节，小端序，COBS 编码后以 0 结尾）：
 *   'L' 'R' version node_id type seq[2] len[2] payload[len] crc[2]
 *   CRC 覆盖前 9 + len 字节，不含自身；编码后末尾追加一个 0 作帧分隔。
 */

#ifndef __LINK_PROTOCOL_HPP
#define __LINK_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>

/* ============================ 协议常量 ============================ */

constexpr uint8_t kProtocolVersion = 6U;          /**< 协议版本号。 */
constexpr uint8_t kBroadcastNodeId = 0U;          /**< 广播地址，仅无回复 STOP 可用。 */
constexpr uint8_t kDefaultNodeId = 1U;            /**< 无有效节点 ID 时的回退值。 */
constexpr uint8_t kMaxNodeId = 254U;              /**< 普通节点上限。 */
constexpr uint16_t kMaxPayloadBytes = 224U;       /**< 单帧载荷上限，字节。 */
constexpr uint16_t kMaxRawFrameBytes = 9U + kMaxPayloadBytes + 2U;
constexpr uint16_t kMaxEncodedFrameBytes =
    kMaxRawFrameBytes + kMaxRawFrameBytes / 254U + 2U;

/* ============================ 消息类型 ============================ */

/** 公开命令 0x01~0x19 与公开事件 0x81~0x8F。其他值保留，收到应忽略。 */
enum class LinkMessageType : uint8_t
{
    kCmdHello = 0x01U,
    kCmdHeartbeat = 0x02U,
    kCmdStart = 0x03U,
    kCmdStop = 0x04U,
    kCmdSelectZone = 0x05U,
    kCmdSetPose = 0x06U,
    kCmdScanLocked = 0x07U,
    kCmdSingleMeasure = 0x08U,
    kCmdCalibrate = 0x09U,
    kCmdClear = 0x0AU,
    kCmdResetCalibration = 0x0BU,
    kCmdSavePose = 0x11U,
    kCmdGetPersistedState = 0x13U,
    kCmdPlanPath = 0x14U,
    kCmdSetNodeId = 0x17U,
    kCmdSetPointCloudOutput = 0x19U,

    kEvtHello = 0x81U,
    kEvtAck = 0x82U,
    kEvtStatus = 0x83U,
    kEvtScanBegin = 0x84U,
    kEvtScanPoints = 0x85U,
    kEvtScanEnd = 0x86U,
    kEvtResult = 0x87U,
    kEvtCalibration = 0x88U,
    kEvtStats = 0x89U,
    kEvtError = 0x8AU,
    kEvtObstacleGrid = 0x8DU,
    kEvtPersistedState = 0x8EU,
    kEvtPathResult = 0x8FU
};

/** 解码后的一帧消息。payload 只在回调期间有效，需长期持有须立即复制。 */
struct LinkMessage
{
    uint8_t node_id;
    LinkMessageType type;
    uint16_t sequence;
    uint16_t payload_length;
    uint8_t payload[kMaxPayloadBytes];
};

/* ============================ 纯函数 ============================ */

/** CRC16-CCITT（初值 0xFFFF，多项式 0x1021，无反射）。 */
uint16_t Crc16Ccitt(const uint8_t* data, size_t length_bytes);

/**
 * COBS 编码。返回写入 output 的字节数，0 表示容量不足或参数非法。
 * @note 输出不含结尾 0，由 EncodeMessage 负责追加。
 */
size_t CobsEncode(const uint8_t* input, size_t length_bytes,
                  uint8_t* output, size_t capacity);

/**
 * COBS 解码。返回写入 output 的字节数，0 表示帧非法或容量不足。
 * @note 输入是两帧之间的编码段，不含分隔 0。
 */
size_t CobsDecode(const uint8_t* input, size_t length_bytes,
                  uint8_t* output, size_t capacity);

/**
 * 组一帧并追加结尾 0。返回总字节数（含结尾 0），0 表示失败。
 */
size_t EncodeMessage(uint8_t node_id, LinkMessageType type, uint16_t sequence,
                     const uint8_t* payload, uint16_t payload_length,
                     uint8_t* output, size_t capacity);

/* ============================ 流式解码器 ============================ */

/**
 * 逐字节喂入的解码器：0 为帧分隔符，连续多帧、垃圾前缀和坏 CRC 都能恢复。
 * 内部只缓存当前帧，解码成功才回调；回调在 Feed 所在的上下文执行。
 */
class LinkDecoder
{
public:
    using Callback = void (*)(const LinkMessage& message, void* context);

    void Init();
    /** 丢弃当前半帧（断链时调用），不动统计计数。 */
    void ResetPartial();
    /**
     * 喂入任意长度的一段字节。允许一次一字节，也允许一次多帧。
     * @param callback 每帧合法消息回调一次；可为 nullptr（仅计数）。
     */
    void Feed(const uint8_t* data, size_t length_bytes,
              Callback callback, void* context);

    uint32_t good_frames() const { return good_frames_; }
    uint32_t bad_frames() const { return bad_frames_; }

private:
    /** 校验 COBS / 版本 / 节点 / 长度 / CRC 后填充 message。 */
    bool DecodeMessage(const uint8_t* encoded, uint16_t encoded_length,
                       LinkMessage* message);

    uint8_t encoded_[kMaxEncodedFrameBytes] = {};
    uint16_t length_ = 0U;
    bool discarding_ = false;
    uint32_t good_frames_ = 0U;
    uint32_t bad_frames_ = 0U;
};

#endif // __LINK_PROTOCOL_HPP
