/**
 * @file    link_protocol.cpp
 * @brief   雷达链路协议 v6 实现（移植自例程 link_protocol.c，语义逐行对齐）。
 */

#include "link_protocol.hpp"

#include <cstring>

namespace {

/** 小端读 u16。 */
uint16_t ReadU16(const uint8_t* data)
{
    return static_cast<uint16_t>(data[0]) |
           (static_cast<uint16_t>(data[1]) << 8);
}

/** 小端写 u16。 */
void WriteU16(uint8_t* data, uint16_t value)
{
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
}

} // namespace

uint16_t Crc16Ccitt(const uint8_t* data, size_t length_bytes)
{
    uint16_t crc = 0xFFFFU;
    for (size_t index = 0U; index < length_bytes; ++index)
    {
        crc ^= static_cast<uint16_t>(data[index]) << 8;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x8000U) != 0U
                      ? static_cast<uint16_t>((crc << 1) ^ 0x1021U)
                      : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

size_t CobsEncode(const uint8_t* input, size_t length_bytes,
                  uint8_t* output, size_t capacity)
{
    size_t read_index = 0U;
    size_t write_index = 1U;
    size_t code_index = 0U;
    uint8_t code = 1U;
    if (input == nullptr || output == nullptr || capacity == 0U) return 0U;
    while (read_index < length_bytes)
    {
        if (input[read_index] == 0U)
        {
            if (code_index >= capacity) return 0U;
            output[code_index] = code;
            code = 1U;
            code_index = write_index++;
            if (write_index > capacity) return 0U;
            ++read_index;
        }
        else
        {
            if (write_index >= capacity) return 0U;
            output[write_index++] = input[read_index++];
            ++code;
            if (code == 0xFFU)
            {
                output[code_index] = code;
                code = 1U;
                code_index = write_index++;
                if (write_index > capacity) return 0U;
            }
        }
    }
    if (code_index >= capacity) return 0U;
    output[code_index] = code;
    return write_index;
}

size_t CobsDecode(const uint8_t* input, size_t length_bytes,
                  uint8_t* output, size_t capacity)
{
    size_t read_index = 0U;
    size_t write_index = 0U;
    if (input == nullptr || output == nullptr) return 0U;
    while (read_index < length_bytes)
    {
        uint8_t code = input[read_index++];
        if (code == 0U || read_index + static_cast<size_t>(code) - 1U > length_bytes)
            return 0U;
        for (uint8_t copy = 1U; copy < code; ++copy)
        {
            if (write_index >= capacity) return 0U;
            output[write_index++] = input[read_index++];
        }
        // 最后一段以隐含 0 结尾，但那不是原始载荷的一部分，不写入。
        if (code != 0xFFU && read_index < length_bytes)
        {
            if (write_index >= capacity) return 0U;
            output[write_index++] = 0U;
        }
    }
    return write_index;
}

size_t EncodeMessage(uint8_t node_id, LinkMessageType type, uint16_t sequence,
                     const uint8_t* payload, uint16_t payload_length,
                     uint8_t* output, size_t capacity)
{
    uint8_t raw[kMaxRawFrameBytes];
    if (node_id > kMaxNodeId || payload_length > kMaxPayloadBytes ||
        output == nullptr || capacity < 2U ||
        (payload_length > 0U && payload == nullptr)) return 0U;

    raw[0] = 'L';
    raw[1] = 'R';
    raw[2] = kProtocolVersion;
    raw[3] = node_id;
    raw[4] = static_cast<uint8_t>(type);
    WriteU16(&raw[5], sequence);
    WriteU16(&raw[7], payload_length);
    if (payload_length > 0U) std::memcpy(&raw[9], payload, payload_length);

    size_t raw_length = 9U + payload_length;
    const uint16_t crc = Crc16Ccitt(raw, raw_length);
    WriteU16(&raw[raw_length], crc);
    raw_length += 2U;

    size_t encoded_length = CobsEncode(raw, raw_length, output, capacity - 1U);
    if (encoded_length == 0U) return 0U;
    output[encoded_length++] = 0U;
    return encoded_length;
}

void LinkDecoder::Init()
{
    std::memset(this, 0, sizeof(*this));
}

void LinkDecoder::ResetPartial()
{
    length_ = 0U;
    discarding_ = false;
}

bool LinkDecoder::DecodeMessage(const uint8_t* encoded, uint16_t encoded_length,
                                LinkMessage* message)
{
    uint8_t raw[kMaxRawFrameBytes];
    size_t raw_length = CobsDecode(encoded, encoded_length, raw, sizeof(raw));
    if (raw_length < 11U || raw[0] != 'L' || raw[1] != 'R' ||
        raw[2] != kProtocolVersion || raw[3] > kMaxNodeId) return false;

    uint16_t payload_length = ReadU16(&raw[7]);
    if (payload_length > kMaxPayloadBytes ||
        raw_length != 11U + payload_length) return false;

    uint16_t expected_crc = ReadU16(&raw[9U + payload_length]);
    if (Crc16Ccitt(raw, 9U + payload_length) != expected_crc) return false;

    message->node_id = raw[3];
    message->type = static_cast<LinkMessageType>(raw[4]);
    message->sequence = ReadU16(&raw[5]);
    message->payload_length = payload_length;
    if (payload_length > 0U)
        std::memcpy(message->payload, &raw[9], payload_length);
    return true;
}

void LinkDecoder::Feed(const uint8_t* data, size_t length_bytes,
                       Callback callback, void* context)
{
    if (data == nullptr || (length_bytes > 0U && data == nullptr)) return;
    for (size_t index = 0U; index < length_bytes; ++index)
    {
        if (data[index] == 0U)
        {
            if (discarding_)
            {
                // 丢弃段遇 0 结束，恢复正常接收。
                discarding_ = false;
            }
            else if (length_ > 0U)
            {
                LinkMessage message;
                if (DecodeMessage(encoded_, length_, &message))
                {
                    ++good_frames_;
                    if (callback != nullptr) callback(message, context);
                }
                else
                {
                    ++bad_frames_;
                }
            }
            length_ = 0U;
        }
        else if (discarding_)
        {
            continue;
        }
        else if (length_ < sizeof(encoded_))
        {
            encoded_[length_++] = data[index];
        }
        else
        {
            // 超长帧：丢弃到下一个 0 为止。
            ++bad_frames_;
            length_ = 0U;
            discarding_ = true;
        }
    }
}
