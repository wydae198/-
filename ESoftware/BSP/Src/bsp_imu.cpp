/**
 * @file    bsp_imu.cpp
 * @brief   姿态模块的帧同步与欧拉角解析。
 */

#include "bsp_imu.hpp"

#include <cstring>

/** 帧头第一个字节。 */
constexpr uint8_t kImuFrameHead = 0x55U;

/** 帧头第二个字节：0x53 表示欧拉角帧。 */
constexpr uint8_t kImuFrameAngle = 0x53U;

/** int16 补码满量程 32768 对应 180 度。 */
constexpr float kImuLsbToDegree = 180.0f / 32768.0f;

/**
 * @brief 帧内第 index、index+1 字节组成的小端 int16，转成角度。
 *
 * @param frame 帧起始地址
 * @param index 低字节在帧内的偏移
 * @return 有符号角度，度
 */
static float RawToDegree(const uint8_t* frame, uint8_t index)
{
    const uint16_t raw =
        static_cast<uint16_t>(frame[index]) | static_cast<uint16_t>(static_cast<uint16_t>(frame[index + 1U]) << 8U);
    return static_cast<float>(static_cast<int16_t>(raw)) * kImuLsbToDegree;
}

/**
 * @brief 计算校验和：前 10 字节按字节累加，取低 8 位。
 *
 * @param frame 帧起始地址
 * @return 校验和
 */
static uint8_t FrameSum(const uint8_t* frame)
{
    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < (kImuFrameBytes - 1U); ++i)
    {
        sum = static_cast<uint8_t>(sum + frame[i]);
    }
    return sum;
}

/**
 * @brief 绑定接收队列。
 *
 * @param rx_queue 接收帧队列，元素类型是 Uart::Frame
 */
void Imu::Init(osMessageQueueId_t rx_queue)
{
    rx_queue_ = rx_queue;
}

/**
 * @brief 消费队列里所有待处理帧。
 *
 * 用 while + 0 超时，一次把队列抽干，避免 100 Hz 的模块把队列堆满。
 */
void Imu::Update(void)
{
    Uart::Frame frame{};

    while (osMessageQueueGet(rx_queue_, &frame, nullptr, 0U) == osOK)
    {
        Parse(frame.data, frame.len);
    }
}

/**
 * @brief 把收到的字节拼进缓冲，凑够一帧就解析。
 *
 * 缓冲只有两帧的余量，一个串口包就超了说明早已错位，整段丢掉重新同步。
 *
 * @param data 本包字节
 * @param len  本包长度
 */
void Imu::Parse(const uint8_t* data, uint16_t len)
{
    if ((parse_len_ + len) > kImuParseBytes)
    {
        parse_len_ = 0U;
        return;
    }

    std::memcpy(&parse_buf_[parse_len_], data, len);
    parse_len_ = static_cast<uint8_t>(parse_len_ + len);

    /* 一帧一帧往外剥：对不上帧头或校验就丢一个字节再找 */
    while (parse_len_ >= kImuFrameBytes)
    {
        if (IsAngleFrame(parse_buf_))
        {
            DecodeAngle(parse_buf_);
            DropBytes(kImuFrameBytes);
        }
        else
        {
            DropBytes(1U);
        }
    }
}

/**
 * @brief 判断缓冲开头是不是一个完整的欧拉角帧。
 *
 * @param frame 待检查的缓冲起始地址
 * @return 帧头、帧类型、校验和全部匹配返回 true
 */
bool Imu::IsAngleFrame(const uint8_t* frame)
{
    return (frame[0] == kImuFrameHead) && (frame[1] == kImuFrameAngle) &&
           (FrameSum(frame) == frame[kImuFrameBytes - 1U]);
}

/**
 * @brief 解出三个角，并刷新在线时间戳。
 *
 * @param frame 已确认合法的帧起始地址
 */
void Imu::DecodeAngle(const uint8_t* frame)
{
    attitude_.roll_deg = RawToDegree(frame, 2U);
    attitude_.pitch_deg = RawToDegree(frame, 4U);
    attitude_.yaw_deg = RawToDegree(frame, 6U);
    last_rx_tick_ = osKernelGetTickCount();
}

/**
 * @brief 从缓冲头部丢掉若干字节并把剩余内容前移。
 *
 * @param count 要丢弃的字节数
 */
void Imu::DropBytes(uint8_t count)
{
    parse_len_ = static_cast<uint8_t>(parse_len_ - count);
    std::memmove(parse_buf_, &parse_buf_[count], parse_len_);
}

/**
 * @brief 判断模块是否在线。
 *
 * @return 距最近一次解析成功不足 kImuTimeoutMs 返回 true
 */
bool Imu::IsOnline(void) const
{
    return (osKernelGetTickCount() - last_rx_tick_) < kImuTimeoutMs;
}
