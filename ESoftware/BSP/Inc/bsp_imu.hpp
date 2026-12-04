/**
 * @file    bsp_imu.hpp
 * @brief   串口姿态模块（JY61P / HWT101 一类）。
 *
 * 姿态由模块自己解算，串口按固定帧率吐出欧拉角。本类只做三件事：
 * 帧同步、取数、判在线，不参与姿态融合。
 *
 * 模块的欧拉角帧是 11 字节定长：
 *     0x55 0x53 | roll(2) pitch(2) yaw(2) | 版本(2) | 和校验(1)
 * 角度是 int16 的小端补码，单位 180/32768 度；校验和是前 10 字节按字节
 * 累加取低 8 位。
 *
 * @note 底盘可以用它的 yaw 做航向修正，抵消麦轮打滑带来的角度漂移。
 *       当前还没有消费方，`Get()` 暂时无人调用。
 */

#ifndef __BSP_IMU_HPP
#define __BSP_IMU_HPP

#include <cstdint>

#include "cmsis_os2.h"

#include "bsp_uart.hpp"

/** 超过这个时间没收到有效帧，视为掉线。 */
constexpr uint32_t kImuTimeoutMs = 500U;

/** 一帧欧拉角数据的长度，字节。 */
constexpr uint8_t kImuFrameBytes = 11U;

/**
 * 解析缓冲大小。
 *
 * 留得比一个串口包大：串口按空闲中断分包，一帧可能被拆进两个 Frame，
 * 也可能连着好几帧挤在一个 Frame 里（模块 100 Hz 连续吐）。
 */
constexpr uint8_t kImuParseBytes = 64U;

/**
 * @brief 串口姿态模块的封装。
 *
 * 收到的字节先拼进内部缓冲，凑够一整帧再解析，因此不要求「一个串口包
 * 恰好等于一帧」。
 */
class Imu
{
public:
    /**
     * @brief 一次解析得到的三轴姿态角。
     */
    struct Attitude
    {
        float yaw_deg;   /**< 航向角，度，逆时针为正 */
        float pitch_deg; /**< 俯仰角，度 */
        float roll_deg;  /**< 横滚角，度 */
    };

    /**
     * @brief 绑定接收队列。
     * @param rx_queue 由板级装配创建，元素类型是 Uart::Frame
     * @note 模块接在哪路串口是板级事实，本类只认队列，不认串口。
     */
    void Init(osMessageQueueId_t rx_queue);

    /**
     * @brief 消费队列里所有待处理帧并更新缓存。每拍调用一次。
     */
    void Update(void);

    /** @brief 读取最近一次解析成功的姿态角。 */
    Attitude Get(void) const { return attitude_; }

    /**
     * @brief 判断模块是否在线。
     * @return 距最近一次解析成功不足 kImuTimeoutMs 返回 true
     */
    bool IsOnline(void) const;

private:
    /**
     * @brief 把收到的字节拼进缓冲，凑够一帧就解析。
     * @param data 本包字节
     * @param len  本包长度
     */
    void Parse(const uint8_t* data, uint16_t len);

    /**
     * @brief 判断缓冲开头的 kImuFrameBytes 字节是不是一个完整的欧拉角帧。
     * @param frame 待检查的缓冲起始地址
     * @return 帧头、帧类型、校验和全部匹配返回 true
     */
    static bool IsAngleFrame(const uint8_t* frame);

    /**
     * @brief 解出三个角，并刷新在线时间戳。
     * @param frame 已确认合法的帧起始地址
     */
    void DecodeAngle(const uint8_t* frame);

    /**
     * @brief 从缓冲头部丢掉 count 字节。
     * @param count 要丢弃的字节数
     * @note 帧没对上时丢 1 字节重新同步，对上了丢整帧。
     */
    void DropBytes(uint8_t count);

    osMessageQueueId_t rx_queue_ = nullptr; /**< 接收帧队列 */

    Attitude attitude_{};       /**< 最近一次解析结果 */
    uint32_t last_rx_tick_ = 0; /**< 最近一次解析成功的系统 tick */

    uint8_t parse_buf_[kImuParseBytes] = {}; /**< 跨包的字节缓冲 */
    uint8_t parse_len_ = 0;                  /**< 缓冲中已有的字节数 */
};

#endif // __BSP_IMU_HPP
