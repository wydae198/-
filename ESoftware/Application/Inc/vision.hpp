/**
 * @file    vision.hpp
 * @brief   视觉：把串口上来的字节流解析成结构化结果，不做任何决策。
 *
 * 分工约定：本类只回答「看到什么」（坐标、颜色、形状、任务码），
 * 「看到之后怎么办」属于任务层。这样换视觉模块只改 `Parse()`。
 *
 * @note 帧格式 `0xAA 0x55 | TYPE | LEN | PAYLOAD | CRC16`，与上位机协议
 *       （`command.hpp`）是两条独立的线：这条是视觉模块 → 主控。
 */

#ifndef __VISION_HPP
#define __VISION_HPP

#include <cstdint>

#include "app_config.hpp"
#include "bsp_uart.hpp"
#include "cmsis_os2.h"

/**
 * @brief 物料颜色。
 */
enum class TargetColor : uint8_t
{
    Unknown = 0U, /**< 还没识别出来 */
    Red,          /**< 红 */
    Green,        /**< 绿 */
    Blue,         /**< 蓝 */
};

/**
 * @brief 物料形状。
 */
enum class TargetShape : uint8_t
{
    Unknown = 0U, /**< 还没识别出来 */
    Block,        /**< 方块 */
    Cylinder,     /**< 圆柱 */
    Ball,         /**< 球 */
};

/**
 * @brief 一次识别结果。
 */
struct Target
{
    int16_t x_mm = 0;                         /**< 相对车体横坐标，向右为正 */
    int16_t y_mm = 0;                         /**< 相对车体纵坐标，向前为正 */
    int16_t yaw_mdeg = 0;                     /**< 物料自身朝向，千分之一度 */
    TargetColor color = TargetColor::Unknown; /**< 颜色 */
    TargetShape shape = TargetShape::Unknown; /**< 形状 */
    bool valid = false;                       /**< 本帧是否有效 */
};

/**
 * @brief 视觉结果的接收与解析。
 */
class Vision
{
public:
    /**
     * @brief 绑定接收队列。
     * @param rx_queue 由 `App_Init()` 创建，元素类型必须是 `Uart::Frame`
     */
    void Init(osMessageQueueId_t rx_queue);

    /**
     * @brief 把队列里积压的帧全部解析掉。
     * @note 每拍调用一次，一次抽干。只解析最新一帧会让位置滞后。
     */
    void Update(void);

    /** @brief 最近一次识别结果。 */
    Target GetTarget(void) const { return target_; }

    /**
     * @brief 取视觉读到的任务码。
     * @param buffer 输出缓冲
     * @param size   缓冲容量，含结尾 0
     * @return 已收到任务码返回 true，还没收到返回 false
     */
    bool GetTaskCode(char* buffer, uint8_t size) const;

    /** @brief 最近 `kVisionTimeoutMs` 内是否收到过有效帧。 */
    bool IsOnline(void) const;

private:
    /**
     * @brief 解析一帧，成功则更新 `target_` 或 `task_code_`。
     * @param frame 从队列取出的一帧
     */
    void Parse(const Uart::Frame& frame);

    osMessageQueueId_t rx_queue_ = nullptr;     /**< 接收队列，元素为 Uart::Frame */
    Target target_{};                           /**< 最近的物料识别结果 */
    char task_code_[kTaskCodeMaxLen + 1U] = {}; /**< 任务码，ASCII，结尾补 0 */
    uint32_t last_rx_tick_ = 0U;                /**< 最近一次有效帧的时刻，tick */
};

#endif // __VISION_HPP
