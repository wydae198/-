/**
 * @file    bsp_encoder.hpp
 * @brief   增量式编码器（定时器编码器模式，TI12 四倍频）。
 *
 * 采样用「读-清零」：每次取走计数后把 CNT 写回 0，于是差值天然只覆盖本周
 * 期，不需要保存上次的值。计数宽度 16 位，回绕靠 int16_t 强制转换吸收。
 *
 * @note 读-清零之间有一个约 60 ns 的窗口，期间到来的计数会被清掉。以比赛
 *       量级的转速估算，丢一个计数的概率约 0.002%，低通滤波可以吸收。
 */

#ifndef __BSP_ENCODER_HPP
#define __BSP_ENCODER_HPP

#include "stm32f4xx_hal.h"

/**
 * @brief 一路增量式编码器。
 *
 * 只输出转速，不维护累计位置；需要位置时由上层自己累加。
 */
class Encoder
{
public:
    /**
     * @param htim           工作在 Encoder Mode 的定时器
     * @param counts_per_rev 一圈的计数 = 线数 × 4 × 减速比（必须实测标定）
     * @param lpf_alpha      一阶低通系数，越大越跟手、越小越平滑，取值 0~1
     */
    Encoder(TIM_HandleTypeDef* htim, float counts_per_rev, float lpf_alpha);

    /** @brief 启动编码器定时器，计数从 0 开始。 */
    void Init(void);

    /**
     * @brief 采样本周期并更新转速。
     * @param dt_s 距上一次采样的秒数，必须大于 0
     */
    void Update(float dt_s);

    /** @brief 回读滤波后的转速，rev/min（输出轴，已含 counts_per_rev 里的减速比）。 */
    float GetRpm(void) const { return rpm_; }

    float GetTotalRevs(void) const { return static_cast<float>(total_) / counts_per_rev_; }

    /** @brief 清掉滤波状态并把计数器归零，用于重新标定或换向调试。 */
    void Reset(void);

    /**
     * @brief 这一路有没有接到真实定时器。
     *
     * board.cpp 里还没接线的占位实例，htim 是 nullptr，本函数返回 false。
     */
    bool IsReady(void) const { return htim_ != nullptr; }

private:
    TIM_HandleTypeDef* htim_; /**< 编码器定时器 */
    float counts_per_rev_;    /**< 一圈的计数 */
    float lpf_alpha_;         /**< 一阶低通系数 */
    float rpm_ = 0.0f;        /**< 滤波后的转速，rev/min */
    int32_t total_ = 0;
};

#endif // __BSP_ENCODER_HPP
