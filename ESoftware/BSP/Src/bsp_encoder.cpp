/**
 * @file    bsp_encoder.cpp
 * @brief   编码器采样与转速换算。
 */

#include "bsp_encoder.hpp"

/**
 * @brief 构造，只保存参数。
 *
 * @param htim           工作在 Encoder Mode 的定时器
 * @param counts_per_rev 一圈的计数
 * @param lpf_alpha      一阶低通系数
 */
Encoder::Encoder(TIM_HandleTypeDef* htim, float counts_per_rev, float lpf_alpha)
    : htim_(htim),
      counts_per_rev_(counts_per_rev),
      lpf_alpha_(lpf_alpha)
{
}

/**
 * @brief 启动编码器定时器并清零计数。
 *
 * 编码器模式下 CH1/CH2 都是输入，所以两个通道一起启动。
 */
void Encoder::Init(void)
{
    HAL_TIM_Encoder_Start(htim_, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(htim_, 0);
}

/**
 * @brief 采样本周期并更新转速。
 *
 * 读走本周期计数并立刻清零，差值即本周期增量（16 位回绕由 int16_t 吸收）。
 * 换算公式：counts/s → rpm 是 ÷ counts_per_rev 得到圈数，× 60 得到每分钟。
 *
 * @param dt_s 距上一次采样的秒数
 */
void Encoder::Update(float dt_s)
{
    const int16_t delta = static_cast<int16_t>(__HAL_TIM_GET_COUNTER(htim_));
    __HAL_TIM_SET_COUNTER(htim_, 0);

    const float rpm_raw = static_cast<float>(delta) * 60.0f / (counts_per_rev_ * dt_s);

    /* 一阶低通：抑制低速时的计数抖动 */
    rpm_ += lpf_alpha_ * (rpm_raw - rpm_);
}

/**
 * @brief 清掉滤波状态并把计数器归零。
 */
void Encoder::Reset(void)
{
    rpm_ = 0.0f;
    __HAL_TIM_SET_COUNTER(htim_, 0);
}
