/**
 * @file    mission_stats.cpp
 * @brief   任务统计计数器的实现。
 */

#include "mission/mission_stats.hpp"

/**
 * @brief 清零所有计数。
 */
void MissionStats::Reset(void)
{
    pick_correct_ = 0U;
    place_correct_ = 0U;
}

/**
 * @brief 记录一次抓取结果：只有正确时才增加正确数。
 *
 * @param correct 本次抓取是否正确
 */
void MissionStats::RecordPick(bool correct)
{
    if (correct)
    {
        ++pick_correct_;
    }
}

/**
 * @brief 记录一次放置结果：只有正确时才增加正确数。
 *
 * @param correct 本次放置是否正确
 */
void MissionStats::RecordPlace(bool correct)
{
    if (correct)
    {
        ++place_correct_;
    }
}
