/**
 * @file    mission/mission_stats.hpp
 * @brief   任务统计：记录并输出“正确抓取数”和“正确放置数”。
 *
 * 规程要求完成搬运后，显示装置上能看到这两项数据，所以统计必须单独
 * 有一个明确的责任人，不能散落在 Mission / StepExecutor 的临时变量里。
 *
 * 约定：只有“确认正确”的抓取/放置才调用 RecordPick(true) / RecordPlace(true)。
 * 骨架阶段 StepExecutor 的每个动作只有成功完成才会返回 Succeeded，因此
 * Mission 在当前实现中把成功完成的抓取/放置步骤计入正确数；后续如果视觉/
 * 裁判计分能给出更细的“正确/错误”结果，应把真实结果传给这里，而不是
 * 继续默认 true。
 */

#ifndef __MISSION_MISSION_STATS_HPP
#define __MISSION_MISSION_STATS_HPP

#include <cstdint>

class MissionStats
{
public:
    /** @brief 清零所有计数，准备开始新的一轮任务。 */
    void Reset(void);

    /**
     * @brief 记录一次抓取的结果。
     * @param correct true=抓取正确，false=抓取错误（错误不计入正确数）
     */
    void RecordPick(bool correct);

    /**
     * @brief 记录一次放置的结果。
     * @param correct true=放置正确，false=放置错误（错误不计入正确数）
     */
    void RecordPlace(bool correct);

    /** @brief 当前正确抓取次数。 */
    uint8_t PickCorrect(void) const { return pick_correct_; }

    /** @brief 当前正确放置次数。 */
    uint8_t PlaceCorrect(void) const { return place_correct_; }

private:
    uint8_t pick_correct_ = 0U;  /**< 正确抓取次数，最多 6 次 */
    uint8_t place_correct_ = 0U; /**< 正确放置次数，最多 6 次 */
};

#endif // __MISSION_MISSION_STATS_HPP
