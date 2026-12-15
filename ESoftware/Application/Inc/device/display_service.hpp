/**
 * @file    device/display_service.hpp
 * @brief   显示服务：把任务码和最终统计按需要刷到车载显示装置上。
 *
 * 为什么要多这一层：
 *   - Mission 只关心“该显示什么”，不关心屏幕是哪一款、分几行、什么字体；
 *   - BSP 的 Display 只负责“把内容画到面板上”，不做缓存判断；
 *   - 本服务是唯一决定“要不要重刷”的地方：任务码/统计没变就不占总线。
 *
 * 换屏幕型号时：只改 BSP 的 Display 实现；本文件只在面板布局变化时调整。
 * 本服务不认识“任务/统计”这些业务名词，只接收“要显示哪些数字/文本”。
 */

#ifndef __DEVICE_DISPLAY_SERVICE_HPP
#define __DEVICE_DISPLAY_SERVICE_HPP

#include <cstdint>

#include "app_config.hpp"

class Display;

class DisplayService
{
public:
    /**
     * @param display 板上的显示屏驱动
     */
    explicit DisplayService(Display& display);

    /**
     * @brief 上电初始化显示：清屏并重置“已经显示过什么”的缓存。
     * @note 在 App_Init() 里调用一次；不能等待按键/阻塞。
     */
    void Init(void);

    /**
     * @brief 显示任务码；内容与上次相同时直接返回，不重复刷屏。
     * @param task_code 以 '\0' 结尾的任务码字符串
     */
    void ShowTaskCode(const char* task_code);

    /**
     * @brief 显示最终统计：正确抓取数、正确放置数。
     *
     * 规程要求完成搬运回到启停区后，查看显示装置上的统计信息是否正确。
     * 面板布局：任务码用 Display::ShowTaskCode，统计用 Display::ShowText
     * 写到第 2 行（行号可按实际屏幕修改）。
     *
     * @param pick_correct 正确抓取数
     * @param place_correct 正确放置数
     */
    void ShowResult(uint8_t pick_correct, uint8_t place_correct);

    /** @brief 清屏并让下一次 ShowTaskCode/ShowResult 强制重刷。 */
    void Clear(void);

private:
    Display& display_; /**< 底层显示屏 */

    char shown_code_[kTaskCodeMaxLen + 1U] = {}; /**< 上次真正刷出去的任务码 */
    bool has_shown_code_ = false;                /**< 是否已经刷过任务码 */

    uint8_t shown_pick_ = 0U;       /**< 上次显示的正确抓取数 */
    uint8_t shown_place_ = 0U;      /**< 上次显示的正确放置数 */
    bool has_shown_result_ = false; /**< 是否已经刷过统计 */
};

#endif // __DEVICE_DISPLAY_SERVICE_HPP
