/**
 * @file    display_service.cpp
 * @brief   显示服务的实现：缓存判断 + 格式化。
 */

#include "device/display_service.hpp"

#include <cstdio>
#include <cstring>

#include "bsp_display.hpp"

/**
 * @brief 构造，只保存显示驱动引用。
 */
DisplayService::DisplayService(Display& display)
    : display_(display)
{
}

/**
 * @brief 上电初始化：清屏并重置缓存。
 */
void DisplayService::Init(void)
{
    Clear();
}

/**
 * @brief 清屏并让下一次显示强制重刷。
 */
void DisplayService::Clear(void)
{
    display_.Clear();
    shown_code_[0] = '\0';
    has_shown_code_ = false;
    shown_pick_ = 0U;
    shown_place_ = 0U;
    has_shown_result_ = false;
}

/**
 * @brief 显示任务码，只有内容变化时才刷屏。
 */
void DisplayService::ShowTaskCode(const char* task_code)
{
    if (task_code == nullptr)
    {
        return;
    }

    if (has_shown_code_ && (std::strcmp(task_code, shown_code_) == 0))
    {
        return; /* 内容没变，省一次总线/刷屏 */
    }

    /* 保存一份本地副本：即使调用方之后改写原缓冲区，缓存也不会失效。 */
    std::strncpy(shown_code_, task_code, kTaskCodeMaxLen);
    shown_code_[kTaskCodeMaxLen] = '\0';
    has_shown_code_ = true;

    display_.ShowTaskCode(shown_code_);
}

/**
 * @brief 显示最终统计，只有数字变化时才刷屏。
 */
void DisplayService::ShowResult(uint8_t pick_correct, uint8_t place_correct)
{
    const uint8_t pick = pick_correct;
    const uint8_t place = place_correct;

    if (has_shown_result_ && (pick == shown_pick_) && (place == shown_place_))
    {
        return;
    }

    shown_pick_ = pick;
    shown_place_ = place;
    has_shown_result_ = true;

    char line[32] = {};
    std::snprintf(line, sizeof(line), "Pick OK:%u Place OK:%u", static_cast<unsigned>(pick),
                  static_cast<unsigned>(place));

    /* 第 2 行只是临时约定，按实际屏幕/字体布局修改。 */
    display_.ShowText(2U, line);
}
