/**
 * @file    bsp_display.hpp
 * @brief   车载显示屏。
 *
 * 赛项强制要求车上有任务码显示装置。面板型号还没有定（串口屏 / I²C OLED /
 * SPI LCD 都可以），因此这里只定义业务需要的接口：换屏时只改本文件的 .cpp，
 * 上层代码不动。
 *
 * @warning 全部方法都还是 TODO 空实现，等面板型号确定后填充。
 */

#ifndef __BSP_DISPLAY_HPP
#define __BSP_DISPLAY_HPP

#include <cstdint>

/**
 * @brief 车载显示屏。
 *
 * 单一实例，由板级装配创建。只负责「把内容画到面板上」，不做任何缓存的判断——
 * 要不要重刷由调用方决定。
 */
class Display
{
public:
    /** @brief 初始化总线与控制器。 */
    void Init(void);

    /** @brief 清空整个屏幕。 */
    void Clear(void);

    /**
     * @brief 在第 row 行左对齐写一行文本。
     * @param row  行号，从 0 开始
     * @param text 以 0 结尾的字符串，超长部分由驱动按面板宽度截断
     */
    void ShowText(uint8_t row, const char* text);

    /**
     * @brief 刷新任务码那一行。
     * @param code 以 0 结尾的任务码字符串，超长部分由驱动按面板宽度截断
     */
    void ShowTaskCode(const char* code);
};

#endif // __BSP_DISPLAY_HPP
