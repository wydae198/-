/**
 * @file    bsp_display.cpp
 * @brief   显示屏接口的空实现，等面板型号确定后替换。
 */

#include "bsp_display.hpp"

/**
 * @brief 初始化总线与控制器。
 *
 * @todo 按选定面板初始化总线与控制器。
 */
void Display::Init(void) {}

/**
 * @brief 清空整个屏幕。
 *
 * @todo
 */
void Display::Clear(void) {}

/**
 * @brief 在第 row 行左对齐写一行文本。
 *
 * @param row  行号，从 0 开始
 * @param text 以 0 结尾的字符串
 * @todo 把 row / text 截断到面板宽度后交给面板驱动。
 */
void Display::ShowText(uint8_t row, const char* text)
{
    (void)row;
    (void)text;
}

/**
 * @brief 刷新任务码那一行。
 *
 * @param code 以 0 结尾的任务码字符串
 * @todo 截断到面板宽度后刷到任务码那一行。内容没变要不要重刷由调用方判断，
 *       驱动这里不做去重。
 */
void Display::ShowTaskCode(const char* code)
{
    (void)code;
}
