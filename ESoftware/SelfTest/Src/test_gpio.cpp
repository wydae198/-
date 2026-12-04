/**
 * @file    test_gpio.cpp
 * @brief   gpio 用例：把限位开关的当前电平报告出来。
 *
 * 这组只报告不断言。原因很直接：限位开关没被压住时，读到低电平是正常的，
 * 读到高电平也是正常的（取决于你是常开还是常闭），没有任何一个电平能说明
 * "接对了"。真正的判定要人拿手按一下开关、看报告里的位有没有翻。
 *
 * 所以这里的用法是：烧进去，记下初始掩码，然后逐个把限位压住再看一遍，
 * 哪个位不动就说明那一路没接好。
 */

#include "self_test.hpp"

#include "board.hpp"
#include "board_config.hpp"
#include "bsp_gpio.hpp"
#include "test_report.hpp"

bool Test_Gpio(void)
{
    int32_t mask = 0;

    for (uint8_t i = 0U; i < kJointCount; ++i)
    {
        if (g_arm_limit[i].Read())
        {
            mask |= (1 << i);
        }
    }

    Report_Note("limit bits", mask);
    Report_NoteText("按一下限位再看这一行,对应位翻转才算接对");

    return true;
}
