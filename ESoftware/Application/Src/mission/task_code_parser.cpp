/**
 * @file    task_code_parser.cpp
 * @brief   任务码字符串解析器（骨架：函数体留空，等待按注释补全）。
 */

#include "mission/task_code_parser.hpp"

namespace task_code
{
/**
 * @brief 解析任务码字符串。
 *
 * @param text 以 '\0' 结尾的任务码，例如 "156+123+516+231"
 * @return 解析结果
 *
 * @todo 当前是骨架占位，直接返回 NotImplemented。
 *
 * 需要完成的事情（详细说明见 task_code_parser.hpp 的函数注释）：
 *   1. 检查 text 非空、非空串、长度正好为 15；
 *   2. 检查下标 3、7、11 三个位置是 '+'；
 *   3. 校验四组数字都在 '1'~'6' 范围内，并转换成 MaterialColor / RingId；
 *   4. 按规程校验颜色顺序（同批三种颜色互不相同）；
 *   5. 全部通过后把 result.spec.valid 设为 true，返回 error=None；
 *   6. 任何一步失败都保持 spec 无效并返回对应的 TaskCodeError。
 *
 * 注意：这个函数不打印日志、不操作硬件，纯输入输出；可以在电脑上直接测。
 */
TaskCodeParseResult Parse(const char* text)
{
    (void)text;
    return TaskCodeParseResult{TaskSpec{}, TaskCodeError::NotImplemented};
}
} // namespace task_code
