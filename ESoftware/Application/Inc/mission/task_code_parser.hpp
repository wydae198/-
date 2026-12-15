/**
 * @file    mission/task_code_parser.hpp
 * @brief   把视觉返回的任务码字符串翻译成结构化的 TaskSpec。
 *
 * 这是纯函数式的“翻译官”：
 *   - 输入：例如 "156+123+516+231"，以 '\0' 结尾；
 *   - 输出：TaskSpec（成功）或 TaskCodeError（失败原因）。
 * 它不读串口、不控制底盘、不依赖 FreeRTOS，因此可以在电脑上单独测试。
 *
 * @note 任务码语义以竞赛规程为准：四组三位数，组间用 '+' 连接。
 *       第 1、3 组是颜色顺序，第 2、4 组是圆环号；颜色/环号数字都取 1~6。
 */

#ifndef __MISSION_TASK_CODE_PARSER_HPP
#define __MISSION_TASK_CODE_PARSER_HPP

#include <cstdint>

#include "mission/task_types.hpp"

/**
 * @brief 任务码解析失败的原因。
 *
 * 把失败原因做成枚举而不是只返回一个 bool，是为了：
 *   1. 调试时能知道到底是长度不对、分隔符不对，还是数字非法；
 *   2. 后续可以在显示装置上给出更明确的提示。
 */
enum class TaskCodeError : uint8_t
{
    None = 0U,      /**< 没有错误，解析成功 */
    NullText,       /**< 传入的是空指针 */
    Empty,          /**< 空字符串 */
    BadLength,      /**< 不是完整的 15 个字符（不含末尾 '\0'） */
    BadSeparator,   /**< 第 4、8、12 个字符不是 '+' */
    BadColorDigit,  /**< 第 1、3 组里有不是 1~6 的字符 */
    BadRingDigit,   /**< 第 2、4 组里有不是 1~6 的字符 */
    DuplicateColor, /**< 同一批的三个颜色不满足规程要求（应为三种不同颜色） */
    NotImplemented, /**< 骨架占位：解析函数还没有实现，补全后删除此错误码 */
};

/**
 * @brief 一次解析的完整结果。
 */
struct TaskCodeParseResult
{
    TaskSpec spec{};                           /**< 成功时的结构化任务 */
    TaskCodeError error = TaskCodeError::None; /**< 失败原因 */

    /** @brief 解析是否成功且得到了有效任务。 */
    bool Ok(void) const { return (error == TaskCodeError::None) && spec.valid; }
};

namespace task_code
{
/**
 * @brief 解析一个任务码字符串。
 *
 * @param text 以 '\0' 结尾的任务码，例如 "156+123+516+231"
 * @return 解析结果；成功时 result.Ok() 为 true，且 result.spec.valid 为 true
 *
 * @par 这个函数应该做什么
 * 1. 判空指针、判空字符串、判长度必须正好 15；
 * 2. 校验第 4、8、12 个字符（下标 3、7、11）必须是 '+'；
 * 3. 把第 1、3 组的字符 '1'~'6' 转成 MaterialColor 并写入
 *    spec.first_colors / spec.second_colors；
 * 4. 把第 2、4 组的字符 '1'~'6' 转成 RingId 并写入
 *    spec.first_rings / spec.second_rings；
 * 5. 按规程校验（例如同一批三种颜色应互不相同；环号是否允许重复以当届
 *    规程/裁判解释为准，不要自行发明规则）；
 * 6. 全部通过后才把 spec.valid 置为 true。
 *
 * @par 约定
 * - 失败时返回对应的 TaskCodeError，spec 保持无效，调用方不得使用它；
 * - 不要做“尽量解析”——任务码错一个字，后续搬运顺序就会全错，必须整串拒绝；
 * - 不修改输入字符串，不分配内存，不调用 printf 等阻塞/重型函数。
 *
 * @todo 骨架阶段当前直接返回 NotImplemented，请按上面的步骤实现。
 *       完成后删除 TaskCodeError::NotImplemented。
 */
TaskCodeParseResult Parse(const char* text);
} // namespace task_code

#endif // __MISSION_TASK_CODE_PARSER_HPP
