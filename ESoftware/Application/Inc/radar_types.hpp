/**
 * @file    radar_types.hpp
 * @brief   雷达客户端的公开数据类型（移植自例程 radar_client.h）。
 *
 * 命名按 README §5：类型 PascalCase，枚举值 k+PascalCase，成员 snake_case_
 * 并带单位后缀。heading_q6 是 1/64 度定点整数，后缀 _q6 刻意保留：换成
 * _Deg 会让人误以为是浮点度数。
 *
 * 本文件只有数据定义，不依赖 HAL / BSP / RTOS。
 */

#ifndef __RADAR_TYPES_HPP
#define __RADAR_TYPES_HPP

#include <cstdint>

/* 数组容量是结构布局的一部分，属于类型定义；协议的定时/重试参数在 app_config.hpp。 */
constexpr uint8_t kRadarMaxObstacles = 25U;       /**< 单次结果最多障碍数。 */
constexpr uint8_t kRadarMaxGridIds = 25U;         /**< 场地方格总数。 */
constexpr uint8_t kRadarMaxWaypoints = 24U;       /**< 路径不含起点，最多拐点数。 */
constexpr uint8_t kRadarGridOutside = 0xFFU;      /**< 障碍不在 25 格内。 */
constexpr uint8_t kRadarMaxDisplayPoints = 120U;  /**< 显示点云抽样点上限。 */

/** 工作区域。kNone 表示本次上电尚未确认区域。 */
enum class RadarZone : uint8_t
{
    kNone = 0,
    kZone1 = 1,
    kZone2 = 2
};

/** 链路状态机。 */
enum class RadarLinkState : uint8_t
{
    kDisconnected = 0,   /**< 未初始化或链路已停用。 */
    kWaitHello,          /**< 周期发 HELLO 寻找目标节点。 */
    kNeedZone,           /**< 已连接但未确认工作区域。 */
    kWaitZoneConfirm,    /**< 等待选区 ACK 与目标区域 HELLO。 */
    kReadingState,       /**< 选区后读取 Flash 保存状态。 */
    kReady               /**< 可提交扫描 / 校准 / 路径业务。 */
};

/** 当前在途事务类型。kNone 表示无普通事务占用。 */
enum class RadarOperation : uint8_t
{
    kNone = 0,
    kConnect,
    kReadState,
    kSelectZone,
    kStartContinuous,
    kScanOnce,
    kGridScan,
    kCalibrate,
    kSetPose,
    kSavePose,
    kResetCalibration,
    kClear,
    kPlanPath,
    kSetNodeId,
    kSetPointCloud,
    kStop
};

/** Request* 的返回值：只表示入队结果，不代表命令完成。 */
enum class RadarRequestResult : uint8_t
{
    kAccepted = 0,       /**< 已登记或入队，完成以最终事件为准。 */
    kNotReady,           /**< 未连接或区域未确认。 */
    kBadParameter,       /**< 参数范围非法。 */
    kQueueFull,          /**< 发送队列无空间。 */
    kBusy                /**< 已有一个普通事务在执行。 */
};

/** 错误类别。 */
enum class RadarErrorKind : uint8_t
{
    kDevice = 1,         /**< 雷达通过 ACK / ERROR 拒绝。 */
    kProtocol,           /**< 版本或事务完成条件异常。 */
    kTimeout,            /**< ACK 或最终事件超时。 */
    kUart,               /**< 串口 / DMA 异常。 */
    kQueueFull,          /**< 内部发送队列满。 */
    kBadEvent,           /**< 事件长度 / 字段 / 分块非法。 */
    kLinkLost            /**< 5 秒无目标节点有效帧。 */
};

/** 位姿：雷达中心的场地坐标与朝向，掉电行为由具体命令决定。 */
struct RadarPose
{
    int16_t x_mm_ = 0;         /**< 场地 X，mm。 */
    int16_t y_mm_ = 0;         /**< 场地 Y，mm。 */
    uint16_t heading_q6_ = 0U; /**< 朝向 ×64，0～23039 对应 [0,360) 度。 */
    RadarZone zone_ = RadarZone::kNone;
};

/** HELLO 事件数据。 */
struct RadarHello
{
    uint8_t firmware_major_ = 0U;
    uint8_t firmware_minor_ = 0U;
    uint8_t protocol_ = 0U;                /**< 必须等于 kProtocolVersion。 */
    RadarPose pose_{};                     /**< 当前会话位姿，zone_ 可为 kNone。 */
    bool running_ = false;
    uint16_t max_scan_points_ = 0U;
};

/** 客户端状态快照（GetState 复制用）。 */
struct RadarState
{
    bool connected_ = false;
    bool ready_ = false;
    bool busy_ = false;
    RadarLinkState link_state_ = RadarLinkState::kDisconnected;
    RadarOperation operation_ = RadarOperation::kNone;
    uint8_t node_id_ = 0U;
    uint8_t selected_zone_ = 0U;           /**< 0 表示未确认。 */
    uint8_t status_ = 0U;                  /**< 雷达原始状态码。 */
    uint8_t mode_ = 0U;                    /**< 雷达原始工作模式。 */
    bool running_ = false;
    uint8_t frame_count_ = 0U;
    bool overflow_ = false;
};

/** 单个障碍。 */
struct RadarObstacle
{
    int16_t x_mm_ = 0;
    int16_t y_mm_ = 0;
    uint8_t grid_id_ = 0U;          /**< 0～24，kRadarGridOutside 表示区域外。 */
    uint8_t frame_hits_ = 0U;       /**< 14 圈窗口命中圈数。 */
    uint8_t confidence_percent_ = 0U;
    uint16_t point_count_ = 0U;
};

/** 障碍坐标结果。 */
struct RadarObstacleResult
{
    uint32_t scan_sequence_ = 0U;
    uint8_t frame_count_ = 0U;
    bool locked_ = false;
    bool overflow_ = false;
    uint8_t obstacle_count_ = 0U;
    RadarObstacle obstacles_[kRadarMaxObstacles]{};
};

/** 障碍方格结果。 */
struct RadarGridResult
{
    uint32_t scan_sequence_ = 0U;
    uint8_t count_ = 0U;            /**< 0 也是有效结果：没有障碍方格。 */
    uint8_t grid_ids_[kRadarMaxGridIds]{};
};

/** 显示点。 */
struct RadarPoint
{
    int16_t x_mm_ = 0;
    int16_t y_mm_ = 0;
    uint8_t intensity_ = 0U;
};

/** 完整显示点云。 */
struct RadarPointCloud
{
    uint32_t scan_sequence_ = 0U;
    uint32_t timestamp_ms_ = 0U;
    uint16_t frequency_deci_hz_ = 0U;
    uint16_t source_point_count_ = 0U;
    uint16_t point_count_ = 0U;
    uint16_t nearest_mm_ = 0U;
    RadarPoint points_[kRadarMaxDisplayPoints]{};
};

/** 点云统计。 */
struct RadarStats
{
    uint32_t scan_sequence_ = 0U;
    uint16_t reported_frequency_deci_hz_ = 0U;
    uint16_t measured_frequency_deci_hz_ = 0U;
    uint16_t point_count_ = 0U;
    uint32_t good_packets_ = 0U;
    uint32_t bad_checksums_ = 0U;
    uint32_t discarded_bytes_ = 0U;
    uint16_t processing_ms_ = 0U;
    uint8_t flags_ = 0U;
};

/** 校准结果。 */
struct RadarCalibration
{
    RadarPose pose_{};
    int16_t x_offset_mm_ = 0;
    int16_t y_offset_mm_ = 0;
    int16_t heading_trim_q6_ = 0;   /**< 朝向偏移 ×64，可为负。 */
    uint8_t residual_mm_ = 0U;
    uint8_t pair_distance_error_mm_ = 0U;
};

/** Flash 中保存的状态。 */
struct RadarPersistedState
{
    uint16_t storage_version_ = 0U;
    uint32_t record_sequence_ = 0U;
    uint8_t source_zone_ = 0U;      /**< 最近修改位姿的区域，非当前工作区。 */
    bool grid_result_valid_ = false;
    uint8_t grid_count_ = 0U;
    RadarPose zone1_pose_{};
    RadarPose zone2_pose_{};
    uint8_t grid_ids_[kRadarMaxGridIds]{};
};

/** 路径规划结果。 */
struct RadarPathResult
{
    uint16_t request_sequence_ = 0U; /**< 必须与 PLAN_PATH 命令序号一致。 */
    uint8_t status_ = 0U;            /**< 0 表示成功。 */
    uint8_t start_ = 0U;
    uint8_t goal_ = 0U;
    uint8_t waypoint_count_ = 0U;
    uint8_t waypoints_[kRadarMaxWaypoints]{};
};

/** 错误详情。 */
struct RadarError
{
    RadarErrorKind kind_ = RadarErrorKind::kProtocol;
    RadarOperation operation_ = RadarOperation::kNone;
    uint8_t code_ = 0U;
    uint16_t detail_ = 0U;
};

#endif // __RADAR_TYPES_HPP
