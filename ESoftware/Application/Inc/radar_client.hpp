/**
 * @file    radar_client.hpp
 * @brief   雷达控制端非阻塞客户端（C++ 版，移植自例程 radar_client.c）。
 *
 * 职责（与例程一致）：HELLO 握手 + 500ms 心跳、显式选区确认、单事务串行化、
 * 分块事件重组（障碍 / 方格 / 点云 / 校准 / 路径）、串口异常与 5 秒断链恢复。
 *
 * 与例程的三处结构差异（修改.md §6）：
 *   1. 全局静态状态 → 类成员，可在主机上造多个实例做单测；
 *   2. 回调函数表 → IRadarEvents 接口，由组合根注入（R2）；
 *   3. HAL 串口直连 → IRadarPort 接口，由板级层实现后注入（R1/R3）。
 *
 * 所有 Request* 只入队并立即返回。kAccepted 仅代表进入发送队列，完成判定
 * 一律以最终事件 + status 为准，ACK 不能代替完成。
 *
 * 典型调用：
 *   RadarClient radar(events, port);
 *   radar.Init(node_id);
 *   radar.RequestSelectZone(RadarZone::kZone1);   // 业务必须显式选区
 *   // 每控制拍：
 *   radar.Poll();
 *   if (radar.IsReady()) { ... }                  // READY 后才能提交业务
 */

#ifndef __RADAR_CLIENT_HPP
#define __RADAR_CLIENT_HPP

#include <cstdint>

#include "iradar_events.hpp"
#include "iradar_port.hpp"
#include "link_protocol.hpp"
#include "radar_types.hpp"

/** 单帧最大字节数（链路协议编码上限）。 */
constexpr uint16_t kRadarTxFrameBytes = kMaxEncodedFrameBytes;
/** 普通发送队列深度。STOP 走独立高优先级槽，不受此队列阻塞。 */
constexpr uint8_t kRadarTxQueueDepth = 4U;
/** 接收 DMA 环形缓冲大小。 */
constexpr uint16_t kRadarRxDmaSize = 512U;

/* 协议定时参数，单位毫秒（R4：可调数值集中在此，不散落在 .cpp）。 */
constexpr uint32_t kRadarHelloRetryMs = 200U;       /**< 未连接时 HELLO 重试间隔。 */
constexpr uint32_t kRadarHelloProbeMs = 2000U;      /**< 已连接时低频 HELLO 探测。 */
constexpr uint32_t kRadarHeartbeatMs = 500U;        /**< 心跳间隔。 */
constexpr uint32_t kRadarAckTimeoutMs = 1500U;      /**< ACK 等待超时。 */
constexpr uint32_t kRadarOperationTimeoutMs = 8000U;/**< 最终事件等待超时。 */
constexpr uint32_t kRadarLinkTimeoutMs = 5000U;     /**< 无有效帧判断链。 */
constexpr uint32_t kRadarUartRetryMs = 100U;        /**< 串口恢复限速。 */
constexpr uint32_t kRadarZoneRetryMs = 500U;        /**< 选区重试间隔。 */

class RadarClient
{
public:
    RadarClient(IRadarEvents& events, IRadarPort& port);
    ~RadarClient() = default;

    RadarClient(const RadarClient&) = delete;
    RadarClient& operator=(const RadarClient&) = delete;

    /**
     * 初始化并启动接收。不阻塞、不等待 HELLO；会清空旧事务和结果。
     * @param node_id 有效范围 1～254，非法值退回 1。
     */
    void Init(uint8_t node_id);

    /** 非阻塞服务入口，建议每控制拍（≤10ms）调用一次。用户回调在此上下文执行。 */
    void Poll();

    /** 复制状态快照。 */
    const RadarState& GetState() const { return state_; }
    /** 区域与 Flash 状态均确认后为 true。 */
    bool IsReady() const;
    /** 有普通事务在等 ACK 或最终事件时为 true。 */
    bool IsBusy() const { return transaction_.active; }

    /* ---------- 请求类：返回值只表示入队结果 ---------- */
    RadarRequestResult RequestHello();
    RadarRequestResult RequestReadPersistedState();
    RadarRequestResult RequestSelectZone(RadarZone zone);
    RadarRequestResult RequestStartContinuous();
    RadarRequestResult RequestScanOnce();       /**< 14 圈坐标扫描，不写 Flash。 */
    RadarRequestResult RequestGridScan();       /**< 14 圈方格扫描，会写雷达 Flash。 */
    RadarRequestResult RequestStop();           /**< 高优先级，可抢占。 */
    RadarRequestResult RequestCalibrate(RadarZone zone);
    RadarRequestResult RequestSetPose(const RadarPose& pose);   /**< 仅会话，掉电丢失。 */
    RadarRequestResult RequestSavePose(const RadarPose& pose);  /**< 写 Flash。 */
    RadarRequestResult RequestResetCalibration(RadarZone zone);
    RadarRequestResult RequestClear();
    RadarRequestResult RequestPlanPath(uint8_t start, uint8_t goal);
    RadarRequestResult RequestSetNodeId(uint8_t node_id);
    RadarRequestResult RequestPointCloudOutput(bool enabled);   /**< 默认关闭。 */

    /* ---------- 中断入口：只置标志，恢复延后到 Poll() ---------- */
    void OnTxComplete();
    void OnUartError(uint32_t error_code);

private:
    /** 一帧发送缓冲。 */
    struct TxFrame
    {
        uint16_t length = 0U;
        uint8_t data[kRadarTxFrameBytes]{};
    };

    /**
     * 一个命令事务可由多种事件共同完成（如 SCAN_ONCE = ACK + GRID +
     * RESULT + LOCKED STATUS）。seen 标志允许事件任意先后顺序到达。
     */
    struct Transaction
    {
        bool active = false;
        bool internal_ = false;
        bool ack_ok = false;
        bool hello_seen = false;
        bool persisted_seen = false;
        bool grid_seen = false;
        bool result_seen = false;
        bool locked_seen = false;
        uint8_t command = 0U;
        uint8_t requested_zone = 0U;
        uint8_t requested_node_id = 0U;
        uint8_t requested_value = 0U;
        uint16_t request_sequence = 0U;
        uint32_t deadline_ms = 0U;
        RadarOperation operation = RadarOperation::kNone;
    };

    /* ---- 字节工具与校验 ---- */
    static int16_t ReadI16(const uint8_t* data);
    static uint32_t ReadU32(const uint8_t* data);
    static void WriteI16(uint8_t* data, int16_t value);
    static bool TimeReached(uint32_t now_ms, uint32_t deadline_ms);
    static bool ZoneValid(RadarZone zone);
    static bool PoseValid(const RadarPose& pose);

    /* ---- 状态与通知 ---- */
    void NotifyState();
    void ReportError(RadarErrorKind kind, uint8_t code, uint16_t detail);
    void ResetPointCloud();
    void ClearResults();
    void ClearTransaction();
    void DropLink(RadarErrorKind reason, uint16_t detail);

    /* ---- 发送 / 事务 ---- */
    bool QueueEncoded(uint8_t node_id, LinkMessageType type,
                      const uint8_t* payload, uint16_t payload_length,
                      bool urgent, uint16_t* sequence_out);
    void ServiceTx();
    bool StartTransaction(uint8_t command, const uint8_t* payload,
                          uint16_t payload_length, RadarOperation operation,
                          bool internal);
    void FinishTransaction(bool success);
    void StartReadPersisted(bool internal);
    void BeginZoneSelection(RadarZone zone, bool internal);

    /* ---- 结果重组 ---- */
    bool AllPointsReceived(uint16_t count) const;
    void MaybePublishObstacles();
    static bool ParseHello(const LinkMessage& message, RadarHello* hello);

    /* ---- 事件处理（On* = 事件回调） ---- */
    void OnHelloEvent(const LinkMessage& message);
    void OnAck(const LinkMessage& message);
    void OnStatus(const LinkMessage& message);
    void OnGridEvent(const LinkMessage& message);
    void OnResultEvent(const LinkMessage& message);
    void OnScanBegin(const LinkMessage& message);
    void OnScanPoints(const LinkMessage& message);
    void OnScanEnd(const LinkMessage& message);
    void OnStatsEvent(const LinkMessage& message);
    void OnCalibrationEvent(const LinkMessage& message);
    void OnPersistedEvent(const LinkMessage& message);
    void OnPathEvent(const LinkMessage& message);
    void OnErrorEvent(const LinkMessage& message);
    static void OnMessage(const LinkMessage& message, void* context);

    /* ---- 每拍服务 ---- */
    void ServiceRx();
    void ServiceUartRecovery(uint32_t now_ms);
    void ServiceConnection(uint32_t now_ms);
    void ServiceTransactionTimeout(uint32_t now_ms);
    RadarRequestResult RequestReadyCommand(uint8_t command,
                                           const uint8_t* payload,
                                           uint16_t payload_length,
                                           RadarOperation operation);
    RadarRequestResult RequestPose(uint8_t command, const RadarPose& pose,
                                   RadarOperation operation);

    /* ---- 成员 ---- */
    IRadarEvents& events_;
    IRadarPort& port_;

    uint8_t rx_dma_[kRadarRxDmaSize]{};       /**< DMA 环形接收缓冲。 */
    uint16_t rx_read_position_ = 0U;          /**< 软件已消费到的位置。 */
    LinkDecoder decoder_;

    TxFrame tx_queue_[kRadarTxQueueDepth]{};
    uint8_t tx_head_ = 0U;
    uint8_t tx_tail_ = 0U;
    TxFrame urgent_tx_{};                     /**< STOP 专用槽。 */
    bool urgent_pending_ = false;
    bool tx_busy_ = false;
    bool tx_active_urgent_ = false;
    volatile bool tx_complete_pending_ = false;
    volatile bool uart_error_pending_ = false;
    volatile uint32_t uart_error_code_ = 0U;

    uint16_t next_sequence_ = 0U;
    uint8_t current_node_id_ = kDefaultNodeId;
    RadarZone desired_zone_ = RadarZone::kNone;
    uint32_t next_hello_ms_ = 0U;
    uint32_t next_heartbeat_ms_ = 0U;
    uint32_t last_probe_ms_ = 0U;
    uint32_t last_valid_message_ms_ = 0U;
    uint32_t next_uart_retry_ms_ = 0U;
    uint32_t next_zone_retry_ms_ = 0U;
    bool startup_read_pending_ = false;
    Transaction transaction_{};
    RadarState state_{};

    RadarGridResult pending_grid_{};
    bool pending_grid_valid_ = false;
    RadarObstacleResult pending_result_{};
    bool pending_result_valid_ = false;

    RadarPointCloud point_cloud_{};
    uint8_t point_received_[(kRadarMaxDisplayPoints + 7U) / 8U]{};
    uint16_t point_expected_ = 0U;
    bool point_cloud_active_ = false;
    bool point_cloud_enabled_ = false;
};

#endif // __RADAR_CLIENT_HPP
