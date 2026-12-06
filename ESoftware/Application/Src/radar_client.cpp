/**
 * @file    radar_client.cpp
 * @brief   雷达非阻塞客户端实现。语义逐行对齐例程 radar_client.c，仅做
 *          C→C++ 的结构改造（全局静态→成员、回调表→接口、HAL→端口接口）。
 */

#include "radar_client.hpp"

#include <cstring>

/* ============================ 字节工具与校验 ============================ */

int16_t RadarClient::ReadI16(const uint8_t* data)
{
    return static_cast<int16_t>(static_cast<uint16_t>(data[0]) |
                                (static_cast<uint16_t>(data[1]) << 8));
}

uint32_t RadarClient::ReadU32(const uint8_t* data)
{
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

void RadarClient::WriteI16(uint8_t* data, int16_t value)
{
    uint16_t raw = static_cast<uint16_t>(value);
    data[0] = static_cast<uint8_t>(raw);
    data[1] = static_cast<uint8_t>(raw >> 8);
}

bool RadarClient::TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
    // 有符号差值比较，uint32 tick 回绕后仍正确。
    return static_cast<int32_t>(now_ms - deadline_ms) >= 0;
}

bool RadarClient::ZoneValid(RadarZone zone)
{
    return zone == RadarZone::kZone1 || zone == RadarZone::kZone2;
}

bool RadarClient::PoseValid(const RadarPose& pose)
{
    if (!ZoneValid(pose.zone_) || pose.heading_q6_ >= 23040U) return false;
    // 区域1在远端（y 1900~2600），区域2在近端原点附近；范围来自例程。
    if (pose.zone_ == RadarZone::kZone1)
        return pose.x_mm_ >= -200 && pose.x_mm_ <= 500 &&
               pose.y_mm_ >= 1900 && pose.y_mm_ <= 2600;
    return pose.x_mm_ >= -200 && pose.x_mm_ <= 500 &&
           pose.y_mm_ >= -200 && pose.y_mm_ <= 500;
}

/* ============================ 构造 ============================ */

RadarClient::RadarClient(IRadarEvents& events, IRadarPort& port)
    : events_(events), port_(port)
{
    decoder_.Init();
}

/* ============================ 状态与通知 ============================ */

void RadarClient::NotifyState()
{
    // busy / ready / operation 是派生状态，每次回调前统一刷新。
    state_.busy_ = transaction_.active;
    state_.ready_ = state_.connected_ &&
                    state_.link_state_ == RadarLinkState::kReady;
    state_.operation_ = transaction_.active
                            ? transaction_.operation
                            : RadarOperation::kNone;
    events_.OnState(state_);
}

void RadarClient::ReportError(RadarErrorKind kind, uint8_t code, uint16_t detail)
{
    RadarError error;
    error.kind_ = kind;
    error.operation_ = transaction_.operation;
    error.code_ = code;
    error.detail_ = detail;
    events_.OnError(error);
}

void RadarClient::ResetPointCloud()
{
    point_cloud_active_ = false;
    point_expected_ = 0U;
    std::memset(point_received_, 0, sizeof(point_received_));
}

void RadarClient::ClearResults()
{
    pending_grid_valid_ = false;
    pending_result_valid_ = false;
    ResetPointCloud();
}

void RadarClient::ClearTransaction()
{
    transaction_ = Transaction{};
}

void RadarClient::DropLink(RadarErrorKind reason, uint16_t detail)
{
    /*
     * 断链后不能继续使用旧 ACK / 旧扫描块 / 旧区域。保留 current_node_id_
     * 与 desired_zone_，下次 HELLO 后据此重新选区。
     */
    RadarOperation operation = transaction_.operation;
    port_.AbortTransmit();
    tx_head_ = 0U;
    tx_tail_ = 0U;
    urgent_pending_ = false;
    tx_busy_ = false;
    tx_active_urgent_ = false;
    ClearTransaction();
    ClearResults();
    state_.connected_ = false;
    state_.ready_ = false;
    state_.running_ = false;
    state_.selected_zone_ = 0U;
    state_.link_state_ = RadarLinkState::kWaitHello;
    state_.operation_ = RadarOperation::kNone;
    state_.frame_count_ = 0U;
    startup_read_pending_ = false;
    next_hello_ms_ = port_.GetTickMs();
    last_valid_message_ms_ = port_.GetTickMs();
    decoder_.ResetPartial();
    if (reason != RadarErrorKind::kDevice) // 调用方用 kDevice+0 表示「不报错」
        ReportError(reason, 0U, detail);
    NotifyState();
    (void)operation;
}

/* ============================ 发送 / 事务 ============================ */

bool RadarClient::QueueEncoded(uint8_t node_id, LinkMessageType type,
                               const uint8_t* payload, uint16_t payload_length,
                               bool urgent, uint16_t* sequence_out)
{
    uint16_t sequence = next_sequence_++;
    TxFrame* frame;

    if (urgent)
    {
        if (urgent_pending_) return false;
        frame = &urgent_tx_;
    }
    else
    {
        uint8_t next = static_cast<uint8_t>((tx_head_ + 1U) % kRadarTxQueueDepth);
        if (next == tx_tail_) return false;
        frame = &tx_queue_[tx_head_];
        tx_head_ = next;
    }

    size_t length = EncodeMessage(node_id, type, sequence, payload,
                                  payload_length, frame->data,
                                  sizeof(frame->data));
    if (length == 0U)
    {
        if (!urgent)
            tx_head_ = static_cast<uint8_t>(
                (tx_head_ + kRadarTxQueueDepth - 1U) % kRadarTxQueueDepth);
        return false;
    }
    frame->length = static_cast<uint16_t>(length);
    if (urgent) urgent_pending_ = true;
    if (sequence_out != nullptr) *sequence_out = sequence;
    return true;
}

void RadarClient::ServiceTx()
{
    // 中断只置 tx_complete_pending_；真正出队仍在本函数完成。
    if (tx_complete_pending_)
    {
        tx_complete_pending_ = false;
        if (tx_busy_)
        {
            if (tx_active_urgent_)
                urgent_pending_ = false;
            else if (tx_tail_ != tx_head_)
                tx_tail_ = static_cast<uint8_t>((tx_tail_ + 1U) % kRadarTxQueueDepth);
        }
        tx_busy_ = false;
        tx_active_urgent_ = false;
    }

    if (tx_busy_) return;
    // 每次启动新 DMA 前都优先检查 STOP。
    TxFrame* frame;
    if (urgent_pending_)
    {
        frame = &urgent_tx_;
        tx_active_urgent_ = true;
    }
    else if (tx_tail_ != tx_head_)
    {
        frame = &tx_queue_[tx_tail_];
        tx_active_urgent_ = false;
    }
    else
    {
        return;
    }

    if (port_.StartTransmit(frame->data, frame->length))
    {
        tx_busy_ = true;
    }
    else
    {
        ReportError(RadarErrorKind::kUart, 0U, 1U);
        uart_error_pending_ = true;
    }
}

bool RadarClient::StartTransaction(uint8_t command, const uint8_t* payload,
                                   uint16_t payload_length,
                                   RadarOperation operation, bool internal)
{
    uint16_t sequence;
    // 单事务：上一个业务没完成时绝不复用 sequence 或完成标志。
    if (transaction_.active) return false;
    if (!QueueEncoded(current_node_id_, static_cast<LinkMessageType>(command),
                      payload, payload_length, false, &sequence))
    {
        ReportError(RadarErrorKind::kQueueFull, 0U, command);
        return false;
    }

    uint32_t now_ms = port_.GetTickMs();
    transaction_ = Transaction{};
    transaction_.active = true;
    transaction_.internal_ = internal;
    transaction_.command = command;
    transaction_.operation = operation;
    transaction_.request_sequence = sequence;
    transaction_.deadline_ms = now_ms + kRadarAckTimeoutMs;
    NotifyState();
    return true;
}

void RadarClient::FinishTransaction(bool success)
{
    bool internal = transaction_.internal_;
    uint8_t command = transaction_.command;
    RadarOperation operation = transaction_.operation;

    ClearTransaction();
    if (!success)
        ReportError(RadarErrorKind::kProtocol, 0U, command);
    // 启动阶段的内部状态读取结束后，才允许进入 READY。
    if (internal && command == static_cast<uint8_t>(LinkMessageType::kCmdGetPersistedState))
    {
        state_.link_state_ = ZoneValid(static_cast<RadarZone>(state_.selected_zone_))
                                 ? RadarLinkState::kReady
                                 : RadarLinkState::kNeedZone;
    }
    NotifyState();
    (void)operation;
}

void RadarClient::StartReadPersisted(bool internal)
{
    if (StartTransaction(static_cast<uint8_t>(LinkMessageType::kCmdGetPersistedState),
                         nullptr, 0U, RadarOperation::kReadState, internal))
    {
        state_.link_state_ = RadarLinkState::kReadingState;
        startup_read_pending_ = false;
    }
}

void RadarClient::BeginZoneSelection(RadarZone zone, bool internal)
{
    uint8_t payload = static_cast<uint8_t>(zone);
    if (!StartTransaction(static_cast<uint8_t>(LinkMessageType::kCmdSelectZone),
                          &payload, 1U, RadarOperation::kSelectZone, internal))
        return;
    transaction_.requested_zone = static_cast<uint8_t>(zone);
    next_zone_retry_ms_ = port_.GetTickMs() + kRadarZoneRetryMs;
    // 切换确认前主动清零，防止业务误用旧区域位姿。
    state_.selected_zone_ = 0U;
    state_.link_state_ = RadarLinkState::kWaitZoneConfirm;
}

/* ============================ 结果重组 ============================ */

bool RadarClient::AllPointsReceived(uint16_t count) const
{
    for (uint16_t index = 0U; index < count; ++index)
    {
        if ((point_received_[index >> 3] &
             static_cast<uint8_t>(1U << (index & 7U))) == 0U)
            return false;
    }
    return true;
}

void RadarClient::MaybePublishObstacles()
{
    // 固件分别发方格和坐标；只有序号和数量都一致才对外发布。
    if (!pending_grid_valid_ || !pending_result_valid_ ||
        pending_grid_.scan_sequence_ != pending_result_.scan_sequence_)
        return;
    if (pending_grid_.count_ != pending_result_.obstacle_count_)
    {
        ReportError(RadarErrorKind::kBadEvent,
                    static_cast<uint8_t>(LinkMessageType::kEvtResult),
                    pending_result_.obstacle_count_);
        pending_grid_valid_ = false;
        pending_result_valid_ = false;
        return;
    }

    for (uint8_t index = 0U; index < pending_result_.obstacle_count_; ++index)
        pending_result_.obstacles_[index].grid_id_ = pending_grid_.grid_ids_[index];
    events_.OnObstacles(pending_result_);
    if (transaction_.active &&
        transaction_.operation == RadarOperation::kScanOnce)
    {
        transaction_.result_seen = true;
        transaction_.grid_seen = true;
        if (transaction_.ack_ok && transaction_.locked_seen)
            FinishTransaction(true);
    }
    pending_grid_valid_ = false;
    pending_result_valid_ = false;
}

bool RadarClient::ParseHello(const LinkMessage& message, RadarHello* hello)
{
    const uint8_t* p = message.payload;
    if (message.payload_length != 13U) return false;
    hello->firmware_major_ = p[0];
    hello->firmware_minor_ = p[1];
    hello->protocol_ = p[2];
    hello->pose_.zone_ = static_cast<RadarZone>(p[3]);
    hello->pose_.x_mm_ = ReadI16(&p[4]);
    hello->pose_.y_mm_ = ReadI16(&p[6]);
    hello->pose_.heading_q6_ = static_cast<uint16_t>(p[8]) |
                               (static_cast<uint16_t>(p[9]) << 8);
    hello->running_ = p[10] != 0U;
    hello->max_scan_points_ = static_cast<uint16_t>(p[11]) |
                              (static_cast<uint16_t>(p[12]) << 8);
    return hello->protocol_ == kProtocolVersion &&
           (hello->pose_.zone_ == RadarZone::kNone || ZoneValid(hello->pose_.zone_));
}

/* ============================ 事件处理 ============================ */

void RadarClient::OnHelloEvent(const LinkMessage& message)
{
    RadarHello hello;
    bool was_connected = state_.connected_;

    if (!ParseHello(message, &hello))
    {
        ReportError(RadarErrorKind::kProtocol,
                    static_cast<uint8_t>(LinkMessageType::kEvtHello),
                    message.payload_length);
        return;
    }

    // SET_NODE_ID 成功后首帧 HELLO 来自新 ID，是唯一允许的跨 ID 事件。
    if (transaction_.active &&
        transaction_.operation == RadarOperation::kSetNodeId &&
        message.node_id == transaction_.requested_node_id)
    {
        current_node_id_ = transaction_.requested_node_id;
        state_.node_id_ = current_node_id_;
        state_.connected_ = true;
        state_.selected_zone_ = static_cast<uint8_t>(hello.pose_.zone_);
        transaction_.hello_seen = true;
        if (transaction_.ack_ok) FinishTransaction(true);
    }
    else if (message.node_id != current_node_id_)
    {
        return;
    }
    else
    {
        state_.connected_ = true;
        state_.running_ = hello.running_;
        if (transaction_.active &&
            (transaction_.operation == RadarOperation::kSavePose ||
             transaction_.operation == RadarOperation::kResetCalibration) &&
            hello.pose_.zone_ == static_cast<RadarZone>(transaction_.requested_zone))
        {
            transaction_.hello_seen = true;
            if (transaction_.ack_ok && transaction_.persisted_seen)
                FinishTransaction(true);
        }
        // HELLO 的 zone 是本次上电会话区域，source_zone 不能替代它。
        if (ZoneValid(hello.pose_.zone_))
        {
            state_.selected_zone_ = static_cast<uint8_t>(hello.pose_.zone_);
            if (transaction_.active &&
                transaction_.operation == RadarOperation::kSelectZone &&
                hello.pose_.zone_ == static_cast<RadarZone>(transaction_.requested_zone))
            {
                transaction_.hello_seen = true;
                if (transaction_.ack_ok)
                {
                    ClearTransaction();
                    startup_read_pending_ = true;
                    state_.link_state_ = RadarLinkState::kReadingState;
                    NotifyState();
                }
            }
            else if (ZoneValid(desired_zone_) &&
                     hello.pose_.zone_ != desired_zone_ && !transaction_.active)
            {
                // 调用方已明确要求另一区域，握手后再执行真正的切换。
                startup_read_pending_ = false;
                state_.link_state_ = RadarLinkState::kNeedZone;
                next_zone_retry_ms_ = port_.GetTickMs();
            }
            else if (!was_connected ||
                     state_.link_state_ == RadarLinkState::kWaitHello ||
                     state_.link_state_ == RadarLinkState::kNeedZone)
            {
                startup_read_pending_ = true;
                state_.link_state_ = RadarLinkState::kReadingState;
            }
        }
        else
        {
            state_.selected_zone_ = 0U;
            if (!transaction_.active ||
                transaction_.operation != RadarOperation::kSelectZone)
                state_.link_state_ = RadarLinkState::kNeedZone;
        }
    }

    events_.OnHello(hello);
    NotifyState();
}

void RadarClient::OnAck(const LinkMessage& message)
{
    if (message.payload_length != 2U)
    {
        ReportError(RadarErrorKind::kBadEvent,
                    static_cast<uint8_t>(LinkMessageType::kEvtAck),
                    message.payload_length);
        return;
    }
    uint8_t command = message.payload[0];
    uint8_t result = message.payload[1];

    if (!transaction_.active || command != transaction_.command) return;
    if (result != 0U)
    {
        RadarOperation operation = transaction_.operation;
        bool select_failed = operation == RadarOperation::kSelectZone;
        ClearTransaction();
        if (select_failed)
        {
            state_.selected_zone_ = 0U;
            state_.link_state_ = RadarLinkState::kNeedZone;
            next_zone_retry_ms_ = port_.GetTickMs() + kRadarZoneRetryMs;
        }
        ReportError(RadarErrorKind::kDevice, result, command);
        NotifyState();
        return;
    }

    // ACK 仅表示命令被接受；各事务的完成条件集中定义如下。
    transaction_.ack_ok = true;
    transaction_.deadline_ms = port_.GetTickMs() + kRadarOperationTimeoutMs;

    switch (transaction_.operation)
    {
    case RadarOperation::kSelectZone:
        if (transaction_.hello_seen)
        {
            ClearTransaction();
            startup_read_pending_ = true;
            state_.link_state_ = RadarLinkState::kReadingState;
            NotifyState();
        }
        break;
    case RadarOperation::kReadState:
        if (transaction_.persisted_seen) FinishTransaction(true);
        break;
    case RadarOperation::kScanOnce:
        if (transaction_.grid_seen && transaction_.result_seen &&
            transaction_.locked_seen) FinishTransaction(true);
        break;
    case RadarOperation::kGridScan:
        if (transaction_.grid_seen && transaction_.locked_seen) FinishTransaction(true);
        break;
    case RadarOperation::kCalibrate:
        if (transaction_.result_seen && transaction_.persisted_seen) FinishTransaction(true);
        break;
    case RadarOperation::kPlanPath:
        if (transaction_.result_seen) FinishTransaction(true);
        break;
    case RadarOperation::kSavePose:
    case RadarOperation::kResetCalibration:
        if (transaction_.hello_seen && transaction_.persisted_seen) FinishTransaction(true);
        break;
    case RadarOperation::kSetNodeId:
        break;
    case RadarOperation::kSetPointCloud:
        point_cloud_enabled_ = transaction_.requested_value != 0U;
        if (!point_cloud_enabled_) ResetPointCloud();
        FinishTransaction(true);
        break;
    default:
        FinishTransaction(true);
        break;
    }
}

void RadarClient::OnStatus(const LinkMessage& message)
{
    const uint8_t* p = message.payload;
    if (message.payload_length != 5U || p[2] > 1U || p[4] > 1U)
    {
        ReportError(RadarErrorKind::kBadEvent,
                    static_cast<uint8_t>(LinkMessageType::kEvtStatus),
                    message.payload_length);
        return;
    }
    state_.status_ = p[0];
    state_.mode_ = p[1];
    state_.running_ = p[2] != 0U;
    state_.frame_count_ = p[3];
    state_.overflow_ = p[4] != 0U;

    if (transaction_.active && p[0] == 4U)
    {
        transaction_.locked_seen = true;
        if (transaction_.operation == RadarOperation::kScanOnce &&
            transaction_.ack_ok && transaction_.grid_seen &&
            transaction_.result_seen)
            FinishTransaction(true);
        else if (transaction_.operation == RadarOperation::kGridScan &&
                 transaction_.ack_ok && transaction_.grid_seen)
            FinishTransaction(true);
    }
    NotifyState();
}

void RadarClient::OnGridEvent(const LinkMessage& message)
{
    RadarGridResult result;
    const uint8_t* p = message.payload;

    {
    if (message.payload_length < 5U) goto bad;
    uint8_t count = p[4];
    if (count > kRadarMaxGridIds ||
        message.payload_length != static_cast<uint16_t>(5U + count))
        goto bad;
    result = RadarGridResult{};
    result.scan_sequence_ = ReadU32(p);
    result.count_ = count;
    for (uint8_t index = 0U; index < count; ++index)
    {
        if (p[5U + index] > 24U && p[5U + index] != kRadarGridOutside) goto bad;
        if (transaction_.active &&
            transaction_.operation == RadarOperation::kGridScan &&
            p[5U + index] == kRadarGridOutside)
            goto bad;
        result.grid_ids_[index] = p[5U + index];
    }

    // GRID_SCAN 直接回调；SCAN_ONCE 还等同序号 RESULT 组合。
    pending_grid_ = result;
    pending_grid_valid_ = true;
    events_.OnGrid(result);
    if (transaction_.active &&
        transaction_.operation == RadarOperation::kGridScan)
    {
        transaction_.grid_seen = true;
        if (transaction_.ack_ok && transaction_.locked_seen) FinishTransaction(true);
    }
    MaybePublishObstacles();
    return;

    }
bad:
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtObstacleGrid),
                message.payload_length);
}

void RadarClient::OnResultEvent(const LinkMessage& message)
{
    RadarObstacleResult result;
    const uint8_t* p = message.payload;

    {
    if (message.payload_length < 8U) goto bad;
    uint8_t count = p[7];
    if (count > kRadarMaxObstacles ||
        message.payload_length != static_cast<uint16_t>(8U + static_cast<uint16_t>(count) * 8U))
        goto bad;
    result = RadarObstacleResult{};
    result.scan_sequence_ = ReadU32(p);
    result.frame_count_ = p[4];
    result.locked_ = p[5] != 0U;
    result.overflow_ = p[6] != 0U;
    result.obstacle_count_ = count;
    for (uint8_t index = 0U; index < count; ++index)
    {
        const uint8_t* item = &p[8U + static_cast<uint16_t>(index) * 8U];
        result.obstacles_[index].x_mm_ = ReadI16(item);
        result.obstacles_[index].y_mm_ = ReadI16(&item[2]);
        result.obstacles_[index].frame_hits_ = item[4];
        result.obstacles_[index].confidence_percent_ = item[5];
        result.obstacles_[index].point_count_ =
            static_cast<uint16_t>(item[6]) | (static_cast<uint16_t>(item[7]) << 8);
    }
    // grid_id 不在 RESULT 载荷中，必须等同序号 GRID 再发布。
    pending_result_ = result;
    pending_result_valid_ = true;
    MaybePublishObstacles();
    return;

    }
bad:
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtResult),
                message.payload_length);
}

void RadarClient::OnScanBegin(const LinkMessage& message)
{
    const uint8_t* p = message.payload;
    // 点云默认关闭；关闭时直接忽略高带宽显示事件。
    if (!point_cloud_enabled_) return;
    {
    if (message.payload_length != 14U) goto bad;
    uint16_t transmitted = static_cast<uint16_t>(p[10]) |
                           (static_cast<uint16_t>(p[11]) << 8);
    if (transmitted > kRadarMaxDisplayPoints) goto bad;
    point_cloud_ = RadarPointCloud{};
    std::memset(point_received_, 0, sizeof(point_received_));
    point_cloud_.scan_sequence_ = ReadU32(p);
    point_cloud_.timestamp_ms_ = ReadU32(&p[4]);
    point_cloud_.frequency_deci_hz_ = static_cast<uint16_t>(p[8]) |
                                      (static_cast<uint16_t>(p[9]) << 8);
    point_cloud_.point_count_ = transmitted;
    point_cloud_.source_point_count_ = static_cast<uint16_t>(p[12]) |
                                       (static_cast<uint16_t>(p[13]) << 8);
    point_expected_ = transmitted;
    point_cloud_active_ = true;
    return;
    }
bad:
    ResetPointCloud();
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtScanBegin),
                message.payload_length);
}

void RadarClient::OnScanPoints(const LinkMessage& message)
{
    const uint8_t* p = message.payload;
    if (!point_cloud_enabled_) return;
    {
    if (message.payload_length < 7U) goto bad;
    uint32_t sequence = ReadU32(p);
    uint16_t offset = static_cast<uint16_t>(p[4]) | (static_cast<uint16_t>(p[5]) << 8);
    uint8_t count = p[6];
    if (!point_cloud_active_ || sequence != point_cloud_.scan_sequence_ ||
        static_cast<uint32_t>(offset) + count > point_expected_ ||
        message.payload_length != static_cast<uint16_t>(7U + static_cast<uint16_t>(count) * 5U))
        goto bad;
    for (uint8_t index = 0U; index < count; ++index)
    {
        uint16_t target = static_cast<uint16_t>(offset + index);
        const uint8_t* item = &p[7U + static_cast<uint16_t>(index) * 5U];
        RadarPoint value;
        value.x_mm_ = ReadI16(item);
        value.y_mm_ = ReadI16(&item[2]);
        value.intensity_ = item[4];
        if ((point_received_[target >> 3] &
             static_cast<uint8_t>(1U << (target & 7U))) != 0U)
        {
            if (point_cloud_.points_[target].x_mm_ != value.x_mm_ ||
                point_cloud_.points_[target].y_mm_ != value.y_mm_ ||
                point_cloud_.points_[target].intensity_ != value.intensity_)
                goto bad;
        }
        else
        {
            point_cloud_.points_[target] = value;
            point_received_[target >> 3] |=
                static_cast<uint8_t>(1U << (target & 7U));
        }
    }
    return;
    }
bad:
    ResetPointCloud();
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtScanPoints),
                message.payload_length);
}

void RadarClient::OnScanEnd(const LinkMessage& message)
{
    const uint8_t* p = message.payload;
    if (!point_cloud_enabled_) return;
    if (message.payload_length != 9U || !point_cloud_active_ ||
        ReadU32(p) != point_cloud_.scan_sequence_ ||
        (static_cast<uint16_t>(p[4]) | (static_cast<uint16_t>(p[5]) << 8)) != point_expected_ ||
        p[6] != 0U || !AllPointsReceived(point_expected_))
    {
        ResetPointCloud();
        ReportError(RadarErrorKind::kBadEvent,
                    static_cast<uint8_t>(LinkMessageType::kEvtScanEnd),
                    message.payload_length);
        return;
    }
    point_cloud_.nearest_mm_ = static_cast<uint16_t>(p[7]) |
                               (static_cast<uint16_t>(p[8]) << 8);
    events_.OnPointCloud(point_cloud_);
    ResetPointCloud();
}

void RadarClient::OnStatsEvent(const LinkMessage& message)
{
    RadarStats stats;
    const uint8_t* p = message.payload;
    if (!point_cloud_enabled_) return;
    if (message.payload_length != 25U)
    {
        ReportError(RadarErrorKind::kBadEvent,
                    static_cast<uint8_t>(LinkMessageType::kEvtStats),
                    message.payload_length);
        return;
    }
    stats.scan_sequence_ = ReadU32(p);
    stats.reported_frequency_deci_hz_ = static_cast<uint16_t>(p[4]) | (static_cast<uint16_t>(p[5]) << 8);
    stats.measured_frequency_deci_hz_ = static_cast<uint16_t>(p[6]) | (static_cast<uint16_t>(p[7]) << 8);
    stats.point_count_ = static_cast<uint16_t>(p[8]) | (static_cast<uint16_t>(p[9]) << 8);
    stats.good_packets_ = ReadU32(&p[10]);
    stats.bad_checksums_ = ReadU32(&p[14]);
    stats.discarded_bytes_ = ReadU32(&p[18]);
    stats.processing_ms_ = static_cast<uint16_t>(p[22]) | (static_cast<uint16_t>(p[23]) << 8);
    stats.flags_ = p[24];
    events_.OnStats(stats);
}

void RadarClient::OnCalibrationEvent(const LinkMessage& message)
{
    RadarCalibration result;
    const uint8_t* p = message.payload;
    {
    if (message.payload_length != 15U) goto bad;
    result.pose_.zone_ = static_cast<RadarZone>(p[0]);
    result.pose_.x_mm_ = ReadI16(&p[1]);
    result.pose_.y_mm_ = ReadI16(&p[3]);
    result.pose_.heading_q6_ = static_cast<uint16_t>(p[5]) | (static_cast<uint16_t>(p[6]) << 8);
    result.x_offset_mm_ = ReadI16(&p[7]);
    result.y_offset_mm_ = ReadI16(&p[9]);
    result.heading_trim_q6_ = ReadI16(&p[11]);
    result.residual_mm_ = p[13];
    result.pair_distance_error_mm_ = p[14];
    if (!ZoneValid(result.pose_.zone_)) goto bad;
    if (transaction_.active &&
        transaction_.operation == RadarOperation::kCalibrate &&
        result.pose_.zone_ != static_cast<RadarZone>(transaction_.requested_zone))
        goto bad;
    events_.OnCalibration(result);
    if (transaction_.active &&
        transaction_.operation == RadarOperation::kCalibrate)
    {
        transaction_.result_seen = true;
        if (transaction_.ack_ok && transaction_.persisted_seen) FinishTransaction(true);
    }
    return;
    }
bad:
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtCalibration),
                message.payload_length);
}

void RadarClient::OnPersistedEvent(const LinkMessage& message)
{
    RadarPersistedState result;
    const uint8_t* p = message.payload;

    {
    if (message.payload_length < 33U) goto bad;
    result = RadarPersistedState{};
    result.storage_version_ = static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
    result.record_sequence_ = ReadU32(&p[2]);
    result.source_zone_ = p[6];
    result.grid_result_valid_ = p[9] != 0U;
    result.grid_count_ = p[10];
    if (result.grid_count_ > kRadarMaxGridIds ||
        message.payload_length != static_cast<uint16_t>(33U + result.grid_count_))
        goto bad;
    result.zone1_pose_.x_mm_ = ReadI16(&p[11]);
    result.zone1_pose_.y_mm_ = ReadI16(&p[13]);
    result.zone1_pose_.heading_q6_ = static_cast<uint16_t>(p[15]) | (static_cast<uint16_t>(p[16]) << 8);
    result.zone1_pose_.zone_ = RadarZone::kZone1;
    result.zone2_pose_.x_mm_ = ReadI16(&p[18]);
    result.zone2_pose_.y_mm_ = ReadI16(&p[20]);
    result.zone2_pose_.heading_q6_ = static_cast<uint16_t>(p[22]) | (static_cast<uint16_t>(p[23]) << 8);
    result.zone2_pose_.zone_ = RadarZone::kZone2;
    for (uint8_t index = 0U; index < result.grid_count_; ++index)
    {
        if (p[33U + index] > 24U) goto bad;
        result.grid_ids_[index] = p[33U + index];
    }
    // 先交完整保存状态，再用 source_zone 确认事务；source_zone 非当前工作区。
    events_.OnPersisted(result);
    if (transaction_.active)
    {
        if (transaction_.operation == RadarOperation::kReadState)
        {
            transaction_.persisted_seen = true;
            if (transaction_.ack_ok) FinishTransaction(true);
        }
        else if ((transaction_.operation == RadarOperation::kSavePose ||
                  transaction_.operation == RadarOperation::kResetCalibration) &&
                 result.source_zone_ == transaction_.requested_zone)
        {
            transaction_.persisted_seen = true;
            if (transaction_.ack_ok && transaction_.hello_seen) FinishTransaction(true);
        }
        else if (transaction_.operation == RadarOperation::kCalibrate &&
                 result.source_zone_ == transaction_.requested_zone)
        {
            transaction_.persisted_seen = true;
            if (transaction_.ack_ok && transaction_.result_seen) FinishTransaction(true);
        }
    }
    return;
    }
bad:
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtPersistedState),
                message.payload_length);
}

void RadarClient::OnPathEvent(const LinkMessage& message)
{
    RadarPathResult result;
    const uint8_t* p = message.payload;
    {
    if (message.payload_length < 6U) goto bad;
    result = RadarPathResult{};
    result.request_sequence_ = static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
    result.status_ = p[2];
    result.start_ = p[3];
    result.goal_ = p[4];
    result.waypoint_count_ = p[5];
    if (result.waypoint_count_ > kRadarMaxWaypoints ||
        message.payload_length != static_cast<uint16_t>(6U + result.waypoint_count_))
        goto bad;
    for (uint8_t index = 0U; index < result.waypoint_count_; ++index)
    {
        if (p[6U + index] > 24U) goto bad;
        result.waypoints_[index] = p[6U + index];
    }
    events_.OnPath(result);
    if (transaction_.active &&
        transaction_.operation == RadarOperation::kPlanPath &&
        result.request_sequence_ == transaction_.request_sequence)
    {
        transaction_.result_seen = true;
        if (transaction_.ack_ok) FinishTransaction(true);
    }
    return;
    }
bad:
    ReportError(RadarErrorKind::kBadEvent,
                static_cast<uint8_t>(LinkMessageType::kEvtPathResult),
                message.payload_length);
}

void RadarClient::OnErrorEvent(const LinkMessage& message)
{
    uint8_t code;
    uint16_t detail;
    if (message.payload_length != 3U)
    {
        ReportError(RadarErrorKind::kBadEvent,
                    static_cast<uint8_t>(LinkMessageType::kEvtError),
                    message.payload_length);
        return;
    }
    code = message.payload[0];
    detail = static_cast<uint16_t>(message.payload[1]) |
             (static_cast<uint16_t>(message.payload[2]) << 8);
    ReportError(RadarErrorKind::kDevice, code, detail);
    if (code == 10U)
    {
        ClearTransaction();
        state_.selected_zone_ = 0U;
        state_.link_state_ = RadarLinkState::kNeedZone;
        next_zone_retry_ms_ = port_.GetTickMs() + kRadarZoneRetryMs;
        NotifyState();
    }
    else if (transaction_.active &&
             transaction_.operation != RadarOperation::kConnect)
    {
        ClearTransaction();
        NotifyState();
    }
}

void RadarClient::OnMessage(const LinkMessage& message, void* context)
{
    RadarClient* self = static_cast<RadarClient*>(context);
    bool accepted_new_node = self->transaction_.active &&
                             self->transaction_.operation == RadarOperation::kSetNodeId &&
                             message.node_id == self->transaction_.requested_node_id &&
                             message.type == LinkMessageType::kEvtHello;

    // 其他节点的合法帧静默忽略，且不刷新本节点 5 秒看门狗。
    if (message.node_id != self->current_node_id_ && !accepted_new_node) return;
    self->last_valid_message_ms_ = self->port_.GetTickMs();

    switch (message.type)
    {
    case LinkMessageType::kEvtHello:         self->OnHelloEvent(message); break;
    case LinkMessageType::kEvtAck:           self->OnAck(message); break;
    case LinkMessageType::kEvtStatus:        self->OnStatus(message); break;
    case LinkMessageType::kEvtScanBegin:     self->OnScanBegin(message); break;
    case LinkMessageType::kEvtScanPoints:    self->OnScanPoints(message); break;
    case LinkMessageType::kEvtScanEnd:       self->OnScanEnd(message); break;
    case LinkMessageType::kEvtResult:        self->OnResultEvent(message); break;
    case LinkMessageType::kEvtCalibration:   self->OnCalibrationEvent(message); break;
    case LinkMessageType::kEvtStats:         self->OnStatsEvent(message); break;
    case LinkMessageType::kEvtError:         self->OnErrorEvent(message); break;
    case LinkMessageType::kEvtObstacleGrid:  self->OnGridEvent(message); break;
    case LinkMessageType::kEvtPersistedState:self->OnPersistedEvent(message); break;
    case LinkMessageType::kEvtPathResult:    self->OnPathEvent(message); break;
    default: break; // v6 保留事件，忽略。
    }
}

/* ============================ 每拍服务 ============================ */

void RadarClient::ServiceRx()
{
    /*
     * DMA 写指针可能位于读指针前方，也可能已绕回缓冲区开头。
     * 两段分别送入流式解码器，不复制、不假设一帧恰好一次到达。
     */
    uint16_t write_position = port_.GetReceivePosition(kRadarRxDmaSize);
    if (write_position == rx_read_position_) return;
    if (write_position > rx_read_position_)
    {
        decoder_.Feed(&rx_dma_[rx_read_position_],
                      write_position - rx_read_position_, OnMessage, this);
    }
    else
    {
        decoder_.Feed(&rx_dma_[rx_read_position_],
                      kRadarRxDmaSize - rx_read_position_, OnMessage, this);
        if (write_position > 0U)
            decoder_.Feed(rx_dma_, write_position, OnMessage, this);
    }
    rx_read_position_ = write_position;
}

void RadarClient::ServiceUartRecovery(uint32_t now_ms)
{
    if (!uart_error_pending_ && port_.ReceiveIsActive()) return;
    if (!TimeReached(now_ms, next_uart_retry_ms_)) return;

    // 100ms 限速，避免硬件故障时主循环无间隔反复初始化 DMA。
    uart_error_pending_ = false;
    next_uart_retry_ms_ = now_ms + kRadarUartRetryMs;
    rx_read_position_ = 0U;
    decoder_.ResetPartial();
    if (port_.StartReceive(rx_dma_, sizeof(rx_dma_)))
    {
        uint32_t code = uart_error_code_;
        DropLink(RadarErrorKind::kUart, static_cast<uint16_t>(code));
        uart_error_code_ = 0U;
    }
}

void RadarClient::ServiceConnection(uint32_t now_ms)
{
    // 未连接时快速 HELLO；连接后维持心跳并做低频 HELLO 健康探测。
    if (!state_.connected_)
    {
        if (TimeReached(now_ms, next_hello_ms_))
        {
            if (QueueEncoded(current_node_id_, LinkMessageType::kCmdHello,
                             nullptr, 0U, false, nullptr))
                next_hello_ms_ = now_ms + kRadarHelloRetryMs;
        }
        return;
    }

    if (TimeReached(now_ms, next_heartbeat_ms_))
    {
        QueueEncoded(current_node_id_, LinkMessageType::kCmdHeartbeat,
                     nullptr, 0U, false, nullptr);
        next_heartbeat_ms_ = now_ms + kRadarHeartbeatMs;
    }
    if (TimeReached(now_ms, last_probe_ms_ + kRadarHelloProbeMs))
    {
        QueueEncoded(current_node_id_, LinkMessageType::kCmdHello,
                     nullptr, 0U, false, nullptr);
        last_probe_ms_ = now_ms;
    }
    if (TimeReached(now_ms, last_valid_message_ms_ + kRadarLinkTimeoutMs))
    {
        DropLink(RadarErrorKind::kLinkLost, 0U);
        return;
    }

    // 选区完成后自动读 Flash；若调用方预先选区，则握手后自动执行。
    if (startup_read_pending_ && !transaction_.active)
        StartReadPersisted(true);
    else if (state_.link_state_ == RadarLinkState::kNeedZone &&
             ZoneValid(desired_zone_) && !transaction_.active &&
             TimeReached(now_ms, next_zone_retry_ms_))
        BeginZoneSelection(desired_zone_, true);
}

void RadarClient::ServiceTransactionTimeout(uint32_t now_ms)
{
    if (!transaction_.active ||
        !TimeReached(now_ms, transaction_.deadline_ms)) return;
    RadarOperation operation = transaction_.operation;
    uint8_t command = transaction_.command;
    // 超时只终止本事务；选区超时回到 NEED_ZONE 等待重试。
    ClearTransaction();
    if (operation == RadarOperation::kSelectZone)
    {
        state_.selected_zone_ = 0U;
        state_.link_state_ = RadarLinkState::kNeedZone;
        next_zone_retry_ms_ = now_ms + kRadarZoneRetryMs;
    }
    else if (operation == RadarOperation::kReadState &&
             !ZoneValid(static_cast<RadarZone>(state_.selected_zone_)))
    {
        state_.link_state_ = RadarLinkState::kNeedZone;
    }
    ReportError(RadarErrorKind::kTimeout, 0U, command);
    NotifyState();
}

/* ============================ 公开 API ============================ */

void RadarClient::Init(uint8_t node_id)
{
    uint32_t now_ms = port_.GetTickMs();

    // 再次 Init 等价于重建干净客户端，不继承旧事务和结果。
    state_ = RadarState{};
    ClearTransaction();
    decoder_.Init();
    ClearResults();

    current_node_id_ = (node_id >= 1U && node_id <= kMaxNodeId)
                           ? node_id : kDefaultNodeId;
    desired_zone_ = RadarZone::kNone;
    state_.node_id_ = current_node_id_;
    state_.link_state_ = RadarLinkState::kWaitHello;
    tx_head_ = 0U;
    tx_tail_ = 0U;
    urgent_pending_ = false;
    tx_busy_ = false;
    tx_complete_pending_ = false;
    uart_error_pending_ = false;
    uart_error_code_ = 0U;
    next_sequence_ = 0U;
    rx_read_position_ = 0U;
    next_hello_ms_ = now_ms;
    next_heartbeat_ms_ = now_ms + kRadarHeartbeatMs;
    last_probe_ms_ = now_ms;
    last_valid_message_ms_ = now_ms;
    next_uart_retry_ms_ = now_ms;
    next_zone_retry_ms_ = now_ms;
    startup_read_pending_ = false;
    point_cloud_enabled_ = false;

    if (!port_.StartReceive(rx_dma_, sizeof(rx_dma_)))
    {
        uart_error_pending_ = true;
        ReportError(RadarErrorKind::kUart, 0U, 0U);
    }
    NotifyState();
}

void RadarClient::Poll()
{
    // 顺序不可调整：先恢复/收包，再判超时和建链，最后启动发送。
    uint32_t now_ms = port_.GetTickMs();
    ServiceUartRecovery(now_ms);
    if (port_.ReceiveIsActive()) ServiceRx();
    ServiceTransactionTimeout(now_ms);
    ServiceConnection(now_ms);
    ServiceTx();
}

bool RadarClient::IsReady() const
{
    return state_.connected_ && state_.link_state_ == RadarLinkState::kReady;
}

RadarRequestResult RadarClient::RequestHello()
{
    if (!QueueEncoded(current_node_id_, LinkMessageType::kCmdHello,
                      nullptr, 0U, false, nullptr))
        return RadarRequestResult::kQueueFull;
    return RadarRequestResult::kAccepted;
}

RadarRequestResult RadarClient::RequestReadPersistedState()
{
    if (!state_.connected_) return RadarRequestResult::kNotReady;
    if (transaction_.active) return RadarRequestResult::kBusy;
    if (!StartTransaction(static_cast<uint8_t>(LinkMessageType::kCmdGetPersistedState),
                          nullptr, 0U, RadarOperation::kReadState, false))
        return RadarRequestResult::kQueueFull;
    return RadarRequestResult::kAccepted;
}

RadarRequestResult RadarClient::RequestSelectZone(RadarZone zone)
{
    if (!ZoneValid(zone)) return RadarRequestResult::kBadParameter;
    if (transaction_.active) return RadarRequestResult::kBusy;
    desired_zone_ = zone;
    if (!state_.connected_) return RadarRequestResult::kAccepted;
    BeginZoneSelection(zone, false);
    return transaction_.active ? RadarRequestResult::kAccepted
                               : RadarRequestResult::kQueueFull;
}

RadarRequestResult RadarClient::RequestReadyCommand(
    uint8_t command, const uint8_t* payload, uint16_t payload_length,
    RadarOperation operation)
{
    // 所有普通业务统一执行 READY、单事务和队列容量检查。
    if (!IsReady()) return RadarRequestResult::kNotReady;
    if (transaction_.active) return RadarRequestResult::kBusy;
    if (!StartTransaction(command, payload, payload_length, operation, false))
        return RadarRequestResult::kQueueFull;
    return RadarRequestResult::kAccepted;
}

RadarRequestResult RadarClient::RequestStartContinuous()
{
    return RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdStart),
                               nullptr, 0U, RadarOperation::kStartContinuous);
}

RadarRequestResult RadarClient::RequestScanOnce()
{
    ClearResults();
    return RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdScanLocked),
                               nullptr, 0U, RadarOperation::kScanOnce);
}

RadarRequestResult RadarClient::RequestGridScan()
{
    ClearResults();
    return RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdSingleMeasure),
                               nullptr, 0U, RadarOperation::kGridScan);
}

RadarRequestResult RadarClient::RequestStop()
{
    uint16_t sequence;
    if (!state_.connected_) return RadarRequestResult::kNotReady;

    // STOP 取消旧事务、清空普通待发帧，并经 urgent 槽抢占下一次发送。
    ClearTransaction();
    ClearResults();
    tx_tail_ = tx_head_;
    point_cloud_enabled_ = false;
    if (!QueueEncoded(current_node_id_, LinkMessageType::kCmdStop,
                      nullptr, 0U, true, &sequence))
        return RadarRequestResult::kQueueFull;
    transaction_ = Transaction{};
    transaction_.active = true;
    transaction_.command = static_cast<uint8_t>(LinkMessageType::kCmdStop);
    transaction_.operation = RadarOperation::kStop;
    transaction_.request_sequence = sequence;
    transaction_.deadline_ms = port_.GetTickMs() + kRadarAckTimeoutMs;
    NotifyState();
    return RadarRequestResult::kAccepted;
}

RadarRequestResult RadarClient::RequestCalibrate(RadarZone zone)
{
    uint8_t payload = static_cast<uint8_t>(zone);
    if (!ZoneValid(zone) ||
        zone != static_cast<RadarZone>(state_.selected_zone_))
        return RadarRequestResult::kBadParameter;
    RadarRequestResult result =
        RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdCalibrate),
                            &payload, 1U, RadarOperation::kCalibrate);
    if (result == RadarRequestResult::kAccepted)
        transaction_.requested_zone = payload;
    return result;
}

RadarRequestResult RadarClient::RequestPose(uint8_t command,
                                            const RadarPose& pose,
                                            RadarOperation operation)
{
    uint8_t payload[7];
    if (!PoseValid(pose) ||
        pose.zone_ != static_cast<RadarZone>(state_.selected_zone_))
        return RadarRequestResult::kBadParameter;
    payload[0] = static_cast<uint8_t>(pose.zone_);
    WriteI16(&payload[1], pose.x_mm_);
    WriteI16(&payload[3], pose.y_mm_);
    uint16_t heading = pose.heading_q6_;
    payload[5] = static_cast<uint8_t>(heading);
    payload[6] = static_cast<uint8_t>(heading >> 8);
    return RequestReadyCommand(command, payload, sizeof(payload), operation);
}

RadarRequestResult RadarClient::RequestSetPose(const RadarPose& pose)
{
    return RequestPose(static_cast<uint8_t>(LinkMessageType::kCmdSetPose),
                       pose, RadarOperation::kSetPose);
}

RadarRequestResult RadarClient::RequestSavePose(const RadarPose& pose)
{
    RadarRequestResult result =
        RequestPose(static_cast<uint8_t>(LinkMessageType::kCmdSavePose),
                    pose, RadarOperation::kSavePose);
    if (result == RadarRequestResult::kAccepted)
        transaction_.requested_zone = static_cast<uint8_t>(pose.zone_);
    return result;
}

RadarRequestResult RadarClient::RequestResetCalibration(RadarZone zone)
{
    uint8_t payload = static_cast<uint8_t>(zone);
    if (!ZoneValid(zone) ||
        zone != static_cast<RadarZone>(state_.selected_zone_))
        return RadarRequestResult::kBadParameter;
    RadarRequestResult result =
        RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdResetCalibration),
                            &payload, 1U, RadarOperation::kResetCalibration);
    if (result == RadarRequestResult::kAccepted)
        transaction_.requested_zone = payload;
    return result;
}

RadarRequestResult RadarClient::RequestClear()
{
    ClearResults();
    return RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdClear),
                               nullptr, 0U, RadarOperation::kClear);
}

RadarRequestResult RadarClient::RequestPlanPath(uint8_t start, uint8_t goal)
{
    if (start > 24U || goal > 24U) return RadarRequestResult::kBadParameter;
    uint8_t payload[2] = {start, goal};
    return RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdPlanPath),
                               payload, sizeof(payload), RadarOperation::kPlanPath);
}

RadarRequestResult RadarClient::RequestSetNodeId(uint8_t node_id)
{
    if (node_id < 1U || node_id > kMaxNodeId)
        return RadarRequestResult::kBadParameter;
    RadarRequestResult result =
        RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdSetNodeId),
                            &node_id, 1U, RadarOperation::kSetNodeId);
    if (result == RadarRequestResult::kAccepted)
        transaction_.requested_node_id = node_id;
    return result;
}

RadarRequestResult RadarClient::RequestPointCloudOutput(bool enabled)
{
    uint8_t payload = enabled ? 1U : 0U;
    RadarRequestResult result =
        RequestReadyCommand(static_cast<uint8_t>(LinkMessageType::kCmdSetPointCloudOutput),
                            &payload, 1U, RadarOperation::kSetPointCloud);
    if (result == RadarRequestResult::kAccepted)
        transaction_.requested_value = payload;
    return result;
}

void RadarClient::OnTxComplete()
{
    // ISR 只置位；出队和下一帧发送由 Poll 完成。
    tx_complete_pending_ = true;
}

void RadarClient::OnUartError(uint32_t error_code)
{
    // ISR 保留 HAL 错误码；协议清理和 DMA 重启由 Poll 按 100ms 限速执行。
    uart_error_code_ = error_code;
    uart_error_pending_ = true;
}


