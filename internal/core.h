#pragma once

#include <array>

#include "bridge/bridge.h"
#include "wire.h"

#ifndef TROBOT_BRIDGE_RX_CAPACITY
#define TROBOT_BRIDGE_RX_CAPACITY 2
#endif

namespace bridge::core {

static_assert(TROBOT_BRIDGE_RX_CAPACITY >= 0 && TROBOT_BRIDGE_RX_CAPACITY <= UINT16_MAX);
using rx_index_t = std::array<detail::rx *, TROBOT_BRIDGE_RX_CAPACITY>;

// HELLO 响应包含设备头、管理头、24 字节固定字段和一个带长度的名称。
constexpr std::size_t reply_size = wire::header_size + 4 + 24 + 1 + detail::name_limit;

// 启动时调用一次。板名保持不变，板名、索引和可选的发送区常驻。
// 适配器提供的发送区平分为两个 4 字节对齐的块。
bool init(const char *name, std::size_t limit, std::span<detail::rx *> index,
          std::span<uint8_t> storage = {});
void cancel_init();  // 仅用于 BSP 注册失败、任务尚未启动时。

// 以下操作由 Bridge 任务串行调用。断开时 reset(false)，模拟已完成握手时可直接 reset(true)。
void reset(bool connected);
bool online();
bool receive(wire::message_t msg, uint32_t timestamp_ms);
void invalid_frame();  // 适配器每丢弃一条损坏帧调用一次。

// UID 按三个小端字排列。dst 独立于请求。返回完整设备消息，空视图表示丢弃。
// 同时只处理一个请求。draining() 时先排空旧数据，否则回复优先。提交回复后调用 replied()。
wire::bytes_t manage(wire::message_t request, std::span<const uint8_t, 12> uid,
                     std::span<uint8_t, reply_size> dst);
void replied();

// 订阅 ACK 优先于新数据。退订后等 draining() 为假再回复 ACK。
bool subscribe(uint16_t id, bool enabled);
bool draining();

// 返回封闭块的未提交部分。BUSY 时保留原位，下次重试。
// 队列为空时，下一次入队在发送任务退出临界区后调用 wake。
wire::bytes_t pending(void (*wake)() = nullptr);
void consume(std::size_t size);  // Serial 已复制一条消息，按编码前的长度前移。
void borrow();                   // USB 已借走整块，完成或取消后再 release()。
void release();

struct tx_stats_t {
    uint32_t accepted, bytes, rejected, overwritten;
};

tx_stats_t tx_stats();

}
