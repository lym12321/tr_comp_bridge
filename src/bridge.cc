#include "core.h"

#include <utility>

namespace bridge::detail {

constinit channel *rx_head{};
static constinit channel *tx_head{};
static constinit uint16_t tx_count{};

// 只追加，已发布节点的 next 和通道描述不再修改。
static channel *senders() {
    const auto key = bsp_sys_enter_critical();
    auto *head = tx_head;
    bsp_sys_exit_critical(key);
    return head;
}

}

namespace bridge::core {

enum class state_e : uint8_t { uninitialized, offline, opening, online };
static constinit state_e state{};
static constinit const char *board_name{};
static constinit uint16_t max_payload{};
static constinit std::span<detail::rx *> rx{};
static constinit struct {
    uint32_t accepted, bytes, invalid, sessions;
} input{};

// 写块由发送任务和 Bridge 任务共享。封闭块只由 Bridge 任务推进。
static constinit struct {
    uint8_t *write, *spare;
    void (*wake)();
    std::size_t capacity, used;
    uint64_t epoch;
    tx_stats_t stats;
} output{};
static constinit wire::bytes_t sealed{};
static constinit std::size_t drain_bytes{};
static constinit bool borrowed{};
static constexpr uint16_t raw_id = UINT16_MAX - 1;
static constinit bool raw_tx{}, raw_rx{};
static constinit receive_fn raw_callback{};

// 仅 Bridge 任务读写。临时 ID 只在双方目录都未用到它时开放。
static constexpr uint16_t bench_id = UINT16_MAX;
static constinit uint16_t bench_count{};
static constinit uint32_t bench_sequence{};
static constinit bool bench_ready{};

bool init(const char *name, std::size_t limit, std::span<detail::rx *> index,
          std::span<uint8_t> storage) {
    if (state != state_e::uninitialized || !detail::valid_name(name) ||
        limit < 128 || limit > wire::usb_limit) return false;

    const auto capacity = storage.size() / 2;
    if (!storage.empty()) {
        if (storage.size() % 8 || reinterpret_cast<uintptr_t>(storage.data()) % 4 ||
            capacity > UINT16_MAX) return false;
        for (auto *p = detail::tx_head; p; p = p->next)
            if (wire::header_size + p->size > capacity) return false;
    }

    const auto assign = [limit](detail::channel *head, std::size_t capacity, uint16_t &count) {
        count = 0;
        for (auto *p = head; p; p = p->next) {
            if (count == capacity || count == UINT16_MAX || p->size > limit || !detail::valid_name(p->name))
                return false;
            for (auto *q = head; q != p; q = q->next)
                if (std::strcmp(q->name, p->name) == 0) return false;
            p->id = ++count;
        }
        return true;
    };
    uint16_t rx_count;
    if (!assign(detail::tx_head, UINT16_MAX, detail::tx_count) ||
        !assign(detail::rx_head, index.size(), rx_count))
        return false;

    for (auto *p = detail::rx_head; p; p = p->next)
        index[p->id - 1] = static_cast<detail::rx *>(p);
    board_name = name;
    max_payload = static_cast<uint16_t>(limit);
    rx = index.first(rx_count);
    output.write = storage.data();
    output.spare = storage.subspan(capacity).data();
    output.capacity = capacity;
    state = state_e::offline;
    return true;
}

void cancel_init() {
    state = state_e::uninitialized;
    max_payload = 0;
}

static void clear_write() {
    output.used = 0;
    if (++output.epoch == 0) {
        for (auto *p = detail::tx_head; p; p = p->next)
            static_cast<detail::tx *>(p)->epoch = 0;
        output.epoch = 1;
    }
}

void reset(bool connected) {
    if (state == state_e::uninitialized) return;
    const auto key = bsp_sys_enter_critical();
    for (auto *p = detail::tx_head; p; p = p->next)
        static_cast<detail::tx *>(p)->enabled = false;
    raw_tx = raw_rx = false;
    output.wake = nullptr;
    clear_write();
    bsp_sys_exit_critical(key);
    // 已借出的块仍归 USB，直到传输完成或取消。
    sealed = {};
    drain_bytes = 0;
    bench_count = 0;
    bench_sequence = 0;
    bench_ready = false;
    for (auto *p : rx) p->update(*p, nullptr, 0);
    state = connected ? state_e::online : state_e::offline;
}

bool online() {
    return state == state_e::online;
}

bool receive(wire::message_t msg, uint32_t timestamp_ms) {
    if (!msg.id) return false;
    if (msg.id == raw_id && raw_rx) {
        const auto key = bsp_sys_enter_critical();
        const auto callback = raw_callback;
        bsp_sys_exit_critical(key);
        if (!callback || msg.payload.empty() || msg.payload.size() > max_payload) {
            ++input.invalid;
            return false;
        }
        ++input.accepted;
        input.bytes += msg.payload.size();
        callback(msg.payload);
        return true;
    }
    if (msg.id == bench_id && bench_count == UINT16_MAX && msg.payload.size() == max_payload) {
        ++input.accepted;
        input.bytes += max_payload;
        return true;
    }
    if (state != state_e::online || msg.id > rx.size() || msg.payload.size() != rx[msg.id - 1]->size) {
        ++input.invalid;
        return false;
    }
    auto &node = *rx[msg.id - 1];
    ++input.accepted;
    input.bytes += node.size;
    node.update(node, msg.payload.data(), timestamp_ms);
    return true;
}

void invalid_frame() {
    ++input.invalid;
}

static detail::tx *find_tx(uint16_t id) {
    auto *p = detail::senders();
    while (p && p->id != id) p = p->next;
    return static_cast<detail::tx *>(p);
}

wire::bytes_t manage(wire::message_t request, std::span<const uint8_t, 12> uid,
                     std::span<uint8_t, reply_size> dst) {
    enum op_e : uint8_t { hello = 1, channels, schema, subscribe_tx, unsubscribe_tx, stats, bench, raw };
    enum status_e : uint8_t { ok, bad_request, version, not_found, no_schema, no_session = 6, unsupported };

    const auto src = request.payload;
    if (state == state_e::uninitialized || request.id || src.size() < 4) return {};
    const auto op = src[0];
    if (!op || op > 127 || !wire::read_u16(src.data() + 2)) return {};

    auto *ack = dst.data() + wire::header_size;
    auto *body = ack + 4;
    const auto reply = [&](status_e status, std::size_t size = 0) -> wire::bytes_t {
        wire::write_u16(dst.data(), 0);
        wire::write_u16(dst.data() + 2, static_cast<uint16_t>(4 + size));
        ack[0] = op | 0x80;
        ack[1] = status;
        std::memcpy(ack + 2, src.data() + 2, 2);
        return dst.first(wire::header_size + 4 + size);
    };
    if (src[1] || src.size() > max_payload) return reply(bad_request);
    const auto args = src.subspan(4);
    const char *name;
    std::size_t fixed;
    if (op == hello) {
        if (args.size() != 6) return reply(bad_request);
        if (wire::read_u16(args.data()) != 1) return reply(version);
        reset(false);
        state = state_e::opening;

        const auto key = bsp_sys_enter_critical();
        const auto tx_count = detail::tx_count;
        bsp_sys_exit_critical(key);
        std::memcpy(body, args.data(), 6);
        std::memcpy(body + 6, uid.data(), uid.size());
        wire::write_u16(body + 18, max_payload);
        wire::write_u16(body + 20, tx_count);
        wire::write_u16(body + 22, static_cast<uint16_t>(rx.size()));
        fixed = 24;
        name = board_name;
    } else {
        if (state != state_e::online) return reply(no_session);
        if (op == subscribe_tx || op == unsubscribe_tx) {
            if (args.size() != 2) return reply(bad_request);
            const auto id = wire::read_u16(args.data());
            if (!id) return reply(bad_request);
            if (!subscribe(id, op == subscribe_tx)) {
                if (!output.capacity && find_tx(id)) return reply(unsupported);
                return reply(not_found);
            }
            std::memcpy(body, args.data(), 2);
            return reply(ok, 2);
        }
        if (op == raw) {
            if (args.size() != 2) return reply(bad_request);
            const auto action = wire::read_u16(args.data());
            if (action > 2) return reply(bad_request);
            if (action == 1 && output.capacity < wire::header_size + max_payload) return reply(unsupported);
            const auto key = bsp_sys_enter_critical();
            status_e status = ok;
            if (rx.size() >= raw_id || detail::tx_count >= raw_id) {
                status = unsupported;
            } else if (action == 2) {
                raw_rx = raw_callback != nullptr;
                if (!raw_rx) status = not_found;
            } else {
                if (raw_tx && !action) drain_bytes = sealed.size() + output.used;
                raw_tx = action != 0;
            }
            bsp_sys_exit_critical(key);
            if (status != ok) return reply(status);
            std::memcpy(body, args.data(), 2);
            return reply(ok, 2);
        }
        if (op == bench) {
            if (args.size() != 2) return reply(bad_request);
            const auto count = wire::read_u16(args.data());
            if (count > 32 && count != UINT16_MAX) return reply(bad_request);
            if (output.capacity < wire::header_size + max_payload || rx.size() == bench_id || find_tx(bench_id))
                return reply(unsupported);
            drain_bytes = sealed.size();
            bench_count = count;
            std::memcpy(body, args.data(), 2);
            return reply(ok, 2);
        }
        if (op == stats) {
            if (!args.empty()) return reply(bad_request);
            const auto tx = tx_stats();
            static_assert(std::endian::native == std::endian::little);
            const uint32_t counters[]{tx.accepted, tx.bytes, tx.rejected, tx.overwritten,
                                      input.accepted, input.bytes, input.invalid, input.sessions};
            std::memcpy(body, counters, sizeof(counters));
            return reply(ok, sizeof(counters));
        }
        if (op != channels && op != schema) return reply(unsupported);
        if (args.size() != (op == channels ? 3u : 5u) || args[0] > 1) return reply(bad_request);
        const auto id = wire::read_u16(args.data() + 1);
        if (!id) return reply(bad_request);
        const detail::channel *node;
        if (args[0] == 0) node = find_tx(id);
        else node = id <= rx.size() ? rx[id - 1] : nullptr;
        if (!node) return reply(not_found);
        if (op == channels) {
            std::memcpy(body, args.data(), 3);
            wire::write_u16(body + 3, node->size);
            fixed = 5;
            name = node->name;
        } else {
            if (node->fields.empty()) return reply(no_schema);
            const auto index = wire::read_u16(args.data() + 3);
            if (index >= node->fields.size()) return reply(bad_request);
            const auto &field = node->fields[index];
            std::memcpy(body, args.data(), 5);
            wire::write_u16(body + 5, static_cast<uint16_t>(node->fields.size()));
            body[7] = field.type;
            wire::write_u16(body + 8, field.offset);
            wire::write_u16(body + 10, field.count);
            fixed = 12;
            name = field.name;
        }
    }
    const auto length = std::strlen(name);
    body[fixed] = static_cast<uint8_t>(length);
    std::memcpy(body + fixed + 1, name, length);
    return reply(ok, fixed + 1 + length);
}

void replied() {
    if (state == state_e::opening) {
        ++input.sessions;
        state = state_e::online;
    }
}

bool subscribe(uint16_t id, bool enabled) {
    if (state != state_e::online || !output.capacity) return false;
    auto *node = find_tx(id);
    if (!node) return false;
    const auto key = bsp_sys_enter_critical();
    if (node->enabled && !enabled) drain_bytes = sealed.size() + output.used;
    node->enabled = enabled;
    bsp_sys_exit_critical(key);
    return true;
}

bool draining() {
    return drain_bytes || borrowed;
}

wire::bytes_t pending(void (*wake)()) {
    if (borrowed || !sealed.empty()) return sealed;
    const auto key = bsp_sys_enter_critical();
    if (output.used) {
        sealed = {output.write, output.used};
        std::swap(output.write, output.spare);
        bench_ready = false;
        clear_write();
    }
    const bool send_bench = sealed.empty() && bench_count && bench_count != UINT16_MAX;
    output.wake = sealed.empty() && !send_bench ? wake : nullptr;
    if (send_bench) {
        ++output.stats.accepted;
        output.stats.bytes += max_payload;
    }
    bsp_sys_exit_critical(key);
    if (send_bench) {
        // 业务任务只写 write。换块前 spare 的帧头和零填充可以复用。
        auto *frame = output.spare;
        auto *payload = frame + wire::header_size;
        if (!bench_ready) {
            wire::write_u16(frame, bench_id);
            wire::write_u16(frame + 2, max_payload);
            std::memset(payload + sizeof(bench_sequence), 0, max_payload - sizeof(bench_sequence));
            bench_ready = true;
        }
        std::memcpy(payload, &bench_sequence, sizeof(bench_sequence));
        sealed = {frame, wire::header_size + max_payload};
        ++bench_sequence;
        --bench_count;
    }
    return sealed;
}

void consume(std::size_t size) {
    sealed = sealed.subspan(size);
    drain_bytes = size < drain_bytes ? drain_bytes - size : 0;
}

void borrow() {
    consume(sealed.size());
    borrowed = true;
}

void release() {
    borrowed = false;
}

tx_stats_t tx_stats() {
    const auto key = bsp_sys_enter_critical();
    const auto stats = output.stats;
    bsp_sys_exit_critical(key);
    return stats;
}

}

void bridge::detail::tx::attach() {
    if (!core::max_payload) {
        // 全局构造阶段尚未启动调度器，统一由 init 校验、编号。
        next = tx_head;
        tx_head = this;
        return;
    }
    if (!valid_name(name) || size > core::max_payload ||
        wire::header_size + size > core::output.capacity) return;

    // 在临界区外查重。若被另一注册任务抢占，只补查新加的节点。
    channel *checked = nullptr;
    for (;;) {
        auto *head = senders();
        for (auto *p = head; p != checked; p = p->next) {
            if (std::strcmp(p->name, name) == 0) return;
        }
        const auto key = bsp_sys_enter_critical();
        if (tx_head == head) {
            if (tx_count == UINT16_MAX || (tx_count + 1 == core::raw_id && (core::raw_tx || core::raw_rx))) {
                bsp_sys_exit_critical(key);
                return;
            }
            id = ++tx_count;
            next = head;
            tx_head = this;
            bsp_sys_exit_critical(key);
            return;
        }
        bsp_sys_exit_critical(key);
        checked = head;
    }
}

namespace bridge {

static bool submit(wire::message_t msg, const bool &enabled, detail::tx *replace) {
    const auto key = bsp_sys_enter_critical();
    if (!enabled) {
        bsp_sys_exit_critical(key);
        return false;
    }
    auto &out = core::output;
    if (replace && replace->epoch == out.epoch) {
        std::memcpy(out.write + replace->offset, msg.payload.data(), msg.payload.size());
        ++out.stats.overwritten;
    } else {
        const auto frame = wire::encode({out.write + out.used, out.capacity - out.used}, msg);
        if (frame.empty()) {
            ++out.stats.rejected;
            bsp_sys_exit_critical(key);
            return false;
        }
        if (replace) {
            replace->epoch = out.epoch;
            replace->offset = static_cast<uint16_t>(out.used + wire::header_size);
        }
        out.used += frame.size();
    }
    ++out.stats.accepted;
    out.stats.bytes += msg.payload.size();
    const auto wake = std::exchange(out.wake, nullptr);
    bsp_sys_exit_critical(key);
    if (wake) wake();
    return true;
}

bool detail::tx::submit(const void *data, policy mode) {
    return bridge::submit({id, {static_cast<const uint8_t *>(data), size}}, enabled,
                          mode == latest ? this : nullptr);
}

bool write(std::span<const uint8_t> bytes) {
    if (bytes.empty() || bytes.size() > core::max_payload) return false;
    return submit({core::raw_id, bytes}, core::raw_tx, nullptr);
}

void on_receive(receive_fn callback) {
    const auto key = bsp_sys_enter_critical();
    core::raw_callback = callback;
    bsp_sys_exit_critical(key);
}

}
