#pragma once

#include <bit>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <type_traits>

#include "bsp/sys.h"
#include "bridge/schema.h"

namespace bridge {

enum policy { queue, latest };

// 每次发送一条非空消息。仅限任务调用，未订阅、超长或发送区已满时返回 false。
bool send(std::span<const uint8_t> bytes);
inline bool send(const void *data, std::size_t len) {
    return data && send({static_cast<const uint8_t *>(data), len});
}

// 字符数组只省略末尾的一个 '\0'，保留中间的零字节。
template <std::size_t N>
bool send(const char (&text)[N]) {
    return send(text, text[N - 1] == '\0' ? N - 1 : N);
}

// 在 Bridge 任务中同步调用，字节只在回调期间有效。传 nullptr 取消，已开始的回调可执行完。
using receive_fn = void (*)(std::span<const uint8_t>);
void on_receive(receive_fn callback);

template <class T>
struct sample {
    T data;
    uint32_t timestamp;  // 收齐消息时的本机毫秒数
    uint32_t sequence;   // 会话内首条为 1，允许回绕
    bool valid;
};

namespace detail {

template <class T>
consteval uint16_t payload_size() {
    static_assert(std::endian::native == std::endian::little);
    static_assert(std::is_standard_layout_v<T> && std::is_trivially_copyable_v<T>);
    static_assert(!std::is_pointer_v<T> && !std::is_member_pointer_v<T>);
    static_assert(requires { T{}; });
    static_assert(sizeof(T) <= UINT16_MAX);
    return sizeof(T);
}

struct channel {
    channel *next{};
    const char *name;
    std::span<const field_t> fields;
    uint16_t size;
    uint16_t id{};

    template <class T>
    channel(const char *name, std::type_identity<T>)
        : name(name), fields(schema<T>()), size(payload_size<T>()) {}
    channel(const channel &) = delete;
    channel &operator=(const channel &) = delete;
};

extern channel *rx_head;

struct tx : channel {
    bool enabled{};
    uint16_t offset{};
    uint64_t epoch{};

    void attach();
    bool submit(const void *data, policy mode);
};

struct rx : channel {
    // 只有会话切换时传入空指针，使上一次接收失效。
    void (*update)(rx &, const uint8_t *, uint32_t);
};

}

// 通道和名称须常驻。初始化后也可在任务中构造 sender。
template <class T, policy P = queue>
class sender : private detail::tx {
public:
    explicit sender(const char *name)
        : tx{{name, std::type_identity<T>{}}} { attach(); }

    // init 成功后可检查注册结果，与当前是否有人订阅无关。
    [[nodiscard]] bool registered() const { return id != 0; }

    [[nodiscard]] bool subscribed() const {
        const auto state = bsp_sys_enter_critical();
        const bool active = enabled;
        bsp_sys_exit_critical(state);
        return active;
    }

    // 仅限任务调用。成功表示已同步复制，未订阅或写块空间不足时返回 false。
    bool send(const T &data) {
        return submit(std::addressof(data), P);
    }
};

template <class T>
class receiver : private detail::rx {
public:
    using callback_t = void (*)(const T &);

    // 回调由 Bridge 任务在临界区外同步调用，参数只在回调期间有效。
    explicit receiver(const char *name, callback_t callback = nullptr)
        : rx{{name, std::type_identity<T>{}}, update_sample}, callback_(callback) {
        next = detail::rx_head;
        detail::rx_head = this;
    }

    [[nodiscard]] sample<T> snapshot() const {
        const auto state = bsp_sys_enter_critical();
        const auto copy = sample_;
        bsp_sys_exit_critical(state);
        return copy;
    }

private:
    static void update_sample(rx &node, const uint8_t *payload, uint32_t timestamp) {
        auto &self = static_cast<receiver &>(node);
        auto &s = self.sample_;
        const auto state = bsp_sys_enter_critical();
        if (payload) {
            std::memcpy(&s.data, payload, sizeof(T));
            s.timestamp = timestamp;
            s.sequence = s.valid ? s.sequence + 1 : 1;
        }
        s.valid = payload != nullptr;
        bsp_sys_exit_critical(state);

        if (payload && self.callback_) self.callback_(s.data);
    }

    callback_t callback_;
    sample<T> sample_{};
};

}
