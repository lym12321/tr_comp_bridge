#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace bridge::wire {

constexpr std::size_t header_size = 4;
constexpr std::size_t usb_limit = 2044;
constexpr std::size_t serial_limit = 480;
constexpr std::size_t serial_raw_size = header_size + serial_limit + sizeof(uint16_t);
constexpr std::size_t serial_frame_size = serial_raw_size + serial_raw_size / 254 + 2;

using bytes_t = std::span<const uint8_t>;

inline uint16_t read_u16(const uint8_t *p) {
    return p[0] | (p[1] << 8);
}

inline void write_u16(uint8_t *p, uint16_t value) {
    p[0] = static_cast<uint8_t>(value);
    p[1] = static_cast<uint8_t>(value >> 8);
}

struct message_t {
    uint16_t id;
    bytes_t payload;
};

enum class result_e { more, ready, invalid };

// 输入和输出各自独立。成功返回 dst 中的有效字节，失败返回空视图。
bytes_t encode(std::span<uint8_t> dst, message_t msg);
bytes_t encode_serial(std::span<uint8_t, serial_frame_size> dst, bytes_t message);

// 仅 ready 时消费一条消息，载荷借用 src。more 保留残段，invalid 需重置流。
result_e decode(bytes_t &src, message_t &msg);

class serial_rx {
public:
    // 每次消费到一个非空段结束或输入耗尽。载荷有效至下次调用。
    result_e next(bytes_t &src, message_t &msg);
    void reset() { used_ = 0; }
    void discard() { used_ = sizeof(buf_) + 1; }  // 丢弃至下一个分隔符。

private:
    uint8_t buf_[serial_frame_size - 1]{};
    std::size_t used_ = 0;
};

}
