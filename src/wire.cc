#include "wire.h"

#include <cstring>
#include <utility>

#include "utils/crc.h"

namespace bridge::wire {

bytes_t encode(std::span<uint8_t> dst, message_t msg) {
    const auto size = msg.payload.size();
    if (!size || size > usb_limit || dst.size() < header_size + size) return {};

    write_u16(dst.data(), msg.id);
    write_u16(dst.data() + 2, static_cast<uint16_t>(size));
    std::memcpy(dst.data() + header_size, msg.payload.data(), size);
    return dst.first(header_size + size);
}

result_e decode(bytes_t &src, message_t &msg) {
    if (src.size() < header_size) return result_e::more;
    const auto size = read_u16(src.data() + 2);
    if (!size || size > usb_limit) return result_e::invalid;
    if (src.size() < header_size + size) return result_e::more;

    msg = {read_u16(src.data()), src.subspan(header_size, size)};
    src = src.subspan(header_size + size);
    return result_e::ready;
}

bytes_t encode_serial(std::span<uint8_t, serial_frame_size> dst, bytes_t message) {
    if (message.size() <= header_size || message.size() > header_size + serial_limit) return {};

    const uint16_t crc = crc16::calc(message.data(), message.size());
    const uint8_t tail[] = {static_cast<uint8_t>(crc), static_cast<uint8_t>(crc >> 8)};
    std::size_t code = 0, end = 1;
    for (const auto part : {message, bytes_t{tail}}) {
        for (const auto byte : part) {
            if (byte) dst[end++] = byte;
            if (!byte || end - code == 255) {
                dst[code] = static_cast<uint8_t>(end - code);
                code = end++;
            }
        }
    }
    dst[code] = static_cast<uint8_t>(end - code);
    dst[end++] = 0;
    return dst.first(end);
}

static result_e decode_serial(std::span<uint8_t> frame, message_t &msg) {
    std::size_t read = 0, written = 0;
    while (read < frame.size()) {
        const auto code = frame[read];
        const auto end = read + code;
        if (end > frame.size()) return result_e::invalid;
        ++read;
        while (read < end) frame[written++] = frame[read++];
        if (code != 255 && read < frame.size()) frame[written++] = 0;
    }

    if (written <= header_size + sizeof(uint16_t) || written > serial_raw_size)
        return result_e::invalid;
    bytes_t raw = frame.first(written - sizeof(uint16_t));
    if (crc16::calc(raw.data(), raw.size()) != read_u16(frame.data() + raw.size()))
        return result_e::invalid;

    message_t decoded;
    if (decode(raw, decoded) != result_e::ready || !raw.empty()) return result_e::invalid;
    msg = decoded;
    return result_e::ready;
}

result_e serial_rx::next(bytes_t &src, message_t &msg) {
    for (std::size_t i = 0; i < src.size(); ++i) {
        const auto byte = src[i];
        if (byte) {
            if (used_ < sizeof(buf_)) buf_[used_++] = byte;
            else discard();
            continue;
        }
        if (!used_) continue;
        src = src.subspan(i + 1);
        const auto size = std::exchange(used_, 0);
        if (size > sizeof(buf_)) return result_e::invalid;
        return decode_serial({buf_, size}, msg);
    }
    src = {};
    return result_e::more;
}

}
