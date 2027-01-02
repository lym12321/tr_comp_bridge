#include "bridge/usb.h"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <optional>

#include "bsp/time.h"
#include "bsp/usb.h"
#include "cmsis_os2.h"
#include "core.h"
#include "task.h"

namespace bridge {
namespace {

constexpr std::size_t packet_size = BSP_USB_WINUSB_REQUEST_SIZE;
constexpr std::size_t stream_size = wire::header_size + wire::usb_limit;
constexpr std::size_t slots = (stream_size + packet_size - 1) / packet_size;

struct packet_t {
    uint32_t session, timestamp;
    uint8_t bytes[packet_size], len;
};

core::rx_index_t rx_index{};
TaskHandle_t worker;
packet_t packets[slots];
uint32_t head, tail;
std::optional<uint32_t> overflow;

void notify() {
    if (!worker) return;
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(worker, &wake);
    portYIELD_FROM_ISR(wake);
}

void receive(const uint8_t *data, std::size_t len) {
    const auto session = bsp_usb_winusb_session();
    // 新会话首包复用旧槽。任务可能仍在读取 tail，须等它自行释放。
    if (head - tail > 1 && packets[(head - 1) % slots].session != session) head = tail + 1;
    if (head - tail == slots) {
        overflow = session;
        return;
    }

    auto &packet = packets[head % slots];
    packet.session = session;
    packet.timestamp = bsp_time_get_ms_isr();
    packet.len = static_cast<uint8_t>(len);
    std::memcpy(packet.bytes, data, len);
    if (head++ == tail) notify();
}

void run(void *) {
    alignas(4) static uint8_t uid[12], reply[core::reply_size];
    static uint8_t frame[stream_size];
    bsp_sys_uid(uid);
    const auto key = bsp_sys_enter_critical();
    worker = xTaskGetCurrentTaskHandle();
    bsp_sys_exit_critical(key);

    auto session = bsp_usb_winusb_session();
    std::size_t used = 0;
    wire::bytes_t bytes, response;
    bool desynchronized = false, reply_busy = false, flush = false;
    const auto take = [&](std::size_t end) {
        const auto n = std::min(end - used, bytes.size());
        std::memcpy(frame + used, bytes.data(), n);
        used += n;
        bytes = bytes.subspan(n);
        return used == end;
    };
    const auto reset = [&](bool lost) {
        bytes = response = {};
        used = 0;
        desynchronized = lost;
        if (lost) core::invalid_frame();
        core::reset(false);
    };
    for (;;) {
        const auto lock = bsp_sys_enter_critical();
        const auto current = bsp_usb_winusb_session();
        const auto *packet = head == tail ? nullptr : &packets[tail % slots];
        const bool lost = overflow == current;
        overflow.reset();
        bsp_sys_exit_critical(lock);
        if (session != current || (lost && !desynchronized)) {
            if (session != current) flush = false;
            session = current;
            reset(lost);
        }

        const bool busy = bsp_usb_winusb_tx_busy();
        if (!busy) {
            reply_busy = false;
            core::release();
        }

        if (packet && response.empty()) {
            if (!desynchronized && packet->session == session && bytes.empty())
                bytes = {packet->bytes, packet->len};
            while (!bytes.empty() && response.empty()) {
                if (used < wire::header_size && !take(wire::header_size)) break;
                const auto id = wire::read_u16(frame);
                const auto size = wire::read_u16(frame + 2);
                const auto *channel = id && id <= std::size(rx_index) ? rx_index[id - 1] : nullptr;
                if (!size || size > wire::usb_limit || (channel && size != channel->size)) {
                    reset(true);
                    break;
                }
                // 管理回复与普通发送块一样，直到最后一个 IN 包完成才可复用。
                if (!id && reply_busy) break;
                if (!take(wire::header_size + size)) break;
                const auto state = bsp_sys_enter_critical();
                const bool stale = session != bsp_usb_winusb_session() || overflow == session;
                bsp_sys_exit_critical(state);
                if (stale) break;
                const wire::message_t msg{id, {frame + wire::header_size, size}};
                used = 0;
                if (id) core::receive(msg, packet->timestamp);
                else response = core::manage(msg, uid, reply);
            }
            if (bytes.empty()) {
                const auto state = bsp_sys_enter_critical();
                ++tail;
                bsp_sys_exit_critical(state);
            }
        }

        if (busy) {
            if (!response.empty() || !bytes.empty() || !packet) ulTaskNotifyTake(pdTRUE, 1);
            continue;
        }
        const bool ack = !response.empty() && !core::draining();
        const auto tx = ack ? response : core::pending([] { xTaskNotifyGive(worker); });
        if (tx.empty() && !flush) {
            if (!packet) ulTaskNotifyTake(pdTRUE, core::online() ? 1 : portMAX_DELAY);
            continue;
        }

        // 连续满块共用一次结尾短包。队列见底时立即补 ZLP，短消息和回复自行收尾。
        const bool full = tx.size() == stream_size;
        const auto state = bsp_sys_enter_critical();
        if (session != bsp_usb_winusb_session() || overflow == session) {
            bsp_sys_exit_critical(state);
            continue;
        }
        const auto status = bsp_usb_winusb_write(tx.empty() ? nullptr : tx.data(),
                                                static_cast<uint16_t>(tx.size()), !full);
        bsp_sys_exit_critical(state);
        if (status == BSP_STATUS_BUSY) {
            ulTaskNotifyTake(pdTRUE, 1);
            continue;
        }
        flush = status == BSP_STATUS_OK && full;
        if (status != BSP_STATUS_OK) {
            response = {};
            core::reset(false);
        } else if (ack) {
            response = {};
            reply_busy = true;
            core::replied();
        } else if (!tx.empty()) {
            core::borrow();
        }
    }
}

}

bool init(const char *name, usb_transport) {
    alignas(4) static uint8_t storage[2 * (wire::header_size + wire::usb_limit)];
    static StaticTask_t task;
    static StackType_t stack[256];

    if (!core::init(name, wire::usb_limit, rx_index, storage)) return false;
    if (bsp_usb_winusb_set_callback(receive) != BSP_STATUS_OK) {
        core::cancel_init();
        return false;
    }
    bsp_usb_winusb_set_tx_callback(notify);
    return xTaskCreateStatic(run, "bridge_usb", std::size(stack), nullptr, osPriorityNormal, stack, &task) != nullptr;
}

}
