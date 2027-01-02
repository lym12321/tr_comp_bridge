#include "bridge/serial.h"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <optional>

#include "bsp/time.h"
#include "bsp/uart.h"
#include "bsp/usb.h"
#include "cmsis_os2.h"
#include "core.h"
#include "task.h"

namespace bridge {
namespace {

constexpr std::size_t packet_size = 64;  // USB FS bulk
constexpr std::size_t slots = (BSP_SERIAL_BUFFER_SIZE + packet_size - 1) / packet_size;
static_assert(wire::serial_frame_size <= BSP_SERIAL_BUFFER_SIZE);

struct packet_t {
    uint32_t session, timestamp;
    uint8_t bytes[packet_size], len;
    bool gap;
};

bsp_serial_t port;
TaskHandle_t worker;
packet_t packets[slots];
uint32_t head, tail;

void notify() {
    if (!worker) return;
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(worker, &wake);
    portYIELD_FROM_ISR(wake);
}

// 所选端口的 ISR 独占写端。任务在临界区交接槽位，读完才推进 tail。
void receive(bsp_serial_t src, const uint8_t *data, std::size_t len) {
    static std::optional<uint32_t> gap;
    static uint32_t rx_errors;
    const auto timestamp = bsp_time_get_ms_isr();
    const auto session = bsp_serial_session(src);
    if (static_cast<unsigned>(src) < BSP_UART_DEVICE_COUNT) {
        // DMA 重挂失败时 BSP 丢弃整段，下一次回调才能看到缺口。
        const auto errors = bsp_uart_stats(src).rx_error_count;
        if (errors != rx_errors) gap = session;
        rx_errors = errors;
    } else if (head - tail > 1 && packets[(head - 1) % slots].session != session) {
        // CDC 换会话时回收旧包，保留任务可能正在读取的 tail。
        head = tail + 1;
    }

    const bool empty = head == tail;
    while (len && head - tail < slots) {
        auto &packet = packets[head % slots];
        const auto n = std::min(len, packet_size);
        packet.session = session;
        packet.timestamp = timestamp;
        packet.len = static_cast<uint8_t>(n);
        packet.gap = gap == session;
        gap.reset();
        std::memcpy(packet.bytes, data, n);
        data += n;
        len -= n;
        ++head;
    }
    if (len) gap = session;
    if (empty) notify();
}

void run(void *) {
    static wire::serial_rx rx;
    static uint8_t uid[12], reply[core::reply_size], frame[wire::serial_frame_size];
    bsp_sys_uid(uid);
    const auto key = bsp_sys_enter_critical();
    worker = xTaskGetCurrentTaskHandle();
    bsp_sys_exit_critical(key);

    auto session = bsp_serial_session(port);
    wire::bytes_t bytes, response;
    std::optional<TickType_t> busy_tick;
    for (;;) {
        const auto lock = bsp_sys_enter_critical();
        const auto *packet = head == tail ? nullptr : &packets[tail % slots];
        bsp_sys_exit_critical(lock);
        const auto current = bsp_serial_session(port);
        if (session != current) {
            session = current;
            bytes = response = {};
            busy_tick.reset();
            rx.reset();
            core::reset(false);
        }

        if (packet && response.empty()) {
            if (packet->session == session && bytes.empty()) {
                if (packet->gap) rx.discard();
                bytes = {packet->bytes, packet->len};
            }
            while (!bytes.empty() && response.empty()) {
                wire::message_t msg;
                const auto result = rx.next(bytes, msg);
                if (result == wire::result_e::more) break;
                if (result == wire::result_e::invalid) {
                    core::invalid_frame();
                } else if (session != bsp_serial_session(port)) {
                    bytes = {};
                } else if (msg.id) {
                    core::receive(msg, packet->timestamp);
                } else {
                    response = core::manage(msg, uid, reply);
                }
            }
            if (bytes.empty()) {
                const auto state = bsp_sys_enter_critical();
                ++tail;
                bsp_sys_exit_critical(state);
            }
        }

        // UART 队列满时下一 tick 再提交，期间继续处理已到达的接收片段。
        if (busy_tick && *busy_tick == xTaskGetTickCount()) {
            if (!response.empty()) vTaskDelay(1);
            else if (!packet) ulTaskNotifyTake(pdTRUE, 1);
            continue;
        }
        busy_tick.reset();
        const bool ack = !response.empty() && !core::draining();
        auto tx = ack ? response : core::pending([] { xTaskNotifyGive(worker); });
        if (tx.empty()) {
            if (!packet) ulTaskNotifyTake(pdTRUE, core::online() ? 1 : portMAX_DELAY);
            continue;
        }
        // 一个封闭块可含多条消息，每条单独组帧。
        if (!ack) tx = tx.first(wire::header_size + wire::read_u16(tx.data() + 2));
        const auto out = wire::encode_serial(frame, tx);
        const auto state = bsp_sys_enter_critical();
        const auto status = session == bsp_serial_session(port)
            ? bsp_serial_send_async(port, out.data(), out.size()) : BSP_STATUS_OFFLINE;
        bsp_sys_exit_critical(state);
        if (status == BSP_STATUS_BUSY) {
            if (port < E_USB_CDC_0) busy_tick = xTaskGetTickCount();
            else if (!response.empty() || !packet) ulTaskNotifyTake(pdTRUE, 1);
        } else if (status != BSP_STATUS_OK) {
            response = {};
            core::reset(false);
        } else if (ack) {
            response = {};
            core::replied();
        } else {
            core::consume(tx.size());
        }
    }
}

}

bool init(const char *name, serial cfg) {
    static core::rx_index_t index{};
    alignas(4) static uint8_t storage[2 * (wire::header_size + wire::serial_limit)];
    static StaticTask_t task;
    static StackType_t stack[256];

    if (static_cast<unsigned>(cfg.port) >= BSP_UART_DEVICE_COUNT &&
        static_cast<unsigned>(cfg.port - E_USB_CDC_0) >= bsp_usb_cdc_count())
        return false;
    if (!core::init(name, wire::serial_limit, index, storage)) return false;
    port = cfg.port;
    if (bsp_serial_set_callback(port, receive) != BSP_STATUS_OK) {
        core::cancel_init();
        return false;
    }
    if (port >= E_USB_CDC_0) bsp_usb_cdc_set_tx_callback(port - E_USB_CDC_0, notify);
    return xTaskCreateStatic(run, "bridge", std::size(stack), nullptr, osPriorityNormal, stack, &task) != nullptr;
}

}
