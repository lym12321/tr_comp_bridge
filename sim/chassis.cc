#include "core.h"

#include <chrono>
#include <cstdio>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

namespace chassis {

struct drive_t {
    uint32_t sample_us;
    float speed[4];
};

TR_SCHEMA(drive_t, sample_us, speed);

struct command_t {
    float vx, vy, rotate;
};

TR_SCHEMA(command_t, vx, vy, rotate);

bridge::sender<drive_t, bridge::latest> drive{"drive"};
bridge::receiver<command_t> cmd{"cmd"};

constexpr uint8_t uid[] = {0x2e, 0x00, 0x34, 0x00, 0x15, 0x51, 0x38, 0x34, 0x39, 0x30, 0x31, 0x35};

}

// 模拟板在同一线程处理所有通道。
unsigned long bsp_sys_enter_critical() { return 0; }
void bsp_sys_exit_critical(unsigned long) {}

int main() {
    using namespace bridge;
    using namespace std::chrono;
    static core::rx_index_t index{};
    alignas(4) static uint8_t storage[2 * (wire::header_size + sizeof(chassis::drive_t))];
    if (!core::init("chassis", wire::serial_limit, index, storage)) return 1;

    int master, slave;
    termios tty{};
    if (openpty(&master, &slave, nullptr, nullptr, nullptr) || tcgetattr(slave, &tty)) return 1;
    cfmakeraw(&tty);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 5;  // 主机读取超时 500 ms。
    if (tcsetattr(slave, TCSANOW, &tty)) return 1;
    const char *path = ttyname(slave);
    if (!path) return 1;
    std::puts(path);
    std::fflush(stdout);

    wire::serial_rx rx;
    uint8_t input[wire::serial_frame_size], reply[core::reply_size], frame[wire::serial_frame_size];
    wire::bytes_t bytes, response;
    uint32_t received_ms = 0;
    const auto start = steady_clock::now();
    auto next = start;
    for (;;) {
        while (!bytes.empty() && response.empty()) {
            wire::message_t msg;
            const auto result = rx.next(bytes, msg);
            if (result == wire::result_e::more) break;
            if (result == wire::result_e::invalid) {
                core::invalid_frame();
            } else if (!msg.id) {
                response = core::manage(msg, chassis::uid, reply);
            } else if (core::receive(msg, received_ms)) {
                const auto s = chassis::cmd.snapshot();
                std::printf("cmd seq=%u ms=%u vx=%.9g vy=%.9g rotate=%.9g\n",
                            s.sequence, s.timestamp, s.data.vx, s.data.vy, s.data.rotate);
                std::fflush(stdout);
            }
        }

        const auto now = steady_clock::now();
        int timeout = -1;
        if (chassis::drive.subscribed()) {
            if (now >= next) {
                const auto us = duration_cast<microseconds>(now - start).count();
                chassis::drive.send({static_cast<uint32_t>(us), {1, 2, 3, 4}});
                next = now + 10ms;
            }
            timeout = static_cast<int>(ceil<milliseconds>(next - now).count());
        }

        const bool ack = !response.empty() && !core::draining();
        const auto tx = ack ? response : core::pending();
        pollfd fd{master, 0, 0};
        if (response.empty()) fd.events |= POLLIN;
        if (!tx.empty()) fd.events |= POLLOUT;
        if (poll(&fd, 1, timeout) < 0 || (fd.revents & (POLLERR | POLLHUP | POLLNVAL))) return 1;
        if (fd.revents & POLLOUT) {
            // 每块只容纳一条 drive。写完再释放，部分写入时保持帧连续。
            auto out = wire::encode_serial(frame, tx);
            while (!out.empty()) {
                const auto sent = write(master, out.data(), out.size());
                if (sent <= 0) return 1;
                out = out.subspan(static_cast<std::size_t>(sent));
            }
            if (ack) {
                core::replied();
                response = {};
            } else {
                core::consume(tx.size());
            }
        }
        if (fd.revents & POLLIN) {
            const auto n = read(master, input, sizeof(input));
            if (n <= 0) return 1;
            received_ms = static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now() - start).count());
            bytes = {input, static_cast<std::size_t>(n)};
        }
    }
}
