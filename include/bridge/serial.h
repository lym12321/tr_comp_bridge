#pragma once

#include "bsp/serial.h"

namespace bridge {

struct serial {
    bsp_serial_t port;
};

// BSP 初始化后在普通任务的临界区外调用一次。板名常驻，独占所选 UART 或已启用的 CDC 端口。
[[nodiscard]] bool init(const char *name, serial cfg);

}
