#pragma once

namespace bridge {

struct usb_transport {};
inline constexpr usb_transport usb{};

// BSP 初始化后在任务中调用一次。独占已启用的 WinUSB 端点。
[[nodiscard]] bool init(const char *name, usb_transport);

}
