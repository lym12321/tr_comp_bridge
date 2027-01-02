# TRobot Bridge

通过 USB 或串口收发变长字节消息，也可定义具名通道来传输结构体。

## 快速开始

Bridge 是 [TRobot](https://github.com/lym12321/trobot) 的默认子模块。更新已有工程后，在项目根目录同步子模块并编译。

```sh
git submodule update --init --recursive
cmake --preset Debug
cmake --build --preset Debug
```

烧录后用 USB 连接开发板。默认使用 USB Bulk，板名为 `board`。启动 [TRobot Host](https://github.com/lym12321/trobot_host) 的 `trobotd` 服务，运行 `trobot list` 即可看到开发板。

## 原始字节

在任务里调用 `bridge::send("hello")` 发送 5 个字节。字符串字面量会省去末尾的 `\0`。二进制数据用 `bridge::send(data, len)` 或直接传入 `std::span<const uint8_t>`。

在初始化任务里注册一次回调，即可接收上位机发来的消息。例如，收到消息后原样回传。

```cpp
bridge::on_receive([](std::span<const uint8_t> bytes) {
    bridge::send(bytes);
});
```

回调在 Bridge 任务里同步执行，尽快返回。需要留到以后处理时，在回调返回前复制数据。上例发送失败时丢弃这次回包。

每次调用发送一条消息，成功时数据已复制。无人订阅、消息为空、超长或发送区已满时返回 `false`。原始消息独立于通道目录，可与具名通道同时收发，共享链路带宽和发送缓冲区。

## 具名通道

Bridge 默认没有业务通道。以底盘为例，在控制任务所在的 `.cc` 文件中定义 `drive` 和 `cmd`，分别用于发布轮速和接收速度指令。

```cpp
#include "bridge/bridge.h"
#include "bsp/time.h"

namespace chassis {

struct drive_t {
    uint32_t sample_us;
    float speed[4];
};

struct command_t {
    float vx, vy, rotate;
};

TR_SCHEMA(drive_t, sample_us, speed);
TR_SCHEMA(command_t, vx, vy, rotate);

bridge::sender<drive_t, bridge::latest> drive{"drive"};
bridge::receiver<command_t> cmd{"cmd"};

command_t command(uint32_t timeout_ms) {
    const auto sample = cmd.snapshot();
    if (!sample.valid || bsp_time_get_ms() - sample.timestamp >= timeout_ms) return {};
    return sample.data;
}

}
```

`receiver` 在 `bridge::init()` 前定义。`sender` 也可以在初始化后的任务里定义，例如 `static bridge::sender<drive_t> drive{"drive"};`。通道对象和名称须一直有效。新增通道后，直接运行 `trobot channels` 或按名称订阅即可。

初始化后可用 `drive.registered()` 检查注册结果。名称无效、同方向重名或载荷过大时，新通道注册失败。`drive.subscribed()` 表示已有订阅者。

`TR_SCHEMA` 向上位机提供字段名和类型，须写在首次定义通道之前。按字段名发送指令时，字段表须覆盖整个载荷。

字段名默认取自成员名。写成 `TR_SCHEMA(drive_t, (sample_us, "time_us"), speed);`，上位机看到的字段就是 `time_us` 和 `speed`。同一通道内的字段名须唯一。

控制任务每次采样后，将时间戳和四轮速度填入 `drive_t state`，调用 `drive.send(state)` 发布。无人订阅或发送空间不足时返回 `false`。`bridge::latest` 用新轮速覆盖当前发送块中的旧值，默认的 `bridge::queue` 逐帧追加。

`cmd.snapshot()` 读取最近一次指令。上例在尚未收到指令或指令超时时返回零速度。

添加通道并重新烧录后，可在上位机读取轮速、发送零速度指令。

```sh
trobot echo drive --count 3
trobot send cmd vx=0 vy=0 rotate=0
```

## 配置

在 TRobot 的 `app/main/ports.h` 中选择传输方式。默认使用 USB Bulk，每帧最多 2044 B。改用 CDC 或 UART 时，每帧最多 480 B。

CMake 选项 `TROBOT_BRIDGE_RX_CAPACITY` 设置具名接收通道数上限，默认 8。原始消息不占用这个名额。详见[设备协议](docs/wire.md)。
