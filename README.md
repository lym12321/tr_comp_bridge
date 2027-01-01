# TRobot Bridge

TRobot 的 C++23 设备通信组件。[设备协议 v1](docs/wire.md) 定义了消息格式、通道和会话。[固定向量](docs/vectors.json) 供设备端与主机端分别核对编码和解码。

## 在 Linux 上运行模拟板

在 TRobot 根目录编译并运行[模拟板](sim/chassis.cc)。它会打印一个虚拟串口路径，例如 `/dev/pts/2`。

```sh
mkdir -p tmp
g++ -std=c++23 -Os -Icomponents/bridge/include -Icomponents/bridge/internal \
    -Ibsp/include -Icomponents/utils/include components/bridge/sim/chassis.cc \
    components/bridge/src/bridge.cc components/bridge/src/wire.cc components/utils/src/crc.cc \
    -lutil -o tmp/trobot-chassis
./tmp/trobot-chassis
```

在另一个终端进入 `trobot_host` 仓库，将路径换成模拟板打印的 PTY。

```sh
cargo run --offline --locked --example discover -- /dev/pts/2 --schema
cargo run --offline --locked --example exchange -- /dev/pts/2
```

`discover` 列出设备和通道，`--schema` 额外显示字段。`exchange` 订阅 `drive`，发送一次 `cmd`，收到三帧轮速后退订并读取统计。

模拟板订阅期间约每 10 ms 发布一帧固定轮速。收到指令时，模拟板终端会打印快照中的序号、接收时间和三个指令值。按 Ctrl+C 退出。

## 底盘指令与轮速

在底盘模块的 `.cc` 文件中定义通道。用 `cmd` 接收指令，用 `drive` 发布轮速。

```cpp
#include "bsp/time.h"
#include "bridge/bridge.h"

namespace chassis {

struct command_t {
    float vx, vy, rotate;
};

TR_SCHEMA(command_t, vx, vy, rotate);

struct drive_t {
    uint32_t sample_us;
    float speed[4];
};

TR_SCHEMA(drive_t, sample_us, speed);

bridge::receiver<command_t> cmd{"cmd"};
bridge::sender<drive_t, bridge::latest> drive{"drive"};

float requested_vx(uint32_t timeout_ms) {
    const auto sample = cmd.snapshot();
    if (!sample.valid || bsp_time_get_ms() - sample.timestamp >= timeout_ms) return 0.f;
    return sample.data.vx;
}

}
```

首次接收前 `valid` 为假。断开或重新握手时保留上次数据并清除有效位。新会话第一条合法指令的 `sequence` 为 1。应用负责判断指令是否超时、数值是否合理。

需要逐帧处理时，可在构造时传入 `void on_command(const command_t &)`。Bridge 任务更新快照后，在临界区外同步调用回调。引用只在回调期间有效。

在任务中调用 `drive.send(state)` 发布一份 `drive_t`。返回 `true` 表示 Bridge 已复制数据。离线、无人订阅或空间不足时返回 `false`。若采样开销较大，可先查 `drive.subscribed()`。

默认的 `queue` 按接受顺序追加。`latest` 保留本通道在当前写块中的首次位置，后续发布只改写这份载荷。块满时仍可覆盖，首次插入需要足够空间。

通道和名称使用静态存储。各模块定义的通道自动注册，TX 和 RX 独立编号。

载荷须采用小端、标准布局，可平凡复制并可值初始化。双方约定字段布局，显式定义填充字节，禁止指针成员。

### 配置 RX 通道上限

固件的默认上限在 [CMakeLists.txt](CMakeLists.txt#L4) 中设置，当前为 8。Debug 和 Release 分别缓存第一次配置时的值。已有构建目录可以在 TRobot 根目录显式更新，例如将 Debug 调整为 8 路。

```sh
cmake --preset Debug -DTROBOT_BRIDGE_RX_CAPACITY=8
cmake --build --preset Debug
```

在 CLion 中可将同一 `-D` 参数填入对应配置的 CMake 选项。纯发送固件可设为 0。直接用 `g++` 编译模拟板时，[core.h](internal/core.h#L8) 的缺省值为 2，可用同一参数覆盖。

USB 和串口都按此上限静态分配索引表，每个槽在本板上占 4 B。主机只枚举实际注册的通道。注册数量超过上限时，`bridge::init` 返回 `false`。

### 公开字段

在类型所在的命名空间中，首次定义通道前写一次 `TR_SCHEMA`。编译器按列出的顺序生成只读字段表。上例中 `sample_us` 位于偏移 0，`speed` 从偏移 4 开始，含 4 个 `float`。

每个类型最多列出 255 个成员，支持 8、16、32、64 位定宽整数、`float`、`double` 及其一维原生数组。上例的 `cmd` 描述了全部 12 B，主机可以按 `vx`、`vy`、`rotate` 发送指令。省略字段仍传输完整载荷，主机需要按约定的字节布局写入。

## 在板上启用串口

在应用入口包含 [`bridge/serial.h`](include/bridge/serial.h)。普通启动时，在 `bsp_hw_init(&usb)` 之后选一个端口，在普通任务的临界区外初始化一次。

- **UART** 由应用选用空闲的 BSP 串口，例如 `bridge::init("board", bridge::serial(E_UART_7))`。Bridge 沿用板级串口配置。DM-MC-Board02 的三个三针口 `E_UART_1`、`E_UART_7`、`E_UART_10` 当前均为 2 Mbaud、8N1、无流控。1 脚共地，2 脚 TX 接主机 RX，3 脚 RX 接主机 TX。拔线后设备仍保留会话，应用按快照时间戳判断超时。重连时主机先发 `00`，再握手并订阅。
- **CDC 0** 调用 `bridge::init("chassis", bridge::serial(E_USB_CDC_0))`。在 `bsp_hw_init(&usb)` 前设置 `usb.cdc0_name = "trobot bridge"`，供 Linux 自动识别。可在 USB 枚举前初始化。USB 挂起、总线复位或数据接口重启后，主机需重新握手并订阅。

板名使用字符串字面量，端口由 Bridge 独占。`init` 返回 `true` 后再启动业务任务，重复初始化会失败。端口未启用、接收回调已被占用或通道配置超出容量时返回 `false`。若 BSP 拒绝注册回调，可在启动阶段换用其他空闲端口重试。[串口适配器](src/serial.cc)使用两个 484 B 发送块。队列满时，CDC 在发送队列腾出空间后唤醒任务，UART 在下一 tick 重试。等待期间继续解码到达的片段，直到有管理回复待发。回调与收发共用一个普通优先级任务，回调应尽快返回。

接收队列有 8 个 64 B 槽。CDC 每包占一槽。UART 在空闲或 DMA 收满 512 B 时分槽入队，不足 64 B 也占一槽。接收时间取帧尾 `00` 所在的 BSP 回调时间。队满时丢弃放不下的部分。队列丢片或 UART 接收出错后，从缺口跳过至下一个 `00`，再继续解码。发送接近 480 B 的载荷时，尽量一次写入完整串口帧。

## 在板上启用 USB Bulk

在应用入口包含 [`bridge/usb.h`](include/bridge/usb.h)，将 `bsp_usb_config_t` 中的 `.winusb` 设为 `true`，`.winusb_name` 设为 `"trobot bridge"`，供 Linux 自动识别。在 `bsp_hw_init(&usb)` 之后调用 `bridge::init("chassis", bridge::usb)`，检查返回值后再启动业务任务。每块板选择一种 Bridge 传输。

[USB 适配器](src/usb.cc)独占 WinUSB 接口。接收队列有 32 个 64 B 槽，短包各占一槽。两个 2048 B 发送块交替使用，在途块保留到最后一包完成或取消，包括整包传输末尾的零长度包。

Bulk 和 CDC 的收发中断共用 Bridge 的任务通知。任务醒来后重新检查会话和端点状态，等待发送进度时最多阻塞一个 tick，覆盖端点取消时缺少完成通知的情况。

主机首次连接和重连时先执行[流重置](docs/wire.md#usb-流重置)，再握手和订阅。接收队列溢出或消息长度非法时，设备停止解析，直到重建流边界。

## 测链路带宽

普通应用初始化 Bridge 后，主机直连运行 `trobot COM10 bench` 或 `trobot --usb bench`。先测板到主机，再测主机到板，默认每个方向 5 秒。指定 `bench test` 可测实际 `test` 通道。

现有 Bridge 任务处理[测速请求](docs/wire.md#按需测速)，优先提交业务数据。每次最多发 32 帧，主机停止续批后自动发完即停。测速复用发送块，接收端只计数，不占业务通道。上面的 PTY 模拟板每块只容纳一条轮速，适合用 `bench drive` 测订阅速率。

## 传输格式

模拟板、串口和 USB Bulk 共用[收发核心](internal/core.h)。订阅确认先于首帧，退订确认等已接受的数据发完。CMake 目标 `components::bridge` 依赖 `bsp` 和 `components::utils`。

| 传输 | 编码 | 最大载荷 |
| --- | --- | ---: |
| USB Bulk | 连续设备消息 | 2044 B |
| Serial | `COBS(设备消息 + CRC16_LE) + 00` | 480 B |

首次联调可按[手工核对](docs/wire.md#手工核对)发送 `cmd`。三个浮点数 `1, 0, -0.5` 对应 16 B 设备消息和 20 B 串口帧。再用 `stats_crc_zero` 核对 CRC 含零字节时的 COBS 分段。
