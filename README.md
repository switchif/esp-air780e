# esp-air780e

ESP-IDF Cat.1 模组组件：**以 [78/esp-ml307](https://github.com/78/esp-ml307) v3.8.3 为基础，增加合宙 Air780E（EC618）后端**。

上游 `esp-ml307` 支持 ML307R / ML307A / EC801E / NT26K，但**不支持合宙的 Air780E**。
本仓库把 Air780E 作为一个并列后端接入同一套 `NetworkInterface` 抽象，提供
MQTT / MQTTS、HTTP / HTTPS、TCP / SSL TCP、UDP、WebSocket 全套能力。

最初为 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32) 项目开发，
但组件本身不依赖小智，任何 ESP-IDF 项目都能用。

## 支持的模组

| 模组 | 厂商 | 状态 |
|---|---|---|
| Air780E / EC618 | 合宙 LuatOS | 本仓库新增 |
| ML307R / ML307A | 广和通 | 继承自上游 |
| EC801E | 移远 | 继承自上游 |
| NT26K | — | 继承自上游（需确认固件支持 SSL TCP） |

## 用法

在项目的 `main/idf_component.yml` 里引用本仓库：

```yaml
dependencies:
  switchif/esp-air780e:
    git: https://github.com/switchif/esp-air780e.git
    version: main
```

然后创建模组实例（自动探测）：

```cpp
#include "at_modem.h"

auto detected = AtModem::Detect(GPIO_NUM_11, GPIO_NUM_12, GPIO_NUM_NC, 115200);
if (!detected) {
    ESP_LOGE(TAG, "Modem detect failed: %s", detected.error().ToString().c_str());
    return;
}
auto modem = std::move(*detected);
auto status = modem->WaitForNetworkReady(30000);
// modem->CreateMqtt(0) / CreateHttp(0) / CreateTcp(0) / CreateUdp(0, false)
```

创建 HTTP / MQTT / TCP / UDP 客户端的 API 与上游 `esp-ml307` 完全一致，
见上游 README 或 `include/` 下的头文件。

### Air780E 硬件连接

```
模组 TXD  -> ESP32 GPIO11 (UART1 RX)
模组 RXD  -> ESP32 GPIO12 (UART1 TX)
模组 GND  -> ESP32 GND
```

Air780E 需要短接 **POW 键上方焊盘**实现通电即开机，或由 MCU 控制 PWRKEY。
烧录用 USB 的 DP(pin9) / DN(pin10) / GND，BOOT(pin12) 接 BAT(pin1) 提供高电平进入下载模式。

### 固件要求

推荐 Air780E 固件 **V1183**（V1132 也验证过）。
新固件默认波特率 **460800**，旧版为 115200 —— 本组件的波特率自动探测两者都支持。

## 相对上游的改动

上游代码全部保留，Air780E 作为新增后端，另有几处公共层的小补丁（都是实测踩坑后的修复）。

| 文件 | 改动 |
|---|---|
| `src/air780e/`（10 文件 / ~1660 行） | 新增：Air780E 的 at_modem / tcp / http / mqtt / udp 后端 |
| `src/at_uart.cc` / `include/at_uart.h` | 原始捕获机制（`StartRawCapture` / `TakeRawCapture` / `PeekRawCapture`）、`DropStaleRxBuffer()` |
| `src/at_modem.cc` | Air780E 型号识别、`+CEREG` 单参数解析修复 |
| `CMakeLists.txt` | 加入 5 个 air780e 源文件 |

详见 [AIR780E-NOTES.md](AIR780E-NOTES.md)（关键补丁与踩坑记录）。

## 关键修复（都是血泪教训）

- **HTTPSSL 前后都设**：只在前面设 → `AT+HTTPINIT` 失败；只在后面设 → http 请求沿用上次 SSL=1 报 605
- **CGATT 轮询**：CEREG（网络注册）≠ PDP 附着。模组不断电重启时 CEREG 秒回缓存值，但 SAPBR 没就绪
- **SEND OK 失败不再假成功**：失败时返回错误，避免 TCP 栈被堵后上层一直以为发送成功
- **DMA 溢出保护**：`FIFO_OVERFLOW` 的回调跑在 AT 事件任务里，在那里发 AT 命令＝自己等自己，会死锁整个 AT 栈
- **DropStaleRxBuffer()**：长时间运行后无 CRLF 的脏字节堵住 rx_buffer_，导致 OK / SEND OK / URC 全部解析不到
- **`+CEREG` 单参数**：原来 `arguments.size()==1` 写死 stat=0，模组发一条 `+CEREG: 1` 就误报断网

## 版本与上游同步

本仓库版本 `3.8.3-air780e.1`，基于上游 `3.8.3`（commit `e05390b`）。

上游升级步骤：
1. 下载新版 `esp-ml307`，覆盖除 `src/air780e/` 以外的公共文件
2. 重新移植 `AIR780E-NOTES.md` 里列的公共层补丁（`at_uart` / `at_modem`）
3. 更新 `idf_component.yml` 的 `version` 和 `repository_info.commit_sha`

上游 3.7.6 → 3.8.3 的移植已验证：`at_uart.h/.cc` 在那两个版本间没有变化，补丁可直接叠加。

## 许可证

继承上游的 Apache-2.0，见 [LICENSE](LICENSE)。
Air780E 后端代码同样以 Apache-2.0 提供。

## 致谢

- [78/esp-ml307](https://github.com/78/esp-ml307) —— 本仓库的基础框架
- [78/xiaozhi-esp32](https://github.com/78/xiaozhi-esp32) —— 最初的应用场景
- 合宙 LuatOS —— Air780E 模组与 AT 固件
