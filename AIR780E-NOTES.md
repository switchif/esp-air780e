# Air780E 后端：关键补丁与踩坑记录

这份文档记录 Air780E 后端相对上游 `esp-ml307` 的所有改动，以及每条改动背后的实际故障。
**升级上游组件时，按这份清单逐条核对补丁是否还在。**

## 1. 为什么 Air780E 不能直接用 ML307 后端

Air780E 是合宙基于 **EC618** 平台的模组，AT 指令集与 ML307/EC801E 有实质差异：

| 能力 | ML307 后端 | Air780E 需要 |
|---|---|---|
| 网络注册 | `+CEREG` 多参数 | `+CEREG` 会发**单参数**形式 |
| HTTP SSL | 端口推断 | 必须 `AT+HTTPSSL` **前后都设** |
| PDP 附着 | 隐含在联网流程 | 必须显式 `AT+CGATT=1` 轮询确认 |
| UDP 上报 | datagram | 模组把 UDP 当**字节流**上报（可能半个包或多个包） |
| 型号识别 | `AT+CGMM` 常规应答 | `AT+CGMR` 以 **URC** 形式应答（`+CGMR: xxx`） |

所以做了独立的 `src/air780e/` 后端，而不是改 ML307 后端。

## 2. 公共层补丁

这些改动在 `src/at_uart.cc` / `include/at_uart.h` / `src/at_modem.cc`，是所有后端共用的。

### 2.1 原始捕获机制

新增 `StartRawCapture` / `TakeRawCapture` / `PeekRawCapture` / `SendRawData` / `IoMutex`。

用途：Air780E 把 UDP 音频当字节流上报，需要在 AT 命令解析之外拿到原始字节。
**注意**：读 `+CGATT` 不能用 `SendCommandWithCapture`（它设了 `binary_capture_`，`+` 行不进 raw_buffer_），
要用纯 `StartRawCapture` + `SendCommand` + `TakeRawCapture`。

### 2.2 `DropStaleRxBuffer()`

**故障现象**：设备运行数小时后，语音卡在 listening。

**根因**：`ParseResponse` 找不到 `\r\n` 就一直等，没有 CRLF 的垃圾字节堵在 `rx_buffer_` 开头，
之后的 `OK` / `SEND OK` / URC 全部解析不到。

**修复**：命令超时后清空 `rx_buffer_`。
**重要**：不要在 `ParseResponse` 里加"超过 2KB 无 CRLF 就清空"——那会把 `CIPRXGET`
正在搬运的 UDP 音频当垃圾删掉（表现为通道 ready 但收不到包）。
只在 `binary_remaining_` / `raw_capture_` / `binary_capture_` 都为假时才清。

### 2.3 `+CEREG` 单参数解析

**故障现象**：模组发一条 `+CEREG: 1`，设备报"网络断开"，随即关音频通道，几百毫秒后又连上。

**根因**：`at_modem.cc` 里 `arguments.size()==1` 分支写死了 `stat = 0`（未注册）。

**修复**：`stat = arguments[0]`。

### 2.4 Air780E 型号识别

- `ATE0` 关回显
- `AT+CGMR` 的应答是 URC 形式（`+CGMR: xxx`），不是普通应答，需要 URC 兜底
- 识别返回串里的 `780E`

## 3. HTTP 后端补丁（`air780e_http.cc`）

### 3.1 HTTPSSL 前后都要设

```
AT+HTTPSSL=<ssl?1:0>   ← 前设：删掉会让 AT+HTTPINIT 失败
AT+HTTPINIT
AT+HTTPSSL=<ssl?1:0>   ← 后设：http 必须显式设 0，否则沿用上次 https 的 SSL=1，明文报 605
```

这个坑踩过两次：只前设 → http 走 SSL；只后设 → OTA 挂。

### 3.2 PDP 附着确认

CEREG（网络注册）≠ PDP 附着（CGATT）。

ESP32 复位但 4G 模块不断电时，CEREG 会立即返回缓存的"已注册"（20ms 就 network ready），
但 PDP 没就绪 → SAPBR / HTTP 必失败。

修复：`Open()` 里加 `AT+CGATT=1` + 轮询 `AT+CGATT?` 确认附着。

**不要用 CIPSTATUS 的 IP CONFIG 判断**——和 SAPBR 承载不是一回事，总误报 not ready。

### 3.3 DMA 溢出保护

上游 3.8.0 给 ML307/EC801E 修了这个问题，Air780E 后端原本不处理。

`at_uart` 检测到 DMA 缓冲溢出时会 `HandleUrc("FIFO_OVERFLOW")`，但回调**跑在 AT 事件任务里**。
在那个任务里发 AT 命令 = 自己等自己的应答 = 直到超时，把整个 AT 栈连同所有 in-flight 命令一起堵死。

这正是历史上"`SEND OK not received` / `AT+CSQ` 超时 / 串口像挂掉"的机制。

修复：`FIFO_OVERFLOW` 时只标记实例为 broken，**不在 AT 事件任务里发 AT 命令**。

## 4. TCP 后端补丁（`air780e_tcp.cc`）

### 4.1 SEND OK 失败不再假成功

**故障现象**：设备长跑 26 小时后，屏保天气照常更新，但对话全部"等待响应超时"，只能复位。

**根因**：`SEND OK` 收不到时（AT 栈被堵），代码仍返回"发送成功"。上层一直以为音频发出去了，
实际 TCP 栈早已卡死。

**修复**：`SEND OK` 收不到就返回错误。上层据此断开重连。

### 4.2 连续失败断开

连续 2 次发送失败就 `Disconnect()`，让上层的重连机制接管。
不要只在第一次失败时重试——卡死的栈不会自愈。

### 4.3 UDP 字节流重组

AT 模组把 UDP 当字节流上报，一次回调可能含多个包，也可能只有半个包。
不能按"一个回调 = 一个 datagram"解析，否则出现：

- `Audio payload length mismatch`
- `Invalid audio packet type`
- `wrong sequence`

一旦错位，后续整条音频流都解不出来（表现为第一轮之后就再没声音）。

修复：先做流式重组——按包头里的 `payload_len` 切出完整包再解码。
（WiFi/lwIP 后端是标准 datagram，不需要这层，应走直解。）

### 4.4 `CIPSTART` 回 `OK` 不等于链路就绪 ⚠️

**故障现象**：4G 下第一次唤醒「有文字没声音」，语音让它退出、再唤醒就正常。

**根因**：`AT+CIPSTART` 回的 `OK` 只表示**命令被接受**；模组真正建好 socket 后
会再发一条 `<id>, CONNECT OK`。在这两条之间发任何数据，一律收到
`+CME ERROR: 3`（operation not allowed）。

实测（每次新建 UDP 通道必现，固定 210ms 后）：
```
link 2 ready (UDP)                                    ← 代码在这里就放行了
SEND OK not received (32 bytes), captured='+CME ERROR: 3
                                          2, CONNECT OK'   ← 迟到 210ms
```
被拒的正是建连后**第一个包**（UDP 探测包 / NAT 打洞包）。
打洞没出去 → 4G NAT 表项建不起来 → 服务端下行首包被丢 → 没声音。

而 UDP 通道会复用，只有新建通道后的第一个包会撞上这个窗口 ——
所以现象是「只错第一次，退出再唤醒就好」。

**修复**：`CIPSTART` 成功后用 raw capture 等 `CONNECT OK`，最多 500ms
（实测通常 50~200ms 就到）。等不到也继续（乐观），避免某些模组固件
不发这条 URC 时把连接卡死。

比原来 1.2 秒的 `CIPSTATUS` 轮询便宜得多，也不像「CIPSTART 回 OK 就认为成功」
那样漏掉就绪状态。

> **教训**：AT 模组里凡是 `CIPSTART`/`CIPSEND` 这类异步命令，
> `OK` 只代表被接受，真正的结果在后续 URC 里。判断「就绪」要看 URC。

### 4.5 快发模式（`CIPQSEND=1`）会丢

**故障现象**：说得越久越卡；日志出现 `captured='> '`。

**根因**：`CIPQSEND=1` 通常只在模组初始化时设一次。模组中途复位（4G 重连 /
掉电 / 收到 `+CME ERROR` 后状态回退）会退回**标准模式**，而代码不知道，
仍按快发模式处理。

而且 `'>'`（标准模式提示符）和 `DATA ACCEPT`（快发模式确认）语义完全不同：

| 提示符 | 含义 | 是否已确认发送 |
|---|---|---|
| `DATA ACCEPT` | 快发模式，模块已接收 | ✅ 是，不用等 `SEND OK` |
| `'>'` | 标准模式「请发数据」 | ❌ 不是，发完**必须**等 `SEND OK` |

把两者混为一谈 = 标准模式下数据还没发完就返回成功。

**修复**：
1. 区分两种提示符，`'>'` 时照常走 `SEND OK` 轮询
2. 检测到 `'>'` 就置标志，这一包发完后重设 `AT+CIPQSEND=1`
3. **重设必须在释放 `IoMutex` 之后** —— `Send()` 内部持着锁，
   锁内再调 `SendCommand()` 会自我死锁

不恢复的后果：后续每包都走慢速路径（等 `SEND OK`），单包从 ~25ms 变成 ~140ms，
上行 16 包/s 压不住，队列贴满开始丢包。

### 4.6 UDP 不必试 `CIPRXGET=3`

`CIPRXGET=3` 是 HEX 读（二进制 → ASCII 十六进制）。UDP 用 `CIPRXGET=2`
本来就能拿到原始字节、二进制安全，不需要 HEX。

而且这个探测本身有害：它是接收任务建连后的**第一个动作**，模组拒绝后状态
需要时间恢复，会连累紧接着的第一个发送（详见 4.4）。

**修复**：`ReadOnce()` 里 UDP 直接跳过 mode 3；TCP/SSL 保持原逻辑。

### 4.7 pong 与音频共用通道（应用层要注意）

这条不在这份组件里，但和 UDP 后端强相关：

`pong` 包（固定 32 字节）和音频走**同一条 UDP 通道**。如果应用层的流式重组
用「逐字节找包头」的方式做失步恢复，pong 内部任意一个 `0x01` 字节都会被误判
成包头，把紧跟的两字节当成 `payload_len`，切出长度荒谬的假包
（实测 490 / 3501 字节），`offset += total` 一次吞掉几百字节真实音频
→ 整条流错位 → 10 秒收不到可用音频 → 上层兜底强制退出。

**修复**：重组时必须显式识别 `0x03`（pong）并**整段跳过 32 字节**，
不让它掉进逐字节扫描。

> **通用教训**：只要通道里可能混入另一种固定长度的包（pong、控制帧），
> 就必须显式分流。逐字节扫的风险不是「丢一个包」，而是「一次吞几百字节、
> 整条流错位」。

## 5. 已知的上游差异

| 上游版本 | 对 Air780E 的影响 |
|---|---|
| 3.7.6 | 最初移植基线 |
| 3.8.0 | 新增 `OnPing()` / `SendPong()`（WebSocket），Air780E 后端需同步 |
| 3.8.3 | 当前基线。`at_uart.h/.cc` 与 3.7.6 完全一致，补丁可直接叠加 |

## 6. 待改进

- [ ] **模组健康检查**：`s_mux_ready`（CIPMUX）、`CIPQSEND`、`CIPRXGET`、`CIPSSL`
      都是一次性全局状态，模组中途复位后会集体失配。4.5 只修了 `CIPQSEND`
      这一个。需要统一的「检测到连续异常 → 重设整套 AT 状态」的自愈流程。
- [ ] 自动化脚本：上游新版本下载后自动跑补丁校验
- [ ] CI：至少做一次 `idf.py build` 验证（当前为人工验证）
- [ ] 补充 `Air780E` 与 `Air780EPV/EC` 等衍生型号的兼容性测试
