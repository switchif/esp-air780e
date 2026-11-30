#include "air780e_tcp.h"

#include <algorithm>
#include <vector>

#include <esp_log.h>

#define TAG "Air780eTcp"

bool Air780eTcp::s_mux_ready = false;
/* 连续建连失败计数：模块偶尔会卡在一个说不清的中间状态，重试也连不上，
 * 攒够两次就做一次完整 CIP 栈复位自愈。 */
static int s_connect_fail_count = 0;

namespace {
constexpr size_t kMaxReadChunk = 1024;

/* 确保 PDP 承载已激活（拿到了本地 IP）。
 *
 * Air780E 上电后通常会自动激活，但有两种情况会把它弄丢：
 *   1. 长时间空闲后运营商回收承载；
 *   2. 我们自己做过的 AT+CIPSHUT（它会顺带清掉 PDP）。
 * 一旦丢失，CIPSTATUS 会停在 "STATE: IP STATUS"（只有附着、没有 IP），
 * 此时任何 CIPSTART 都必然超时，表现就是 MQTT 一直在重连、屏幕显示断网。
 */
bool EnsurePdpActivated(std::shared_ptr<AtUart> uart) {
    auto has_ip = [&uart]() {
        uart->StartRawCapture();
        static_cast<void>(uart->SendCommand("AT+CIPSTATUS", 2000));
        vTaskDelay(pdMS_TO_TICKS(200));
        std::string state = uart->TakeRawCapture();
        return state.find("IP CONFIG") != std::string::npos;
    };

    if (has_ip()) {
        return true;
    }

    ESP_LOGW(TAG, "PDP not active, reactivating (CGATT/CSTT/CIICR)");
    static_cast<void>(uart->SendCommand("AT+CGATT=1", 8000));
    static_cast<void>(uart->SendCommand("AT+CSTT=\"\",\"\",\"\"", 5000));

    /* CIICR 会失败在两种情况：刚 CIPSHUT 完模块还没重新附着、信号弱。
     * 重试两次，不要一次失败就放弃——放弃后上层会认为网络断了。 */
    bool ciicr_ok = false;
    for (int i = 0; i < 3 && !ciicr_ok; i++) {
        if (i > 0) {
            vTaskDelay(pdMS_TO_TICKS(1500));
            static_cast<void>(uart->SendCommand("AT+CGATT=1", 8000));
        }
        ciicr_ok = static_cast<bool>(uart->SendCommand("AT+CIICR", 10000));
        if (!ciicr_ok) {
            ESP_LOGW(TAG, "AT+CIICR failed (attempt %d)", i + 1);
        }
    }
    if (!ciicr_ok) {
        ESP_LOGE(TAG, "PDP activation failed: CIICR never succeeded");
        return false;
    }

    /* CIICR 之后拿 IP 需要一点时间，轮询 AT+CIFSR 直到出现点分地址。
     * 总时长控制在 10 秒内：MQTT 重连时这个方法会被反复调用，不能长时间阻塞。 */
    for (int i = 0; i < 8; i++) {
        uart->StartRawCapture();
        static_cast<void>(uart->SendCommand("AT+CIFSR", 1200));
        vTaskDelay(pdMS_TO_TICKS(150));
        std::string ip = uart->TakeRawCapture();
        if (ip.find("ERROR") == std::string::npos && ip.find('.') != std::string::npos) {
            ESP_LOGI(TAG, "PDP activated, local IP: %s", ip.c_str());
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(400));
    }
    ESP_LOGE(TAG, "PDP activation failed (no IP)");
    return false;
}
}  // namespace

Air780eTcp::Air780eTcp(std::shared_ptr<AtUart> at_uart, bool use_ssl, bool udp, int link_id)
    : at_uart_(at_uart), use_ssl_(use_ssl), udp_(udp), link_id_(link_id) {
    event_group_handle_ = xEventGroupCreate();

    urc_callback_it_ = at_uart_->RegisterUrcCallback(
        [this](const std::string& command, const std::vector<AtArgumentValue>& arguments) {
            /* DMA 缓冲溢出：这段时间收到的数据已经丢了，连接状态不可信。
             *
             * 这个回调跑在 **AT 事件任务**里，所以绝不能在这里发 AT 命令 ——
             * Disconnect() 会发 AT+CIPCLOSE 然后等自己的应答，等于自己等自己，
             * 直到超时才返回，把整个 AT 栈（含所有 in-flight 命令）堵死一次。
             *
             * 只标记 broken + 上层回调，真正的关闭留给下一次 Disconnect()/Connect()。
             * 这是 esp-ml307 3.8.0 给 ML307/EC801E 的修法，Air780E 后端是我们自己的，照搬。 */
            if (command == "FIFO_OVERFLOW") {
                ESP_LOGW(TAG, "DMA FIFO overflow on link %d, marking broken", link_id_);
                xEventGroupSetBits(event_group_handle_, AIR780E_TCP_ERROR);
                if (connected_.exchange(false) && disconnect_callback_) {
                    disconnect_callback_();
                }
                return;
            }
            if (command != "CIPRXGET" || arguments.empty()) {
                return;
            }
            int mode = arguments[0].int_value;

            /* 单链接：+CIPRXGET:1 / +CIPRXGET:2,<cnlen>,<rlen>
             * 多链接：+CIPRXGET:1,<id> / +CIPRXGET:2,<id>,<cnlen>,<rlen> */
            if (mode == 1) {
                if (arguments.size() >= 2 && arguments[1].int_value != link_id_) {
                    return;
                }
                xEventGroupSetBits(event_group_handle_, AIR780E_TCP_RX_PENDING);
            } else if (mode == 2 || mode == 3) {
                if (arguments.size() >= 4) {
                    if (arguments[1].int_value != link_id_) {
                        return;
                    }
                    pending_rlen_ = arguments[2].int_value;  /* <cnlen> */
                } else if (arguments.size() == 3) {
                    pending_rlen_ = arguments[1].int_value;
                }
            }
        });
}

Air780eTcp::~Air780eTcp() {
    Disconnect();
    at_uart_->UnregisterUrcCallback(urc_callback_it_);
    if (event_group_handle_) {
        vEventGroupDelete(event_group_handle_);
        event_group_handle_ = nullptr;
    }
}

NetworkResult<> Air780eTcp::Connect(const std::string& host, int port) {
    if (connected_) {
        Disconnect();
    }
    xEventGroupClearBits(event_group_handle_,
                         AIR780E_TCP_CONNECTED | AIR780E_TCP_ERROR | AIR780E_TCP_RX_PENDING);

    /* 多链接模式：MQTT 和 UDP 要同时存在，必须 CIPMUX=1。
     * CIPMUX 只能在所有连接都关闭时切换，所以只在进程内第一次建连时设置。
     *
     * 这里刻意**不做每次建连的状态体检**（不查 AT+CIPMUX? / AT+CIPSTATUS）：
     * 实测有活动连接、URC 频繁时，这两条查询的响应会被干扰，误判一次就会触发
     * CIPSHUT，把好端端的 MQTT 连接砍断——表现就是"连上十几秒后自己断、消息发不出去"。
     * 策略改成乐观执行：先正常建连，真失败了再走修复流程。 */
    if (!s_mux_ready) {
        AtResult mux = at_uart_->SendCommand("AT+CIPMUX=1", 5000);
        if (!mux) {
            /* 典型是刚跑完 AT+HTTP，CIP 栈被 SAPBR 锁住。
             * 先用最轻的手段：释放 SAPBR 后重试 CIPMUX —— PDP/CIP 上下文不会被拆，
             * 已经建好的连接有机会保住。只有仍然失败才 CIPSHUT 整栈复位，
             * 那是重量级操作：实测会让所有连接掉线，加上 MQTT+TLS 重连约 6 秒，
             * 这段时间里用户一说话就会「等待响应超时」。 */
            ESP_LOGW(TAG, "CIPMUX=1 rejected, try releasing SAPBR first");
            static_cast<void>(at_uart_->SendCommand("AT+SAPBR=0,1", 2000));
            vTaskDelay(pdMS_TO_TICKS(300));
            mux = at_uart_->SendCommand("AT+CIPMUX=1", 5000);
            if (!mux) {
                ESP_LOGW(TAG, "CIPMUX=1 still rejected, reset TCPIP stack");
                static_cast<void>(at_uart_->SendCommand("AT+CIPSHUT", 3000));
                vTaskDelay(pdMS_TO_TICKS(800));
                mux = at_uart_->SendCommand("AT+CIPMUX=1", 5000);
            }
        }
        s_mux_ready = static_cast<bool>(mux);
        if (s_mux_ready) {
            ESP_LOGI(TAG, "CIPMUX=1 ready (multi-link)");
        } else {
            ESP_LOGE(TAG, "CIPMUX=1 failed, continue anyway");
        }
    }

    static_cast<void>(at_uart_->SendCommand("AT+CIPCLOSE=" + std::to_string(link_id_), 2000));

    if (use_ssl_ && !udp_) {
        /* CIPSSL 必须在 CIPSTART 之前打开；seclevel=0 表示不校验证书 */
        static_cast<void>(at_uart_->SendCommand("AT+CIPSSL=1"));
        static_cast<void>(at_uart_->SendCommand("AT+SSLCFG=\"seclevel\",1,0"));
        static_cast<void>(at_uart_->SendCommand("AT+SSLCFG=\"sslversion\",1,4"));
    } else if (!udp_) {
        static_cast<void>(at_uart_->SendCommand("AT+CIPSSL=0"));
    }

    /* 手动收数据模式（5 = 每次来数据都上报 URC） */
    static_cast<void>(at_uart_->SendCommand("AT+CIPRXGET=5", 2000));

    std::string command = std::string("AT+CIPSTART=") + std::to_string(link_id_) + ",\"" +
                          (udp_ ? "UDP" : "TCP") + "\",\"" + host + "\"," + std::to_string(port);
    ESP_LOGI(TAG, "connect link %d: %s:%d (%s, ssl=%d)", link_id_, host.c_str(), port,
             udp_ ? "UDP" : "TCP", (int)use_ssl_);

    AtResult start_result = std::unexpected(AtError{});
    for (int attempt = 1; attempt <= 4; attempt++) {
        start_result = at_uart_->SendCommand(command, AIR780E_CONNECT_TIMEOUT_MS);
        if (start_result) {
            break;
        }
        ESP_LOGW(TAG, "CIPSTART attempt %d failed (cme %d)", attempt, start_result.error().cme);
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
    if (!start_result) {
        ESP_LOGE(TAG, "CIPSTART failed: %s", start_result.error().ToString().c_str());
        /* 到这里说明命令级就失败了，多半是 PDP 被回收或 CIP 栈状态不同步。
         * 直接做一次完整修复，让上层下一次重连就能成功，而不是一直空转重试。 */
        if (++s_connect_fail_count >= 1) {
            s_connect_fail_count = 0;
            ESP_LOGW(TAG, "repairing CIP stack (CIPSHUT + PDP)");
            static_cast<void>(at_uart_->SendCommand("AT+CIPSHUT", 3000));
            static_cast<void>(at_uart_->SendCommand("AT+SAPBR=0,1", 1000));
            vTaskDelay(pdMS_TO_TICKS(1000));
            s_mux_ready = false;              /* 下次重建 CIPMUX */
            EnsurePdpActivated(at_uart_);     /* 顺带把 PDP 拉起来 */
        }
        return Fail(start_result.error().ToNetworkError());
    }

    /* UDP 是无连接协议：CIPSTART 回 OK 就表示远端地址已记录，模块内部没有握手过程，
     * 链路表里也**不会**出现 "CONNECTED"（只会停在 UDP/INITIAL）。
     *
     * 这里曾经轮询 6 次 AT+CIPSTATUS（每次还固定 vTaskDelay 200ms）去抓
     * "CONNECT FAIL"，累计平白多花 1.2 秒 —— 实测「4G 唤醒比 WiFi 慢」的
     * 主要开销就在这里（每次唤醒都要重建 UDP 通道，服务器端口还会变，
     * 无法复用旧连接）。
     *
     * 现在直接认为成功：DNS 解析失败或地址非法会让 CIPSTART 本身返回 ERROR，
     * 上面已经由 AtResult 判定并走了修复流程，不需要再逐条查链路表。
     * 真是坏的，第一次发包/收包时也会暴露出来，并触发重连。 */
    if (udp_) {
        /* 【必须确认模组真的就绪，不能只看 CIPSTART 的 OK】
         *
         * AT+CIPSTART 回 OK 只表示"命令被接受"；模组真正建好 socket 后
         * 会再发一条 "<id>, CONNECT OK"。这两个事件之间有一个窗口，
         * 在窗口内发任何数据都会被 +CME ERROR: 3（operation not allowed）拒掉。
         *
         * 实测铁证（4g_unstable2.log / verify_pinhole.log，每次新建 UDP 通道必现）：
         *   89328  link 2 ready (UDP)
         *   89538  SEND OK not received (32 bytes), captured='+CME ERROR: 3
         *                                                     2, CONNECT OK'   ← 迟到 210ms
         * 被拒的正是建连后第一个包（UDP 探测 / NAT 打洞包），
         * 后果就是「首次唤醒有文字没声音，退出再唤醒就好」。
         *
         * 这里等这条 URC，最多 500ms（实测通常 50~200ms 就到）。
         * 比原来 1.2 秒的 CIPSTATUS 轮询快得多，也不像"直接认为成功"那样漏掉就绪状态。
         * 等不到也继续（乐观）：不能因为某版模组固件不发这条 URC 就卡死连接。 */
        at_uart_->StartRawCapture();
        bool link_up = false;
        for (int i = 0; i < 10; i++) {
            if (at_uart_->PeekRawCapture().find("CONNECT OK") != std::string::npos) {
                link_up = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        at_uart_->StopRawCapture();
        connected_ = true;
        s_connect_fail_count = 0;
        if (link_up) {
            ESP_LOGI(TAG, "link %d ready (UDP)", link_id_);
        } else {
            ESP_LOGW(TAG, "link %d: CONNECT OK not seen in 500ms, continue optimistically",
                     link_id_);
        }
        StartRxTask();
        return {};
    }

    /* TCP：CIPSTART 先回 OK，真正的连接结果稍后出现，用 CIPSTATUS 轮询确认。
     * 多链接模式下 CIPSTATUS 返回 6 行链路表（C: 0,0,"TCP",...,"CONNECTING"），
     * GetResponse() 只保留最后一行，所以这里用原始捕获拿整段文本再搜。 */
    std::string last_state;
    for (int i = 0; i < 40; i++) {
        at_uart_->StartRawCapture();
        bool cmd_ok = static_cast<bool>(at_uart_->SendCommand("AT+CIPSTATUS", 3000));
        /* CIPSTATUS 先回 OK，链路状态表是之后几行才到的，要等一下再取 */
        vTaskDelay(pdMS_TO_TICKS(300));
        std::string state = at_uart_->TakeRawCapture();
        last_state = state;
        if (cmd_ok) {
            /* 单链接回 "STATE: CONNECT OK"，多链接的链路表里状态字是 "CONNECTED" */
            if (state.find("CONNECT OK") != std::string::npos ||
                state.find("\"CONNECTED\"") != std::string::npos ||
                state.find("ALREADY CONNECT") != std::string::npos) {
                connected_ = true;
                s_connect_fail_count = 0;
                ESP_LOGI(TAG, "link %d connected", link_id_);
                StartRxTask();
                return {};
            }
            if (state.find("\"CONNECTFAIL\"") != std::string::npos ||
                state.find("CONNECT FAIL") != std::string::npos ||
                state.find("IP ERROR") != std::string::npos) {
                ESP_LOGE(TAG, "link %d connect failed", link_id_);
                static_cast<void>(
                    at_uart_->SendCommand("AT+CIPCLOSE=" + std::to_string(link_id_), 2000));
                return Fail(NetworkError::ConnectFailed());
            }
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    ESP_LOGE(TAG, "link %d connect timeout to %s:%d", link_id_, host.c_str(), port);
    if (!last_state.empty()) {
        /* CIPSTATUS 是多行链路表，压成一行才看得清 */
        std::string flat = last_state;
        for (auto& ch : flat) {
            if (ch == '\r' || ch == '\n') {
                ch = ' ';
            }
        }
        ESP_LOGE(TAG, "link %d last CIPSTATUS: %s", link_id_, flat.c_str());
    }

    /* 连续两次连不上，说明模块卡在某种中间状态，做一次完整复位自愈 */
    if (++s_connect_fail_count >= 2) {
        ESP_LOGW(TAG, "connect failed %d times in a row, reset CIP stack",
                 s_connect_fail_count);
        s_connect_fail_count = 0;
        static_cast<void>(at_uart_->SendCommand("AT+CIPCLOSE=" + std::to_string(link_id_), 2000));
        static_cast<void>(at_uart_->SendCommand("AT+CIPSHUT", 3000));
        static_cast<void>(at_uart_->SendCommand("AT+SAPBR=0,1", 1000));
        vTaskDelay(pdMS_TO_TICKS(1000));
        s_mux_ready = false;  /* 强制下次重建 CIPMUX + PDP */
    } else {
        static_cast<void>(at_uart_->SendCommand("AT+CIPCLOSE=" + std::to_string(link_id_), 2000));
    }
    return Fail(NetworkError::Timeout());
}

void Air780eTcp::Disconnect() {
    bool was_connected = connected_;
    connected_ = false;
    StopRxTask();

    if (was_connected) {
        static_cast<void>(at_uart_->SendCommand("AT+CIPCLOSE=" + std::to_string(link_id_), 2000));
        if (disconnect_callback_) {
            disconnect_callback_();
        }
    }
}

int Air780eTcp::Send(const std::string& data) {
    if (!connected_) {
        ESP_LOGE(TAG, "link %d not connected", link_id_);
        return -1;
    }

    size_t total_sent = 0;
    /* 本次发送如果撞见标准模式提示符（'>'），说明模组把 CIPQSEND=1 丢了
     * （中途复位 / 掉电 / 收到 +CME ERROR 后状态回退都会这样）。
     * 发完这一包后必须重设，否则后面每一包都走慢速路径：
     *   · 标准模式要等 SEND OK，单包从 ~25ms 变成 ~140ms
     *   · '>' 没有换行，在共享 AtUart 下同步点脆弱（实测 captured='> ' 超时）
     * 这里只置标志，重设放在 while 外——Send 内部持着 IoMutex，
     * 在锁内再调 SendCommand 会自我死锁。 */
    bool need_restore_quick_send = false;
    while (total_sent < data.size()) {
        size_t chunk = std::min(data.size() - total_sent, (size_t)AIR780E_MAX_PACKET);
        std::string command = "AT+CIPSEND=" + std::to_string(link_id_) + "," + std::to_string(chunk);

        /* 整段发送与接收任务的 CIPRXGET 串行化：两边都读写 AtUart 的响应/捕获缓冲，
         * 不互斥会出现 "SEND OK not received" 和数据丢失。 */
        std::lock_guard<std::mutex> send_lock(at_uart_->IoMutex());

        /* 必须在发数据**之前**就打开捕获：模块回 "SEND OK" 往往比
         * SendCommandWithRawData() 返回还早（发完最后字节就出），
         * 若返回后才开捕获，这条 SEND OK 已经被解析掉了，只能空等到超时。 */
        at_uart_->StartRawCapture();

        /* 快发模式（CIPQSEND=1）下，模块收到 AT+CIPSEND 后立即回
         * "DATA ACCEPT:<id>,<len>" —— 这是带 \r\n 的完整行，raw capture 能可靠
         * 捕获；不像标准模式的 '>' 提示符没有换行、在共享 AtUart 下同步点脆弱，
         * 只能靠固定 100ms 延时盲等。
         *
         * 改成事件驱动等待：通常 5~15ms 就能拿到 DATA ACCEPT，单包耗时从
         * ~140ms 降到 ~25ms，上行 16 包/s 终于能被消化，队列不再贴满丢包。
         *
         * 兜底：100ms 内等不到（模块固件差异 / 快发未启用）就直接发数据，
         * 走原来的 SEND OK 确认轮询；总耗时与原版固定 100ms 盲等一致。 */
        std::string line = command + "\r\n";
        if (!at_uart_->SendRawData(line.data(), line.size())) {
            at_uart_->StopRawCapture();
            ESP_LOGE(TAG, "link %d CIPSEND command send failed", link_id_);
            Disconnect();
            return -1;
        }

        bool prompt_seen = false;
        /* 区分两种提示符，语义完全不同：
         *   DATA ACCEPT  → 快发模式（CIPQSEND=1），它就是接收确认，不用再等 SEND OK
         *   '>'          → 标准模式，只是"请发数据"，发完还得等 SEND OK
         * 原来两者混为一谈，见到 '>' 也当成功直接返回，等于把没发完的数据
         * 当成发出去了。 */
        bool standard_prompt = false;
        for (int i = 0; i < 20; i++) {
            vTaskDelay(pdMS_TO_TICKS(5));
            /* 全程只读快照，raw_capture_ 从 StartRawCapture() 到 StopRawCapture()
             * 一直为 true。旧实现每 5ms 用 TakeRawCapture() 关一次捕获再重开，
             * ParseResponse 是独立任务且不受串口事务锁保护，那些微小空窗会把
             * DATA ACCEPT / '>' 行当普通 AT 响应处理，污染 MQTT 的 CONNACK、
             * PUBLISH 解析（实测 body 出现 "state":"s 等 JSON 片段，会话起不来）。 */
            std::string resp = at_uart_->PeekRawCapture();
            if (resp.find("DATA ACCEPT") != std::string::npos) {
                prompt_seen = true;
                break;
            }
            if (resp.find('>') != std::string::npos) {
                prompt_seen = true;
                standard_prompt = true;
                need_restore_quick_send = true;
                break;
            }
            if (resp.find("ERROR") != std::string::npos) {
                break;
            }
        }
        /* 等不到 DATA ACCEPT 时不再额外延时：上面已经轮询了 100ms，
         * 与原版固定 100ms 盲等完全等价；接着直接发数据并走原确认轮询，
         * 最坏情况耗时与原版一致，不会更慢。 */
        if (!at_uart_->SendRawData(data.data() + total_sent, chunk)) {
            at_uart_->StopRawCapture();
            ESP_LOGE(TAG, "link %d CIPSEND data send failed", link_id_);
            Disconnect();
            return -1;
        }

        bool send_ok = false;
        if (prompt_seen && !standard_prompt) {
            /* 快发模式下 DATA ACCEPT 就是模块的接收确认，不再等 SEND OK
             * （模块在快发模式不发它）。短等一下让残余响应落进捕获区，
             * 最后由本次的 StopRawCapture() 统一丢弃，全程只有一对开关。 */
            send_ok = true;
            vTaskDelay(pdMS_TO_TICKS(udp_ ? 8 : 20));
        } else {
            /* 兜底：标准模式的确认轮询（同样用只读 peek，不反复关捕获） */
            int max_polls = udp_ ? 5 : 20;
            for (int i = 0; i < max_polls; i++) {
                vTaskDelay(pdMS_TO_TICKS(udp_ ? 40 : 50));
                std::string resp = at_uart_->PeekRawCapture();
                if (resp.find("SEND OK") != std::string::npos ||
                    resp.find("DATA ACCEPT") != std::string::npos) {
                    send_ok = true;
                    break;
                }
                if (resp.find("SEND FAIL") != std::string::npos) {
                    break;
                }
            }
        }
        /* Stop 之前抓一次捕获快照：失败时用它区分三种原因，修法完全不同
         *   · 空          → 模块完全没回（链路被回收 / 串口 RX 挂了）
         *   · 只有残留    → 上一包的响应晚了，把这次的顶掉（时序问题）
         *   · 含 ERROR    → 模块明确拒绝（链路已关 / link id 失效）
         * 只在失败时抓，正常路径不拷贝字符串，不影响吞吐。 */
        std::string captured_on_fail;
        if (!send_ok) {
            captured_on_fail = at_uart_->PeekRawCapture();
        }
        at_uart_->StopRawCapture();

        if (!send_ok) {
            ESP_LOGW(TAG, "link %d SEND OK not received (%d bytes), captured='%.80s'", link_id_,
                     static_cast<int>(chunk), captured_on_fail.c_str());
            /* 【关键】SEND OK 没收到 = 这段数据很可能压根没进模块。
             * 原来这里继续往下跑到 `total_sent += chunk`，最终返回 data.size()，
             * 上层 Air780eMqtt::SendAll 检查 sent != size 时永远通过 →
             *   认为 PINGREQ/PUBLISH 发出去了，继续等 PINGRESP，永远等不到，
             *   也永远不会触发重连。
             * 实测表现：长跑 26 小时后，屏保一切正常（HTTP 走另一条链路），
             * 但每次对话都是「等待响应超时」，只有复位才能恢复。
             *
             * 现在直接返回「实际成功的字节数」（必然 < size），让上层看见失败。 */
            /* 连续失败说明不是偶发丢包，断开重连（PINGREQ 每 2 分钟一次，
             * 2 次即约 4 分钟；比原来 5 次/10 分钟恢复快得多）。 */
            if (++send_fail_streak_ >= 2) {
                send_fail_streak_ = 0;
                ESP_LOGE(TAG, "link %d 2 consecutive send failures, disconnect", link_id_);
                Disconnect();
                return -1;
            }
            return static_cast<int>(total_sent);
        }
        send_fail_streak_ = 0;
        total_sent += chunk;
    }
    /* 本次发送撞见过标准模式提示符（'>'）→ 快发模式丢了，重新打开。
     *
     * 放在 while 外有两个原因：
     * 1) IoMutex 已释放（send_lock 是循环内作用域），SendCommand 可以安全加锁；
     *    在锁内调用会自我死锁。
     * 2) 只有走到这里才说明所有 chunk 都发成功了（失败路径都提前 return），
     *    模组此刻已回到命令模式，发 AT+CIPQSEND 才是合法的。
     *
     * 不重设的后果：后续每包都要走标准模式慢速路径（等 SEND OK），
     * 上行 16 包/s 压不住，队列贴满开始丢包 —— 表现为语音越说越卡。 */
    if (need_restore_quick_send) {
        ESP_LOGW(TAG, "link %d: '>' standard prompt detected — CIPQSEND lost, restoring",
                 link_id_);
        static_cast<void>(at_uart_->SendCommand("AT+CIPQSEND=1", 2000));
    }
    return static_cast<int>(total_sent);
}

size_t Air780eTcp::ReadOnce(size_t max_len) {
    if (!connected_) {
        return 0;
    }

    const std::string id = std::to_string(link_id_);
    std::lock_guard<std::mutex> io_lock(at_uart_->IoMutex());

    /* SSL 链路上 CIPRXGET=3（HEX 读）会回 +CME ERROR: 3。原来每次读取都先试一遍，
     * 白白吃满 5 秒超时——而接收任务持有 io_mutex_，发送线程就被彻底堵死了
     * （表现就是音频发不出去、"发送失败"）。第一次失败后记住，之后只走 mode 2。
     *
     * 【UDP 直接跳过 mode 3，别试】
     * mode 3 是 HEX 读（二进制→ASCII 十六进制），UDP 的 mode 2 本来就返回原始
     * 字节、二进制安全，根本不需要 HEX。
     *
     * 更要紧的是时序：这段探测是接收任务在建连后做的**第一件事**。模组以
     * +CME ERROR: 3 拒绝它之后，状态需要时间恢复，而主任务几乎同时发出的
     * 第一个打洞包（NAT pinhole）就吃到同一个错误 ——
     *   560248  link 2 ready (UDP)
     *   560258  CIPRXGET=3 unsupported here, use mode 2
     *   560458  SEND OK not received (32 bytes), captured='+CME ERROR: 3'
     * 打洞包没出去 → 4G NAT 表项没建立 → 服务器下行的 TTS 首包被丢弃
     * → 「首次唤醒有文字没声音，退出再唤醒就正常」。
     *
     * 而 hex_unsupported_ 是实例成员：一旦置位就不再探测，所以只有**一个连接
     * 实例的第一次**会中招 —— 实测 6 分钟 10 次唤醒只出现 1 次，与现象吻合。 */
    if (!udp_ && !hex_unsupported_) {
        pending_rlen_ = -1;
        auto result =
            at_uart_->SendCommand("AT+CIPRXGET=3," + id + "," + std::to_string(max_len), 1500);
        if (!result) {
            hex_unsupported_ = true;
            ESP_LOGI(TAG, "link %d: CIPRXGET=3 unsupported here, use mode 2", link_id_);
        } else if (pending_rlen_ > 0) {
            std::string payload = at_uart_->GetResponse();
            size_t want_chars = static_cast<size_t>(pending_rlen_) * 2;
            if (payload.size() > want_chars) {
                payload.resize(want_chars);
            }
            std::string bin = at_uart_->DecodeHex(payload);
            if (!bin.empty() && stream_callback_) {
                stream_callback_(bin);
            }
            return bin.size();
        } else {
            return 0;
        }
    }

    /* mode 2：读原始字节。SendCommandWithCapture 是原子的「开捕获→发命令→取捕获」，
     * 并且 AtUart 会按 +CIPRXGET: 2 控制行声明的 cnlen **按字节**精确提取，
     * +CSQ / HTTP JSON / 其它 URC 都不再混入。所以这里拿到的就是纯网络数据，
     * 不需要再靠「取尾部 want 字节」去猜哪一段才是真数据。 */
    std::string raw;
    auto result2 = at_uart_->SendCommandWithCapture(
        "AT+CIPRXGET=2," + id + "," + std::to_string(max_len), 1500, raw);
    if (!result2 || raw.empty()) {
        return 0;
    }

    /* 这里**不再**用 pending_rlen_ 校验/裁剪长度。
     *
     * SendCommandWithCapture 内部已按 "+CIPRXGET: 2,...,<cnlen>" 里的 cnlen
     * 按字节精确搬运，captured 的长度就是 cnlen，天然正确。
     * 而 pending_rlen_ 是 URC 回调在另一个任务里异步写入的，与本次请求并不
     * 严格配对：URC 稍晚到达、或模块偶发回单链接格式（3 个参数、没有 link id
     * 可过滤）时，它可能还是上一帧的值。用错误的 want 去 resize 会把真实的
     * MQTT 字节切掉，TCP 字节流一旦缺字节就永久错位 —— 实测表现为偶发
     * "CONNACK refused"，body 里带着 ",2\r\n" 这种 +CIPRXGET 控制行残留。 */
    if (stream_callback_) {
        /* 抽样打印，确认下行数据真的收到了（每 ~30 包一条，避免刷屏） */
        static int rx_log_counter = 0;
        if (++rx_log_counter % 30 == 1) {
            ESP_LOGI(TAG, "link %d rx %d bytes", link_id_, static_cast<int>(raw.size()));
        }
        stream_callback_(raw);
    }
    return raw.size();
}

void Air780eTcp::StartRxTask() {
    if (rx_task_ != nullptr) {
        return;
    }
    running_ = true;
    if (xTaskCreate(RxTaskEntry, "air780e_rx", 4096, this, 6, &rx_task_) != pdPASS) {
        ESP_LOGE(TAG, "create rx task failed");
        running_ = false;
        rx_task_ = nullptr;
    }
}

void Air780eTcp::StopRxTask() {
    running_ = false;
    if (rx_task_ != nullptr && rx_task_ != xTaskGetCurrentTaskHandle()) {
        vTaskDelay(pdMS_TO_TICKS(100));
        rx_task_ = nullptr;
    }
}

void Air780eTcp::RxTaskEntry(void *arg) {
    static_cast<Air780eTcp *>(arg)->RxLoop();
}

void Air780eTcp::RxLoop() {
    while (running_) {
        for (int i = 0; i < 16; i++) {
            if (!connected_) {
                break;
            }
            if (ReadOnce(kMaxReadChunk) == 0) {
                break;
            }
        }
        /* 轮询间隔别太密：每次 ReadOnce 都会占用 io_mutex_，空轮询太频繁会挤掉发送。
         * 音频 URC(+CIPRXGET:1) 到达时会立刻唤醒本任务，所以这里只是兜底。 */
        xEventGroupWaitBits(event_group_handle_, AIR780E_TCP_RX_PENDING, pdTRUE, pdFALSE,
                            pdMS_TO_TICKS(300));
        if (!connected_) {
            break;
        }
    }
    rx_task_ = nullptr;
    vTaskDelete(NULL);
}
