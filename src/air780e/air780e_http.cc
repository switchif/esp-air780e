#include "air780e_http.h"

#include <algorithm>
#include <array>
#include <vector>

#include <esp_log.h>

#define TAG "Air780eHttp"

/* HTTP 分块读取诊断：打印每块的 offset / 请求长度 / 实际拿到长度。
 * 排查「音乐播一会儿就停」时置 1，交付改回 0。 */
#define HTTP_READ_DEBUG 0

/* 单次 HTTPREAD 的最大字节数。模块手册给的上限是 3356；
 * 验证分块逻辑时临时改小（如 256）就能让任何响应都走多块路径。 */
#ifndef HTTP_READ_CHUNK
#define HTTP_READ_CHUNK 3356
#endif

namespace {

/* "https://host/path" -> ssl=true, "host/path" */
bool ParseUrl(const std::string& url, bool& ssl, std::string& host_path) {
    if (url.rfind("https://", 0) == 0) {
        ssl = true;
        host_path = url.substr(8);
    } else if (url.rfind("http://", 0) == 0) {
        ssl = false;
        host_path = url.substr(7);
    } else {
        ssl = false;
        host_path = url;
    }
    return !host_path.empty();
}

}  // namespace

Air780eHttp::Air780eHttp(std::shared_ptr<AtUart> at_uart) : at_uart_(std::move(at_uart)) {
    event_group_ = xEventGroupCreate();
    urc_callback_it_ = at_uart_->RegisterUrcCallback(
        [this](const std::string& command, const std::vector<AtArgumentValue>& arguments) {
            /* DMA 缓冲溢出：HTTP 的应答体可能残缺。同样不能在这里发 AT 命令，
             * 只把本次请求标记失败，让调用方按失败处理（会走重试/回退逻辑）。 */
            if (command == "FIFO_OVERFLOW") {
                ESP_LOGW(TAG, "DMA FIFO overflow during HTTP, marking request failed");
                status_code_ = -1;
                body_len_ = 0;
                xEventGroupSetBits(event_group_, AIR780E_HTTP_DONE);
                return;
            }
            if (command == "HTTPACTION" && arguments.size() >= 3) {
                /* +HTTPACTION:<method>,<status>,<data_len> */
                status_code_ = arguments[1].int_value;
                body_len_ = arguments[2].int_value;
                xEventGroupSetBits(event_group_, AIR780E_HTTP_DONE);
            }
        });
}

Air780eHttp::~Air780eHttp() {
    Close();
    at_uart_->UnregisterUrcCallback(urc_callback_it_);
    if (event_group_ != nullptr) {
        vEventGroupDelete(event_group_);
        event_group_ = nullptr;
    }
}

void Air780eHttp::SetTimeout(int timeout_ms) {
    timeout_ms_ = timeout_ms > 0 ? timeout_ms : 30000;
}

void Air780eHttp::SetHeader(const std::string& key, const std::string& value) {
    headers_[key] = value;
}

void Air780eHttp::SetContent(std::string&& content) {
    content_ = std::move(content);
}

NetworkResult<> Air780eHttp::Open(const std::string& method, const std::string& url) {
    bool ssl = false;
    std::string host_path;
    if (!ParseUrl(url, ssl, host_path)) {
        return Fail(NetworkError::InvalidArgument());
    }

    body_.clear();
    read_offset_ = 0;
    body_offset_ = 0;
    status_code_ = 0;
    body_len_ = 0;

    /* 清掉上一次可能残留的 HTTP 会话。ESP32 复位时 4G 模块没断电，上次的
     * HTTP 服务可能残留。注意 HTTPTERM 在服务未初始化时会回 CME error 3（正常，
     * 首次 HTTP 请求必然如此），所以不当作错误、不打日志。
     *
     * 重试 3 次、每次间隔 500ms 的意义不只是清理：实测网络刚连上就立刻发 HTTP，
     * HTTPINIT 会因 SAPBR/PDP 承载未就绪直接回 ERROR（140ms 就失败）；这段约
     * 1.5 秒的间隔给了承载就绪时间，加上后面的 CGATT 轮询，连续多次启动全成功。 */
    for (int i = 0; i < 3; i++) {
        if (at_uart_->SendCommand("AT+HTTPTERM", 3000)) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    initialized_ = false;

    /* 确保 PDP 真正附着：SAPBR 依赖底层 PDP 附着，否则激活失败、HTTP 超时。
     * CGATT=1 只是「请求附着」，附着是异步的 —— 只发不查会立即返回，PDP 其实
     * 还没就绪（之前只发 CGATT=1 的方案就是这么失败的）。这里轮询 AT+CGATT?
     * 确认真正附着，最多约 10 秒；已附着时第一次就命中，不增加延迟。
     * 注意：+CGATT 会被当作 URC，GetResponse()/SendCommandWithCapture 都拿不到
     * （后者会设 binary_capture_，+ 行不进 raw_buffer_）。必须用纯 StartRawCapture
     * + SendCommand + TakeRawCapture 读整段，才能搜到 "+CGATT: 1"。 */
    {
        bool pdp_attached = false;
        for (int i = 0; i < 10; i++) {
            static_cast<void>(at_uart_->SendCommand("AT+CGATT=1", 3000));
            at_uart_->StartRawCapture();
            static_cast<void>(at_uart_->SendCommand("AT+CGATT?", 2000));
            vTaskDelay(pdMS_TO_TICKS(100));
            std::string resp = at_uart_->TakeRawCapture();
            if (resp.find("+CGATT: 1") != std::string::npos) {
                pdp_attached = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        if (!pdp_attached) {
            ESP_LOGW(TAG, "PDP not attached after wait, HTTP may fail");
        }
    }

    /* HTTP 走的是 SAPBR 承载，先把 PDP 上下文激活（已激活时会回 ERROR，忽略） */
    auto sapbr_contype = at_uart_->SendCommand("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"", 3000);
    auto sapbr_apn = at_uart_->SendCommand("AT+SAPBR=3,1,\"APN\",\"\"", 3000);
    auto sapbr_open = at_uart_->SendCommand("AT+SAPBR=1,1", 15000);
    /* 诊断：SAPBR 激活是否成功、有没有拿到 IP。
     * 这条链路一旦失败（比如被 MQTT 的 CIPMUX 占用），HTTPACTION 会静默挂到超时。 */
    {
        std::string sapbr_status;
        static_cast<void>(at_uart_->SendCommandWithCapture("AT+SAPBR=2,1", 3000, sapbr_status));
        bool has_ip = sapbr_status.find("0.0.0.0") == std::string::npos &&
                      sapbr_status.find("10.") != std::string::npos;
        ESP_LOGW(TAG, "SAPBR contype=%d apn=%d activate=%d ip=%d",
                 static_cast<int>(static_cast<bool>(sapbr_contype)),
                 static_cast<int>(static_cast<bool>(sapbr_apn)),
                 static_cast<int>(static_cast<bool>(sapbr_open)), static_cast<int>(has_ip));
    }

    /* HTTPINIT 之前必须发一次 HTTPSSL。实测 V1183 上删掉这条命令，后面的
     * AT+HTTPINIT 会直接失败（AT+HTTPINIT failed）—— 无论这条命令在此刻是否
     * 真正生效，缺失它就会让 HTTPINIT 挂掉。所以这里保留「前设」。 */
    static_cast<void>(at_uart_->SendCommand(ssl ? "AT+HTTPSSL=1" : "AT+HTTPSSL=0", 2000));
    auto init_res = at_uart_->SendCommand("AT+HTTPINIT", 5000);
    bool init_ok = static_cast<bool>(init_res);
    if (!init_ok) {
        ESP_LOGW(TAG, "AT+HTTPINIT failed (%s), cleanup and retry once",
                 init_res.error().ToString().c_str());
        /* HTTPINIT 偶发失败：网络刚连上时 PDP/SAPBR 承载还没就绪，AT+SAPBR=1,1
         * 可能立即回 ERROR（被上面忽略），紧接着 HTTPINIT 就失败。
         * 失败后模块 HTTP 栈可能半初始化，若不清理，后续重试的 HTTPACTION 会一直
         * 30 秒超时（实测）。所以这里 HTTPTERM 彻底清理 + 等 1.5s 让 PDP 就绪，
         * 再重新激活 SAPBR 重试一次。 */
        ESP_LOGW(TAG, "AT+HTTPINIT failed, cleanup and retry once");
        static_cast<void>(at_uart_->SendCommand("AT+HTTPTERM", 3000));
        vTaskDelay(pdMS_TO_TICKS(1500));
        static_cast<void>(at_uart_->SendCommand("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"", 3000));
        static_cast<void>(at_uart_->SendCommand("AT+SAPBR=3,1,\"APN\",\"\"", 3000));
        static_cast<void>(at_uart_->SendCommand("AT+SAPBR=1,1", 15000));
        static_cast<void>(at_uart_->SendCommand(ssl ? "AT+HTTPSSL=1" : "AT+HTTPSSL=0", 2000));
        init_ok = static_cast<bool>(at_uart_->SendCommand("AT+HTTPINIT", 5000));
    }
    if (!init_ok) {
        ESP_LOGE(TAG, "AT+HTTPINIT failed twice");
        /* 失败也要释放 SAPBR，否则承载锁住 CIP 栈，后续 MQTT 的 CIPSTART 会被拖死 */
        Close();
        return Fail(NetworkError::HttpFailed());
    }
    initialized_ = true;
    /* HTTPINIT 之后再设一次，且无论 ssl 与否都设。
     * 这一步是让 http 真正走明文的关键：HTTPINIT 前的 HTTPSSL 不决定最终状态，
     * 若只有 ssl 分支在之后设 HTTPSSL=1，http 请求会沿用上次 https 会话遗留的
     * SSL=1，实测 wttr.in 纯 http 却报 605「SSL 建通道失败」。这里 http 也显式
     * 设 HTTPSSL=0 覆盖，保证明文请求真正走明文。 */
    if (!at_uart_->SendCommand(ssl ? "AT+HTTPSSL=1" : "AT+HTTPSSL=0", 2000)) {
        ESP_LOGW(TAG, "AT+HTTPSSL=%d failed", (int)ssl);
    }

    static_cast<void>(at_uart_->SendCommand("AT+HTTPPARA=\"CID\",1", 2000));
    if (!at_uart_->SendCommand("AT+HTTPPARA=\"URL\",\"" + host_path + "\"", 3000)) {
        ESP_LOGE(TAG, "AT+HTTPPARA URL failed: %s", host_path.c_str());
        Close();
        return Fail(NetworkError::HttpFailed());
    }

    if (!headers_.empty()) {
        /* 逐条用 USER_DEFINED 设置（手册说明多条会累积、不覆盖）。
         * 之前用 USERDATA 拼接 "\r\n" 的方式模块没把多条头发出去，服务器报
         * "Device ID is required"。 */
        for (const auto& kv : headers_) {
            std::string one = kv.first + ": " + kv.second;
            if (!at_uart_->SendCommand("AT+HTTPPARA=\"USER_DEFINED\",\"" + one + "\"", 3000)) {
                ESP_LOGW(TAG, "USER_DEFINED failed: %s", one.c_str());
            }
        }
    }

    /* 模块单独有个 CONTENT 参数控制请求体的 Content-Type，
     * 不设置的话服务器会回 415 Unsupported Media Type */
    auto content_type = headers_.find("Content-Type");
    if (content_type != headers_.end()) {
        if (!at_uart_->SendCommand(
                "AT+HTTPPARA=\"CONTENT\",\"" + content_type->second + "\"", 3000)) {
            ESP_LOGW(TAG, "AT+HTTPPARA CONTENT failed");
        }
    }

    bool post = (method == "POST" || method == "post");
    if (post && !content_.empty()) {
        /* AT+HTTPDATA 会先回 DOWNLOAD，收完数据才回 OK，所以这里手动发、手动等。
         * 注意：这个 OK 是"命令完成"信号，会从事件位走，不会进 GetResponse()。 */
        static_cast<void>(at_uart_->SendCommand(
            "AT+HTTPDATA=" + std::to_string(content_.size()) + ",10000", 0));
        vTaskDelay(pdMS_TO_TICKS(300));

        if (!at_uart_->SendRawDataWaitOk(content_.data(), content_.size(), 15000)) {
            ESP_LOGE(TAG, "AT+HTTPDATA upload failed");
            Close();
            return Fail(NetworkError::HttpFailed());
        }
    }

    xEventGroupClearBits(event_group_, AIR780E_HTTP_DONE);
    auto action = at_uart_->SendCommand(std::string("AT+HTTPACTION=") + (post ? "1" : "0"), 5000);
    if (!action) {
        ESP_LOGE(TAG, "AT+HTTPACTION failed");
        Close();
        return Fail(action.error().ToNetworkError());
    }

    auto bits = xEventGroupWaitBits(event_group_, AIR780E_HTTP_DONE, pdTRUE, pdFALSE,
                                    timeout_ms_ / portTICK_PERIOD_MS);
    if (!(bits & AIR780E_HTTP_DONE)) {
        ESP_LOGE(TAG, "HTTP request timeout");
        Close();
        return Fail(NetworkError::Timeout());
    }

    ESP_LOGI(TAG, "%s %s -> status %d, %d bytes", method.c_str(), host_path.c_str(),
             status_code_, body_len_);
    if (status_code_ != 200) {
        /* 把服务器返回的错误内容打出来，方便定位（正常 200 时由上层读取） */
        std::string err_body = ReadAll();
        ESP_LOGW(TAG, "HTTP %d body: %.240s", status_code_, err_body.c_str());
    }
    if (status_code_ == 0) {
        Close();
        return Fail(NetworkError::HttpFailed());
    }
    return {};
}

void Air780eHttp::Close() {
    if (initialized_) {
        static_cast<void>(at_uart_->SendCommand("AT+HTTPTERM", 3000));
        initialized_ = false;
    }
    /* 释放 SAPBR 承载，否则后面的 AT+CIPSTART 会回 CME ERROR 3（操作不允许）
     * —— MQTT 走 CIPSTART，必须在 HTTP 之后把这条路径让出来。 */
    static_cast<void>(at_uart_->SendCommand("AT+SAPBR=0,1", 5000));
}

NetworkResult<int> Air780eHttp::GetStatusCode() {
    if (status_code_ == 0) {
        return FailValue<int>(NetworkError::HttpFailed());
    }
    return status_code_;
}

std::string Air780eHttp::GetResponseHeader(const std::string& key) const {
    return {};
}

size_t Air780eHttp::GetBodyLength() {
    return body_len_ > 0 ? static_cast<size_t>(body_len_) : 0;
}

bool Air780eHttp::LoadBody() {
    if (body_len_ <= 0) {
        return false;
    }
    if (body_offset_ >= static_cast<size_t>(body_len_)) {
        return false;   /* 已经读完，由 Read() 判为正常结束 */
    }

    /* 单次最多读 3356 字节（模块手册限制）。注意这里必须用**当前偏移**，
     * 并从响应里续着读：之前固定写 offset=0 且只读一次，音乐/通知这种
     * 几十 KB 的 Ogg 流只播了前 3356 字节（约 0.1~0.2 秒）就结束，
     * 表现为「播放音乐没有声音」，而短提示音（<3356 字节）恰好能播完，
     * 所以看起来像"偶尔"。 */
    size_t remaining = static_cast<size_t>(body_len_) - body_offset_;
    size_t want = std::min<size_t>(remaining, HTTP_READ_CHUNK);

    /* 与 TCP/UDP 的 CIPRXGET 串行化：HTTPREAD 的原始字节和 CIPRXGET 的音频
     * 数据放在同一个 raw_buffer_ 里，对端只要 StartRawCapture() 就会清空它，
     * 音乐数据就丢了。持有串口事务锁保证「开捕获 → 读命令 → 取数据」整段原子。 */
    std::lock_guard<std::mutex> io_lock(at_uart_->IoMutex());

    at_uart_->StartRawCapture();
    bool ok = static_cast<bool>(at_uart_->SendCommand(
        "AT+HTTPREAD=" + std::to_string(body_offset_) + "," + std::to_string(want), 15000));
    std::string raw = at_uart_->TakeRawCapture();
    if (!ok) {
        ESP_LOGE(TAG, "AT+HTTPREAD failed (offset=%u want=%u)",
                 static_cast<unsigned>(body_offset_), static_cast<unsigned>(want));
        return false;
    }
    if (raw.size() > want) {
        raw.resize(want);
    }
    if (raw.empty()) {
        /* 模块没给数据：避免 Read() 死循环，当作读完 */
        ESP_LOGW(TAG, "AT+HTTPREAD returned no data at offset %u/%d",
                 static_cast<unsigned>(body_offset_), body_len_);
        body_offset_ = static_cast<size_t>(body_len_);
        return false;
    }
    body_.append(raw);
    body_offset_ += raw.size();
#if HTTP_READ_DEBUG
    ESP_LOGI(TAG, "[HTTP] read offset=%u want=%u got=%u (%u/%d)", 
             static_cast<unsigned>(body_offset_ - raw.size()), static_cast<unsigned>(want),
             static_cast<unsigned>(raw.size()), static_cast<unsigned>(body_offset_), body_len_);
#endif
    return true;
}

std::string Air780eHttp::ReadAll() {
    /* 必须循环读到 body_len_ 为止。
     *
     * 原来只调用了一次 LoadBody()，而单次 HTTPREAD 最多取 HTTP_READ_CHUNK 字节，
     * 于是只要响应体超过一个块（OTA 的 JSON 473 字节、音乐 Ogg 几十 KB），
     * 拿到的就只有开头一小段：
     *   - OTA：JSON 不完整 -> "Failed to parse JSON response"
     *   - 音乐/通知：只播开头一小段就判定"流结束"，表现为没有声音
     * 这里复用 Read() 的滑动窗口逻辑，它会自动续读下一块。 */
    std::string out;
    body_.clear();
    read_offset_ = 0;
    std::array<char, 1024> buf;
    while (true) {
        auto n = Read(buf.data(), buf.size());
        if (!n) {
            ESP_LOGE(TAG, "ReadAll aborted at %u/%d bytes", static_cast<unsigned>(out.size()),
                     body_len_);
            break;
        }
        if (*n == 0) {
            break;
        }
        out.append(buf.data(), static_cast<size_t>(*n));
    }
    return out;
}

NetworkResult<int> Air780eHttp::Read(char* buffer, size_t buffer_size) {
    /* 滑动窗口：当前块读完就丢掉并续读下一块，body_ 最多保留 3356 字节，
     * 这样几十 KB 的音乐流不会把内存吃满，也不会只播开头一段。 */
    if (read_offset_ >= body_.size()) {
        body_.clear();
        read_offset_ = 0;
        if (body_offset_ < static_cast<size_t>(body_len_)) {
            if (!LoadBody()) {
                return FailValue<int>(NetworkError::ReceiveFailed());
            }
        }
    }
    if (read_offset_ >= body_.size()) {
#if HTTP_READ_DEBUG
        ESP_LOGI(TAG, "[HTTP] body exhausted: offset=%u body_len=%d",
                 static_cast<unsigned>(body_offset_), body_len_);
#endif
        return 0;   /* HTTP 响应已全部读完，正常结束 */
    }
    size_t n = std::min(buffer_size, body_.size() - read_offset_);
    memcpy(buffer, body_.data() + read_offset_, n);
    read_offset_ += n;
    return static_cast<int>(n);
}

NetworkResult<int> Air780eHttp::Write(const char* buffer, size_t buffer_size) {
    content_.append(buffer, buffer_size);
    return static_cast<int>(buffer_size);
}
