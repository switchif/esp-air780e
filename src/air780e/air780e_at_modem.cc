#include "air780e_at_modem.h"

#include "air780e_http.h"
#include "air780e_mqtt.h"
#include "air780e_tcp.h"
#include "air780e_udp.h"
#include "web_socket.h"

#include <cassert>
#include <esp_log.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "Air780eAtModem"

Air780eAtModem::Air780eAtModem(std::shared_ptr<AtUart> at_uart) : AtModem(at_uart) {
    /* 异常重启（panic / 看门狗 / 掉电）时 ESP32 复位但 4G 模组并没有断电，
     * 里面还留着上一次的 HTTP 会话、SAPBR 承载和 CIP 链路。实测这种「脏状态」下
     * 开机后会连续 OTA HTTP 30 秒超时、CIPMUX=1 被拒两次、CIPSTART 失败，
     * 用户看到的就是「闪退重启后好几分钟连不上网」。
     * 这里只在异常重启时把模组侧状态清干净；正常上电/软重启不动它。 */
    auto reset_reason = esp_reset_reason();
    if (reset_reason == ESP_RST_PANIC || reset_reason == ESP_RST_TASK_WDT ||
        reset_reason == ESP_RST_INT_WDT || reset_reason == ESP_RST_WDT ||
        reset_reason == ESP_RST_BROWNOUT) {
        ESP_LOGW(TAG, "abnormal reset (%d), cleaning stale modem state", (int)reset_reason);
        static_cast<void>(at_uart_->SendCommand("AT+HTTPTERM", 3000));
        static_cast<void>(at_uart_->SendCommand("AT+SAPBR=0,1", 3000));
        static_cast<void>(at_uart_->SendCommand("AT+CIPSHUT", 3000));
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    /* 关键：禁用模块睡眠。
     * Air780E 在 AT+CSCLK=1/2 下会睡眠，睡眠期间「不响应 AT 指令」，只能靠 DTR 或
     * 连续多次 AT 唤醒。我们这块板 DTR 悬空（MODEM_DTR_PIN=NC），一旦睡过去就再也叫不醒，
     * 表现就是切到 4G 后一直卡在「检测模组」。这里显式禁止睡眠，一劳永逸。 */
    static_cast<void>(at_uart_->SendCommand("AT+CSCLK=0", 2000));

    /* 关回显：模组断电重启后默认可能开着回显，会让 AT+CGMR 的型号识别拿到命令本身 */
    static_cast<void>(at_uart_->SendCommand("ATE0"));
    /* 快发模式（CIPQSEND=1）：AT+CIPSEND 后模块立即回
     * "DATA ACCEPT:<id>,<len>"（完整行，带 \r\n），不再需要等 '>' 提示符，
     * 发完数据也不等 "SEND OK"。Air780E 在标准模式下每个 UDP 音频包要
     * 100ms 固定延时 + 40ms 确认轮询，约 7 包/s，慢于 Opus 60ms 一帧的
     * 16 包/s，上行队列必然贴满并丢最旧包（表现为响应慢、ASR 识别错）。
     * Send() 已同时兼容 DATA ACCEPT / SEND OK，且带等不到就退回固定延时的
     * 兜底，所以这里可以放心启用。 */
    auto quick_send = at_uart_->SendCommand("AT+CIPQSEND=1", 2000);
    ESP_LOGI(TAG, "Air780E quick-send CIPQSEND=1: %s",
             quick_send ? "OK" : "FAILED (will fall back to standard send)");
    static_cast<void>(at_uart_->SendCommand("AT+CIPMUX=0"));
    ESP_LOGI(TAG, "Air780E modem initialized (sleep disabled)");
}

std::unique_ptr<Http> Air780eAtModem::CreateHttp(int connect_id) {
    return std::make_unique<Air780eHttp>(at_uart_);
}

std::unique_ptr<Tcp> Air780eAtModem::CreateTcp(int connect_id) {
    /* connect_id 直接当多链接的 <id> 用 */
    return std::make_unique<Air780eTcp>(at_uart_, false, false, connect_id < 0 ? 0 : connect_id);
}

std::unique_ptr<Tcp> Air780eAtModem::CreateSsl(int connect_id) {
    return std::make_unique<Air780eTcp>(at_uart_, true, false, connect_id < 0 ? 0 : connect_id);
}

std::unique_ptr<Udp> Air780eAtModem::CreateUdp(int connect_id) {
    /* 音频通道默认用 id 2，与 MQTT 的 id 0 分开 */
    return std::make_unique<Air780eUdp>(at_uart_, connect_id < 0 ? 2 : connect_id);
}

std::unique_ptr<Mqtt> Air780eAtModem::CreateMqtt(int connect_id) {
    return std::make_unique<Air780eMqtt>(at_uart_, connect_id < 0 ? 0 : connect_id);
}

std::unique_ptr<WebSocket> Air780eAtModem::CreateWebSocket(int connect_id) {
    assert(connect_id >= 0);
    return std::make_unique<WebSocket>(this, connect_id);
}
