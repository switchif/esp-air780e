#ifndef _AT_UART_H_
#define _AT_UART_H_

#include <string>
#include <vector>
#include <functional>
#include <mutex>
#include <list>
#include <cstdlib>
#include <memory>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_pm.h>
#include <esp_log.h>
#include <esp_sleep.h>
#include <uart_uhci.h>
#include "at_error.h"

// UART Events
#define AT_EVENT_COMMAND_DONE   BIT1
#define AT_EVENT_COMMAND_ERROR  BIT2
#define AT_EVENT_RI_PIN_INT     BIT3  // RI pin interrupt event
#define AT_EVENT_FIFO_OVERFLOW  BIT4  // DMA buffer overflow event
#define AT_EVENT_PARSE_NEEDED   BIT5  // Signal EventTask to parse response

// Default Configuration
#define UART_NUM                UART_NUM_1

// DMA Buffer Configuration, OTA upgrade will use up to 6 Buffers
#define AT_UART_RX_BUFFER_COUNT 12
#define AT_UART_RX_BUFFER_SIZE  512

// AT Command Argument Value Structure
struct AtArgumentValue {
    enum class Type { String, Int, Double };
    Type type;
    std::string string_value;
    int int_value;
    double double_value;
    
    std::string ToString() const {
        switch (type) {
            case Type::String:
                return "\"" + string_value + "\"";
            case Type::Int:
                return std::to_string(int_value);
            case Type::Double:
                return std::to_string(double_value);
            default:
                return "";
        }
    }
};

// Data Receive Callback Function Type
typedef std::function<void(const std::string& command, const std::vector<AtArgumentValue>& arguments)> UrcCallback;

class AtUart {
public:
    AtUart(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin = GPIO_NUM_NC, gpio_num_t ri_pin = GPIO_NUM_NC);
    ~AtUart();

    void Initialize();
    
    // Baud Rate Management
    AtResult SetBaudRate(int new_baud_rate, int timeout_ms = -1);
    int GetBaudRate() const { return baud_rate_; }

    // Data Sending
    AtResult SendCommand(const std::string& command, size_t timeout_ms = 3000, bool add_crlf = true);
    /* 发命令同时抓原始数据，整个过程持锁，避免其它任务的 AT 响应混进来 */
    AtResult SendCommandWithCapture(const std::string& command, size_t timeout_ms,
                                    std::string& captured);
    AtResult SendCommandWithData(const std::string& command, size_t timeout_ms = 3000, bool add_crlf = true,
                                 const char* data = nullptr, size_t data_length = 0);
    /* 只等到数据输入提示符（'>'）就发数据，发完不等最终结果。
     * Air780E 这类模组发完数据回的是 "SEND OK"（不是 "OK"），需要调用方自己轮询 GetResponse()。 */
    AtResult SendCommandWithRawData(const std::string& command, size_t timeout_ms,
                                    const char* data, size_t data_length);
    /* 直接往串口写原始数据（调用方自己负责前后状态），例如 AT+HTTPDATA 的实体数据 */
    AtResult SendRawData(const char* data, size_t length);
    /* 写完原始数据后等模块的 OK（AT+HTTPDATA 上传完只会回一个普通 OK，
     * 这个 OK 会被当作"命令完成"消费掉，不能靠 GetResponse() 轮询） */
    AtResult SendRawDataWaitOk(const char* data, size_t length, size_t timeout_ms);
    std::string GetResponse() const;
    
    // Callback Management
    std::list<UrcCallback>::iterator RegisterUrcCallback(UrcCallback callback);
    void UnregisterUrcCallback(std::list<UrcCallback>::iterator iterator);
    
    // Control Interface
    void SetDtrPin(bool high);
    bool GetDtrPin() const { return dtr_pin_state_; }
    bool IsInitialized() const { return initialized_; }
    void SetDebug(bool enable);

    std::string EncodeHex(const std::string& data);
    std::string DecodeHex(const std::string& data);
    void EncodeHexAppend(std::string& dest, const char* data, size_t length);
    void DecodeHexAppend(std::string& dest, const char* data, size_t length);

    /* ---- 原始数据捕获 ----
     * 有些模组（如 Air780E）在 SSL 连接下只支持 AT+CIPRXGET=2 的"原文"读取方式，
     * 二进制数据会混在 AT 应答流里。开启捕获后，AT 层把数据行（含空行）按原样
     * 还原并累积起来，控制行（OK / ERROR / +CIPRXGET）不计入。 */
    void StartRawCapture();
    std::string TakeRawCapture();   /* 取出累积数据并停止捕获 */
    /* 只读快照：不清空、不关闭捕获。用于「等某个响应行出现」的轮询场景。
     * TakeRawCapture() 会关闭 raw_capture_，若在轮询里反复调用，
     * ParseResponse 独立任务会在那些微小空窗里把数据行当普通 AT 响应处理，
     * 污染 MQTT 的 CONNACK / PUBLISH 解析（实测 body 出现 "state":"s 等 JSON 片段）。 */
    std::string PeekRawCapture();
    void StopRawCapture();

    /* 共享 AT 串口的「事务锁」：任何需要「发命令 + 收原始数据」保持原子的操作
     * （TCP/UDP 收发的 CIPRXGET、HTTP 的 HTTPREAD）都必须持有它。
     *
     * 之前这把锁只存在于 Air780eTcp 内部，Air780eHttp 完全没有加锁：
     * 音乐/通知播放时 HTTP 正在 StartRawCapture() → AT+HTTPREAD → TakeRawCapture()，
     * 而 MQTT 接收任务会同时调 StartRawCapture() 清空同一个 raw_buffer_，
     * HTTP 读到的音频就被抹掉 —— 表现为「偶尔播放音乐没有声音」。
     * 现在把锁上移到 AtUart，所有 AT 使用者共享同一把。 */
    std::mutex& IoMutex() { return io_mutex_; }

private:
    gpio_num_t tx_pin_;
    gpio_num_t rx_pin_;
    gpio_num_t dtr_pin_;
    gpio_num_t ri_pin_;
    uart_port_t uart_num_;
    int baud_rate_;
    bool initialized_;
    bool dtr_pin_state_;  // Record the current state of the DTR pin
    bool debug_ = false;  // Debug mode flag
    AtError last_error_{};
    std::string response_;
    bool wait_for_response_ = false;
    std::mutex command_mutex_;
    std::mutex io_mutex_;   // AT 事务锁，见 IoMutex()
    mutable std::mutex mutex_;
    mutable std::mutex urc_mutex_;  // Independent mutex for urc_callbacks_
    std::mutex dtr_mutex_;
    esp_pm_lock_handle_t pm_lock_;
    esp_pm_lock_handle_t ri_pm_lock_;  // RI pin PM lock
    bool ri_pm_lock_acquired_;  // Track RI PM lock state
    
    // DMA controller
    UartUhci uart_uhci_;
    
    // FreeRTOS Objects
    TaskHandle_t receive_task_handle_ = nullptr;
    TaskHandle_t event_task_handle_ = nullptr;  // Task for parsing and event handling
    QueueHandle_t rx_data_queue_;  // Queue for DMA received data
    EventGroupHandle_t event_group_handle_;
    
    std::string rx_buffer_;
    std::mutex rx_buffer_mutex_;  // Mutex to protect rx_buffer_ access

    bool raw_capture_ = false;
    std::string raw_buffer_;
    mutable std::mutex raw_mutex_;

    /* ---- CIPRXGET 二进制精确提取 ----
     * 只由 SendCommandWithCapture() 使用。开启后 raw_buffer_ **只**接受
     * "+CIPRXGET: 2,<...>,<cnlen>,<rlen>" 控制行声明的那 cnlen 个原始字节，
     * 按字节流拷贝（不做行解析、不补 \r\n），其余 AT 行 / URC（+CSQ、
     * HTTP JSON 等）一律不收。这样上层拿到的就是纯网络数据，不再需要靠
     * "取尾部 want 字节" 去猜哪一段才是真数据。
     * 以下两个字段由 rx_buffer_mutex_ 保护（ParseResponse 已持有该锁）。 */
    bool binary_capture_ = false;
    size_t binary_remaining_ = 0;
    
    // Callback Functions
    std::list<UrcCallback> urc_callbacks_;
    
    // Internal Methods
    void ReceiveTask();   // Task for receiving data from DMA queue
    void EventTask();     // Task for parsing response and handling events
    bool ParseResponse();
    bool DetectBaudRate(int timeout_ms = -1);
    // Handle URC
    void HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments);
    AtResult Fail(AtError err) {
        last_error_ = err;
        return std::unexpected(err);
    }
    AtResult WaitCommandComplete(size_t timeout_ms);
    AtResult SendData(const char* data, size_t length);
    // 命令超时后清理 rx_buffer_ 里残留的垃圾（不碰二进制/捕获中的数据），见 .cc
    void DropStaleRxBuffer();
    
    // DMA RX Callback (called from ISR context)
    static bool IRAM_ATTR DmaRxCallback(const UartUhci::RxEventData& data, void* user_data);
    
    // DMA Overflow Callback (called from ISR context when buffer exhaustion detected)
    static bool IRAM_ATTR DmaOverflowCallback(void* user_data);
    
    // RI Pin ISR Handler
    static void IRAM_ATTR RiPinIsrHandler(void* arg);

    friend class DtrGuard;
};

/**
 * RAII guard for modem DTR pin management
 * Automatically activates modem (DTR=false) on construction
 * and deactivates modem (DTR=true) on destruction
 */
class DtrGuard {
public:
    explicit DtrGuard(AtUart* at_uart)
        : at_uart_(at_uart), active_(false) {
        if (at_uart_ && at_uart_->GetDtrPin()) {
            // Lock DTR mutex to ensure exclusive access
            lock_ = std::unique_lock<std::mutex>(at_uart_->dtr_mutex_);
            // Acquire PM lock before activating modem
            esp_pm_lock_acquire(at_uart_->pm_lock_);
            at_uart_->SetDtrPin(false);
            active_ = true;
        }
    }

    ~DtrGuard() {
        if (at_uart_ && active_) {
            at_uart_->SetDtrPin(true);
            // Release PM lock after deactivating modem
            esp_pm_lock_release(at_uart_->pm_lock_);
        }
        // lock_ will be automatically unlocked when it goes out of scope
    }

    // Non-copyable
    DtrGuard(const DtrGuard&) = delete;
    DtrGuard& operator=(const DtrGuard&) = delete;

    // Non-movable
    DtrGuard(DtrGuard&&) = delete;
    DtrGuard& operator=(DtrGuard&&) = delete;

private:
    AtUart* at_uart_;
    bool active_;
    std::unique_lock<std::mutex> lock_;
};

#endif // _AT_UART_H_
