#include "at_uart.h"
#include <esp_log.h>
#include <esp_err.h>
#include <esp_pm.h>
#include <esp_sleep.h>
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <cstdint>
#include <sstream>

#define TAG "AtUart"

// RX data item for queue - stores the buffer pointer for later return
struct RxDataItem {
    UartUhci::RxBuffer* buffer;
    size_t size;
};

// AtUart 构造函数实现
AtUart::AtUart(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin, gpio_num_t ri_pin)
    : tx_pin_(tx_pin), rx_pin_(rx_pin), dtr_pin_(dtr_pin), ri_pin_(ri_pin), uart_num_(UART_NUM),
      baud_rate_(115200), initialized_(false), dtr_pin_state_(false),
      pm_lock_(nullptr), ri_pm_lock_(nullptr), ri_pm_lock_acquired_(false),
      receive_task_handle_(nullptr), rx_data_queue_(nullptr), event_group_handle_(nullptr) {
    // Create power management lock for DTR operations
    esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "at_uart_pm_lock", &pm_lock_);
    // Create power management lock for RI pin operations
    if (ri_pin_ != GPIO_NUM_NC) {
        esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "at_uart_ri_pm_lock", &ri_pm_lock_);
    }
}

AtUart::~AtUart() {
    // Stop the producer before deleting its consumers or draining their leases.
    uart_uhci_.StopReceive();
    if (receive_task_handle_) {
        vTaskDelete(receive_task_handle_);
    }
    if (event_task_handle_) {
        vTaskDelete(event_task_handle_);
    }
    if (event_group_handle_) {
        vEventGroupDelete(event_group_handle_);
    }
    if (rx_data_queue_) {
        // Clean up any remaining items in queue - return buffers to pool
        RxDataItem item;
        while (xQueueReceive(rx_data_queue_, &item, 0) == pdTRUE) {
            if (item.buffer) {
                uart_uhci_.ReturnBuffer(item.buffer);
            }
        }
        vQueueDelete(rx_data_queue_);
    }
    uart_uhci_.ReclaimDeferredBuffers();
    if (initialized_) {
        // Remove RI pin ISR handler if configured
        if (ri_pin_ != GPIO_NUM_NC) {
            gpio_isr_handler_remove(ri_pin_);
        }
        // Deinitialize UHCI
        uart_uhci_.Deinit();
    }
    if (ri_pm_lock_) {
        if (ri_pm_lock_acquired_) {
            esp_pm_lock_release(ri_pm_lock_);
        }
        esp_pm_lock_delete(ri_pm_lock_);
    }
    if (pm_lock_) {
        esp_pm_lock_delete(pm_lock_);
    }
}

void AtUart::Initialize() {
    if (initialized_) {
        return;
    }
    
    event_group_handle_ = xEventGroupCreate();
    if (!event_group_handle_) {
        ESP_LOGE(TAG, "创建事件组失败");
        return;
    }

    // Create RX data queue
    rx_data_queue_ = xQueueCreate(16, sizeof(RxDataItem));
    if (!rx_data_queue_) {
        ESP_LOGE(TAG, "创建RX数据队列失败");
        return;
    }

    // Configure UART parameters (no driver install, UHCI will take over)
    uart_config_t uart_config = {};
    uart_config.baud_rate = baud_rate_;
    uart_config.data_bits = UART_DATA_8_BITS;
    uart_config.parity = UART_PARITY_DISABLE;
    uart_config.stop_bits = UART_STOP_BITS_1;
    uart_config.source_clk = UART_SCLK_DEFAULT;
    
    ESP_ERROR_CHECK(uart_param_config(uart_num_, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num_, tx_pin_, rx_pin_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    
    // Enable pull-up on RX pin
    gpio_set_pull_mode(rx_pin_, GPIO_PULLUP_ONLY);
    
    // Initialize UHCI DMA controller
    UartUhci::Config uhci_cfg = {
        .uart_port = uart_num_,
        .dma_burst_size = 32,
        .rx_pool = {
            .buffer_count = AT_UART_RX_BUFFER_COUNT,
            .buffer_size = AT_UART_RX_BUFFER_SIZE,
        },
    };
    
    esp_err_t ret = uart_uhci_.Init(uhci_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UHCI初始化失败: %s", esp_err_to_name(ret));
        return;
    }
    
    // Register DMA RX callback
    uart_uhci_.SetRxCallback(DmaRxCallback, this);
    
    // Register DMA overflow callback
    uart_uhci_.SetOverflowCallback(DmaOverflowCallback, this);
    
    // Start DMA receive
    ret = uart_uhci_.StartReceive();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "启动DMA接收失败: %s", esp_err_to_name(ret));
        return;
    }
    
    if (dtr_pin_ != GPIO_NUM_NC) {
        gpio_config_t config = {};
        config.pin_bit_mask = (1ULL << dtr_pin_);
        config.mode = GPIO_MODE_OUTPUT;
        config.pull_up_en = GPIO_PULLUP_DISABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&config);
        gpio_set_level(dtr_pin_, 0);
        dtr_pin_state_ = false;  // 记录初始状态为低电平
    }

    // Configure RI pin as input with interrupt
    if (ri_pin_ != GPIO_NUM_NC) {
        gpio_config_t ri_config = {};
        ri_config.pin_bit_mask = (1ULL << ri_pin_);
        ri_config.mode = GPIO_MODE_INPUT;
        ri_config.pull_up_en = GPIO_PULLUP_ENABLE;  // Enable pull-up for RI pin
        ri_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        ri_config.intr_type = GPIO_INTR_LOW_LEVEL;  // Trigger on falling edge (low level)
        gpio_config(&ri_config);

        gpio_wakeup_enable(ri_pin_, GPIO_INTR_LOW_LEVEL);

        // Add ISR handler for RI pin
        gpio_isr_handler_add(ri_pin_, RiPinIsrHandler, this);
    }

    // ReceiveTask: high priority, only handles DMA data reception
    xTaskCreate([](void* arg) {
        auto at_uart = (AtUart*)arg;
        at_uart->ReceiveTask();
        vTaskDelete(NULL);
    }, "modem_receive", 2048, this, configMAX_PRIORITIES - 2, &receive_task_handle_);

    // EventTask: lower priority, handles parsing and URC callbacks
    xTaskCreate([](void* arg) {
        auto at_uart = (AtUart*)arg;
        at_uart->EventTask();
        vTaskDelete(NULL);
    }, "modem_event", 2048 * 3, this, configMAX_PRIORITIES - 3, &event_task_handle_);

    initialized_ = true;
}

// DMA RX callback (called from ISR context)
bool IRAM_ATTR AtUart::DmaRxCallback(const UartUhci::RxEventData& data, void* user_data) {
    AtUart* self = static_cast<AtUart*>(user_data);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    if (data.buffer && data.recv_size > 0) {
        // Send buffer pointer to queue for processing in task context
        // The buffer will be returned by ReceiveTask after processing
        RxDataItem item;
        item.buffer = data.buffer;
        item.size = data.recv_size;
        
        if (xQueueSendFromISR(self->rx_data_queue_, &item, &xHigherPriorityTaskWoken) != pdTRUE) {
            // DMA recovery must run in task context, even when the queue is full.
            self->uart_uhci_.DeferReturnBuffer(data.buffer);
        }
    } else if (data.buffer) {
        self->uart_uhci_.DeferReturnBuffer(data.buffer);
    }

    // Wake for both queued data and deferred returns without another queue item.
    // Data received before task creation is drained on the task's first iteration.
    if (data.buffer && self->receive_task_handle_) {
        vTaskNotifyGiveFromISR(self->receive_task_handle_, &xHigherPriorityTaskWoken);
    }
    
    return xHigherPriorityTaskWoken == pdTRUE;
}

// DMA overflow callback (called from ISR context when buffer exhaustion detected)
bool IRAM_ATTR AtUart::DmaOverflowCallback(void* user_data) {
    AtUart* self = static_cast<AtUart*>(user_data);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    // Signal overflow event to ReceiveTask
    xEventGroupSetBitsFromISR(self->event_group_handle_, AT_EVENT_FIFO_OVERFLOW, &xHigherPriorityTaskWoken);
    
    return xHigherPriorityTaskWoken == pdTRUE;
}

void AtUart::ReceiveTask() {
    // This task only handles data reception from DMA queue
    // It runs at high priority to ensure timely buffer return to UHCI pool
    RxDataItem item;
    while (true) {
        // Drain before waiting so data received during Initialize is not stranded.
        while (xQueueReceive(rx_data_queue_, &item, 0) == pdTRUE) {
            if (item.buffer && item.size > 0) {
                // Append to rx_buffer_ with lock protection
                {
                    std::lock_guard<std::mutex> lock(rx_buffer_mutex_);
                    rx_buffer_.append(reinterpret_cast<char*>(item.buffer->data), item.size);
                }
            }
            if (item.buffer) {
                uart_uhci_.ReturnBuffer(item.buffer);
            }
            if (item.buffer && item.size > 0) {
                // Return the DMA lease before waking the parser.
                xEventGroupSetBits(event_group_handle_, AT_EVENT_PARSE_NEEDED);
            }
        }
        uart_uhci_.ReclaimDeferredBuffers();
        // A notification arriving between reclamation and this wait stays pending.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

void AtUart::EventTask() {
    // This task handles parsing and event processing
    // It runs at lower priority so ReceiveTask can quickly return DMA buffers
    while (true) {
        auto bits = xEventGroupWaitBits(event_group_handle_, 
            AT_EVENT_PARSE_NEEDED | AT_EVENT_RI_PIN_INT | AT_EVENT_FIFO_OVERFLOW,
            pdTRUE, pdFALSE, portMAX_DELAY);
        
        if (bits & AT_EVENT_PARSE_NEEDED) {
            // Parse all available responses
            while (ParseResponse()) {}
        }
        
        if (bits & AT_EVENT_FIFO_OVERFLOW) {
            // DMA buffer exhaustion detected - notify upper layer via URC
            ESP_LOGW(TAG, "DMA buffer overflow detected, notifying upper layer");
            HandleUrc("FIFO_OVERFLOW", {});
        }

        if (ri_pin_ != GPIO_NUM_NC) {
            if (bits & AT_EVENT_RI_PIN_INT) {
                // RI pin went low - acquire PM lock to prevent sleep
                if (!ri_pm_lock_acquired_) {
                    esp_pm_lock_acquire(ri_pm_lock_);
                    ri_pm_lock_acquired_ = true;
                    ESP_LOGD(TAG, "RI pin went low, PM lock acquired");
                }
            } else {
                // Release RI PM lock when data is available (modem has data to send)
                if (ri_pm_lock_acquired_) {
                    esp_pm_lock_release(ri_pm_lock_);
                    ri_pm_lock_acquired_ = false;
                    gpio_intr_enable(ri_pin_);
                    ESP_LOGD(TAG, "Data available, RI PM lock released");
                }
            }
        }
    }
}

static bool is_number(const std::string& s) {
    return !s.empty() && std::all_of(s.begin(), s.end(), ::isdigit) && s.length() < 10;
}

bool AtUart::ParseResponse() {
    std::string command, values;
    std::string::size_type end_pos;
    
    // Lock rx_buffer_ for the duration of parsing
    {
        std::lock_guard<std::mutex> lock(rx_buffer_mutex_);
        
        if (rx_buffer_.empty()) {
            return false;
        }
        
        /* 二进制精确提取：前面的 +CIPRXGET:2 控制行已声明本次数据长度，
         * 后续字节原样搬进 raw_buffer_，保留数据里出现的任意 0x0D/0x0A/0x00。
         * 这段时间不走行解析，URC / OK / 其它命令响应都不会混进业务数据。 */
        if (binary_remaining_ > 0) {
            if (rx_buffer_.empty()) {
                return false;   /* 等下一批 UART 数据唤醒 EventTask */
            }
            size_t n = std::min(rx_buffer_.size(), binary_remaining_);
            {
                std::lock_guard<std::mutex> raw_lock(raw_mutex_);
                raw_buffer_.append(rx_buffer_, 0, n);
            }
            rx_buffer_.erase(0, n);
            binary_remaining_ -= n;
            return true;
        }

        if (wait_for_response_ && rx_buffer_[0] == '>') {
            rx_buffer_.erase(0, 1);
            xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_DONE);
            return true;
        }

        end_pos = rx_buffer_.find("\r\n");
        if (end_pos == std::string::npos) {
            // FIXME: for +MHTTPURC: "ind", missing newline
            if (rx_buffer_.size() >= 16 && memcmp(rx_buffer_.c_str(), "+MHTTPURC: \"ind\"", 16) == 0) {
                // Find the end of this line and add \r\n if missing
                auto next_plus = rx_buffer_.find("+", 1);
                if (next_plus != std::string::npos) {
                    // Insert \r\n before the next + command
                    rx_buffer_.insert(next_plus, "\r\n");
                } else {
                    // Append \r\n at the end
                    rx_buffer_.append("\r\n");
                }
                end_pos = rx_buffer_.find("\r\n");
            } else {
                return false;
            }
        }

        // Ignore empty lines（原始数据模式下，空行也是数据的一部分，但不能把开头的空行算进来）
        if (end_pos == 0) {
            /* 二进制精确提取时，数据里的 0x0D/0x0A 已按字节原样搬运，
             * 这里响应帧之间的分隔空行不能再补 "\r\n"，否则 raw_buffer_
             * 会比 cnlen 多出 4~6 字节（日志里的 rx length mismatch）。 */
            if (raw_capture_ && !binary_capture_) {
                std::lock_guard<std::mutex> raw_lock(raw_mutex_);
                if (!raw_buffer_.empty()) {
                    raw_buffer_ += "\r\n";
                }
            }
            rx_buffer_.erase(0, 2);
            return true;
        }

        if (debug_) {
            ESP_LOGI(TAG, "<< %.64s (%u bytes) [%02x%02x%02x]", rx_buffer_.substr(0, end_pos).c_str(), end_pos,
                rx_buffer_[0], rx_buffer_[1], rx_buffer_[2]);
        }

        // Parse "+CME ERROR: 123,456,789"
        if (rx_buffer_[0] == '+') {
            /* 原始数据模式下：数据行首恰好是 '+' 也要收下；但下面这些是控制行，跳过。
             * 二进制精确提取模式下，所有 '+' 行都是控制行/URC（+CSQ 等），一律不收。 */
            if (raw_capture_ && !binary_capture_ &&
                rx_buffer_.compare(0, 9, "+CIPRXGET") != 0 &&
                rx_buffer_.compare(0, 9, "+HTTPREAD") != 0 &&
                rx_buffer_.compare(0, 11, "+HTTPACTION") != 0) {
                std::lock_guard<std::mutex> raw_lock(raw_mutex_);
                raw_buffer_.append(rx_buffer_, 0, end_pos);
                raw_buffer_ += "\r\n";
            }
            auto pos = rx_buffer_.find(": ");
            if (pos == std::string::npos || pos > end_pos) {
                command = rx_buffer_.substr(1, end_pos - 1);
            } else {
                command = rx_buffer_.substr(1, pos - 1);
                values = rx_buffer_.substr(pos + 2, end_pos - pos - 2);
            }
            rx_buffer_.erase(0, end_pos + 2);

            /* 多链接：+CIPRXGET: 2,<id>,<cnlen>,<rlen>
             * 单链接：+CIPRXGET: 2,<cnlen>,<rlen>
             * 只认 mode 2（原文读取）；mode 3 是 HEX 文本，走 GetResponse/DecodeHex。
             * 记下 cnlen 后，ParseResponse 下次进入上面的字节搬运分支。 */
            if (binary_capture_ && command == "CIPRXGET" && !values.empty()) {
                int nums[4] = {0, 0, 0, 0};
                int count = 0;
                size_t p = 0;
                while (count < 4 && p < values.size()) {
                    size_t q = values.find(',', p);
                    size_t stop = (q == std::string::npos) ? values.size() : q;
                    nums[count++] = std::atoi(values.substr(p, stop - p).c_str());
                    if (q == std::string::npos) {
                        break;
                    }
                    p = q + 1;
                }
                if (nums[0] == 2 && count >= 3) {
                    int cnlen = (count >= 4) ? nums[2] : nums[1];
                    binary_remaining_ = (cnlen > 0) ? static_cast<size_t>(cnlen) : 0;
                }
            }
            // Will call HandleUrc after releasing lock
        } else if (rx_buffer_.size() >= 4 && rx_buffer_[0] == 'O' && rx_buffer_[1] == 'K' && rx_buffer_[2] == '\r' && rx_buffer_[3] == '\n') {
            rx_buffer_.erase(0, 4);
            xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_DONE);
            return true;
        } else if (rx_buffer_.size() >= 7 && rx_buffer_[0] == 'E' && rx_buffer_[1] == 'R' && rx_buffer_[2] == 'R' && rx_buffer_[3] == 'O' && rx_buffer_[4] == 'R' && rx_buffer_[5] == '\r' && rx_buffer_[6] == '\n') {
            rx_buffer_.erase(0, 7);
            xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_ERROR);
            return true;
        } else if (rx_buffer_[0] == 0xE0) { // 4G wake up MCU, just ignore
            rx_buffer_.erase(0, end_pos + 2);
            return true;
        } else {
            /* 二进制提取模式下，普通文本行（HTTP JSON、命令响应等）不是数据，不收。 */
            if (raw_capture_ && !binary_capture_) {
                std::lock_guard<std::mutex> raw_lock(raw_mutex_);
                raw_buffer_.append(rx_buffer_, 0, end_pos);
                raw_buffer_ += "\r\n";
            }
            std::lock_guard<std::mutex> response_lock(mutex_);
            response_ = rx_buffer_.substr(0, end_pos);
            rx_buffer_.erase(0, end_pos + 2);
            return true;
        }
    }
    
    // Handle URC outside the rx_buffer_ lock to avoid blocking ReceiveTask
    if (!command.empty()) {
        // Parse "string", int, int, ... into AtArgumentValue
        std::vector<AtArgumentValue> arguments;
        std::istringstream iss(values);
        std::string item;
        while (std::getline(iss, item, ',')) {
            AtArgumentValue argument;
            if (item.front() == '"') {
                argument.type = AtArgumentValue::Type::String;
                argument.string_value = item.substr(1, item.size() - 2);
            } else if (item.find(".") != std::string::npos) {
                argument.type = AtArgumentValue::Type::Double;
                argument.double_value = std::stod(item);
            } else if (is_number(item)) {
                argument.type = AtArgumentValue::Type::Int;
                argument.int_value = std::stoi(item);
                argument.string_value = std::move(item);
            } else {
                argument.type = AtArgumentValue::Type::String;
                argument.string_value = std::move(item);
            }
            arguments.push_back(argument);
        }

        HandleUrc(command, arguments);
        return true;
    }
    
    return false;
}

void AtUart::HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments) {
    if (command == "CME ERROR") {
        last_error_ = {AtErrc::CmeError, arguments[0].int_value};
        xEventGroupSetBits(event_group_handle_, AT_EVENT_COMMAND_ERROR);
        return;
    }

    std::lock_guard<std::mutex> lock(urc_mutex_);
    for (auto& callback : urc_callbacks_) {
        callback(command, arguments);
    }
}

bool AtUart::DetectBaudRate(int timeout_ms) {
    int baud_rates[] = {115200, 921600, 460800, 230400, 57600, 38400, 19200, 9600};
    TickType_t start_time = xTaskGetTickCount();
    TickType_t timeout_ticks = (timeout_ms == -1) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    
    while (true) {
        ESP_LOGI(TAG, "Detecting baud rate...");
        for (size_t i = 0; i < sizeof(baud_rates) / sizeof(baud_rates[0]); i++) {
            int rate = baud_rates[i];
            uart_set_baudrate(uart_num_, rate);
            /* 唤醒序列：合宙 Air780E 等模组在「睡眠模式 2」下串口空闲几秒就会自动睡眠，
             * 期间**不响应 AT**，而唤醒方式官方明确写着「串口输入几个 AT 命令，
             * 一个往往唤不醒，需要多输几个」。所以每个波特率连发多次再判定。 */
            bool ok = false;
            for (int attempt = 0; attempt < 8; attempt++) {
                if (SendCommand("AT", 50)) {
                    ok = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            if (ok) {
                ESP_LOGI(TAG, "Detected baud rate: %d", rate);
                baud_rate_ = rate;
                return true;
            }
        }
        
        // Check timeout before delay if specified
        if (timeout_ms != -1) {
            TickType_t elapsed = xTaskGetTickCount() - start_time;
            if (elapsed >= timeout_ticks) {
                ESP_LOGE(TAG, "Baud rate detection timeout");
                return false;
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    return false;
}

AtResult AtUart::SetBaudRate(int new_baud_rate, int timeout_ms) {
    if (!DetectBaudRate(timeout_ms)) {
        ESP_LOGE(TAG, "Failed to detect baud rate");
        return Fail({AtErrc::Timeout});
    }
    if (new_baud_rate == baud_rate_) {
        return {};
    }
    if (auto result = SendCommand(std::string("AT+IPR=") + std::to_string(new_baud_rate)); !result) {
        ESP_LOGI(TAG, "Failed to set baud rate to %d", new_baud_rate);
        return result;
    }
    uart_set_baudrate(uart_num_, new_baud_rate);
    baud_rate_ = new_baud_rate;
    ESP_LOGI(TAG, "Set baud rate to %d", new_baud_rate);
    return {};
}

AtResult AtUart::SendData(const char* data, size_t length) {
    if (!initialized_) {
        ESP_LOGE(TAG, "UART未初始化");
        return Fail({AtErrc::NotInitialized});
    }

    if (length == 0) {
        return {};
    }

    // UART is configured as 8N1: ten wire bits per byte. Use the actual rate
    // because baud detection changes hardware before updating baud_rate_.
    uint32_t baud_rate = 0;
    esp_err_t ret = uart_get_baudrate(uart_num_, &baud_rate);
    if (ret != ESP_OK || baud_rate == 0) {
        return Fail({AtErrc::TransmitFailed, 0, ret != ESP_OK ? ret : ESP_ERR_INVALID_STATE});
    }
    const uint64_t wire_ms = (static_cast<uint64_t>(length) * 10000 + baud_rate - 1) / baud_rate;
    const uint32_t timeout_ms = static_cast<uint32_t>(std::min<uint64_t>(wire_ms + 1000, UINT32_MAX));
    ret = uart_uhci_.Transmit(reinterpret_cast<const uint8_t*>(data), length, timeout_ms);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UHCI transmit failed: %s", esp_err_to_name(ret));
        return Fail({AtErrc::TransmitFailed, 0, ret});
    }
    return {};
}

/* 命令超时后清理 rx_buffer_ 里残留的垃圾字节。
 *
 * 背景：ParseResponse 在 rx_buffer_ 找不到 \r\n 时直接 return false 等更多数据，
 * 若残留字节（异常响应、格式错误）不含换行，会永久堵在开头，后续所有
 * OK / SEND OK / URC 都排在后面解析不到 —— 实测设备连续运行约 12 小时后
 * MQTT SEND OK 收不到、AT+CSQ 连续失败、语音卡 listening。
 *
 * 关键约束（踩过坑）：**绝不能在二进制/原始捕获期间清理**。UDP/TCP 音频数据走
 * SendCommandWithCapture（binary_capture_ + raw_capture_），CIPRXGET 的数据正
 * 在按 cnlen 搬运时若被清掉，就会出现「UDP 通道 ready 但一个音频包都收不到」
 * （实测回退本清理后 UDP 立刻恢复正常）。所以任何捕获标志为真时直接跳过。 */
void AtUart::DropStaleRxBuffer() {
    std::lock_guard<std::mutex> lock(rx_buffer_mutex_);
    if (binary_remaining_ > 0 || raw_capture_ || binary_capture_) {
        return;
    }
    if (!rx_buffer_.empty()) {
        ESP_LOGW(TAG, "drop %u stale rx bytes after command timeout",
                 (unsigned)rx_buffer_.size());
        rx_buffer_.clear();
    }
}

AtResult AtUart::WaitCommandComplete(size_t timeout_ms) {
    auto bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR,
                                    pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
    wait_for_response_ = false;
    if (bits & AT_EVENT_COMMAND_DONE) {
        return {};
    }
    if (bits & AT_EVENT_COMMAND_ERROR) {
        if (last_error_.code != AtErrc::CmeError) {
            last_error_ = {AtErrc::CommandError};
        }
        return std::unexpected(last_error_);
    }
    /* 超时：清理残留垃圾（内部会跳过二进制/捕获中的情形，不影响 UDP/TCP 数据） */
    DropStaleRxBuffer();
    return Fail({AtErrc::Timeout});
}

AtResult AtUart::SendCommandWithData(const std::string& command, size_t timeout_ms, bool add_crlf, const char* data, size_t data_length) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (debug_) {
        ESP_LOGI(TAG, ">> %.64s (%u bytes)", command.data(), command.length());
    }

    xEventGroupClearBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR);
    wait_for_response_ = true;
    last_error_ = {};
    {
        std::lock_guard<std::mutex> response_lock(mutex_);
        response_.clear();
    }

    if (add_crlf) {
        if (auto result = SendData((command + "\r\n").data(), command.length() + 2); !result) {
            return result;
        }
    } else {
        if (auto result = SendData(command.data(), command.length()); !result) {
            return result;
        }
    }
    if (timeout_ms > 0) {
        if (auto result = WaitCommandComplete(timeout_ms); !result) {
            return result;
        }
    } else {
        wait_for_response_ = false;
    }

    if (data && data_length > 0) {
        wait_for_response_ = true;
        if (auto result = SendData(data, data_length); !result) {
            return result;
        }
        if (auto result = WaitCommandComplete(timeout_ms); !result) {
            return result;
        }
    }
    return {};
}

AtResult AtUart::SendCommand(const std::string& command, size_t timeout_ms, bool add_crlf) {
    return SendCommandWithData(command, timeout_ms, add_crlf, nullptr, 0);
}

/* 原子版的"发命令 + 原始捕获"。
 *
 * 为什么必须原子：raw_capture_ 是 AtUart 全局标志，一旦打开，**所有**流入的字节
 * （包括其它任务正在进行的 AT 命令响应，比如 +CSQ: 27,0）都会进入 raw_buffer_。
 * 如果调用方先 StartRawCapture() 再 SendCommand()，两者之间存在空窗期，
 * 杂质就会混进业务数据里 —— 表现为把 "SQ: 27,0" 当成 TCP 数据，导致
 * MQTT 解析出 "CONNACK refused, code 81" 这类错位现象。
 * 这里全程持有 command_mutex_，其它任务插不进来。 */
AtResult AtUart::SendCommandWithCapture(const std::string& command, size_t timeout_ms,
                                        std::string& captured) {
    std::lock_guard<std::mutex> lock(command_mutex_);

    /* 开关捕获必须与 ParseResponse 完全互斥：它在 rx_buffer_mutex_ 内解析，
     * 并可能嵌套取 raw_mutex_。这里按相同顺序一次持有两把锁，避免
     * 「先清 binary_capture_ 再关 raw_capture_」之间残留空行被追加进来。 */
    {
        std::lock_guard<std::mutex> parse_lock(rx_buffer_mutex_);
        std::lock_guard<std::mutex> raw_lock(raw_mutex_);
        binary_capture_ = true;
        binary_remaining_ = 0;
        raw_buffer_.clear();
        raw_capture_ = true;
    }

    xEventGroupClearBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR);
    wait_for_response_ = true;
    last_error_ = {};
    {
        std::lock_guard<std::mutex> response_lock(mutex_);
        response_.clear();
    }

    AtResult result = SendData((command + "\r\n").data(), command.length() + 2);
    if (result) {
        result = WaitCommandComplete(timeout_ms);
    }

    /* OK 到达时 EventTask 可能还在搬运最后几个数据字节，等 binary_remaining_
     * 归零（上限 50ms），避免把一帧数据截成两半。 */
    for (int i = 0; i < 10; i++) {
        size_t left = 0;
        {
            std::lock_guard<std::mutex> parse_lock(rx_buffer_mutex_);
            left = binary_remaining_;
        }
        if (left == 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    /* 同样一次持有两把锁：关捕获、清状态、取走数据必须是原子的，
     * 否则 ParseResponse 会在两个动作之间把 OK 后的空行补进 raw_buffer_。 */
    {
        std::lock_guard<std::mutex> parse_lock(rx_buffer_mutex_);
        std::lock_guard<std::mutex> raw_lock(raw_mutex_);
        binary_capture_ = false;
        binary_remaining_ = 0;
        raw_capture_ = false;
        captured.swap(raw_buffer_);
    }
    return result;
}

AtResult AtUart::SendRawData(const char* data, size_t length) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    wait_for_response_ = false;
    if (debug_) {
        ESP_LOGI(TAG, ">> raw data %u bytes", (unsigned)length);
    }
    return SendData(data, length);
}

AtResult AtUart::SendRawDataWaitOk(const char* data, size_t length, size_t timeout_ms) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    xEventGroupClearBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR);
    wait_for_response_ = true;
    last_error_ = {};
    if (debug_) {
        ESP_LOGI(TAG, ">> raw data %u bytes (wait ok)", (unsigned)length);
    }
    if (auto result = SendData(data, length); !result) {
        wait_for_response_ = false;
        return result;
    }
    auto result = WaitCommandComplete(timeout_ms);
    wait_for_response_ = false;
    return result;
}

AtResult AtUart::SendCommandWithRawData(const std::string& command, size_t timeout_ms,
                                        const char* data, size_t data_length) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (debug_) {
        ESP_LOGI(TAG, ">> %.64s (%u bytes, raw)", command.data(), command.length());
    }

    xEventGroupClearBits(event_group_handle_, AT_EVENT_COMMAND_DONE | AT_EVENT_COMMAND_ERROR);
    wait_for_response_ = true;
    last_error_ = {};
    {
        std::lock_guard<std::mutex> response_lock(mutex_);
        response_.clear();
    }

    if (auto result = SendData((command + "\r\n").data(), command.length() + 2); !result) {
        wait_for_response_ = false;
        return result;
    }
    if (auto result = WaitCommandComplete(timeout_ms); !result) {
        wait_for_response_ = false;
        return result;
    }

    /* 进入数据模式后不再等待 "OK"：后面的 "SEND OK"/"SEND FAIL" 是普通行，
     * 不会置 COMMAND_DONE，交给调用方轮询 GetResponse() 判断。 */
    wait_for_response_ = false;
    if (data != nullptr && data_length > 0) {
        return SendData(data, data_length);
    }
    return {};
}

std::string AtUart::GetResponse() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return response_;
}

void AtUart::StartRawCapture() {
    /* 非原子捕获是"按行收集文本"（找 SEND OK、CIPSTATUS 等），不是二进制读取。
     * 两个锁必须分作用域：ParseResponse 的顺序是 rx_buffer_mutex_ -> raw_mutex_。 */
    {
        std::lock_guard<std::mutex> parse_lock(rx_buffer_mutex_);
        binary_capture_ = false;
        binary_remaining_ = 0;
    }
    std::lock_guard<std::mutex> lock(raw_mutex_);
    raw_buffer_.clear();
    raw_capture_ = true;
}

std::string AtUart::TakeRawCapture() {
    std::lock_guard<std::mutex> lock(raw_mutex_);
    raw_capture_ = false;
    std::string out;
    out.swap(raw_buffer_);
    return out;
}

std::string AtUart::PeekRawCapture() {
    std::lock_guard<std::mutex> lock(raw_mutex_);
    return raw_buffer_;
}

void AtUart::StopRawCapture() {
    std::lock_guard<std::mutex> lock(raw_mutex_);
    raw_capture_ = false;
    raw_buffer_.clear();
}

std::list<UrcCallback>::iterator AtUart::RegisterUrcCallback(UrcCallback callback) {
    std::lock_guard<std::mutex> lock(urc_mutex_);
    return urc_callbacks_.insert(urc_callbacks_.end(), callback);
}

void AtUart::UnregisterUrcCallback(std::list<UrcCallback>::iterator iterator) {
    std::lock_guard<std::mutex> lock(urc_mutex_);
    urc_callbacks_.erase(iterator);
}

void AtUart::SetDtrPin(bool high) {
    if (dtr_pin_ != GPIO_NUM_NC) {
        if (debug_) {
            ESP_LOGI(TAG, "Set DTR pin %d to %d", dtr_pin_, high ? 1 : 0);
        }
        gpio_set_level(dtr_pin_, high ? 1 : 0);
        dtr_pin_state_ = high;  // 记录DTR pin的状态
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static const char hex_chars[] = "0123456789ABCDEF";
// 辅助函数，将单个十六进制字符转换为对应的数值
inline uint8_t CharToHex(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return 0;  // 对于无效输入，返回0
}

void AtUart::EncodeHexAppend(std::string& dest, const char* data, size_t length) {
    dest.reserve(dest.size() + length * 2 + 4);  // 预分配空间，多分配4个字节用于\r\n\0
    for (size_t i = 0; i < length; i++) {
        dest.push_back(hex_chars[(data[i] & 0xF0) >> 4]);
        dest.push_back(hex_chars[data[i] & 0x0F]);
    }
}

void AtUart::DecodeHexAppend(std::string& dest, const char* data, size_t length) {
    dest.reserve(dest.size() + length / 2 + 4);  // 预分配空间，多分配4个字节用于\r\n\0
    for (size_t i = 0; i < length; i += 2) {
        char byte = (CharToHex(data[i]) << 4) | CharToHex(data[i + 1]);
        dest.push_back(byte);
    }
}

std::string AtUart::EncodeHex(const std::string& data) {
    std::string encoded;
    EncodeHexAppend(encoded, data.c_str(), data.size());
    return encoded;
}

std::string AtUart::DecodeHex(const std::string& data) {
    std::string decoded;
    DecodeHexAppend(decoded, data.c_str(), data.size());
    return decoded;
}

void AtUart::SetDebug(bool enable) {
    debug_ = enable;
}

// RI pin ISR handler (runs in IRAM)
void IRAM_ATTR AtUart::RiPinIsrHandler(void* arg) {
    AtUart* at_uart = static_cast<AtUart*>(arg);
    // Disable interrupt
    gpio_intr_disable(at_uart->ri_pin_);
    // Notify the task to handle the interrupt
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xEventGroupSetBitsFromISR(at_uart->event_group_handle_, AT_EVENT_RI_PIN_INT, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
