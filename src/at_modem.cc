#include "at_modem.h"
#include "ml307/ml307_at_modem.h"
#include "ec801e/ec801e_at_modem.h"
#include "air780e/air780e_at_modem.h"
#include <esp_log.h>
#include <esp_err.h>
#include <sstream>
#include <iomanip>
#include <cstring>

static const char* TAG = "AtModem";

AtValue<std::unique_ptr<AtModem>> AtModem::Detect(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin, int baud_rate, int timeout_ms) {
    return Detect(tx_pin, rx_pin, dtr_pin, GPIO_NUM_NC, baud_rate, timeout_ms);
}

AtValue<std::unique_ptr<AtModem>> AtModem::Detect(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin, gpio_num_t ri_pin, int baud_rate, int timeout_ms) {
    auto uart = std::make_shared<AtUart>(tx_pin, rx_pin, dtr_pin, ri_pin);
    uart->Initialize();

    if (auto result = uart->SetBaudRate(baud_rate, timeout_ms); !result) {
        return std::unexpected(result.error());
    }

    // 关回显。部分模组（Air780E 断电重启后常见）默认开着回显，此时 AT+CGMR 的响应里
    // 会先出现命令本身 "AT+CGMR"，型号识别拿到这个字符串就会错误回落到 ML307 驱动，
    // 后续 AT+MCCID / AT+HTTPxxx 全部 ERROR。ATE0 是幂等的，失败也不影响后续。
    static_cast<void>(uart->SendCommand("ATE0", 2000));

    // 有的模组（如合宙 Air780E）把 AT+CGMR 的应答做成 "+CGMR: xxx" 的 URC 形式，
    // 这种行不会进入 GetResponse()，所以额外挂一个临时 URC 回调兜底。
    std::string urc_revision;
    auto it = uart->RegisterUrcCallback(
        [&urc_revision](const std::string& command, const std::vector<AtArgumentValue>& arguments) {
            if ((command == "CGMR" || command == "CGMM" || command == "CGMI") && !arguments.empty()) {
                urc_revision = arguments[0].string_value;
            }
        });

    auto send_result = uart->SendCommand("AT+CGMR", 3000);
    std::string response = uart->GetResponse();
    uart->UnregisterUrcCallback(it);

    if (auto result = send_result; !result) {
        ESP_LOGE(TAG, "Failed to send AT+CGMR command: %s", result.error().ToString().c_str());
        return std::unexpected(result.error());
    }
    // 万一回显还残留着，响应就是命令本身（"AT+CGMR"），视为无效，改用 URC 兜底值
    if (response.rfind("AT", 0) == 0) {
        response.clear();
    }
    if (response.empty()) {
        response = urc_revision;
    }
    if (response.empty()) {
        // 两个途径都没拿到，再试一次（模组刚上电时偶发不回）
        vTaskDelay(pdMS_TO_TICKS(300));
        static_cast<void>(uart->SendCommand("AT+CGMR", 3000));
        response = uart->GetResponse();
        if (response.rfind("AT", 0) == 0) {
            response.clear();
        }
        if (response.empty()) {
            response = urc_revision;
        }
    }
    ESP_LOGI(TAG, "Detected modem: %s", response.c_str());
    
    // 检查响应中的模组型号
    if (response.find("EC801E") == 0) {
        return std::make_unique<Ec801EAtModem>(uart);
    } else if (response.find("NT26K") == 0) {
        return std::make_unique<Ec801EAtModem>(uart);
    } else if (response.find("780E") != std::string::npos ||
               response.find("Air780E") != std::string::npos) {
        // 合宙 Air780E，AT+CGMR 形如 "AirM2M_780E_V1132_LTE_AT"
        ESP_LOGI(TAG, "Detected Air780E modem");
        return std::make_unique<Air780eAtModem>(uart);
    } else if (response.find("ML307") == 0) {
        return std::make_unique<Ml307AtModem>(uart);
    } else {
        ESP_LOGE(TAG, "Unrecognized modem type: %s, use ML307 AtModem as default", response.c_str());
        return std::make_unique<Ml307AtModem>(uart);
    }
}

AtModem::AtModem(std::shared_ptr<AtUart> at_uart) : at_uart_(at_uart) {
    event_group_handle_ = xEventGroupCreate();
    at_uart_->RegisterUrcCallback([this](const std::string& command, const std::vector<AtArgumentValue>& arguments) {
        HandleUrc(command, arguments);
    });
}

AtModem::~AtModem() {
    if (event_group_handle_) {
        vEventGroupDelete(event_group_handle_);
    }
}

void AtModem::OnNetworkStateChanged(std::function<void(bool network_ready)> callback) {
    on_network_state_changed_ = callback;
}

void AtModem::Reboot() {
}

void AtModem::SetFlightMode(bool enable) {
    if (enable) {
        static_cast<void>(at_uart_->SendCommand("AT+CFUN=4")); // flight mode
        at_uart_->SetDtrPin(enable);
        network_ready_ = false;
    } else {
        at_uart_->SetDtrPin(enable);
        static_cast<void>(at_uart_->SendCommand("AT+CFUN=1")); // normal mode
    }
}

bool AtModem::SetSleepMode(bool enable, int delay_seconds) {
    return false;
}

NetworkStatus AtModem::WaitForNetworkReady(int timeout_ms) {
    ESP_LOGI(TAG, "Waiting for network ready...");
    network_ready_ = false;
    cereg_state_ = CeregState{};
    xEventGroupClearBits(event_group_handle_, AT_EVENT_NETWORK_READY | AT_EVENT_NETWORK_ERROR);
    
    // 检查 SIM 卡是否准备好
    for (int i = 0; i < 10; i++) {
        if (auto result = at_uart_->SendCommand("AT+CPIN?"); result) {
            pin_ready_ = true;
            break;
        } else if (result.error().cme == 10) {
            pin_ready_ = false;
            return NetworkStatus::ErrorInsertPin;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // 检查网络注册状态
    if (!at_uart_->SendCommand("AT+CEREG=2")) {
        return NetworkStatus::Error;
    }
    if (!at_uart_->SendCommand("AT+CEREG?")) {
        return NetworkStatus::Error;
    }
    
    TickType_t timeout = portMAX_DELAY;
    if (timeout_ms > 0) {
        timeout = pdMS_TO_TICKS(timeout_ms);
    }
    auto bits = xEventGroupWaitBits(event_group_handle_, AT_EVENT_NETWORK_READY | AT_EVENT_NETWORK_ERROR, pdTRUE, pdFALSE, timeout);
    if (bits & AT_EVENT_NETWORK_READY) {
        return NetworkStatus::Ready;
    } else if (bits & AT_EVENT_NETWORK_ERROR) {
        if (cereg_state_.stat == 3) {
            return NetworkStatus::ErrorRegistrationDenied;
        } else if (!pin_ready_) {
            return NetworkStatus::ErrorInsertPin;
        } else {
            return NetworkStatus::Error;
        }
    }
    return NetworkStatus::ErrorTimeout;
}

std::string AtModem::GetImei() {
    if (!imei_.empty()) {
        return imei_;
    }
    if (!at_uart_->SendCommand("AT+CGSN=1")) {
        ESP_LOGE(TAG, "Failed to send AT+CGSN=1 command");
    }
    return imei_;
}

std::string AtModem::GetIccid() {
    if (!at_uart_->SendCommand("AT+ICCID")) {
        ESP_LOGE(TAG, "Failed to send AT+ICCID command");
    }
    return iccid_;
}

std::string AtModem::GetModuleRevision() {
    if (!module_revision_.empty()) {
        return module_revision_;
    }
    if (at_uart_->SendCommand("AT+CGMR")) {
        module_revision_ = at_uart_->GetResponse();
    } else {
        ESP_LOGE(TAG, "Failed to send AT+CGMR command");
    }
    return module_revision_;
}

std::string AtModem::GetCarrierName() {
    if (!at_uart_->SendCommand("AT+COPS?")) {
        ESP_LOGE(TAG, "Failed to send AT+COPS? command");
    }
    return carrier_name_;
}

int AtModem::GetCsq() {
    if (!at_uart_->SendCommand("AT+CSQ", 100)) {
        ESP_LOGE(TAG, "Failed to send AT+CSQ command");
    }
    return csq_;
}

CeregState AtModem::GetRegistrationState() {
    if (!at_uart_->SendCommand("AT+CEREG?")) {
        ESP_LOGE(TAG, "Failed to send AT+CEREG? command");
    }
    return cereg_state_;
}

void AtModem::HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments) {
    if (command == "CGSN" && arguments.size() >= 1) {
        imei_ = arguments[0].string_value;
    } else if (command == "ICCID" && arguments.size() >= 1) {
        iccid_ = arguments[0].string_value;
    } else if (command == "COPS" && arguments.size() >= 4) {
        carrier_name_ = arguments[2].string_value;
    } else if (command == "CSQ" && arguments.size() >= 1) {
        csq_ = arguments[0].int_value;
    } else if (command == "CEREG" && arguments.size() >= 1) {
        cereg_state_ = CeregState{};
        if (arguments.size() == 1) {
            /* 只有一个参数时，它就是 <stat>。
             * 这里原来写死为 0（未注册），于是模组只要发一条 "+CEREG: 1"（只带 stat）
             * 就会被判成掉网：上层立刻打 "Network disconnected"、关掉音频通道，
             * 几秒后下一条完整的 "+CEREG: 1,\"tac\",\"ci\",7" 又恢复连接。
             * 实测这类假掉线 300ms 就自己恢复，用户体感是「说着话突然断网/被退出对话」。 */
            cereg_state_.stat = arguments[0].int_value;
        } else if (arguments.size() >= 2) {
            int state_index = arguments[1].type == AtArgumentValue::Type::Int ? 1 : 0;
            cereg_state_.stat = arguments[state_index].int_value;
            if (arguments.size() >= state_index + 2) {
                cereg_state_.tac = arguments[state_index + 1].string_value;
                cereg_state_.ci = arguments[state_index + 2].string_value;
                if (arguments.size() >= state_index + 4) {
                    cereg_state_.AcT = arguments[state_index + 3].int_value;
                }
            }
        }

        bool new_network_ready = cereg_state_.stat == 1 || cereg_state_.stat == 5;
        if (new_network_ready != network_ready_) {
            ESP_LOGW(TAG, "CEREG stat=%d (args=%d) -> network_ready=%d", cereg_state_.stat,
                     (int)arguments.size(), (int)new_network_ready);
            network_ready_ = new_network_ready;
            if (on_network_state_changed_) {
                on_network_state_changed_(new_network_ready);
            }
        }
        if (new_network_ready) {
            xEventGroupSetBits(event_group_handle_, AT_EVENT_NETWORK_READY);
        } else if (cereg_state_.stat == 3) {
            xEventGroupSetBits(event_group_handle_, AT_EVENT_NETWORK_ERROR);
        }
    } else if (command == "CPIN" && arguments.size() >= 1) {
        if (arguments[0].string_value == "READY") {
            pin_ready_ = true;
        } else {
            pin_ready_ = false;
        }
    }
}
