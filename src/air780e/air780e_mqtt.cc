#include "air780e_mqtt.h"

#include "air780e_tcp.h"

#include <esp_log.h>

#define TAG "Air780eMqtt"

namespace {

void AppendRemainingLength(std::string& out, size_t len) {
    do {
        uint8_t byte = static_cast<uint8_t>(len % 128);
        len /= 128;
        if (len > 0) {
            byte |= 0x80;
        }
        out.push_back(static_cast<char>(byte));
    } while (len > 0);
}

/* MQTT 的 UTF-8 字符串：2 字节大端长度 + 内容 */
std::string MqttString(const std::string& s) {
    std::string out;
    out.push_back(static_cast<char>((s.size() >> 8) & 0xFF));
    out.push_back(static_cast<char>(s.size() & 0xFF));
    out += s;
    return out;
}

}  // namespace

Air780eMqtt::Air780eMqtt(std::shared_ptr<AtUart> at_uart, int link_id)
    : at_uart_(std::move(at_uart)), link_id_(link_id) {}

Air780eMqtt::~Air780eMqtt() {
    Disconnect();
}

NetworkResult<> Air780eMqtt::Connect(const std::string broker_address, int broker_port,
                                     const std::string client_id, const std::string username,
                                     const std::string password) {
    Disconnect();

    /* 必须清空接收缓冲：上一次连接可能留下半个 MQTT 包，不清掉的话新连接的数据
     * 接在残留后面，整个字节流就错位了（表现：把文本当成 CONNACK，
     * 打出 "CONNACK refused, code 81/101" 这种非法返回码）。 */
    {
        std::lock_guard<std::mutex> lock(rx_mutex_);
        rx_buf_.clear();
    }
    connack_ = false;

    /* 8883 走 TLS，1883 走明文；这里按端口判断 */
    bool use_ssl = (broker_port == 8883 || broker_port == 8884);
    tcp_ = std::make_unique<Air780eTcp>(at_uart_, use_ssl, false, link_id_);

    tcp_->OnStream([this](const std::string& data) { OnStreamData(data); });
    tcp_->OnDisconnected([this]() {
        connected_ = false;
        if (on_disconnected_callback_) {
            on_disconnected_callback_();
        }
    });

    if (auto result = tcp_->Connect(broker_address, broker_port); !result) {
        tcp_.reset();
        return Fail(result.error());
    }

    uint8_t flags = 0x02;  /* clean session */
    if (!username.empty()) {
        flags |= 0x80;
    }
    if (!password.empty()) {
        flags |= 0x40;
    }

    std::string variable;
    variable += MqttString("MQTT");
    variable.push_back(4);  /* protocol level 3.1.1 */
    variable.push_back(static_cast<char>(flags));
    variable.push_back(static_cast<char>((keep_alive_seconds_ >> 8) & 0xFF));
    variable.push_back(static_cast<char>(keep_alive_seconds_ & 0xFF));
    variable += MqttString(client_id);
    if (!username.empty()) {
        variable += MqttString(username);
    }
    if (!password.empty()) {
        variable += MqttString(password);
    }

    std::string packet;
    packet.push_back(static_cast<char>(0x10));  /* CONNECT */
    AppendRemainingLength(packet, variable.size());
    packet += variable;

    if (!SendAll(packet)) {
        tcp_->Disconnect();
        tcp_.reset();
        return Fail(NetworkError::ProtocolError());
    }

    connack_ = false;
    connected_ = false;
    running_ = true;
    xTaskCreate(ReaderEntry, "air780e_mqtt", 4096, this, 5, &reader_task_);

    for (int i = 0; i < 100 && !connack_; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (!connack_) {
        ESP_LOGE(TAG, "CONNACK timeout");
        Disconnect();
        return Fail(NetworkError::ConnectFailed());
    }

    connected_ = true;
    ESP_LOGI(TAG, "MQTT connected to %s:%d", broker_address.c_str(), broker_port);
    if (on_connected_callback_) {
        on_connected_callback_();
    }
    return {};
}

void Air780eMqtt::Disconnect() {
    running_ = false;
    if (connected_ && tcp_) {
        std::string bye;
        bye.push_back(static_cast<char>(0xE0));  /* DISCONNECT */
        bye.push_back(0);
        SendAll(bye);
    }
    connected_ = false;
    if (tcp_) {
        tcp_->Disconnect();
        tcp_.reset();
    }
}

bool Air780eMqtt::IsConnected() {
    return connected_ && tcp_ && tcp_->connected();
}

bool Air780eMqtt::Publish(const std::string topic, const std::string payload, int qos) {
    /* 注意：不能用 IsConnected() 判断。上层在 on_connected 回调里会立刻发第一条消息，
     * 那一刻底层 TCP 已经连通、CONNACK 也收到了，但本对象的 connected_ 可能还没置位，
     * 导致第一条消息被误拒。这里只看底层连接。 */
    if (!tcp_ || !tcp_->connected()) {
        return false;
    }
    /* 只支持 qos0：qos1/2 需要 packet id 与 PUBACK，小智控制通道用不到 */
    std::string variable = MqttString(topic) + payload;
    std::string packet;
    packet.push_back(static_cast<char>(0x30));
    AppendRemainingLength(packet, variable.size());
    packet += variable;
    return SendAll(packet);
}

bool Air780eMqtt::Subscribe(const std::string topic, int qos) {
    if (!tcp_ || !tcp_->connected()) {
        return false;
    }
    std::string variable;
    variable.push_back(0);  /* packet id = 1（只用一条订阅） */
    variable.push_back(1);
    variable += MqttString(topic);
    variable.push_back(static_cast<char>(qos));

    std::string packet;
    packet.push_back(static_cast<char>(0x82));
    AppendRemainingLength(packet, variable.size());
    packet += variable;
    return SendAll(packet);
}

bool Air780eMqtt::Unsubscribe(const std::string topic) {
    if (!IsConnected()) {
        return false;
    }
    std::string variable;
    variable.push_back(0);
    variable.push_back(2);
    variable += MqttString(topic);

    std::string packet;
    packet.push_back(static_cast<char>(0xA2));
    AppendRemainingLength(packet, variable.size());
    packet += variable;
    return SendAll(packet);
}

bool Air780eMqtt::SendAll(const std::string& packet) {
    if (!tcp_) {
        return false;
    }
    int sent = tcp_->Send(packet);
    if (sent != static_cast<int>(packet.size())) {
        ESP_LOGE(TAG, "send failed: %d/%d", sent, (int)packet.size());
        return false;
    }
    return true;
}

void Air780eMqtt::OnStreamData(const std::string& data) {
    std::lock_guard<std::mutex> lock(rx_mutex_);
    rx_buf_ += data;
}

void Air780eMqtt::ReaderEntry(void* arg) {
    static_cast<Air780eMqtt*>(arg)->ReaderLoop();
}

void Air780eMqtt::ReaderLoop() {
    TickType_t last_ping = xTaskGetTickCount();
    const TickType_t ping_interval = pdMS_TO_TICKS(keep_alive_seconds_ * 500);

    while (running_) {
        bool have_frame = false;
        uint8_t header = 0;
        std::string body;

        {
            std::lock_guard<std::mutex> lock(rx_mutex_);
            if (rx_buf_.size() >= 2) {
                size_t pos = 1;
                size_t len = 0;
                size_t mul = 1;
                bool length_ok = false;
                while (pos < rx_buf_.size() && mul <= 128 * 128 * 128) {
                    uint8_t byte = static_cast<uint8_t>(rx_buf_[pos++]);
                    len += (byte & 0x7F) * mul;
                    mul *= 128;
                    if ((byte & 0x80) == 0) {
                        length_ok = true;
                        break;
                    }
                }
                if (length_ok && rx_buf_.size() >= pos + len) {
                    header = static_cast<uint8_t>(rx_buf_[0]);
                    body = rx_buf_.substr(pos, len);
                    rx_buf_.erase(0, pos + len);
                    have_frame = true;
                }
            }
        }

        if (have_frame) {
            HandlePacket(header, body);
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        if (xTaskGetTickCount() - last_ping > ping_interval) {
            last_ping = xTaskGetTickCount();
            if (connected_) {
                std::string ping;
                ping.push_back(static_cast<char>(0xC0));  /* PINGREQ */
                ping.push_back(0);
                SendAll(ping);
            }
        }
    }

    reader_task_ = nullptr;
    vTaskDelete(NULL);
}

void Air780eMqtt::HandlePacket(uint8_t header, const std::string& body) {
    switch (header >> 4) {
        case 2:  /* CONNACK */
            if (connack_) {
                /* 已经连接成功后又解析出 CONNACK：几乎一定是接收字节流错位，
                 * 把某段 PUBLISH / AT 残留当成了 CONNACK 包头。若继续按这个
                 * 错位的长度往后切，后面每一帧都会错（日志里表现为连续
                 * CONNACK refused，body 里能看到设备标识、"state":" 之类的片段），
                 * 打断/回复这类关键消息就整段丢失。
                 * 这里直接丢弃剩余接收缓冲，让下一批 TCP 数据重新对齐。 */
                ESP_LOGW(TAG, "Unexpected CONNACK after connect -> resync rx buffer");
                {
                    std::lock_guard<std::mutex> lock(rx_mutex_);
                    rx_buf_.clear();
                }
                break;
            }
            if (body.size() >= 2) {
                if (static_cast<uint8_t>(body[1]) == 0) {
                    connack_ = true;
                } else {
                    /* 正常不会走到这里（CONNACK 只在连接时出现一次）。出现说明
                     * 接收字节流错位，把别的数据当成了 CONNACK 包。打印原始字节定位。 */
                    char hex[80] = {0};
                    size_t n = body.size() < 10 ? body.size() : 10;
                    for (size_t i = 0; i < n; i++) {
                        snprintf(hex + i * 3, 4, "%02x ", static_cast<uint8_t>(body[i]));
                    }
                    ESP_LOGE(TAG, "CONNACK refused, code %d (hdr=0x%02x body=%d: %s)",
                             static_cast<uint8_t>(body[1]), header, static_cast<int>(body.size()),
                             hex);
                }
            }
            break;

        case 3: {  /* PUBLISH */
            if (body.size() < 2) {
                break;
            }
            size_t topic_len = (static_cast<uint8_t>(body[0]) << 8) | static_cast<uint8_t>(body[1]);
            if (body.size() < 2 + topic_len) {
                break;
            }
            std::string topic = body.substr(2, topic_len);
            /* QoS>0 时 topic 之后还有 2 字节 packet identifier，不算进 payload，
             * 否则 JSON 前两个字节是垃圾，解析必失败。 */
            size_t offset = 2 + topic_len;
            size_t qos = (header >> 1) & 0x03;
            if (qos > 0 && body.size() >= offset + 2) {
                offset += 2;
            }
            if (body.size() < offset) {
                break;
            }
            std::string payload = body.substr(offset);
            if (on_message_callback_) {
                on_message_callback_(topic, payload);
            }
            break;
        }

        case 9:   /* SUBACK */
        case 13:  /* PINGRESP */
        case 4:   /* PUBACK */
            break;

        default:
            ESP_LOGD(TAG, "ignore packet type %d", header >> 4);
            break;
    }
}
