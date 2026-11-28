#ifndef AIR780E_MQTT_H
#define AIR780E_MQTT_H

#include "at_uart.h"
#include "mqtt.h"
#include "tcp.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

/*
 * 基于 Air780eTcp（AT+CIPSTART + CIPSSL）自己实现的 MQTT 3.1.1 客户端。
 *
 * 只用 qos0：小智的控制通道只发 JSON 文本，qos0 足够；
 * 音频走另一条 UDP 通道（Air780eUdp）。
 *
 * 支持：CONNECT/CONNACK、PUBLISH(qos0)、SUBSCRIBE/SUBACK、PINGREQ/PINGRESP、DISCONNECT
 */
class Air780eMqtt : public Mqtt {
public:
    explicit Air780eMqtt(std::shared_ptr<AtUart> at_uart, int link_id = 0);
    ~Air780eMqtt() override;

    NetworkResult<> Connect(const std::string broker_address, int broker_port,
                            const std::string client_id, const std::string username,
                            const std::string password) override;
    void Disconnect() override;

    bool Publish(const std::string topic, const std::string payload, int qos = 0) override;
    bool Subscribe(const std::string topic, int qos = 0) override;
    bool Unsubscribe(const std::string topic) override;
    bool IsConnected() override;

private:
    std::shared_ptr<AtUart> at_uart_;
    std::unique_ptr<Tcp> tcp_;
    int link_id_ = 0;

    std::mutex rx_mutex_;
    std::string rx_buf_;

    std::atomic<bool> connected_{false};
    std::atomic<bool> connack_{false};
    std::atomic<bool> running_{false};
    TaskHandle_t reader_task_ = nullptr;

    void OnStreamData(const std::string& data);
    void ReaderLoop();
    static void ReaderEntry(void* arg);
    void HandlePacket(uint8_t header, const std::string& body);
    bool SendAll(const std::string& packet);
};

#endif  // AIR780E_MQTT_H
