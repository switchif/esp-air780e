#ifndef AIR780E_UDP_H
#define AIR780E_UDP_H

#include "at_uart.h"
#include "tcp.h"
#include "udp.h"

#include <memory>

/*
 * Air780E 的 UDP 通道（小智的音频走这条）。
 * 直接复用 Air780eTcp 的 UDP 模式：AT+CIPSTART="UDP",host,port + CIPSEND + CIPRXGET。
 */
class Air780eUdp : public Udp {
public:
    explicit Air780eUdp(std::shared_ptr<AtUart> at_uart, int link_id = 2);
    ~Air780eUdp() override = default;

    NetworkResult<> Connect(const std::string& host, int port) override;
    void Disconnect() override;
    int Send(const std::string& data) override;

private:
    std::shared_ptr<AtUart> at_uart_;
    std::unique_ptr<Tcp> tcp_;
    int link_id_ = 2;
};

#endif  // AIR780E_UDP_H
