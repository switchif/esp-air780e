#include "air780e_udp.h"

#include "air780e_tcp.h"

Air780eUdp::Air780eUdp(std::shared_ptr<AtUart> at_uart, int link_id)
    : at_uart_(std::move(at_uart)), link_id_(link_id) {}

NetworkResult<> Air780eUdp::Connect(const std::string& host, int port) {
    tcp_ = std::make_unique<Air780eTcp>(at_uart_, false, true /* udp */, link_id_);
    tcp_->OnStream([this](const std::string& data) {
        if (message_callback_) {
            message_callback_(data);
        }
    });
    tcp_->OnDisconnected([this]() { connected_ = false; });

    if (auto result = tcp_->Connect(host, port); !result) {
        tcp_.reset();
        return Fail(result.error());
    }
    connected_ = true;
    return {};
}

void Air780eUdp::Disconnect() {
    connected_ = false;
    if (tcp_) {
        tcp_->Disconnect();
        tcp_.reset();
    }
}

int Air780eUdp::Send(const std::string& data) {
    if (!tcp_ || !connected_) {
        return -1;
    }
    return tcp_->Send(data);
}
