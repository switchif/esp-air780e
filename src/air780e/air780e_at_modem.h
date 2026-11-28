#ifndef _AIR780E_AT_MODEM_H_
#define _AIR780E_AT_MODEM_H_

#include "at_modem.h"

/*
 * 合宙 Air780E（移芯 EC618 平台）驱动。
 *
 * Air780E 的 AT 是 SIMCom 风格：AT+CIPSTART / AT+CIPSEND / AT+CIPRXGET / AT+CIPSSL，
 * 与 ML307 的 AT+MIPOPEN、EC801E 的 AT+QIOPEN 都不兼容，所以单独一个类。
 *
 * 当前实现：Tcp / Ssl（Ssl 用 CIPSSL=1 + CIPSTART，模块自动握手）
 *           WebSocket 走通用实现（内部调用 CreateTcp/CreateSsl）
 * 未实现：Http / Udp / Mqtt（Create* 返回 nullptr）
 */
class Air780eAtModem : public AtModem {
public:
    Air780eAtModem(std::shared_ptr<AtUart> at_uart);
    ~Air780eAtModem() override = default;

    std::unique_ptr<Http> CreateHttp(int connect_id) override;
    std::unique_ptr<Tcp> CreateTcp(int connect_id) override;
    std::unique_ptr<Tcp> CreateSsl(int connect_id) override;
    std::unique_ptr<Udp> CreateUdp(int connect_id) override;
    std::unique_ptr<Mqtt> CreateMqtt(int connect_id) override;
    std::unique_ptr<WebSocket> CreateWebSocket(int connect_id) override;
};

#endif  // _AIR780E_AT_MODEM_H_
