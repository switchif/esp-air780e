#ifndef AIR780E_TCP_H
#define AIR780E_TCP_H

#include "tcp.h"
#include "at_uart.h"

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>

#include <mutex>
#include <string>

#define AIR780E_TCP_CONNECTED    BIT0
#define AIR780E_TCP_ERROR        BIT1
#define AIR780E_TCP_RX_PENDING   BIT2

#define AIR780E_CONNECT_TIMEOUT_MS 12000
#define AIR780E_MAX_PACKET          1460

/*
 * Air780E 的连接通道（TCP/UDP 共用）。
 *
 * 小智同时需要 MQTT(TCP) 和 UDP 音频两条通道，所以统一用多链接模式（CIPMUX=1），
 * 每条通道有自己的 <link_id>（对应上层传下来的 connect_id：MQTT=0，UDP=2）：
 *   建连：AT+CIPSTART=<id>,"TCP"/"UDP",host,port
 *   发送：AT+CIPSEND=<id>,<len>
 *   接收：AT+CIPRXGET=<mode>,<id>,<len>
 *   断开：AT+CIPCLOSE=<id>
 * 与 ML307 用 MIPOPEN=<id>、EC801E 用 QIOPEN=1,<id> 的思路一致。
 */
class Air780eTcp : public Tcp {
public:
    Air780eTcp(std::shared_ptr<AtUart> at_uart, bool use_ssl, bool udp = false, int link_id = 0);
    ~Air780eTcp() override;

    NetworkResult<> Connect(const std::string& host, int port) override;
    void Disconnect() override;
    int Send(const std::string& data) override;

private:
    std::shared_ptr<AtUart> at_uart_;
    bool use_ssl_;
    bool udp_ = false;
    int link_id_ = 0;

    EventGroupHandle_t event_group_handle_ = nullptr;
    std::list<UrcCallback>::iterator urc_callback_it_;

    TaskHandle_t rx_task_ = nullptr;
    volatile bool running_ = false;
    volatile int pending_rlen_ = -1;
    /* 串口事务锁已上移到 AtUart::IoMutex()：
     * MQTT(link0)、UDP(link2) 和 HTTP（音乐/通知下载）都共享同一个 AtUart，
     * 任何「发命令 + 收原始数据」的操作都必须持有同一把锁，否则 HTTP 的
     * AT+HTTPREAD 原始数据会被 MQTT 接收任务的 StartRawCapture() 清空。 */
    /* 连续 "SEND OK" 丢失次数：偶尔丢一次不断链，连续多次才认为链路真的坏了 */
    int send_fail_streak_ = 0;
    /* 该链路是否不支持 CIPRXGET=3（HEX 读）。首次失败后置位，之后只走 mode 2，
     * 避免每次都白等一个超时把 io_mutex_ 长时间占住。 */
    bool hex_unsupported_ = false;

    /* 进程级只做一次：确保 CIPMUX=1，并处理 AT+HTTP 之后 CIP 栈被锁的情况 */
    static bool s_mux_ready;

    void StartRxTask();
    void StopRxTask();
    static void RxTaskEntry(void *arg);
    void RxLoop();
    size_t ReadOnce(size_t max_len);
};

#endif  // AIR780E_TCP_H
