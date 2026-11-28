#ifndef AIR780E_HTTP_H
#define AIR780E_HTTP_H

#include "at_uart.h"
#include "http.h"

#include <map>
#include <string>

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>

#define AIR780E_HTTP_DONE BIT0

/*
 * Air780E 的 HTTP 客户端，走模块自带的 HTTP 协议栈：
 *   AT+HTTPTERM（清理） → AT+HTTPSSL=<0|1> → AT+HTTPINIT → AT+HTTPPARA="CID",1
 *   → AT+HTTPPARA="URL","host/path" → AT+HTTPPARA="USERDATA","k: v\r\n..."（自定义头）
 *   → AT+HTTPDATA=<len>（POST 实体） → AT+HTTPACTION=<0|1>
 *   → URC +HTTPACTION:<method>,<status>,<len> → AT+HTTPREAD → AT+HTTPTERM
 *
 * 注意：AT+HTTPREAD 返回的是原始数据，走 AtUart 的"原始数据捕获"通道，二进制安全。
 */
class Air780eHttp : public Http {
public:
    explicit Air780eHttp(std::shared_ptr<AtUart> at_uart);
    ~Air780eHttp() override;

    void SetTimeout(int timeout_ms) override;
    void SetHeader(const std::string& key, const std::string& value) override;
    void SetContent(std::string&& content) override;
    void SetKeepAlive(bool enable) override {}

    NetworkResult<> Open(const std::string& method, const std::string& url) override;
    void Close() override;
    NetworkResult<int> Read(char* buffer, size_t buffer_size) override;
    NetworkResult<int> Write(const char* buffer, size_t buffer_size) override;
    NetworkResult<int> GetStatusCode() override;
    std::string GetResponseHeader(const std::string& key) const override;
    size_t GetBodyLength() override;
    std::string ReadAll() override;

private:
    std::shared_ptr<AtUart> at_uart_;
    EventGroupHandle_t event_group_ = nullptr;
    std::list<UrcCallback>::iterator urc_callback_it_;

    std::map<std::string, std::string> headers_;
    std::string content_;
    std::string body_;
    size_t read_offset_ = 0;
    /* 已经从模块 HTTP 响应里读到的字节偏移。
     * AT+HTTPREAD 单次最多 3356 字节，音乐/通知这类几十 KB 的响应必须按
     * offset 分块循环读取；否则只播开头一小段就"流结束"，表现为没有声音。 */
    size_t body_offset_ = 0;
    int status_code_ = 0;
    int body_len_ = 0;
    int timeout_ms_ = 30000;
    bool initialized_ = false;

    bool LoadBody();
};

#endif  // AIR780E_HTTP_H
