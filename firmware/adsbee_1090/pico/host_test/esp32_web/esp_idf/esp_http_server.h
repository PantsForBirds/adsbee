#pragma once

// Just enough of ESP-IDF's web server for websocket_server.cpp. test_websocket_server.cc holds the model behind it.

#include <cstddef>
#include <cstdint>
#include <cstring>

// From esp/sdkconfig.
#define CONFIG_LWIP_TCP_SND_BUF_DEFAULT 4096
#define CONFIG_LWIP_TCP_MSS              1440
#define CONFIG_LWIP_UDP_RECVMBOX_SIZE    6

typedef int esp_err_t;
#define ESP_OK         0
#define ESP_FAIL       (-1)
#define ESP_ERR_NO_MEM 0x101
inline const char* esp_err_to_name(esp_err_t) { return "error"; }

typedef void* httpd_handle_t;
enum httpd_method_t { HTTP_DELETE = 0, HTTP_GET = 1 };

enum httpd_ws_type_t {
    HTTPD_WS_TYPE_CONTINUE = 0x0,
    HTTPD_WS_TYPE_TEXT = 0x1,
    HTTPD_WS_TYPE_BINARY = 0x2,
    HTTPD_WS_TYPE_CLOSE = 0x8,
    HTTPD_WS_TYPE_PING = 0x9,
    HTTPD_WS_TYPE_PONG = 0xA
};
enum httpd_ws_client_info_t { HTTPD_WS_CLIENT_INVALID, HTTPD_WS_CLIENT_HTTP, HTTPD_WS_CLIENT_WEBSOCKET };

struct httpd_ws_frame_t {
    bool final;
    bool fragmented;
    httpd_ws_type_t type;
    uint8_t* payload;
    size_t len;
};
struct httpd_req_t {
    int method;
    void* user_ctx;
    int fd;
};
struct httpd_uri_t {
    const char* uri;
    httpd_method_t method;
    esp_err_t (*handler)(httpd_req_t*);
    void* user_ctx;
    bool is_websocket;
    bool handle_ws_control_frames;
    const char* supported_subprotocol;
};

esp_err_t httpd_register_uri_handler(httpd_handle_t handle, const httpd_uri_t* uri);
typedef void (*httpd_work_fn_t)(void*);
esp_err_t httpd_queue_work(httpd_handle_t handle, httpd_work_fn_t work, void* arg);
esp_err_t httpd_sess_trigger_close(httpd_handle_t handle, int fd);
int httpd_req_to_sockfd(httpd_req_t* req);
httpd_ws_client_info_t httpd_ws_get_fd_info(httpd_handle_t handle, int fd);
esp_err_t httpd_ws_recv_frame(httpd_req_t* req, httpd_ws_frame_t* frame, size_t max_len);
esp_err_t httpd_ws_send_frame(httpd_req_t* req, httpd_ws_frame_t* frame);
