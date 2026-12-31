#include "websocket_server.hh"

#include "esp_heap_caps.h"
#include "hardware_capabilities.hh"  // Internal RAM heap guards.

#include "comms.hh"
#include "hal.hh"
#include "lwip/sockets.h"

/**
 * This helper function digs out the WebSocketServer stored in the user context of an HTTP request in order to allow the
 * Handler() function of the proper WebSocketServer to be called.
 */
esp_err_t ws_handler(httpd_req_t* req) {
    WebSocketServer* instance = static_cast<WebSocketServer*>(req->user_ctx);
    if (instance) {
        return instance->Handler(req);
    }
    return ESP_FAIL;
}

bool WebSocketServer::Init() {
    if (!send_mutex_) {
        send_mutex_ = xSemaphoreCreateMutex();
        if (!send_mutex_) {
            CONSOLE_ERROR("WebSocketServer::Init", "[%s] Failed to create send mutex.", config_.label);
            return false;
        }
    }

    // if (!config_.message_received_callback) {
    //     CONSOLE_WARNING("WebSocketServer::Init",
    //                     "[%s] Message received callback is nullptr, WebSocketServer will probably do nothing.",
    //                     config_.label);
    // }

    // Network console Websocket handler
    httpd_uri_t console_ws = {.uri = config_.uri,
                              .method = HTTP_GET,
                              // Pass in instance as user context to allow use of member functions in callbacks.
                              .handler = ws_handler,
                              .user_ctx = this,
                              .is_websocket = true,
                              // Answer PING / CLOSE ourselves so replies can't land mid-frame (see SendFrame()).
                              .handle_ws_control_frames = true,
                              .supported_subprotocol = nullptr};
    esp_err_t ret = httpd_register_uri_handler(config_.server, &console_ws);
    if (ret != ESP_OK) {
        CONSOLE_ERROR("WebSocketServer::Init", "[%s] Failed to register websocket URI handler due to error %s.",
                      config_.label, esp_err_to_name(ret));
        return false;
    }

    return true;
}

bool WebSocketServer::Update() {
    // Prune inactive network console clients.
    uint32_t timestamp_ms = get_time_since_boot_ms();  // Refresh timestamp to avoid negative values for time since last
                                                       // message (except for wraps)
    for (uint16_t i = 0; i < config_.num_clients_allowed; i++) {
        uint32_t last_ts = clients_[i].last_message_timestamp_ms;
        uint32_t time_since_last_message_ms = (last_ts <= timestamp_ms) ? (timestamp_ms - last_ts) : 0;
        if (config_.inactivity_timeout_ms > 0 && clients_[i].in_use &&
            time_since_last_message_ms > config_.inactivity_timeout_ms) {
            // Client is in use and has timed out.
            int client_fd = clients_[i].client_fd;
            CONSOLE_WARNING("WebSocketServer::Update",
                            "[%s] Network console client %d with fd %d timed out after %lu ms.", config_.label, i,
                            client_fd, time_since_last_message_ms);
            DropClient(client_fd);
        }
    }

    const bool has_dropped_clients = std::any_of(std::begin(dropped_clients_), std::end(dropped_clients_),
                                                 [](const DroppedClient& client) { return client.fd >= 0; });
    if (has_dropped_clients && timestamp_ms - last_close_request_timestamp_ms_ >= kCloseRequestIntervalMs) {
        last_close_request_timestamp_ms_ = timestamp_ms;
        httpd_queue_work(
            config_.server, [](void* server) { static_cast<WebSocketServer*>(server)->CloseDroppedClients(); }, this);
    }
    return true;
}

void WebSocketServer::CloseDroppedClients() {
    for (DroppedClient& client : dropped_clients_) {
        portENTER_CRITICAL(&clients_lock_);
        const int client_fd = client.fd;
        const bool ask_again = client.num_calls_to_wait == 0;
        client.num_calls_to_wait = ask_again ? kWebServerQueueLen : client.num_calls_to_wait - 1;
        portEXIT_CRITICAL(&clients_lock_);
        if (client_fd < 0) continue;

        if (httpd_ws_get_fd_info(config_.server, client_fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
            // Closed, or the client left and httpd is about to close it.
            portENTER_CRITICAL(&clients_lock_);
            if (client.fd == client_fd) client.fd = -1;
            portEXIT_CRITICAL(&clients_lock_);
        } else if (ask_again) {
            httpd_sess_trigger_close(config_.server, client_fd);
        }
    }
}

esp_err_t WebSocketServer::Handler(httpd_req_t* req) {
    int client_fd = httpd_req_to_sockfd(req);

    if (req->method == HTTP_GET) {
        CONSOLE_INFO("WebSocketServer::Handler", " [%s] Handshake done, new connection was opened.", config_.label);
        uint32_t free_heap_bytes = HardwareCapabilities::GetInternalFreeBytes();
        bool heap_ok = free_heap_bytes >= kMinFreeHeapBytesToAcceptClient;
        if (!heap_ok) {
            CONSOLE_WARNING("WebSocketServer::Handler",
                            "[%s] Rejecting websocket connection: %lu Bytes of heap free, need at least %lu.",
                            config_.label, (unsigned long)free_heap_bytes,
                            (unsigned long)kMinFreeHeapBytesToAcceptClient);
        }
        if (!heap_ok || !AddClient(client_fd)) {
            CONSOLE_ERROR("WebSocketServer::Handler", "[%s] Rejecting websocket connection.", config_.label);
            // Close with status 1013 (try again later), which the web pages show as a notice.
            uint8_t close_status[] = {1013 >> 8, 1013 & 0xFF};
            httpd_ws_frame_t ws_pkt = {.final = true,
                                       .fragmented = false,
                                       .type = HTTPD_WS_TYPE_CLOSE,
                                       .payload = close_status,
                                       .len = sizeof(close_status)};

            httpd_ws_send_frame(req, &ws_pkt);

            // Return error to reject the connection
            return ESP_FAIL;
        }
        if (config_.post_connect_callback) {
            config_.post_connect_callback(this, client_fd);
        }

        return ESP_OK;
    }
    httpd_ws_frame_t ws_pkt;
    uint8_t* buf = NULL;
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
    ws_pkt.type = config_.send_as_binary ? HTTPD_WS_TYPE_BINARY : HTTPD_WS_TYPE_TEXT;
    /* Set max_len = 0 to get the frame len */
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        CONSOLE_ERROR("WebSocketServer::Handler", "[%s] httpd_ws_recv_frame failed to get frame len with %d.",
                      config_.label, ret);
        return ret;
    }
    if (ws_pkt.type == HTTPD_WS_TYPE_PING || ws_pkt.type == HTTPD_WS_TYPE_PONG || ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
        return HandleControlFrame(req, client_fd, ws_pkt);
    }
    CONSOLE_INFO("WebSocketServer::Handler", "[%s] frame len is %d.", config_.label, ws_pkt.len);
    if (ws_pkt.len) {
        /* ws_pkt.len + 1 is for NULL termination as we are expecting a string */
        buf = (uint8_t*)calloc(1, ws_pkt.len + 1);
        if (buf == NULL) {
            CONSOLE_ERROR("WebSocketServer::Handler", "[%s] Failed to calloc memory for buf.", config_.label);
            return ESP_ERR_NO_MEM;
        }
        ws_pkt.payload = buf;
        /* Set max_len = ws_pkt.len to get the frame payload */
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret != ESP_OK) {
            CONSOLE_ERROR("WebSocketServer::Handler", "[%s] httpd_ws_recv_frame failed with %d.", config_.label, ret);
            free(buf);
            if (config_.pre_disconnect_callback) {
                config_.pre_disconnect_callback(this, client_fd);
            }
            return ret;  // httpd closes the session on handler error, triggering ws_close_fd.
        }

        UpdateActivityTimer(client_fd);
        // Don't print packet payload, it's not safe if it's binary data that isn't null-terminated.
        // CONSOLE_INFO("WebSocketServer::Handler", "[%s] Got packet with message: %s", config_.label, ws_pkt.payload);
        if (config_.message_received_callback) {
            config_.message_received_callback(this, client_fd, ws_pkt);
        }
    }

    free(buf);
    return ret;
}

bool WebSocketServer::AddClient(int client_fd) {
    for (int i = 0; i < config_.num_clients_allowed; i++) {
        if (!clients_[i].in_use) {
            clients_[i].in_use = true;
            clients_[i].client_fd = client_fd;
            clients_[i].last_message_timestamp_ms = get_time_since_boot_ms();
            clients_[i].stalled = false;
            struct timeval send_timeout = {.tv_sec = kClientSendTimeoutMs / 1000,
                                           .tv_usec = (kClientSendTimeoutMs % 1000) * 1000};
            if (setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &send_timeout, sizeof(send_timeout)) != 0) {
                CONSOLE_WARNING("WebSocketServer::AddClient", "[%s] Failed to set send timeout on fd %d.",
                                config_.label, client_fd);
            }
            CONSOLE_INFO("WebSocketServer::AddClient", "[%s] New client stored at index %d.", config_.label, i);
            return true;
        }
    }
    CONSOLE_ERROR("WebSocketServer::AddClient", "[%s] Can't connect additional clients, already reached maximum of %d.",
                  config_.label, config_.num_clients_allowed);
    return false;
}

bool WebSocketServer::RemoveClient(int client_fd) {
    portENTER_CRITICAL(&clients_lock_);
    for (DroppedClient& client : dropped_clients_) {
        if (client.fd == client_fd) client.fd = -1;  // Closed: another connection can get this file descriptor now.
    }
    const int index = StopTracking(client_fd);
    portEXIT_CRITICAL(&clients_lock_);
    if (index >= 0) {
        CONSOLE_INFO("WebSocketServer::RemoveClient", "[%s] Client %d with fd %d removed.", config_.label, index,
                     client_fd);
        return true;
    }
    CONSOLE_INFO(
        "WebSocketServer::RemoveClient",
        "[%s] Client with fd %d not found; it belong to a different websocket server or may have already been removed.",
        config_.label, client_fd);
    return false;
}

int WebSocketServer::StopTracking(int client_fd) {
    for (int i = 0; i < config_.num_clients_allowed; i++) {
        if (clients_[i].in_use && clients_[i].client_fd == client_fd) {
            clients_[i].in_use = false;
            clients_[i].client_fd = -1;
            return i;
        }
    }
    return -1;
}

bool WebSocketServer::HeapAllowsSend() {
    uint32_t free_heap_bytes = HardwareCapabilities::GetInternalFreeBytes();
    if (free_heap_bytes >= kMinFreeHeapBytesToBroadcast) {
        return true;
    }
    // Sending queues TCP segments on the heap; when it's this low, dropping the message is the safe choice.
    uint32_t timestamp_ms = get_time_since_boot_ms();
    if (timestamp_ms - last_low_heap_warning_timestamp_ms_ > kLowHeapWarningIntervalMs) {
        last_low_heap_warning_timestamp_ms_ = timestamp_ms;
        CONSOLE_WARNING("WebSocketServer::HeapAllowsSend",
                        "[%s] Dropping messages while heap is low (%lu Bytes free, need %lu).", config_.label,
                        (unsigned long)free_heap_bytes, (unsigned long)kMinFreeHeapBytesToBroadcast);
    }
    return false;
}

void WebSocketServer::BroadcastMessage(const char* message, int16_t len_bytes) {
    if (GetNumClients() == 0 || !HeapAllowsSend()) {
        return;
    }
    for (int i = 0; i < config_.num_clients_allowed; i++) {
        if (clients_[i].in_use) {
            SendMessageToClientIndex(i, message, len_bytes);
        }
    }
}

bool WebSocketServer::SendMessageToClient(int client_fd, const char* message, int16_t len_bytes) {
    if (!HeapAllowsSend()) {
        return false;
    }
    for (int i = 0; i < config_.num_clients_allowed; i++) {
        if (clients_[i].in_use && clients_[i].client_fd == client_fd) {
            return SendMessageToClientIndex(i, message, len_bytes);
        }
    }
    return false;
}

bool WebSocketServer::SendMessageToClientIndex(uint16_t i, const char* message, int16_t len_bytes) {
    int client_fd = clients_[i].client_fd;
    uint32_t writable_timeout_ms = clients_[i].stalled ? 0 : kClientWritableTimeoutMs;
    if (SendMessageFrame(client_fd, message, len_bytes, writable_timeout_ms) == WebSocketFrameWriter::kSent) {
        clients_[i].stalled = false;
        return true;
    }
    if (!clients_[i].in_use || clients_[i].client_fd != client_fd) {
        return false;  // Dropped by SendFrame().
    }
    uint32_t timestamp_ms = get_time_since_boot_ms();
    if (!clients_[i].stalled) {
        clients_[i].stalled = true;
        clients_[i].stalled_timestamp_ms = timestamp_ms;
    } else if (timestamp_ms - clients_[i].stalled_timestamp_ms >= kClientStallTimeoutMs) {
        CONSOLE_WARNING("WebSocketServer::BroadcastMessage", "[%s] Dropping client %d: stalled for %lu ms.",
                        config_.label, i, (unsigned long)(timestamp_ms - clients_[i].stalled_timestamp_ms));
        DropClient(client_fd);
    }
    return false;
}

void WebSocketServer::DropClient(int client_fd) {
    portENTER_CRITICAL(&clients_lock_);
    // Not tracked any more: the session closed meanwhile, and another connection can have this file descriptor.
    const bool tracked = StopTracking(client_fd) >= 0;
    if (tracked) {
        for (DroppedClient& client : dropped_clients_) {
            if (client.fd >= 0) continue;
            client = {.fd = client_fd, .num_calls_to_wait = kWebServerQueueLen};
            break;
        }
    }
    portEXIT_CRITICAL(&clients_lock_);
    if (tracked) httpd_sess_trigger_close(config_.server, client_fd);
}

uint16_t WebSocketServer::GetClientFds(int* client_fds) const {
    uint16_t num_clients = 0;
    for (uint16_t i = 0; i < kMaxNumClients; i++) {
        if (clients_[i].in_use) client_fds[num_clients++] = clients_[i].client_fd;
    }
    return num_clients;
}

bool WebSocketServer::ClientIsWritable(int client_fd, uint32_t timeout_ms) {
    fd_set write_fds;
    FD_ZERO(&write_fds);
    FD_SET(client_fd, &write_fds);
    struct timeval timeout = {.tv_sec = static_cast<time_t>(timeout_ms / 1000),
                              .tv_usec = static_cast<suseconds_t>((timeout_ms % 1000) * 1000)};
    return lwip_select(client_fd + 1, nullptr, &write_fds, nullptr, &timeout) > 0;
}

esp_err_t WebSocketServer::SendMessage(int client_fd, const char* message, int16_t len_bytes) {
    return SendMessageFrame(client_fd, message, len_bytes, kClientWritableTimeoutMs) == WebSocketFrameWriter::kSent
               ? ESP_OK
               : ESP_FAIL;
}

WebSocketFrameWriter::Result WebSocketServer::SendMessageFrame(int client_fd, const char* message, int16_t len_bytes,
                                                               uint32_t writable_timeout_ms) {
    if (len_bytes > kWebSocketMessageMaxLen) {
        CONSOLE_ERROR("WebSocketServer::SendMessage",
                      "[%s] Message length %d exceeds maximum of %d, truncating message.", config_.label, len_bytes,
                      kWebSocketMessageMaxLen);
        len_bytes = kWebSocketMessageMaxLen;
    }
    uint16_t message_len_bytes = len_bytes > 0 ? len_bytes : strnlen(message, kWebSocketMessageMaxLen);
    return SendFrame(client_fd, config_.send_as_binary ? HTTPD_WS_TYPE_BINARY : HTTPD_WS_TYPE_TEXT,
                     (const uint8_t*)message, message_len_bytes, writable_timeout_ms);
}

// Adapts an lwIP socket to WebSocketFrameWriter.
struct FrameSocket {
    int fd;

    bool WaitWritable(uint32_t timeout_ms) { return WebSocketServer::ClientIsWritable(fd, timeout_ms); }
    int Send(const uint8_t* data, size_t num_bytes, bool wait) {
        return lwip_send(fd, data, num_bytes, wait ? 0 : MSG_DONTWAIT);  // A waiting send ends at SO_SNDTIMEO.
    }
    uint32_t TimeMs() { return get_time_since_boot_ms(); }
};

WebSocketFrameWriter::Result WebSocketServer::SendFrame(int client_fd, httpd_ws_type_t type, const uint8_t* payload,
                                                        uint16_t len_bytes, uint32_t writable_timeout_ms) {
    if (!send_mutex_ || xSemaphoreTake(send_mutex_, pdMS_TO_TICKS(kSendMutexTimeoutMs)) != pdTRUE) {
        return WebSocketFrameWriter::kSkipped;
    }
    if (httpd_ws_get_fd_info(config_.server, client_fd) == HTTPD_WS_CLIENT_INVALID) {
        xSemaphoreGive(send_mutex_);
        RemoveClient(client_fd);  // The session is gone.
        return WebSocketFrameWriter::kSkipped;
    }
    FrameSocket socket = {client_fd};
    WebSocketFrameWriter::Result result =
        WebSocketFrameWriter::WriteFrame(socket, type, payload, len_bytes, writable_timeout_ms, kClientSendTimeoutMs);
    xSemaphoreGive(send_mutex_);
    if (result == WebSocketFrameWriter::kBroken) {
        CONSOLE_WARNING("WebSocketServer::SendFrame", "[%s] Dropping client with fd %d: frame not sent completely.",
                        config_.label, client_fd);
        DropClient(client_fd);
    }
    return result;
}

esp_err_t WebSocketServer::HandleControlFrame(httpd_req_t* req, int client_fd, httpd_ws_frame_t& ws_pkt) {
    uint8_t payload[kControlFramePayloadMaxLen] = {0};
    if (ws_pkt.len > kControlFramePayloadMaxLen) {
        CONSOLE_WARNING("WebSocketServer::HandleControlFrame", "[%s] Control frame too long (%d Bytes), closing.",
                        config_.label, ws_pkt.len);
        return ESP_FAIL;
    }
    if (ws_pkt.len > 0) {
        ws_pkt.payload = payload;
        esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, sizeof(payload));
        if (ret != ESP_OK) {
            return ret;
        }
    }
    UpdateActivityTimer(client_fd);

    switch (ws_pkt.type) {
        case HTTPD_WS_TYPE_PING: {
            SendFrame(client_fd, HTTPD_WS_TYPE_PONG, payload, ws_pkt.len, 0);  // A skipped PONG is acceptable.
            return ESP_OK;
        }
        case HTTPD_WS_TYPE_CLOSE: {
            SendFrame(client_fd, HTTPD_WS_TYPE_CLOSE, nullptr, 0, 0);
            if (config_.pre_disconnect_callback) {
                config_.pre_disconnect_callback(this, client_fd);
            }
            RemoveClient(client_fd);  // Stop broadcasting to it now; ws_close_fd will find it already removed.
            // Must return ESP_OK: httpd queues its own close for this session slot. An error deletes the session now,
            // and the queued close could then reset the next connection accepted into that slot.
            return ESP_OK;
        }
        default:
            return ESP_OK;  // PONG: nothing to do beyond the activity timer.
    }
}

bool WebSocketServer::UpdateActivityTimer(int client_fd) {
    for (int i = 0; i < config_.num_clients_allowed; i++) {
        if (clients_[i].client_fd == client_fd) {
            clients_[i].last_message_timestamp_ms = get_time_since_boot_ms();
            return true;
        }
    }
    return false;  // Couldn't find client.
}