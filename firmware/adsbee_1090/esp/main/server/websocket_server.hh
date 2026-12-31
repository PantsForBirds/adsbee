#ifndef WEBSOCKET_MANAGER_HH_
#define WEBSOCKET_MANAGER_HH_

#include <algorithm>
#include <functional>

#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "websocket_frame_writer.hh"

class WebSocketServer {
   public:
    static const uint16_t kWebSocketLabelMaxLen =
        100;  // Number of chars available for label used in WebSocketManager error messages.
    static const uint16_t kMaxNumClients =
        8;  // Sizes the per-server client arrays. The three live endpoints each set num_clients_allowed=4, so 8 leaves
            // headroom while saving internal SRAM vs the old 20. See config_.num_clients_allowed for the runtime limit.
    static const uint16_t kURIMaxLen = 200;
    static const uint32_t kInactivityTimeoutMsDefault =
        60 * 60e3;  // 1 hour default inactivity timeout for network console clients.
    static const uint16_t kWebSocketMessageMaxLen = 4000;  // Maximum size of a single websocket message.

    // Heap guards. A browser page opens three websockets (console, metrics, aircraft) and each pins several kB of
    // httpd/lwIP buffers; the aircraft stream additionally sends one frame per aircraft per second per client. On the
    // PSRAM-less ESP32-S3 the heap is tight enough that one extra page can exhaust it, which starves WiFi/lwIP
    // allocations and takes the ESP32 down. Refuse new clients and skip broadcasts while free heap is low so the web UI
    // degrades (stale map, rejected tab) instead of crashing the device.
    static constexpr uint32_t kMinFreeHeapBytesToAcceptClient = 36 * 1024;
    static constexpr uint32_t kMinFreeHeapBytesToBroadcast = 14 * 1024;
    static constexpr uint32_t kLowHeapWarningIntervalMs = 5000;
    // How long a frame write waits for another write to the same server to finish before the frame is dropped.
    static constexpr uint32_t kSendMutexTimeoutMs = 100;
    static constexpr uint16_t kControlFramePayloadMaxLen = 125;  // RFC 6455 section 5.5.
    // Frame writes block the caller, so a client gets this long to make room for a frame. After that it counts as
    // stalled: its frames are skipped without waiting until its socket is writable again.
    static constexpr uint32_t kClientWritableTimeoutMs = 250;
    // A frame the socket took part of gets this long to finish before the client is dropped.
    static constexpr uint32_t kClientSendTimeoutMs = 1000;
    // A client that stays stalled for this long is dropped.
    static constexpr uint32_t kClientStallTimeoutMs = 10000;
    static constexpr uint32_t kCloseRequestIntervalMs = 1000;
    static constexpr uint8_t kWebServerQueueLen = CONFIG_LWIP_UDP_RECVMBOX_SIZE;  // httpd's control socket.
    // ClientIsWritable() guarantees room for this much: lwIP reports a socket writable while more than TCP_SNDLOWAT
    // (here 2 * MSS + 1) bytes of its send buffer are free. Broadcasts keep to this length so a frame never fits only in
    // part. The send buffer itself is kept small (4 KB), since every client pins up to that much heap.
    static constexpr uint16_t kNonBlockingMessageMaxLen = 2048;
    static_assert(kNonBlockingMessageMaxLen + 4 <=
                  std::min(std::max(CONFIG_LWIP_TCP_SND_BUF_DEFAULT / 2, 2 * CONFIG_LWIP_TCP_MSS + 1),
                           CONFIG_LWIP_TCP_SND_BUF_DEFAULT - 1));

    struct WebSocketServerConfig {
        char label[kWebSocketLabelMaxLen] = "Untitled";
        httpd_handle_t server;
        char uri[kURIMaxLen] = "/your-websocket-uri";
        uint16_t num_clients_allowed = kMaxNumClients;
        bool send_as_binary = false;  // Set to true if sending anything other than ASCII.
        // Time without a message before a network console client is disconnected.
        uint32_t inactivity_timeout_ms = kInactivityTimeoutMsDefault;
        // Callback function that gets executed when the websocket connects.
        std::function<void(WebSocketServer *ws_server, int client_fd)> post_connect_callback = nullptr;
        // Callback function that gets executed when the websocket disconnects.
        std::function<void(WebSocketServer *ws_server, int client_fd)> pre_disconnect_callback = nullptr;
        // Callback function that gets executed when a message is received via the websocket.
        std::function<void(WebSocketServer *ws_server, int client_fd, httpd_ws_frame_t &ws_pkt)>
            message_received_callback = nullptr;
    };

    /**
     * Constructor.
     */
    WebSocketServer(WebSocketServerConfig config_in) : config_(config_in) {};

    /**
     * Default constructor.
     */
    WebSocketServer() {};

    bool Init();
    bool Update();

    uint16_t GetNumClients() const {
        uint16_t count = 0;
        for (uint16_t i = 0; i < kMaxNumClients; i++) {
            if (clients_[i].in_use) count++;
        }
        return count;
    }
    uint16_t GetNumClientsAllowed() const { return config_.num_clients_allowed; }

    /**
     * Send a message to all clients currently connected to this websocket.
     * @param[in] message Null-terminated string to send.
     * @param[in] len_bytes Optional value for length of message to send, in case the full string in message should not
     * be sent. Does not add a null terminator.
     */
    void BroadcastMessage(const char *message, int16_t len_bytes = -1);

    /**
     * Send a message to a specific client matching the provided client file descriptor.
     * @param[in] client_fd Websocket file descriptor for the client to send the message to.
     * @param[in] message Null-terminated string to send.
     * @param[in] len_bytes Optional value for length of message to send, in case the full string in message should not
     * be sent. Does not add a null terminator.
     * @retval ESP_OK if the message was sent.
     */
    esp_err_t SendMessage(int client_fd, const char *message, int16_t len_bytes = -1);

    /**
     * Lists the connected clients.
     * @param[out] client_fds Array of at least kMaxNumClients file descriptors.
     * @retval Number of file descriptors written.
     */
    uint16_t GetClientFds(int *client_fds) const;

    /**
     * True if a frame can be sent to the client without waiting: its TCP send buffer has room for more than a frame of
     * up to kNonBlockingMessageMaxLen.
     * @param[in] timeout_ms Longest time to wait for that room.
     */
    static bool ClientIsWritable(int client_fd, uint32_t timeout_ms = 0);

    /**
     * Sends a message to one client, with the heap guard and failed client handling of BroadcastMessage().
     * @retval True if the message was sent.
     */
    bool SendMessageToClient(int client_fd, const char *message, int16_t len_bytes = -1);

    /**
     * Handler function that gets called with all HTTP requests made to the web socket.
     * @param[in] req Incoming HTTP request.
     * @retval ESP_OK if request was handled successfully, ESP_FAIL if connection should be rejected.
     */
    esp_err_t Handler(httpd_req_t *req);

    /**
     * Looks up a currently connected client by its websocket file descriptor and removes it from the pool of connected
     * clients.
     * @param[in] client_fd File descriptor for the websocket to remove from the pool, obtained with
     * httpd_req_to_sockfd(req).
     * @retval True if the client was successfully removed, false if the provided client_fd wasn't a match for any
     * currently connected websocket clients.
     */
    bool RemoveClient(int client_fd);

   private:
    struct WSClientInfo {
        bool in_use = false;
        int client_fd = 0;
        uint32_t last_message_timestamp_ms = 0;
        bool stalled = false;  // The last frame was skipped: the socket did not become writable in time.
        uint32_t stalled_timestamp_ms = 0;
    };

    /**
     * Adds a file descriptor for a websocket client to the currently tracked pool of open websockets.
     * @param[in] client_fd File descriptor for a newly opened websocket, obtained with httpd_req_to_sockfd(req).
     * @retval True if client was successfully added to the pool, false if already tracking the maximum number of
     * clients.
     */
    bool AddClient(int client_fd);

    bool UpdateActivityTimer(int client_fd);

    // False (with a rate limited warning) while the heap is too low to queue more TCP segments.
    bool HeapAllowsSend();
    // Sends to the client in clients_[index] and drops it if it stopped reading.
    bool SendMessageToClientIndex(uint16_t index, const char *message, int16_t len_bytes);

    /**
     * Writes one frame to a client while holding send_mutex_. Every frame, including PONG / CLOSE replies, must go
     * through here so frames from different tasks don't interleave. Drops the client if only part of the frame could
     * be written.
     * @param[in] writable_timeout_ms Longest time to wait for the client's socket before skipping the frame.
     * @retval kSkipped also if the mutex could not be taken in time.
     */
    WebSocketFrameWriter::Result SendFrame(int client_fd, httpd_ws_type_t type, const uint8_t *payload,
                                           uint16_t len_bytes, uint32_t writable_timeout_ms);
    // SendMessage() with a choice of how long to wait for the client's socket.
    WebSocketFrameWriter::Result SendMessageFrame(int client_fd, const char *message, int16_t len_bytes,
                                                  uint32_t writable_timeout_ms);

    // Frees the client's entry in clients_. Takes no lock: the caller holds clients_lock_.
    // Returns the entry's index, -1 if the client isn't tracked.
    int StopTracking(int client_fd);
    // Stops tracking the client and asks httpd to close its session. CloseDroppedClients() asks again if that got lost.
    void DropClient(int client_fd);
    /**
     * Runs on the web server's task, once a second while a dropped client's session is open. Asks httpd again to close
     * it if the request got lost: httpd's queue holds kWebServerQueueLen requests, and it is full when the task hung in
     * sending a page. A request to close names the session's slot, not the client, so a second one must not be queued
     * while the first can still be there: it would close the next visitor. After kWebServerQueueLen more calls, which
     * came through the same queue, it can't be.
     */
    void CloseDroppedClients();

    /**
     * Handles a PING, PONG or CLOSE frame whose header has already been read with httpd_ws_recv_frame().
     * @retval ESP_OK to keep the session, ESP_FAIL to have httpd close it (after a CLOSE).
     */
    esp_err_t HandleControlFrame(httpd_req_t *req, int client_fd, httpd_ws_frame_t &ws_pkt);

    WebSocketServerConfig config_;
    SemaphoreHandle_t send_mutex_ = nullptr;  // Created in Init(), after the object has been copied into place.
    uint32_t last_low_heap_warning_timestamp_ms_ = 0;

    WSClientInfo clients_[kMaxNumClients] = {0};

    struct DroppedClient {
        int fd = -1;                    // -1: free entry.
        uint8_t num_calls_to_wait = 0;  // Calls of CloseDroppedClients() before it may ask again.
    };
    DroppedClient dropped_clients_[kMaxNumClients];
    // Clients are dropped by the main task and by the web server's task, which also closes sessions: held to take a
    // client out of clients_ and to change dropped_clients_.
    portMUX_TYPE clients_lock_ = portMUX_INITIALIZER_UNLOCKED;
    uint32_t last_close_request_timestamp_ms_ = 0;
};

#endif /* WEBSOCKET_MANAGER_HH_ */