// The ESP32's live web connections: the shipped websocket_server.cpp on a model of ESP-IDF's web server (httpd).
//
// The model does what matters for closing a connection:
// - One task serves everything. While it sends a page to a client that takes no data, nothing else happens.
// - Other tasks reach it through a queue of 6 requests. More are lost, and the caller isn't told.
// - A request to close names the session's slot. If a new visitor has that slot by then, the visitor is closed.

#include <deque>
#include <functional>
#include <map>
#include <vector>

#include "gtest/gtest.h"
#include "lwip/sockets.h"
#include "websocket_server.hh"

int64_t model_time_us = 0;

namespace {

void Wait(uint32_t ms) { model_time_us += ms * 1000ll; }

struct Socket {
    bool writable = true;
    bool broken = false;  // Reset by the client or shut down here: every read fails at once.
    bool stuck = false;   // Only the first byte of the next frame gets out.
    uint32_t num_first_bytes = 0;
    // Stuck, too. While the main task waits to send the rest, the client leaves (its page is reloaded) and the web
    // server's task closes the session.
    bool leaves_during_next_frame = false;
    uint32_t num_frames = 0;
};

class WebServerModel {
   public:
    static constexpr size_t kNumSlots = 3;
    static constexpr size_t kQueueLen = CONFIG_LWIP_UDP_RECVMBOX_SIZE;

    void Queue(std::function<void()> work) {
        if (queue.size() < kQueueLen) queue.push_back(work);
    }
    void QueueClose(int slot) {
        Queue([this, slot]() {
            if (sessions[slot].fd >= 0) Delete(slot);
        });
    }
    int FindSlot(int fd) const {
        for (size_t i = 0; i < kNumSlots; i++) {
            if (sessions[i].fd == fd) return i;
        }
        return -1;
    }
    bool IsOpen(int fd) const { return FindSlot(fd) >= 0; }

    int Accept(bool websocket);

    // One pass of the web server's task: a queued request, then every session with something to read, then a visitor.
    void Pass() {
        std::vector<int> readable;
        for (const Session& session : sessions) {
            if (session.fd >= 0 && session.websocket && sockets[session.fd].broken) readable.push_back(session.fd);
        }
        const bool can_accept = FindSlot(-1) >= 0;
        if (!queue.empty()) {
            std::function<void()> work = queue.front();
            queue.pop_front();
            work();
        }
        for (int fd : readable) {
            if (IsOpen(fd)) Read(fd);
        }
        if (can_accept && num_visitors_waiting > 0) {
            num_visitors_waiting--;
            last_visitor_fd = Accept(false);
        }
    }

    struct Session {
        int fd = -1;
        bool websocket = false;
        bool marked_to_close = false;
    };
    Session sessions[kNumSlots];
    std::deque<std::function<void()>> queue;
    std::map<int, Socket> sockets;
    int num_visitors_waiting = 0;
    int next_fd = 10;
    int last_visitor_fd = -1;
    httpd_uri_t uri = {};
    httpd_ws_type_t frame_type = HTTPD_WS_TYPE_TEXT;

   private:
    void Read(int fd) {
        Session& session = sessions[FindSlot(fd)];
        esp_err_t ret = ESP_OK;
        if (!session.marked_to_close) {
            session.marked_to_close = true;  // The first byte of a frame can't be read: taken for a CLOSE frame.
            frame_type = HTTPD_WS_TYPE_CLOSE;
            httpd_req_t req = {.method = 0, .user_ctx = uri.user_ctx, .fd = fd};
            ret = uri.handler(&req);
        }
        QueueClose(FindSlot(fd));
        if (ret != ESP_OK) Delete(FindSlot(fd));
    }
    void Delete(int slot);
};

WebServerModel* web_server;
WebSocketServer* live;

int WebServerModel::Accept(bool websocket) {
    int fd = next_fd++;
    sessions[FindSlot(-1)] = {.fd = fd, .websocket = websocket};
    sockets[fd] = Socket();
    if (websocket) {
        httpd_req_t req = {.method = HTTP_GET, .user_ctx = uri.user_ctx, .fd = fd};
        EXPECT_EQ(uri.handler(&req), ESP_OK);
    }
    return fd;
}

void WebServerModel::Delete(int slot) {
    live->RemoveClient(sessions[slot].fd);  // As ws_close_fd() does.
    sockets.erase(sessions[slot].fd);
    sessions[slot] = Session();
}

class LiveConnections : public ::testing::Test {
   protected:
    void SetUp() override {
        model_time_us = 100 * 1000000ll;
        web_server = &web_server_;
        live = &live_;
        live_ = WebSocketServer({.label = "Test", .server = &web_server_, .uri = "/test", .num_clients_allowed = 2});
        ASSERT_TRUE(live_.Init());
        fd_ = web_server_.Accept(true);
        ASSERT_EQ(live_.GetNumClients(), 1);
    }

    // The client takes no data for long enough to be dropped.
    void StallUntilDropped(uint16_t num_others = 0) {
        web_server_.sockets[fd_].writable = false;
        for (int i = 0; i < 12 && live_.GetNumClients() > num_others; i++) {
            live_.BroadcastMessage("{}");
            Wait(1000);
        }
        ASSERT_EQ(live_.GetNumClients(), num_others);
    }
    // All other slots are taken, so the next visitor gets the one of the dropped client.
    void LetAVisitorWait() {
        while (web_server_.FindSlot(-1) >= 0) web_server_.Accept(false);
        web_server_.num_visitors_waiting = 1;
    }
    void ExpectThatTheVisitorStays() {
        ASSERT_GE(web_server_.last_visitor_fd, 0);
        EXPECT_TRUE(web_server_.IsOpen(web_server_.last_visitor_fd));
    }
    // The task hangs in a page load, and the once a second cleanup has filled its queue.
    void FillQueue() {
        while (web_server_.queue.size() < WebServerModel::kQueueLen) web_server_.Queue([]() {});
    }
    // Both tasks run for a while. The main task calls Update() all the time. The web server's task makes a pass every
    // ms_per_pass: 5 s and more while page loads hang.
    void Run(uint32_t ms_per_pass = 50) {
        for (int pass = 0; pass < 200; pass++) {
            for (uint32_t ms = 0; ms < ms_per_pass; ms += 50) {
                live_.Update();
                Wait(50);
            }
            web_server_.Pass();
        }
    }

    WebServerModel web_server_;
    WebSocketServer live_;
    int fd_ = -1;
};

}  // namespace

esp_err_t httpd_register_uri_handler(httpd_handle_t, const httpd_uri_t* uri) {
    web_server->uri = *uri;
    return ESP_OK;
}
esp_err_t httpd_sess_trigger_close(httpd_handle_t, int fd) {
    int slot = web_server->FindSlot(fd);
    if (slot < 0) return ESP_FAIL;
    web_server->QueueClose(slot);
    return ESP_OK;
}
esp_err_t httpd_queue_work(httpd_handle_t, httpd_work_fn_t work, void* arg) {
    web_server->Queue([work, arg]() { work(arg); });
    return ESP_OK;
}
int httpd_req_to_sockfd(httpd_req_t* req) { return req->fd; }
httpd_ws_client_info_t httpd_ws_get_fd_info(httpd_handle_t, int fd) {
    int slot = web_server->FindSlot(fd);
    if (slot < 0) return HTTPD_WS_CLIENT_INVALID;
    const WebServerModel::Session& session = web_server->sessions[slot];
    return session.websocket && !session.marked_to_close ? HTTPD_WS_CLIENT_WEBSOCKET : HTTPD_WS_CLIENT_HTTP;
}
esp_err_t httpd_ws_recv_frame(httpd_req_t* req, httpd_ws_frame_t* frame, size_t) {
    frame->type = web_server->frame_type;
    return web_server->sockets[req->fd].broken ? ESP_FAIL : ESP_OK;
}
esp_err_t httpd_ws_send_frame(httpd_req_t*, httpd_ws_frame_t*) { return ESP_OK; }

int lwip_select(int max_fd_plus_1, fd_set*, fd_set*, fd_set*, struct timeval*) {
    return web_server->sockets[max_fd_plus_1 - 1].writable ? 1 : 0;
}
ssize_t lwip_send(int fd, const void*, size_t len, int flags) {
    Socket& socket = web_server->sockets[fd];
    if (socket.stuck || socket.leaves_during_next_frame) {
        if (socket.num_first_bytes++ == 0) return 1;
        if ((flags & MSG_DONTWAIT) || socket.stuck) return -1;
        socket.broken = true;
        while (web_server->IsOpen(fd)) web_server->Pass();
        return -1;
    }
    socket.num_frames++;
    return len;
}
int lwip_setsockopt(int, int, int, const void*, socklen_t) { return 0; }

// The case on the bench: the connection stayed open without data until the page was reloaded.
TEST_F(LiveConnections, ADroppedClientIsClosedAlthoughTheWebServerIsHeldUp) {
    FillQueue();
    StallUntilDropped();
    Run();
    EXPECT_FALSE(web_server_.IsOpen(fd_));
}

TEST_F(LiveConnections, TheNextVisitorIsLeftAloneAfterTheWebServerWasHeldUp) {
    FillQueue();
    StallUntilDropped();
    LetAVisitorWait();
    Run();
    EXPECT_FALSE(web_server_.IsOpen(fd_));
    ExpectThatTheVisitorStays();
}

// The task goes on hanging between two passes: requests stay in the queue for seconds.
TEST_F(LiveConnections, ASlowWebServerIsNotAskedTwice) {
    LetAVisitorWait();
    StallUntilDropped();
    Run(5000);
    EXPECT_FALSE(web_server_.IsOpen(fd_));
    ExpectThatTheVisitorStays();
}

// The first request got lost. The second one waits behind five calls, which must not ask a third time.
TEST_F(LiveConnections, ASlowWebServerIsNotAskedAgainTooEarly) {
    LetAVisitorWait();
    FillQueue();
    StallUntilDropped();
    Run(5000);
    EXPECT_FALSE(web_server_.IsOpen(fd_));
    ExpectThatTheVisitorStays();
}

// The same for the first request: the five calls ahead of it are left over from a client dropped before.
TEST_F(LiveConnections, ARequestBehindAnotherClientsCallsIsNotRepeatedTooEarly) {
    const int second_fd = web_server_.Accept(true);
    LetAVisitorWait();
    web_server_.num_visitors_waiting = 2;
    StallUntilDropped(1);
    for (int i = 0; i < 5; i++) {
        live_.Update();
        Wait(1000);
    }
    ASSERT_EQ(web_server_.queue.size(), WebServerModel::kQueueLen);
    web_server_.Pass();
    ASSERT_FALSE(web_server_.IsOpen(fd_));
    // The second client's frame gets stuck half way: dropped now, its request takes the last place.
    web_server_.sockets[second_fd].stuck = true;
    live_.BroadcastMessage("{}");
    ASSERT_EQ(live_.GetNumClients(), 0);
    Run(5000);
    EXPECT_FALSE(web_server_.IsOpen(second_fd));
    ASSERT_EQ(web_server_.num_visitors_waiting, 0);
    ExpectThatTheVisitorStays();
}

// The queue has room for only one of the two requests.
TEST_F(LiveConnections, TwoDroppedClientsAreClosedAlthoughOneRequestIsLost) {
    int second_fd = web_server_.Accept(true);
    web_server_.sockets[second_fd].writable = false;
    StallUntilDropped();
    Run(10000);
    EXPECT_FALSE(web_server_.IsOpen(fd_));
    EXPECT_FALSE(web_server_.IsOpen(second_fd));
}

// A file descriptor is used again as soon as its session closes.
TEST_F(LiveConnections, ANewClientWithTheSameFileDescriptorStays) {
    StallUntilDropped();
    for (int i = 0; i < 100 && web_server_.IsOpen(fd_); i++) {
        live_.Update();
        web_server_.Pass();
        Wait(50);
    }
    ASSERT_FALSE(web_server_.IsOpen(fd_));
    web_server_.next_fd = fd_;
    ASSERT_EQ(web_server_.Accept(true), fd_);
    Run();
    EXPECT_TRUE(web_server_.IsOpen(fd_));
    EXPECT_EQ(live_.GetNumClients(), 1);
}

TEST_F(LiveConnections, AnInactiveClientIsClosedAlthoughTheWebServerIsHeldUp) {
    FillQueue();
    Wait(WebSocketServer::kInactivityTimeoutMsDefault + 1000);
    live_.Update();
    Run();
    EXPECT_EQ(live_.GetNumClients(), 0);
    EXPECT_FALSE(web_server_.IsOpen(fd_));
}

TEST_F(LiveConnections, DroppingAClientLeavesTheNextVisitorAlone) {
    StallUntilDropped();
    LetAVisitorWait();
    Run();
    EXPECT_FALSE(web_server_.IsOpen(fd_));
    ExpectThatTheVisitorStays();
}

TEST_F(LiveConnections, AClientThatReadsAgainInTimeStays) {
    web_server_.sockets[fd_].writable = false;
    for (int i = 0; i < 9; i++) {
        live_.BroadcastMessage("{}");
        Wait(1000);
    }
    EXPECT_EQ(web_server_.sockets[fd_].num_frames, 0u);
    web_server_.sockets[fd_].writable = true;
    live_.BroadcastMessage("{}");
    Run();
    EXPECT_TRUE(web_server_.IsOpen(fd_));
    EXPECT_GT(web_server_.sockets[fd_].num_frames, 0u);
}

// The client leaves by itself about when it is dropped. The closed session's slot goes to the next visitor at once, and
// a request to close that is still in the queue would hit them.
TEST_F(LiveConnections, AClientThatLeavesWhileItIsDroppedLeavesTheNextVisitorAlone) {
    for (uint32_t ms_per_pass : {50, 500, 1000}) {
        for (uint32_t leaves_at_ms = 9000; leaves_at_ms < 19000; leaves_at_ms += 50) {
            SCOPED_TRACE(testing::Message() << "pass every " << ms_per_pass << " ms, leaves at " << leaves_at_ms);
            web_server_ = WebServerModel();
            SetUp();
            LetAVisitorWait();
            web_server_.sockets[fd_].writable = false;
            for (uint32_t ms = 0; ms < 40000; ms += 50) {
                if (ms % 1000 == 0) {
                    live_.BroadcastMessage("{}");
                    web_server_.Queue([]() {});  // The cleanup of idle page loads.
                }
                if (ms == leaves_at_ms && web_server_.IsOpen(fd_)) web_server_.sockets[fd_].broken = true;
                live_.Update();
                if (ms % ms_per_pass == 0) web_server_.Pass();
                Wait(50);
            }
            ASSERT_FALSE(web_server_.IsOpen(fd_));
            ASSERT_NO_FATAL_FAILURE(ExpectThatTheVisitorStays());
        }
    }
}

// The page is reloaded while a frame to it is half sent. httpd has closed the session by the time the main task drops
// the client, and the reloaded page's connection gets the same file descriptor.
TEST_F(LiveConnections, AReloadedPageWithTheSameFileDescriptorStays) {
    for (bool after_another_drop : {false, true}) {
        SCOPED_TRACE(after_another_drop);
        web_server_ = WebServerModel();
        SetUp();
        if (after_another_drop) {  // The main task has asked for another client's close a moment ago.
            int other_fd = web_server_.Accept(true);
            web_server_.sockets[other_fd].writable = false;
            while (live_.GetNumClients() > 1) {
                live_.BroadcastMessage("{}");
                Wait(1000);
            }
            for (int i = 0; i < 5 && web_server_.IsOpen(other_fd); i++) {
                live_.Update();
                web_server_.Pass();
                Wait(50);
            }
            ASSERT_FALSE(web_server_.IsOpen(other_fd));
        }
        web_server_.sockets[fd_].leaves_during_next_frame = true;
        live_.BroadcastMessage("{}");
        ASSERT_FALSE(web_server_.IsOpen(fd_));
        while (!web_server_.queue.empty()) web_server_.Pass();

        web_server_.next_fd = fd_;
        ASSERT_EQ(web_server_.Accept(true), fd_);
        Run();
        EXPECT_TRUE(web_server_.IsOpen(fd_));
        EXPECT_EQ(live_.GetNumClients(), 1);
    }
}