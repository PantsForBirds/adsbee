#pragma once

// lwIP's socket calls, as far as websocket_server.cpp uses them. test_websocket_server.cc holds the model behind them.

#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>

int lwip_select(int max_fd_plus_1, fd_set* read_fds, fd_set* write_fds, fd_set* error_fds, struct timeval* timeout);
ssize_t lwip_send(int fd, const void* data, size_t len, int flags);
int lwip_setsockopt(int fd, int level, int name, const void* value, socklen_t len);

#define setsockopt lwip_setsockopt
