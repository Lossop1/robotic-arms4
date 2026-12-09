// 最小网络层：POSIX / Winsock 双实现。
#pragma once

#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0601
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
using socket_t = SOCKET;
static const socket_t BAD_SOCKET = INVALID_SOCKET;
using socklen_type = int;
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cerrno>
using socket_t = int;
static const socket_t BAD_SOCKET = -1;
using socklen_type = socklen_t;
#endif

namespace net {

class NetError : public std::runtime_error {
public:
    explicit NetError(const std::string& what) : std::runtime_error(what) {}
};

inline void init() {
#ifdef _WIN32
    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w) != 0)
        throw NetError("WSAStartup 失败");
#endif
}

inline void quit() {
#ifdef _WIN32
    WSACleanup();
#endif
}

inline std::string last_error() {
#ifdef _WIN32
    return "winsock error " + std::to_string(WSAGetLastError());
#else
    return std::string(std::strerror(errno));
#endif
}

inline bool in_progress() {
#ifdef _WIN32
    int e = WSAGetLastError();
    return e == WSAEWOULDBLOCK || e == WSAEINPROGRESS;
#else
    return errno == EINPROGRESS;
#endif
}

inline bool would_block() {
#ifdef _WIN32
    return WSAGetLastError() == WSAEWOULDBLOCK;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK;
#endif
}

inline void close_socket(socket_t s) {
    if (s == BAD_SOCKET) return;
#ifdef _WIN32
    closesocket(s);
#else
    ::close(s);
#endif
}

inline void set_nonblocking(socket_t s, bool on) {
#ifdef _WIN32
    u_long mode = on ? 1 : 0;
    ioctlsocket(s, FIONBIO, &mode);
#else
    int flags = fcntl(s, F_GETFL, 0);
    if (flags < 0) return;
    fcntl(s, F_SETFL, on ? (flags | O_NONBLOCK) : (flags & ~O_NONBLOCK));
#endif
}

inline void set_recv_timeout(socket_t s, int ms) {
#ifdef _WIN32
    DWORD t = static_cast<DWORD>(ms);
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO,
               reinterpret_cast<const char*>(&t), sizeof(t));
#else
    timeval tv{};
    tv.tv_sec = ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif
}

inline bool wait_readable(socket_t s, int timeout_ms) {
    fd_set f;
    FD_ZERO(&f);
    FD_SET(s, &f);
    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
#ifdef _WIN32
    return select(0, &f, nullptr, nullptr, &tv) > 0;
#else
    return select(s + 1, &f, nullptr, nullptr, &tv) > 0;
#endif
}

inline bool wait_writable(socket_t s, int timeout_ms) {
    fd_set f;
    FD_ZERO(&f);
    FD_SET(s, &f);
    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
#ifdef _WIN32
    return select(0, nullptr, &f, nullptr, &tv) > 0;
#else
    return select(s + 1, nullptr, &f, nullptr, &tv) > 0;
#endif
}

inline socket_t connect_tcp(const std::string& host, int port, int timeout_ms = 2000) {
    socket_t s = ::socket(AF_INET, SOCK_STREAM, 0);
    if (s == BAD_SOCKET) throw NetError("socket 失败：" + last_error());
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port));
#ifdef _WIN32
    a.sin_addr.s_addr = inet_addr(host.c_str());
    if (a.sin_addr.s_addr == INADDR_NONE) {
#else
    if (inet_pton(AF_INET, host.c_str(), &a.sin_addr) != 1) {
#endif
        close_socket(s);
        throw NetError("地址解析失败：" + host);
    }
    set_nonblocking(s, true);
    int rc = ::connect(s, reinterpret_cast<sockaddr*>(&a), sizeof(a));
    if (rc != 0) {
        if (!in_progress()) {
            std::string e = last_error();
            close_socket(s);
            throw NetError("connect 失败：" + e);
        }
        if (!wait_writable(s, timeout_ms)) {
            close_socket(s);
            throw NetError("connect 超时");
        }
        int err = 0;
        socklen_type len = sizeof(err);
        getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&err), &len);
        if (err != 0) {
            close_socket(s);
            throw NetError("connect SO_ERROR=" + std::to_string(err));
        }
    }
    set_nonblocking(s, false);
    set_recv_timeout(s, timeout_ms);
    return s;
}

#ifndef _WIN32
inline socket_t connect_unix(const std::string& path, int type, int timeout_ms = 2000) {
    socket_t s = ::socket(AF_UNIX, type, 0);
    if (s == BAD_SOCKET) throw NetError("unix socket 失败：" + last_error());
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (path.size() >= sizeof(a.sun_path)) {
        close_socket(s);
        throw NetError("unix 路径太长");
    }
    std::strncpy(a.sun_path, path.c_str(), sizeof(a.sun_path) - 1);
    if (::connect(s, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
        std::string e = last_error();
        close_socket(s);
        throw NetError("unix connect 失败：" + e);
    }
    set_recv_timeout(s, timeout_ms);
    return s;
}
#endif

inline bool send_all(socket_t s, const uint8_t* data, size_t n) {
    size_t off = 0;
    while (off < n) {
        int chunk = static_cast<int>(n - off);
#ifdef _WIN32
        int r = ::send(s, reinterpret_cast<const char*>(data + off), chunk, 0);
#else
        ssize_t r = ::send(s, data + off, static_cast<size_t>(chunk), MSG_NOSIGNAL);
#endif
        if (r <= 0) return false;
        off += static_cast<size_t>(r);
    }
    return true;
}

inline bool send_record(socket_t s, const uint8_t* data, size_t n) {
#ifdef _WIN32
    int r = ::send(s, reinterpret_cast<const char*>(data), static_cast<int>(n), 0);
    return r == static_cast<int>(n);
#else
    ssize_t r = ::send(s, data, n, MSG_NOSIGNAL);
    return r == static_cast<ssize_t>(n);
#endif
}

inline bool recv_line(socket_t s, std::string& out, int timeout_ms = 2000) {
    out.clear();
    char buf[8192];
    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        int remain = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count());
        if (remain < 0) remain = 0;
        if (!wait_readable(s, remain)) break;
#ifdef _WIN32
        int r = ::recv(s, buf, sizeof(buf), 0);
#else
        ssize_t r = ::recv(s, buf, sizeof(buf), 0);
#endif
        if (r <= 0) break;
        out.append(buf, static_cast<size_t>(r));
        if (!out.empty() && out.back() == '\n') return true;
    }
    return !out.empty();
}

inline socket_t udp_bind(int port) {
    socket_t s = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (s == BAD_SOCKET) throw NetError("udp socket 失败：" + last_error());
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char*>(&one), sizeof(one));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(s, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
        std::string e = last_error();
        close_socket(s);
        throw NetError("udp bind 失败：" + e);
    }
    set_nonblocking(s, true);
    return s;
}

inline int udp_recvfrom(socket_t s, uint8_t* buf, size_t n, sockaddr_in& addr) {
    socklen_type len = sizeof(addr);
#ifdef _WIN32
    int r = ::recvfrom(s, reinterpret_cast<char*>(buf), static_cast<int>(n), 0,
                       reinterpret_cast<sockaddr*>(&addr), &len);
#else
    ssize_t r = ::recvfrom(s, buf, n, 0,
                           reinterpret_cast<sockaddr*>(&addr), &len);
#endif
    return static_cast<int>(r);
}

inline bool udp_sendto(socket_t s, const uint8_t* data, size_t n,
                       const sockaddr_in& addr) {
#ifdef _WIN32
    int r = ::sendto(s, reinterpret_cast<const char*>(data), static_cast<int>(n), 0,
                     reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
#else
    ssize_t r = ::sendto(s, data, n, 0,
                         reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
#endif
    return r == static_cast<int>(n);
}

inline uint64_t mono_ns() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
}

inline void sleep_ms(int ms) {
    if (ms <= 0) return;
#ifdef _WIN32
    Sleep(static_cast<DWORD>(ms));
#else
    usleep(static_cast<useconds_t>(ms) * 1000);
#endif
}

}  // namespace net
