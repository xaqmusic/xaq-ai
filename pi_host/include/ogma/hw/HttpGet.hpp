// HttpGet -- one plain-HTTP GET with a hard timeout, for benchd's power cut (PowerWatch.hpp).  Header-only, POSIX
// sockets, no dependency: the smart plug's local interface (a Shelly: /rpc/Switch.Set?id=0&on=false) is a GET on the
// LAN, and benchd must not grow a library for one request.  http:// only, no redirects, no TLS, no auth.
#pragma once

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

namespace ogma::hw {

struct HttpUrl { std::string host, port = "80", path = "/"; };

// "http://host[:port][/path?query]" -> parts; false for anything else (https, userinfo, an empty host).
inline bool parse_http_url(const std::string& url, HttpUrl& out) {
    const std::string scheme = "http://";
    if (url.compare(0, scheme.size(), scheme) != 0) return false;
    const std::string rest = url.substr(scheme.size());
    const auto slash = rest.find('/');
    const std::string hostport = rest.substr(0, slash);
    if (hostport.empty() || hostport.find('@') != std::string::npos) return false;
    out = HttpUrl{};
    const auto colon = hostport.rfind(':');
    if (colon != std::string::npos) {
        out.host = hostport.substr(0, colon);
        out.port = hostport.substr(colon + 1);
        if (out.port.empty() || out.port.find_first_not_of("0123456789") != std::string::npos) return false;
    } else {
        out.host = hostport;
    }
    if (out.host.empty()) return false;
    if (slash != std::string::npos) out.path = rest.substr(slash);
    return true;
}

struct HttpResult { bool ok = false; int status = 0; std::string error; std::string body; };

// GET url; the whole exchange (resolve aside) bounded by timeout_ms.  ok = a 2xx status line came back.
inline HttpResult http_get(const std::string& url, int timeout_ms = 2000) {
    HttpResult r;
    HttpUrl u;
    if (!parse_http_url(url, u)) { r.error = "not an http:// URL"; return r; }
    addrinfo hints{}; hints.ai_family = AF_UNSPEC; hints.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    if (int e = getaddrinfo(u.host.c_str(), u.port.c_str(), &hints, &res); e != 0) {
        r.error = std::string("resolve: ") + gai_strerror(e); return r;
    }
    using clk = std::chrono::steady_clock;
    const auto deadline = clk::now() + std::chrono::milliseconds(timeout_ms);
    auto left = [&] { return int(std::max<long long>(0, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - clk::now()).count())); };
    int fd = -1;
    for (addrinfo* a = res; a && fd < 0; a = a->ai_next) {
        fd = ::socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, a->ai_protocol);
        if (fd < 0) continue;
        ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
        if (::connect(fd, a->ai_addr, a->ai_addrlen) != 0 && errno != EINPROGRESS) { ::close(fd); fd = -1; continue; }
        pollfd p{fd, POLLOUT, 0};
        int soerr = 0; socklen_t sl = sizeof soerr;
        if (::poll(&p, 1, left()) != 1 || ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &sl) != 0 || soerr != 0) {
            r.error = soerr ? std::string("connect: ") + std::strerror(soerr) : "connect: timed out";
            ::close(fd); fd = -1;
        }
    }
    freeaddrinfo(res);
    if (fd < 0) { if (r.error.empty()) r.error = "connect failed"; return r; }
    const std::string req = "GET " + u.path + " HTTP/1.0\r\nHost: " + u.host + "\r\nConnection: close\r\n\r\n";
    size_t sent = 0;
    while (sent < req.size()) {
        pollfd p{fd, POLLOUT, 0};
        if (::poll(&p, 1, left()) != 1) { r.error = "send: timed out"; ::close(fd); return r; }
        const ssize_t n = ::send(fd, req.data() + sent, req.size() - sent, MSG_NOSIGNAL);
        if (n <= 0) { r.error = std::string("send: ") + std::strerror(errno); ::close(fd); return r; }
        sent += size_t(n);
    }
    std::string resp;
    char buf[1024];
    for (;;) {
        pollfd p{fd, POLLIN, 0};
        if (::poll(&p, 1, left()) != 1) { if (resp.empty()) r.error = "recv: timed out"; break; }
        const ssize_t n = ::recv(fd, buf, sizeof buf, 0);
        if (n <= 0) break;
        resp.append(buf, size_t(n));
        if (resp.size() > 16384) break;
    }
    ::close(fd);
    // "HTTP/1.x NNN ..."
    if (resp.compare(0, 5, "HTTP/") == 0) {
        const auto sp = resp.find(' ');
        if (sp != std::string::npos && sp + 4 <= resp.size()) r.status = std::atoi(resp.substr(sp + 1, 3).c_str());
    }
    const auto hdr_end = resp.find("\r\n\r\n");
    if (hdr_end != std::string::npos) r.body = resp.substr(hdr_end + 4);
    r.ok = r.status >= 200 && r.status < 300;
    if (!r.ok && r.error.empty()) r.error = r.status ? "HTTP " + std::to_string(r.status) : "no HTTP status line";
    return r;
}

} // namespace ogma::hw
