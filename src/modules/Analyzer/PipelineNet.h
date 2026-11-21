#pragma once
// =====================================================================
//  Small network layer for the pipeline's I/O blocks (included at the
//  top of Pipeline.h, outside namespace pl): TCP / UDP sockets on
//  Windows and POSIX, a background sender (Outbox), and the wire formats
//  other programs speak:
//    - ZeroMQ ZMTP 3.0 (NULL security): PUB server, SUB client - what
//      GNU Radio's ZMQ PUB Sink / SUB Source use;
//    - MQTT 3.1.1, QoS 0 publish (Home Assistant, Node-RED, mosquitto);
//    - KISS (TNC framing for AX.25: direwolf, APRSIS32, Xastir, YAAC).
//  The pipeline thread never waits for the network: what it sends goes
//  into a queue (the oldest is dropped when it grows past its limit), a
//  thread of the block's own does the sending and the reconnecting.
// =====================================================================

#ifdef _WIN32
  #ifndef NOMINMAX
  #define NOMINMAX
  #endif
  #include <winsock2.h>
  #include <ws2tcpip.h>
#else
  #include <sys/types.h>
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <netinet/tcp.h>
  #include <netdb.h>
  #include <unistd.h>
  #include <fcntl.h>
  #include <sys/select.h>
  #include <cerrno>
#endif
#include <string>
#include <vector>
#include <deque>
#include <mutex>
#include <thread>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <chrono>
#include <cstring>
#include <cstdint>

namespace plnet {

#ifdef _WIN32
using sock_t = SOCKET;
static const sock_t BAD = INVALID_SOCKET;
inline void closeSock(sock_t s) { if (s != BAD) closesocket(s); }
inline bool init() { static bool ok = []() { WSADATA w; return WSAStartup(MAKEWORD(2, 2), &w) == 0; }(); return ok; }
inline void setNonBlocking(sock_t s) { u_long m = 1; ioctlsocket(s, FIONBIO, &m); }
inline bool wouldBlock() { const int e = WSAGetLastError(); return e == WSAEWOULDBLOCK || e == WSAEINPROGRESS || e == WSAEALREADY; }
constexpr int SEND_FLAGS = 0;
#else
using sock_t = int;
static const sock_t BAD = -1;
inline void closeSock(sock_t s) { if (s != BAD) ::close(s); }
inline bool init() { return true; }
inline void setNonBlocking(sock_t s) { const int f = fcntl(s, F_GETFL, 0); fcntl(s, F_SETFL, f | O_NONBLOCK); }
inline bool wouldBlock() { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS; }
#ifdef MSG_NOSIGNAL
constexpr int SEND_FLAGS = MSG_NOSIGNAL;
#else
constexpr int SEND_FLAGS = 0;
#endif
#endif

inline void noSigPipe(sock_t s) {
#ifdef SO_NOSIGPIPE
    int one = 1; setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#else
    (void)s;
#endif
}

// waits until the socket can be read (r) or written (!r); false on timeout
inline bool waitSock(sock_t s, bool r, int ms) {
    fd_set fs; FD_ZERO(&fs); FD_SET(s, &fs);
    timeval tv; tv.tv_sec = ms / 1000; tv.tv_usec = (ms % 1000) * 1000;
    const int n = select((int)s + 1, r ? &fs : nullptr, r ? nullptr : &fs, nullptr, &tv);
    return n > 0;
}

inline bool resolve(const std::string& host, int port, int type, sockaddr_storage& out, socklen_t& len) {
    addrinfo hints {}; hints.ai_family = AF_INET; hints.ai_socktype = type;
    addrinfo* res = nullptr;
    const std::string ps = std::to_string(port);
    if (getaddrinfo(host.empty() ? "127.0.0.1" : host.c_str(), ps.c_str(), &hints, &res) != 0 || !res) return false;
    std::memcpy(&out, res->ai_addr, res->ai_addrlen);
    len = (socklen_t)res->ai_addrlen;
    freeaddrinfo(res);
    return true;
}

// A TCP connection (blocking afterwards), or BAD
inline sock_t connectTcp(const std::string& host, int port, int timeoutMs, std::string& err) {
    if (!init()) { err = "no network"; return BAD; }
    sockaddr_storage a; socklen_t al;
    if (!resolve(host, port, SOCK_STREAM, a, al)) { err = "unknown host " + host; return BAD; }
    sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    if (s == BAD) { err = "no socket"; return BAD; }
    noSigPipe(s);
    setNonBlocking(s);
    if (connect(s, (sockaddr*)&a, al) != 0 && !wouldBlock()) { closeSock(s); err = "cannot connect"; return BAD; }
    if (!waitSock(s, false, timeoutMs)) { closeSock(s); err = "no answer from " + host + ":" + std::to_string(port); return BAD; }
    int so = 0; socklen_t sl = sizeof(so);
    getsockopt(s, SOL_SOCKET, SO_ERROR, (char*)&so, &sl);
    if (so != 0) { closeSock(s); err = "refused by " + host + ":" + std::to_string(port); return BAD; }
#ifdef _WIN32
    u_long m = 0; ioctlsocket(s, FIONBIO, &m);
#else
    fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) & ~O_NONBLOCK);
#endif
    int one = 1; setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof(one));
    return s;
}

// A listening TCP socket (non-blocking), or BAD
inline sock_t listenTcp(int port, bool anyHost, std::string& err) {
    if (!init()) { err = "no network"; return BAD; }
    sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    if (s == BAD) { err = "no socket"; return BAD; }
    int one = 1; setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof(one));
    sockaddr_in a {}; a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(anyHost ? INADDR_ANY : INADDR_LOOPBACK);
    if (bind(s, (sockaddr*)&a, sizeof(a)) != 0 || listen(s, 8) != 0) { closeSock(s); err = "port " + std::to_string(port) + " is taken"; return BAD; }
    setNonBlocking(s);
    return s;
}

// Sends everything (waits up to timeoutMs for room); false: the peer is gone or too slow
inline bool sendAll(sock_t s, const void* p, size_t n, int timeoutMs = 2000) {
    const char* c = (const char*)p;
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (n > 0) {
        const int k = send(s, c, (int)std::min<size_t>(n, 1 << 20), SEND_FLAGS);
        if (k > 0) { c += k; n -= (size_t)k; continue; }
        if (k < 0 && wouldBlock()) {
            const int left = (int)std::chrono::duration_cast<std::chrono::milliseconds>(end - std::chrono::steady_clock::now()).count();
            if (left <= 0 || !waitSock(s, false, left)) return false;
            continue;
        }
        return false;
    }
    return true;
}
// Reads exactly n bytes (blocking socket, with a timeout); false on error / timeout
inline bool recvAll(sock_t s, void* p, size_t n, int timeoutMs) {
    char* c = (char*)p;
    while (n > 0) {
        if (!waitSock(s, true, timeoutMs)) return false;
        const int k = recv(s, c, (int)n, 0);
        if (k <= 0) return false;
        c += k; n -= (size_t)k;
    }
    return true;
}

// ---------------------------------------------------------------------
//  Outbox: the queue between the pipeline thread and a sender thread
// ---------------------------------------------------------------------
class Outbox {
public:
    explicit Outbox(size_t capBytes = 8u << 20) : cap(capBytes) {}
    ~Outbox() { stop(); }
    // the sender: runs until stopping() (it calls pop() for the next message)
    void start(std::function<void()> loop) {
        stop();
        quit = false;
        th = std::thread(std::move(loop));
    }
    void stop() {
        { std::lock_guard<std::mutex> l(m); quit = true; }
        cv.notify_all();
        if (th.joinable()) th.join();
        std::lock_guard<std::mutex> l(m);
        q.clear(); bytes = 0;
    }
    void push(std::string msg) {
        {
            std::lock_guard<std::mutex> l(m);
            bytes += msg.size();
            q.push_back(std::move(msg));
            while (bytes > cap && q.size() > 1) { bytes -= q.front().size(); q.pop_front(); dropped++; }
        }
        cv.notify_one();
    }
    // the next message (waits up to ms); false: nothing (or stopping)
    bool pop(std::string& out, int ms) {
        std::unique_lock<std::mutex> l(m);
        cv.wait_for(l, std::chrono::milliseconds(ms), [&] { return quit || !q.empty(); });
        if (quit || q.empty()) return false;
        out = std::move(q.front()); q.pop_front(); bytes -= out.size();
        return true;
    }
    bool stopping() { std::lock_guard<std::mutex> l(m); return quit; }
    // sleeps up to ms, waking at once when stopping
    void nap(int ms) { std::unique_lock<std::mutex> l(m); cv.wait_for(l, std::chrono::milliseconds(ms), [&] { return quit; }); }
    void setState(const std::string& s) { std::lock_guard<std::mutex> l(sm); st = s; }
    std::string state() { std::lock_guard<std::mutex> l(sm); return st; }
    std::atomic<long long> sent {0}, dropped {0};
    std::atomic<int> clients {0};
private:
    std::mutex m, sm;
    std::condition_variable cv;
    std::deque<std::string> q;
    size_t bytes = 0, cap;
    bool quit = false;
    std::thread th;
    std::string st;
};

// ---------------------------------------------------------------------
//  ZeroMQ (ZMTP 3.0, NULL mechanism)
// ---------------------------------------------------------------------
namespace zmtp {
// the greeting: signature, version 3.0, mechanism NULL, as-server flag
inline std::string greeting(bool asServer) {
    std::string g(64, '\0');
    g[0] = (char)0xFF; g[9] = 0x7F; g[10] = 3; g[11] = 0;
    std::memcpy(&g[12], "NULL", 4);
    g[32] = asServer ? 1 : 0;
    return g;
}
// READY command with Socket-Type
inline std::string ready(const std::string& socketType) {
    std::string body = "\x05READY";
    const std::string name = "Socket-Type";
    body += (char)name.size(); body += name;
    const uint32_t vl = (uint32_t)socketType.size();
    body += (char)(vl >> 24); body += (char)(vl >> 16); body += (char)(vl >> 8); body += (char)vl;
    body += socketType;
    std::string f;
    f += (char)0x04; f += (char)body.size();
    return f + body;
}
// one message frame (the last part of a message)
inline std::string frame(const std::string& data) {
    std::string f;
    if (data.size() < 256) { f += (char)0x00; f += (char)data.size(); }
    else { f += (char)0x02; for (int i = 7; i >= 0; i--) f += (char)((uint64_t)data.size() >> (8 * i)); }
    return f + data;
}
// reads one frame (blocking with timeout); cmd: it was a command. false on error
inline bool readFrame(sock_t s, std::string& data, bool& cmd, bool& more, int timeoutMs) {
    uint8_t fl;
    if (!recvAll(s, &fl, 1, timeoutMs)) return false;
    uint64_t n = 0;
    if (fl & 0x02) { uint8_t b[8]; if (!recvAll(s, b, 8, timeoutMs)) return false; for (int i = 0; i < 8; i++) n = (n << 8) | b[i]; }
    else { uint8_t b; if (!recvAll(s, &b, 1, timeoutMs)) return false; n = b; }
    if (n > (64u << 20)) return false;
    data.resize((size_t)n);
    if (n && !recvAll(s, &data[0], (size_t)n, timeoutMs)) return false;
    cmd = (fl & 0x04) != 0; more = (fl & 0x01) != 0;
    return true;
}
// the handshake as a client of type `type` (SUB): greeting both ways, READY both ways
inline bool clientHandshake(sock_t s, const std::string& type, std::string& err) {
    const std::string g = greeting(false);
    if (!sendAll(s, g.data(), g.size())) { err = "send failed"; return false; }
    char peer[64];
    if (!recvAll(s, peer, 64, 3000) || (uint8_t)peer[0] != 0xFF || peer[9] != 0x7F) { err = "not a ZeroMQ peer"; return false; }
    if (peer[10] < 3) { err = "ZeroMQ peer too old (ZMTP < 3)"; return false; }
    if (std::memcmp(peer + 12, "NULL", 4) != 0) { err = "the peer wants a security mechanism (only NULL is supported)"; return false; }
    const std::string r = ready(type);
    if (!sendAll(s, r.data(), r.size())) { err = "send failed"; return false; }
    std::string d; bool cmd = false, more = false;
    if (!readFrame(s, d, cmd, more, 3000) || !cmd) { err = "no READY from the peer"; return false; }
    return true;
}
} // namespace zmtp

// ---------------------------------------------------------------------
//  MQTT 3.1.1 (QoS 0)
// ---------------------------------------------------------------------
namespace mqtt {
inline std::string remLen(size_t n) {
    std::string o;
    do { uint8_t b = n % 128; n /= 128; if (n) b |= 0x80; o += (char)b; } while (n);
    return o;
}
inline std::string str(const std::string& s) { std::string o; o += (char)(s.size() >> 8); o += (char)(s.size() & 0xFF); return o + s; }
inline std::string connectPkt(const std::string& clientId, const std::string& user, const std::string& pass, int keepAlive) {
    std::string v = str("MQTT");
    v += (char)4;   // 3.1.1
    uint8_t flags = 0x02;   // clean session
    if (!user.empty()) flags |= 0x80;
    if (!user.empty() && !pass.empty()) flags |= 0x40;
    v += (char)flags;
    v += (char)(keepAlive >> 8); v += (char)(keepAlive & 0xFF);
    v += str(clientId);
    if (!user.empty()) v += str(user);
    if (!user.empty() && !pass.empty()) v += str(pass);
    return std::string(1, (char)0x10) + remLen(v.size()) + v;
}
inline std::string publishPkt(const std::string& topic, const std::string& payload, bool retain) {
    const std::string v = str(topic) + payload;
    return std::string(1, (char)(0x30 | (retain ? 1 : 0))) + remLen(v.size()) + v;
}
inline std::string pingPkt() { return std::string("\xC0\x00", 2); }
// CONNACK: 0x20 0x02 flags code
inline bool readConnack(sock_t s, std::string& err) {
    uint8_t b[4];
    if (!recvAll(s, b, 4, 4000)) { err = "no answer from the broker"; return false; }
    if (b[0] != 0x20) { err = "not an MQTT broker"; return false; }
    static const char* why[] = {"", "protocol version refused", "client id refused", "broker unavailable", "bad user name or password", "not authorised"};
    if (b[3] != 0) { err = std::string("broker refused: ") + (b[3] < 6 ? why[b[3]] : "?"); return false; }
    return true;
}
} // namespace mqtt

// ---------------------------------------------------------------------
//  KISS framing (AX.25 frames to / from a TNC client)
// ---------------------------------------------------------------------
namespace kiss {
constexpr uint8_t FEND = 0xC0, FESC = 0xDB, TFEND = 0xDC, TFESC = 0xDD;
inline std::string wrap(const uint8_t* p, size_t n, int port = 0) {
    std::string o;
    o += (char)FEND; o += (char)((port & 15) << 4);   // data frame
    for (size_t i = 0; i < n; i++) {
        if (p[i] == FEND) { o += (char)FESC; o += (char)TFEND; }
        else if (p[i] == FESC) { o += (char)FESC; o += (char)TFESC; }
        else o += (char)p[i];
    }
    o += (char)FEND;
    return o;
}
} // namespace kiss

} // namespace plnet
