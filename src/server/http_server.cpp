#include "server/http_server.hpp"

#include <arpa/inet.h>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sstream>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace cube {

namespace {

constexpr std::size_t kMaxHeaderBytes = 64 * 1024;
constexpr std::size_t kMaxBodyBytes = 64 * 1024;
constexpr std::size_t kWorkerCount = 4;
constexpr std::size_t kMaxPendingClients = 128;

std::string toLowerAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string trimAscii(const std::string& s) {
    std::size_t start = 0;
    while (start < s.size() && (s[start] == ' ' || s[start] == '\t' || s[start] == '\r' || s[start] == '\n')) {
        ++start;
    }
    std::size_t end = s.size();
    while (end > start && (s[end - 1] == ' ' || s[end - 1] == '\t' || s[end - 1] == '\r' || s[end - 1] == '\n')) {
        --end;
    }
    return s.substr(start, end - start);
}

const char* statusReason(int status) {
    switch (status) {
        case 200: return "OK";
        case 204: return "No Content";
        case 400: return "Bad Request";
        case 404: return "Not Found";
        case 405: return "Method Not Allowed";
        case 413: return "Payload Too Large";
        case 500: return "Internal Server Error";
        case 503: return "Service Unavailable";
        default:  return "OK";
    }
}

std::string escapeJsonString(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '\"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[7];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

std::string makeErrorJson(const std::string& msg) {
    return std::string("{\"ok\":false,\"error\":\"") + escapeJsonString(msg) + "\"}";
}

// Self-contained strict RFC 8259 JSON parser for /api/control payloads
struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool boolVal = false;
    double numVal = 0.0;
    bool isInteger = false;
    bool isNegative = false;
    uint64_t uintVal = 0;
    std::string strVal;
    std::vector<JsonValue> arrVal;
    std::map<std::string, JsonValue> objVal;
};

class JsonParser {
public:
    explicit JsonParser(const std::string& input) : src_(input) {}

    bool parseRoot(JsonValue& out, std::string& err) {
        skipWs();
        if (!parseValue(out, err, 0)) {
            return false;
        }
        skipWs();
        if (pos_ != src_.size()) {
            err = "Unexpected trailing characters in JSON";
            return false;
        }
        return true;
    }

private:
    static constexpr int kMaxDepth = 32;

    void skipWs() {
        while (pos_ < src_.size()) {
            char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                ++pos_;
            } else {
                break;
            }
        }
    }

    bool parseValue(JsonValue& out, std::string& err, int depth) {
        if (depth > kMaxDepth) {
            err = "JSON nesting depth exceeded";
            return false;
        }
        skipWs();
        if (pos_ >= src_.size()) {
            err = "Unexpected end of JSON input";
            return false;
        }
        char c = src_[pos_];
        if (c == '{') return parseObject(out, err, depth + 1);
        if (c == '[') return parseArray(out, err, depth + 1);
        if (c == '\"') {
            out = JsonValue{};
            out.type = JsonValue::Type::String;
            return parseString(out.strVal, err);
        }
        if (c == 't') return parseLiteral("true", true, out, err);
        if (c == 'f') return parseLiteral("false", false, out, err);
        if (c == 'n') return parseNull(out, err);
        if (c == '-' || (c >= '0' && c <= '9')) return parseNumber(out, err);
        err = "Invalid token in JSON";
        return false;
    }

    bool parseLiteral(const char* lit, bool bval, JsonValue& out, std::string& err) {
        std::size_t len = std::strlen(lit);
        if (src_.compare(pos_, len, lit) == 0) {
            pos_ += len;
            out = JsonValue{};
            out.type = JsonValue::Type::Bool;
            out.boolVal = bval;
            return true;
        }
        err = "Invalid literal in JSON";
        return false;
    }

    bool parseNull(JsonValue& out, std::string& err) {
        if (src_.compare(pos_, 4, "null") == 0) {
            pos_ += 4;
            out = JsonValue{};
            out.type = JsonValue::Type::Null;
            return true;
        }
        err = "Invalid literal in JSON";
        return false;
    }

    bool parseString(std::string& out, std::string& err) {
        if (pos_ >= src_.size() || src_[pos_] != '\"') {
            err = "Expected string";
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            unsigned char c = static_cast<unsigned char>(src_[pos_++]);
            if (c == '\"') {
                return true;
            }
            if (c < 0x20) {
                err = "Unescaped control character in JSON string";
                return false;
            }
            if (c == '\\') {
                if (pos_ >= src_.size()) {
                    err = "Unterminated escape in JSON string";
                    return false;
                }
                char esc = src_[pos_++];
                switch (esc) {
                    case '\"': out.push_back('\"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/'); break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > src_.size()) {
                            err = "Invalid unicode escape in JSON string";
                            return false;
                        }
                        unsigned int cp = 0;
                        for (int i = 0; i < 4; ++i) {
                            char h = src_[pos_++];
                            cp <<= 4;
                            if (h >= '0' && h <= '9') cp |= static_cast<unsigned int>(h - '0');
                            else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned int>(10 + h - 'a');
                            else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned int>(10 + h - 'A');
                            else {
                                err = "Invalid hex digit in unicode escape";
                                return false;
                            }
                        }
                        if (cp <= 0x7F) {
                            out.push_back(static_cast<char>(cp));
                        } else if (cp <= 0x7FF) {
                            out.push_back(static_cast<char>(0xC0 | ((cp >> 6) & 0x1F)));
                            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                        } else {
                            out.push_back(static_cast<char>(0xE0 | ((cp >> 12) & 0x0F)));
                            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
                            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
                        }
                        break;
                    }
                    default:
                        err = "Invalid escape sequence in JSON string";
                        return false;
                }
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
        err = "Unterminated JSON string";
        return false;
    }

    bool parseNumber(JsonValue& out, std::string& err) {
        const std::size_t start = pos_;
        bool neg = false;
        if (src_[pos_] == '-') {
            neg = true;
            ++pos_;
        }
        if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            err = "Malformed JSON number";
            return false;
        }
        const std::size_t digitsStart = pos_;
        if (src_[pos_] == '0') {
            ++pos_;
            if (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                err = "Leading zeros not allowed in JSON number";
                return false;
            }
        } else {
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        const std::size_t digitsEnd = pos_;

        bool hasFracOrExp = false;
        if (pos_ < src_.size() && src_[pos_] == '.') {
            hasFracOrExp = true;
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                err = "Malformed fractional part in JSON number";
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            hasFracOrExp = true;
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                err = "Malformed exponent in JSON number";
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }

        const std::string token = src_.substr(start, pos_ - start);
        char* endPtr = nullptr;
        errno = 0;
        const double val = std::strtod(token.c_str(), &endPtr);
        if (errno == ERANGE || endPtr != token.c_str() + token.size() || !std::isfinite(val)) {
            err = "Numeric value out of range or non-finite";
            return false;
        }

        out = JsonValue{};
        out.type = JsonValue::Type::Number;
        out.numVal = val;
        out.isNegative = neg;

        if (!hasFracOrExp && !neg) {
            uint64_t acc = 0;
            bool overflow = false;
            for (std::size_t i = digitsStart; i < digitsEnd; ++i) {
                uint64_t d = static_cast<uint64_t>(src_[i] - '0');
                if (acc > (std::numeric_limits<uint64_t>::max() - d) / 10ULL) {
                    overflow = true;
                    break;
                }
                acc = acc * 10ULL + d;
            }
            if (!overflow) {
                out.isInteger = true;
                out.uintVal = acc;
            }
        } else if (!hasFracOrExp && neg) {
            // Negative integer (e.g. -1)
            out.isInteger = true;
        }

        return true;
    }

    bool parseArray(JsonValue& out, std::string& err, int depth) {
        ++pos_; // consume '['
        out = JsonValue{};
        out.type = JsonValue::Type::Array;
        skipWs();
        if (pos_ < src_.size() && src_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (true) {
            JsonValue elem;
            if (!parseValue(elem, err, depth)) return false;
            out.arrVal.push_back(std::move(elem));
            skipWs();
            if (pos_ >= src_.size()) {
                err = "Unterminated JSON array";
                return false;
            }
            if (src_[pos_] == ']') {
                ++pos_;
                return true;
            }
            if (src_[pos_] != ',') {
                err = "Expected ',' or ']' in JSON array";
                return false;
            }
            ++pos_;
        }
    }

    bool parseObject(JsonValue& out, std::string& err, int depth) {
        ++pos_; // consume '{'
        out = JsonValue{};
        out.type = JsonValue::Type::Object;
        skipWs();
        if (pos_ < src_.size() && src_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (true) {
            skipWs();
            if (pos_ >= src_.size() || src_[pos_] != '\"') {
                err = "Expected string key in JSON object";
                return false;
            }
            std::string key;
            if (!parseString(key, err)) return false;
            skipWs();
            if (pos_ >= src_.size() || src_[pos_] != ':') {
                err = "Expected ':' after key in JSON object";
                return false;
            }
            ++pos_;
            JsonValue val;
            if (!parseValue(val, err, depth)) return false;
            out.objVal[std::move(key)] = std::move(val);
            skipWs();
            if (pos_ >= src_.size()) {
                err = "Unterminated JSON object";
                return false;
            }
            if (src_[pos_] == '}') {
                ++pos_;
                return true;
            }
            if (src_[pos_] != ',') {
                err = "Expected ',' or '}' in JSON object";
                return false;
            }
            ++pos_;
        }
    }

    const std::string& src_;
    std::size_t pos_ = 0;
};

void configureClientSocket(int fd) {
    struct timeval rcvTimeout{};
    rcvTimeout.tv_sec = 0;
    rcvTimeout.tv_usec = 200000; // 200 ms
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rcvTimeout, sizeof(rcvTimeout));

    struct timeval sndTimeout{};
    sndTimeout.tv_sec = 0;
    sndTimeout.tv_usec = 500000; // 500 ms
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &sndTimeout, sizeof(sndTimeout));

#ifdef SO_NOSIGPIPE
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif

    int nodelay = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
}

} // namespace

HttpServer::HttpServer(Simulation& sim, uint16_t port, std::string webDir)
    : sim_(sim), port_(port), webDir_(std::move(webDir)) {}

HttpServer::~HttpServer() {
    stop();
}

bool HttpServer::start() {
    if (running_.load()) {
        return true;
    }

    std::signal(SIGPIPE, SIG_IGN);

    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }

    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct timeval rcvTimeout{};
    rcvTimeout.tv_sec = 0;
    rcvTimeout.tv_usec = 200000; // 200 ms
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rcvTimeout, sizeof(rcvTimeout));

#ifdef SO_NOSIGPIPE
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &reuse, sizeof(reuse));
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_.load());
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(fd);
        return false;
    }

    if (::listen(fd, 128) < 0) {
        ::close(fd);
        return false;
    }

    sockaddr_in boundAddr{};
    socklen_t addrLen = sizeof(boundAddr);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&boundAddr), &addrLen) == 0) {
        port_.store(ntohs(boundAddr.sin_port));
    }

    listenFd_ = fd;
    stopRequested_.store(false);
    running_.store(true);

    workers_.reserve(kWorkerCount);
    for (std::size_t i = 0; i < kWorkerCount; ++i) {
        workers_.emplace_back(&HttpServer::workerLoop, this);
    }
    acceptThread_ = std::thread(&HttpServer::acceptLoop, this);

    return true;
}

bool HttpServer::startIpc(int ipcFd) {
    if (running_.load()) {
        return true;
    }
    if (ipcFd < 0) {
        return false;
    }

    std::signal(SIGPIPE, SIG_IGN);

    ipcFd_ = ipcFd;
    port_.store(0);
    stopRequested_.store(false);
    running_.store(true);

    workers_.reserve(kWorkerCount);
    for (std::size_t i = 0; i < kWorkerCount; ++i) {
        workers_.emplace_back(&HttpServer::workerLoop, this);
    }
    acceptThread_ = std::thread(&HttpServer::ipcAcceptLoop, this);

    return true;
}

void HttpServer::stop() {
    if (!running_.exchange(false)) {
        return;
    }

    stopRequested_.store(true);

    if (listenFd_ >= 0) {
        ::shutdown(listenFd_, SHUT_RDWR);
        ::close(listenFd_);
        listenFd_ = -1;
    }

    if (ipcFd_ >= 0) {
        ::shutdown(ipcFd_, SHUT_RDWR);
        ::close(ipcFd_);
        ipcFd_ = -1;
    }

    if (acceptThread_.joinable()) {
        acceptThread_.join();
    }

    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        while (!clientQueue_.empty()) {
            int cfd = clientQueue_.front();
            clientQueue_.pop_front();
            ::close(cfd);
        }
    }
    queueCv_.notify_all();

    for (std::thread& w : workers_) {
        if (w.joinable()) {
            w.join();
        }
    }
    workers_.clear();
}

void HttpServer::acceptLoop() {
    auto enqueueClient = [this](int clientFd) {
        configureClientSocket(clientFd);

        bool enqueued = false;
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            if (!stopRequested_.load() && clientQueue_.size() < kMaxPendingClients) {
                clientQueue_.push_back(clientFd);
                enqueued = true;
            }
        }
        if (enqueued) {
            queueCv_.notify_one();
        } else {
            HttpResponse busy;
            busy.status = 503;
            busy.contentType = "application/json; charset=utf-8";
            busy.cacheControl = "no-store";
            busy.body = makeErrorJson("Server busy");
            sendResponse(clientFd, busy);
            ::close(clientFd);
        }
    };

    while (!stopRequested_.load()) {
        int lfd = listenFd_;
        if (lfd < 0) {
            break;
        }

        struct pollfd pfd{};
        pfd.fd = lfd;
        pfd.events = POLLIN;
        int rc = ::poll(&pfd, 1, 50); // 50 ms poll for fast clean shutdown
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (rc == 0) {
            continue;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            break;
        }

        sockaddr_in clientAddr{};
        socklen_t clientLen = sizeof(clientAddr);
        int clientFd = ::accept(lfd, reinterpret_cast<sockaddr*>(&clientAddr), &clientLen);
        if (clientFd < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            break;
        }

        enqueueClient(clientFd);
    }
}

void HttpServer::ipcAcceptLoop() {
    auto enqueueClient = [this](int clientFd) {
        configureClientSocket(clientFd);

        bool enqueued = false;
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            if (!stopRequested_.load() && clientQueue_.size() < kMaxPendingClients) {
                clientQueue_.push_back(clientFd);
                enqueued = true;
            }
        }
        if (enqueued) {
            queueCv_.notify_one();
        } else {
            HttpResponse busy;
            busy.status = 503;
            busy.contentType = "application/json; charset=utf-8";
            busy.cacheControl = "no-store";
            busy.body = makeErrorJson("Server busy");
            sendResponse(clientFd, busy);
            ::close(clientFd);
        }
    };

    while (!stopRequested_.load()) {
        int fd = ipcFd_;
        if (fd < 0) {
            break;
        }

        struct pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLIN;
        int rc = ::poll(&pfd, 1, 50);
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (rc == 0) {
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLNVAL)) ||
            ((pfd.revents & POLLHUP) && !(pfd.revents & POLLIN))) {
            break;
        }

        char dummy = 0;
        struct iovec iov{};
        iov.iov_base = &dummy;
        iov.iov_len = sizeof(dummy);

        alignas(struct cmsghdr) char cmsgBuf[CMSG_SPACE(sizeof(int) * 16)]{};
        struct msghdr msg{};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = cmsgBuf;
        msg.msg_controllen = sizeof(cmsgBuf);

        ssize_t n = ::recvmsg(fd, &msg, 0);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            break;
        }
        if (n == 0) {
            break;
        }

        for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
             cmsg != nullptr;
             cmsg = CMSG_NXTHDR(&msg, cmsg)) {
            if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS) {
                const std::size_t dataLen =
                    (cmsg->cmsg_len >= CMSG_LEN(0))
                        ? static_cast<std::size_t>(cmsg->cmsg_len - CMSG_LEN(0))
                        : 0;
                const std::size_t fdCount = dataLen / sizeof(int);
                const unsigned char* dataPtr = CMSG_DATA(cmsg);
                for (std::size_t i = 0; i < fdCount; ++i) {
                    int clientFd = -1;
                    std::memcpy(&clientFd, dataPtr + i * sizeof(int), sizeof(int));
                    if (clientFd >= 0) {
                        enqueueClient(clientFd);
                    }
                }
            }
        }
    }
}

void HttpServer::workerLoop() {
    while (true) {
        int clientFd = -1;
        {
            std::unique_lock<std::mutex> lock(queueMutex_);
            queueCv_.wait(lock, [this]() {
                return stopRequested_.load() || !clientQueue_.empty();
            });
            if (stopRequested_.load() && clientQueue_.empty()) {
                return;
            }
            clientFd = clientQueue_.front();
            clientQueue_.pop_front();
        }
        handleClient(clientFd);
        ::close(clientFd);
    }
}

void HttpServer::handleClient(int clientFd) {
    HttpRequest req = readRequest(clientFd);
    if (!req.valid) {
        HttpResponse errResp;
        errResp.status = req.errorStatus;
        errResp.contentType = "application/json; charset=utf-8";
        errResp.cacheControl = "no-store";
        errResp.body = makeErrorJson(req.errorMessage);
        sendResponse(clientFd, errResp);
        return;
    }

    HttpResponse resp = routeRequest(req);
    sendResponse(clientFd, resp, req.method == "HEAD");
}

HttpServer::HttpRequest HttpServer::readRequest(int clientFd) {
    HttpRequest req;
    std::string buffer;
    buffer.reserve(1024);

    char chunk[4096];
    std::size_t headerEnd = std::string::npos;

    while (headerEnd == std::string::npos) {
        ssize_t n = ::recv(clientFd, chunk, sizeof(chunk), 0);
        if (n < 0) {
            if (errno == EINTR) continue;
            req.errorStatus = 400;
            req.errorMessage = "Timed out or failed reading request";
            return req;
        }
        if (n == 0) {
            req.errorStatus = 400;
            req.errorMessage = "Empty or truncated HTTP request";
            return req;
        }
        buffer.append(chunk, static_cast<std::size_t>(n));
        if (buffer.size() > kMaxHeaderBytes) {
            req.errorStatus = 413;
            req.errorMessage = "HTTP headers too large";
            return req;
        }
        headerEnd = buffer.find("\r\n\r\n");
    }

    const std::string headerBlock = buffer.substr(0, headerEnd);
    std::size_t lineEnd = headerBlock.find("\r\n");
    const std::string requestLine = (lineEnd == std::string::npos)
        ? headerBlock
        : headerBlock.substr(0, lineEnd);

    std::istringstream rlStream(requestLine);
    std::string target;
    std::string version;
    if (!(rlStream >> req.method >> target >> version)) {
        req.errorStatus = 400;
        req.errorMessage = "Malformed HTTP request line";
        return req;
    }

    const std::size_t qPos = target.find('?');
    req.path = (qPos == std::string::npos) ? target : target.substr(0, qPos);

    std::size_t contentLength = 0;
    if (lineEnd != std::string::npos) {
        std::size_t pos = lineEnd + 2;
        while (pos < headerBlock.size()) {
            std::size_t next = headerBlock.find("\r\n", pos);
            const std::string line = (next == std::string::npos)
                ? headerBlock.substr(pos)
                : headerBlock.substr(pos, next - pos);
            const std::size_t colon = line.find(':');
            if (colon != std::string::npos) {
                const std::string key = toLowerAscii(trimAscii(line.substr(0, colon)));
                const std::string val = trimAscii(line.substr(colon + 1));
                if (key == "content-length") {
                    if (val.empty()) {
                        req.errorStatus = 400;
                        req.errorMessage = "Invalid Content-Length";
                        return req;
                    }
                    for (char ch : val) {
                        if (!std::isdigit(static_cast<unsigned char>(ch))) {
                            req.errorStatus = 400;
                            req.errorMessage = "Invalid Content-Length";
                            return req;
                        }
                    }
                    unsigned long long parsedLen = std::strtoull(val.c_str(), nullptr, 10);
                    if (parsedLen > kMaxBodyBytes) {
                        req.errorStatus = 413;
                        req.errorMessage = "Request body too large";
                        return req;
                    }
                    contentLength = static_cast<std::size_t>(parsedLen);
                }
            }
            if (next == std::string::npos) break;
            pos = next + 2;
        }
    }

    const std::size_t bodyStart = headerEnd + 4;
    if (contentLength > 0) {
        req.body = buffer.substr(bodyStart);
        while (req.body.size() < contentLength) {
            ssize_t n = ::recv(clientFd, chunk, sizeof(chunk), 0);
            if (n < 0) {
                if (errno == EINTR) continue;
                req.errorStatus = 400;
                req.errorMessage = "Incomplete request body";
                return req;
            }
            if (n == 0) {
                req.errorStatus = 400;
                req.errorMessage = "Truncated request body";
                return req;
            }
            req.body.append(chunk, static_cast<std::size_t>(n));
            if (req.body.size() > kMaxBodyBytes) {
                req.errorStatus = 413;
                req.errorMessage = "Request body too large";
                return req;
            }
        }
        if (req.body.size() > contentLength) {
            req.body.resize(contentLength);
        }
    }

    req.valid = true;
    return req;
}

bool HttpServer::sendAll(int fd, const char* data, std::size_t len) {
    std::size_t sent = 0;
    int flags = 0;
#ifdef MSG_NOSIGNAL
    flags |= MSG_NOSIGNAL;
#endif
    while (sent < len) {
        ssize_t n = ::send(fd, data + sent, len - sent, flags);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (n == 0) return false;
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

void HttpServer::sendResponse(int clientFd, const HttpResponse& resp, bool headOnly) {
    std::ostringstream hdr;
    hdr << "HTTP/1.1 " << resp.status << ' ' << statusReason(resp.status) << "\r\n"
        << "Content-Type: " << resp.contentType << "\r\n"
        << "Content-Length: " << resp.body.size() << "\r\n"
        << "Connection: close\r\n"
        << "X-Content-Type-Options: nosniff\r\n";
    if (!resp.cacheControl.empty()) {
        hdr << "Cache-Control: " << resp.cacheControl << "\r\n";
    }
    if (!resp.extraHeaders.empty()) {
        hdr << resp.extraHeaders;
    }
    hdr << "\r\n";

    const std::string headerStr = hdr.str();
    if (!sendAll(clientFd, headerStr.data(), headerStr.size())) {
        return;
    }
    if (!headOnly && !resp.body.empty()) {
        sendAll(clientFd, resp.body.data(), resp.body.size());
    }
}

HttpServer::HttpResponse HttpServer::serveStaticFile(const std::string& relPath,
                                                   const std::string& contentType) const {
    HttpResponse resp;
    if (relPath.find("..") != std::string::npos) {
        resp.status = 404;
        resp.contentType = "application/json; charset=utf-8";
        resp.body = makeErrorJson("Not found");
        return resp;
    }

    std::string fullPath = webDir_;
    if (!fullPath.empty() && fullPath.back() != '/') {
        fullPath.push_back('/');
    }
    fullPath += relPath;

    std::ifstream ifs(fullPath, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        resp.status = 404;
        resp.contentType = "application/json; charset=utf-8";
        resp.body = makeErrorJson("Static file not found: " + relPath);
        return resp;
    }

    const std::streamsize size = ifs.tellg();
    if (size < 0) {
        resp.status = 500;
        resp.contentType = "application/json; charset=utf-8";
        resp.body = makeErrorJson("Failed to read static file");
        return resp;
    }

    ifs.seekg(0, std::ios::beg);
    std::string data(static_cast<std::size_t>(size), '\0');
    if (size > 0 && !ifs.read(&data[0], size)) {
        resp.status = 500;
        resp.contentType = "application/json; charset=utf-8";
        resp.body = makeErrorJson("Failed reading static file");
        return resp;
    }

    resp.status = 200;
    resp.contentType = contentType;
    resp.cacheControl = "no-cache";
    resp.body = std::move(data);
    return resp;
}

HttpServer::HttpResponse HttpServer::handleControlPost(const std::string& body) {
    HttpResponse resp;
    resp.contentType = "application/json; charset=utf-8";
    resp.cacheControl = "no-store";

    if (body.empty()) {
        resp.status = 400;
        resp.body = makeErrorJson("Empty request body");
        return resp;
    }

    JsonValue root;
    std::string parseErr;
    JsonParser parser(body);
    if (!parser.parseRoot(root, parseErr)) {
        resp.status = 400;
        resp.body = makeErrorJson(parseErr);
        return resp;
    }
    if (root.type != JsonValue::Type::Object) {
        resp.status = 400;
        resp.body = makeErrorJson("JSON payload must be an object");
        return resp;
    }

    auto actIt = root.objVal.find("action");
    if (actIt == root.objVal.end() || actIt->second.type != JsonValue::Type::String) {
        resp.status = 400;
        resp.body = makeErrorJson("Missing or non-string 'action' field");
        return resp;
    }

    const std::string& actionStr = actIt->second.strVal;
    ControlCommand cmd{};
    if (actionStr == "play") {
        cmd.action = ControlCommand::Action::Play;
    } else if (actionStr == "pause") {
        cmd.action = ControlCommand::Action::Pause;
    } else if (actionStr == "step") {
        cmd.action = ControlCommand::Action::Step;
    } else if (actionStr == "reset") {
        cmd.action = ControlCommand::Action::Reset;
    } else if (actionStr == "set_speed") {
        cmd.action = ControlCommand::Action::SetSpeed;
    } else if (actionStr == "scramble") {
        cmd.action = ControlCommand::Action::Scramble;
    } else {
        resp.status = 400;
        resp.body = makeErrorJson("Unknown action: " + actionStr);
        return resp;
    }

    auto speedIt = root.objVal.find("speed");
    if (speedIt != root.objVal.end()) {
        const JsonValue& sv = speedIt->second;
        if (sv.type != JsonValue::Type::Number || !std::isfinite(sv.numVal) || sv.numVal <= 0.0) {
            resp.status = 400;
            resp.body = makeErrorJson("Invalid 'speed': must be a finite positive number");
            return resp;
        }
        cmd.speed = sv.numVal;
    } else if (cmd.action == ControlCommand::Action::SetSpeed) {
        resp.status = 400;
        resp.body = makeErrorJson("Missing required 'speed' for set_speed action");
        return resp;
    }

    auto seedIt = root.objVal.find("seed");
    if (seedIt != root.objVal.end()) {
        const JsonValue& sdv = seedIt->second;
        if (sdv.type != JsonValue::Type::Number || !sdv.isInteger || sdv.isNegative) {
            resp.status = 400;
            resp.body = makeErrorJson("Invalid 'seed': must be a non-negative integer");
            return resp;
        }
        cmd.hasSeed = true;
        cmd.seed = sdv.uintVal;
    }

    auto movesIt = root.objVal.find("scramble_moves");
    if (movesIt != root.objVal.end()) {
        const JsonValue& mv = movesIt->second;
        if (mv.type != JsonValue::Type::Number || !mv.isInteger || mv.isNegative ||
            mv.uintVal > 10000ULL) {
            resp.status = 400;
            resp.body = makeErrorJson("Invalid 'scramble_moves': must be an integer in [0, 10000]");
            return resp;
        }
        cmd.hasScrambleMoves = true;
        cmd.scrambleMoves = static_cast<int>(mv.uintVal);
    }

    sim_.enqueueControl(cmd);

    resp.status = 200;
    resp.body = std::string("{\"ok\":true,\"action\":\"") + escapeJsonString(actionStr) + "\"}";
    return resp;
}

HttpServer::HttpResponse HttpServer::routeRequest(const HttpRequest& req) {
    if (req.method == "OPTIONS") {
        HttpResponse resp;
        resp.status = 204;
        resp.contentType = "text/plain; charset=utf-8";
        resp.extraHeaders = "Allow: GET, HEAD, POST, OPTIONS\r\n";
        return resp;
    }

    if (req.method == "GET" || req.method == "HEAD") {
        if (req.path == "/" || req.path == "/index.html") {
            return serveStaticFile("index.html", "text/html; charset=utf-8");
        }
        if (req.path == "/style.css") {
            return serveStaticFile("style.css", "text/css; charset=utf-8");
        }
        if (req.path == "/viewer.js") {
            return serveStaticFile("viewer.js", "application/javascript; charset=utf-8");
        }
        if (req.path == "/api/state") {
            HttpResponse resp;
            resp.status = 200;
            resp.contentType = "application/json; charset=utf-8";
            resp.cacheControl = "no-store";
            resp.body = sim_.toStateJson();
            return resp;
        }
        if (req.path == "/api/telemetry") {
            HttpResponse resp;
            resp.status = 200;
            resp.contentType = "application/json; charset=utf-8";
            resp.cacheControl = "no-store";
            resp.body = sim_.toTelemetryJson();
            return resp;
        }

        HttpResponse resp;
        resp.status = 404;
        resp.contentType = "application/json; charset=utf-8";
        resp.cacheControl = "no-store";
        resp.body = makeErrorJson("Not found");
        return resp;
    }

    if (req.method == "POST") {
        if (req.path == "/api/control") {
            return handleControlPost(req.body);
        }
        HttpResponse resp;
        resp.status = 404;
        resp.contentType = "application/json; charset=utf-8";
        resp.cacheControl = "no-store";
        resp.body = makeErrorJson("Not found");
        return resp;
    }

    HttpResponse resp;
    resp.status = 405;
    resp.contentType = "application/json; charset=utf-8";
    resp.cacheControl = "no-store";
    resp.extraHeaders = "Allow: GET, HEAD, POST, OPTIONS\r\n";
    resp.body = makeErrorJson("Method not allowed");
    return resp;
}

} // namespace cube
