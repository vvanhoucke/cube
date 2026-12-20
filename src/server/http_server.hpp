#pragma once

#include "sim/simulation.hpp"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace cube {

class HttpServer {
public:
    HttpServer(Simulation& sim, uint16_t port = 8080, std::string webDir = "web");
    ~HttpServer();

    HttpServer(const HttpServer&) = delete;
    HttpServer& operator=(const HttpServer&) = delete;

    bool start();
    bool startIpc(int ipcFd);
    void stop();

    bool isRunning() const { return running_.load(); }
    uint16_t port() const { return port_.load(); }
    const std::string& webDir() const { return webDir_; }

private:
    struct HttpRequest {
        std::string method;
        std::string path;
        std::string body;
        bool valid = false;
        int errorStatus = 400;
        std::string errorMessage;
    };

    struct HttpResponse {
        int status = 200;
        std::string contentType = "text/plain; charset=utf-8";
        std::string cacheControl;
        std::string extraHeaders;
        std::string body;
    };

    void acceptLoop();
    void ipcAcceptLoop();
    void workerLoop();
    void handleClient(int clientFd);

    static HttpRequest readRequest(int clientFd);
    static bool sendAll(int fd, const char* data, std::size_t len);
    static void sendResponse(int clientFd, const HttpResponse& resp, bool headOnly = false);

    HttpResponse routeRequest(const HttpRequest& req);
    HttpResponse serveStaticFile(const std::string& relPath, const std::string& contentType) const;
    HttpResponse handleControlPost(const std::string& body);

    Simulation& sim_;
    std::atomic<uint16_t> port_{8080};
    std::string webDir_;

    int listenFd_ = -1;
    int ipcFd_ = -1;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopRequested_{false};

    std::thread acceptThread_;
    std::vector<std::thread> workers_;
    std::mutex queueMutex_;
    std::condition_variable queueCv_;
    std::deque<int> clientQueue_;
};

} // namespace cube
