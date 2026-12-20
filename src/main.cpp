#include "server/http_server.hpp"
#include "sim/simulation.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace {

volatile std::sig_atomic_t gStopFlag = 0;

void handleSignal(int /*sig*/) {
    gStopFlag = 1;
}

void printUsage(const char* prog) {
    std::cout
        << "Usage: " << prog << " [options]\n"
        << "Options:\n"
        << "  --headless             Run unthrottled headless solve & audit, then exit\n"
        << "  --port <N>             HTTP server port (default: 8080)\n"
        << "  --seed <N>             RNG scramble seed (default: 42)\n"
        << "  --scramble-moves <N>   Scramble quarter-turns per cube (default: 20)\n"
        << "  --max-time <sec>       Max simulation seconds in headless mode (default: 480.0)\n"
        << "  --post-solve <sec>     Post-solve cascade duration in headless mode (default: 8.0)\n"
        << "  --paused               Start viewer simulation paused\n"
        << "  --web-dir <path>       Path to static web assets directory (default: auto-detect)\n"
        << "  --ipc-fd <N>           Receive client socket FDs via SCM_RIGHTS on fd N\n"
        << "  -h, --help             Show this help message\n";
}

bool parseUInt64(const char* s, uint64_t& out) {
    if (!s || *s == '\0' || *s == '-') return false;
    char* end = nullptr;
    unsigned long long v = std::strtoull(s, &end, 10);
    if (end == s || *end != '\0') return false;
    out = static_cast<uint64_t>(v);
    return true;
}

bool parseInt(const char* s, int& out) {
    if (!s || *s == '\0') return false;
    char* end = nullptr;
    long v = std::strtol(s, &end, 10);
    if (end == s || *end != '\0') return false;
    out = static_cast<int>(v);
    return true;
}

bool parseDouble(const char* s, double& out) {
    if (!s || *s == '\0') return false;
    char* end = nullptr;
    double v = std::strtod(s, &end);
    if (end == s || *end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}

std::string detectWebDir(const char* argv0) {
    namespace fs = std::filesystem;
    std::error_code ec;

    auto hasIndex = [&](const fs::path& dir) -> bool {
        return fs::is_regular_file(dir / "index.html", ec);
    };

    if (hasIndex("web")) {
        return "web";
    }

    fs::path exePath;
#ifdef __APPLE__
    uint32_t bufSize = 0;
    _NSGetExecutablePath(nullptr, &bufSize);
    if (bufSize > 0) {
        std::string buf(bufSize, '\0');
        if (_NSGetExecutablePath(&buf[0], &bufSize) == 0) {
            exePath = fs::weakly_canonical(fs::path(buf.c_str()), ec);
        }
    }
#endif
    if (exePath.empty() && argv0) {
        exePath = fs::weakly_canonical(fs::path(argv0), ec);
    }

    if (!exePath.empty()) {
        fs::path exeDir = exePath.parent_path();
        if (hasIndex(exeDir / "web")) {
            return (exeDir / "web").string();
        }
        if (hasIndex(exeDir.parent_path() / "web")) {
            return (exeDir.parent_path() / "web").string();
        }
    }

    return "web";
}

} // namespace

int main(int argc, char** argv) {
    bool headless = false;
    uint16_t port = 8080;
    uint64_t seed = 42;
    int scrambleMoves = 20;
    double maxTime = 480.0;
    double postSolveDuration = 8.0;
    bool startPaused = false;
    int ipcFd = -1;
    std::string webDir;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "--headless") {
            headless = true;
        } else if (arg == "--paused") {
            startPaused = true;
        } else if (arg == "--port") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --port\n";
                return 2;
            }
            int p = 0;
            if (!parseInt(argv[++i], p) || p < 0 || p > 65535) {
                std::cerr << "Invalid --port value\n";
                return 2;
            }
            port = static_cast<uint16_t>(p);
        } else if (arg == "--seed") {
            if (i + 1 >= argc || !parseUInt64(argv[++i], seed)) {
                std::cerr << "Invalid --seed value\n";
                return 2;
            }
        } else if (arg == "--scramble-moves") {
            if (i + 1 >= argc || !parseInt(argv[++i], scrambleMoves) || scrambleMoves < 0) {
                std::cerr << "Invalid --scramble-moves value\n";
                return 2;
            }
        } else if (arg == "--max-time") {
            if (i + 1 >= argc || !parseDouble(argv[++i], maxTime) || maxTime <= 0.0) {
                std::cerr << "Invalid --max-time value\n";
                return 2;
            }
        } else if (arg == "--post-solve") {
            if (i + 1 >= argc || !parseDouble(argv[++i], postSolveDuration) || postSolveDuration < 0.0) {
                std::cerr << "Invalid --post-solve value\n";
                return 2;
            }
        } else if (arg == "--web-dir") {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for --web-dir\n";
                return 2;
            }
            webDir = argv[++i];
        } else if (arg == "--ipc-fd") {
            if (i + 1 >= argc || !parseInt(argv[++i], ipcFd) || ipcFd < 0) {
                std::cerr << "Invalid --ipc-fd value\n";
                return 2;
            }
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (headless) {
        cube::Simulation sim(seed, scrambleMoves);
        const cube::TelemetrySnapshot tel =
            sim.runHeadless(seed, maxTime, scrambleMoves, postSolveDuration);
        std::cout << cube::Simulation::serializeTelemetryJson(tel) << '\n';

        const bool ok = tel.allSolved &&
                        tel.drops == 0 &&
                        tel.multiplexes == 0 &&
                        tel.integrity.passed;
        return ok ? 0 : 1;
    }

    if (webDir.empty()) {
        webDir = detectWebDir(argv[0]);
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
    std::signal(SIGPIPE, SIG_IGN);

    cube::Simulation sim(seed, scrambleMoves);
    if (startPaused) {
        cube::ControlCommand pauseCmd{};
        pauseCmd.action = cube::ControlCommand::Action::Pause;
        sim.enqueueControl(pauseCmd);
        sim.processPendingControls();
    }

    cube::HttpServer server(sim, port, webDir);
    if (ipcFd >= 0) {
        if (!server.startIpc(ipcFd)) {
            std::cerr << "Failed to start HTTP server on ipc_fd=" << ipcFd << '\n';
            return 1;
        }
        std::cout << "Cube Juggle viewer listening on ipc_fd=" << ipcFd
                  << " (web_dir=" << server.webDir() << ", seed=" << seed << ")" << std::endl;
    } else {
        if (!server.start()) {
            std::cerr << "Failed to start HTTP server on 127.0.0.1:" << port << '\n';
            return 1;
        }
        std::cout << "Cube Juggle viewer listening on http://127.0.0.1:" << server.port()
                  << " (web_dir=" << server.webDir() << ", seed=" << seed << ")" << std::endl;
    }

    std::atomic<bool> physicsStop{false};
    std::thread physicsThread([&sim, &physicsStop]() {
        using Clock = std::chrono::steady_clock;
        constexpr auto kFramePeriod = std::chrono::microseconds(16667); // ~60 Hz visual pacing

        auto lastTime = Clock::now();
        auto nextTick = lastTime;
        double accumSec = 0.0;
        bool wasPaused = sim.isPaused();

        while (!physicsStop.load(std::memory_order_relaxed) && gStopFlag == 0) {
            const bool pausedNow = sim.isPaused();
            if (pausedNow) {
                accumSec = 0.0;
                sim.stepFrame(1);
                wasPaused = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(8));
                lastTime = Clock::now();
                nextTick = lastTime;
                continue;
            }

            const auto now = Clock::now();
            if (wasPaused) {
                lastTime = now;
                nextTick = now;
                wasPaused = false;
            }

            double wallDt = std::chrono::duration<double>(now - lastTime).count();
            lastTime = now;
            if (wallDt > 0.05) wallDt = 0.05;
            if (wallDt < 0.0) wallDt = 0.0;

            accumSec += wallDt * sim.speed();
            int substeps = static_cast<int>(std::floor(accumSec / 0.001));
            if (substeps > 0) {
                constexpr int kMaxSubstepsPerTick = 200;
                if (substeps > kMaxSubstepsPerTick) {
                    substeps = kMaxSubstepsPerTick;
                    accumSec = 0.0;
                } else {
                    accumSec -= static_cast<double>(substeps) * 0.001;
                }
                sim.stepFrame(substeps);
            } else {
                sim.processPendingControls();
            }

            nextTick += kFramePeriod;
            const auto after = Clock::now();
            if (nextTick <= after) {
                nextTick = after;
            } else {
                std::this_thread::sleep_until(nextTick);
            }
        }
    });

    while (gStopFlag == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    physicsStop.store(true, std::memory_order_relaxed);
    if (physicsThread.joinable()) {
        physicsThread.join();
    }
    server.stop();

    return 0;
}
