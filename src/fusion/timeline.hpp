#pragma once
#include "common.hpp"
#include <spdlog/async.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/stdout_sinks.h>
#include <atomic>

namespace lig {
namespace lvl = spdlog::level;
// 独立线程池，不修改 ROS 2 自带 spdlog 后端的全局配置。
class Timeline {
    std::shared_ptr<spdlog::details::thread_pool> pool;
    std::shared_ptr<spdlog::logger> logger;
    std::shared_ptr<std::atomic_bool> failed = std::make_shared<std::atomic_bool>(false);
    double origin;

  public:
    Timeline(const fs::path &out, const J &config, double start) : origin(start) {
        const auto &cfg = config.at("logger");
        const std::map<std::string, lvl::level_enum> levels = {
            {"trace", lvl::trace}, {"debug", lvl::debug}, {"info", lvl::info},
            {"warn", lvl::warn},   {"error", lvl::err},   {"critical", lvl::critical},
            {"off", lvl::off}};
        auto name = cfg.at("level").get<std::string>();
        require(levels.count(name), "无效的 logger.level");
        for (auto key : {"async", "console", "file"})
            require(cfg.at(key).is_boolean(), std::string("logger.") + key + " 需要布尔值");
        for (auto key : {"max_file_size_mb", "max_files"})
            require(cfg.at(key).is_number_integer() && cfg.at(key) > 0 && cfg.at(key) <= 10000,
                    std::string("logger.") + key + " 应为 1 到 10000 的整数");
        if (name == "off")
            return;
        std::vector<spdlog::sink_ptr> sinks;
        if (cfg.at("file") == true) {
            auto path = out / "logs" / "localization.log";
            fs::create_directories(path.parent_path());
            sinks.push_back(std::make_shared<spdlog::sinks::rotating_file_sink_mt>(
                path.string(), cfg.at("max_file_size_mb").get<size_t>() * 1024 * 1024,
                cfg.at("max_files").get<size_t>()));
        }
        if (cfg.at("console") == true)
            sinks.push_back(std::make_shared<spdlog::sinks::stdout_sink_mt>());
        if (sinks.empty())
            return;
        if (cfg.at("async") == true) {
            pool = std::make_shared<spdlog::details::thread_pool>(8192, 1);
            logger = std::make_shared<spdlog::async_logger>("timeline", sinks.begin(), sinks.end(),
                                                            pool, spdlog::async_overflow_policy::block);
        } else
            logger = std::make_shared<spdlog::logger>("timeline", sinks.begin(), sinks.end());
        logger->set_error_handler([flag = failed](const std::string &error) {
            if (!flag->exchange(true))
                std::cerr << "统一日志写入异常 " << error << std::endl;
        });
        logger->set_level(levels.at(name));
        logger->set_pattern("[system_time=%Y-%m-%dT%H:%M:%S.%fZ] %v", spdlog::pattern_time_type::utc);
        logger->flush_on(lvl::warn);
    }
    bool enabled(lvl::level_enum level) const { return logger && logger->should_log(level); }
    void flush() {
        if (logger)
            logger->flush();
    }
    bool healthy() const { return !failed->load(); }
    // 只在同一 ROS 时钟域计算延迟。系统 UTC 时间由 spdlog 在入队时生成。
    void write(lvl::level_enum level, const std::string &module, double sensor, double now,
               std::string msg) {
        if (!enabled(level))
            return;
        for (char &ch : msg)
            if (ch == '\n' || ch == '\r')
                ch = ' ';
        const char *labels[] = {"TRACE", "DEBUG", "INFO", "WARN", "ERROR", "CRITICAL"};
        std::string clock = now > 0 ? fmt::format("{:.6f}", now - origin) : "NA";
        std::string sensorTime = sensor > 0 ? fmt::format("{:.6f}", sensor) : "NA";
        std::string latency =
            sensor > 0 && now > 0 ? fmt::format("{:.2f}", (now - sensor) * 1000) : "NA";
        logger->log(level, "[{}] [{}] bag_s={} sensor_time={} latency_ms={} {}", labels[level], module,
                    clock, sensorTime, latency, msg);
    }
    void close() {
        flush();
        logger.reset();
        pool.reset(); // 等待队列中已有的日志落盘。
    }
    ~Timeline() { close(); }
};
} // namespace lig
