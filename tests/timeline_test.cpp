#include "../src/fusion/timeline.hpp"
#include <unistd.h>
using namespace lig;
std::string contents(fs::path p) {
    std::ifstream f(p);
    require(bool(f), p.string());
    return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}
int main(int argc, char **argv) {
    require(argc == 2, "需要全局配置");
    auto cfg = config(argv[1]);
    auto &options = cfg.at("logger");
    options["max_files"] = 2;
    options["max_file_size_mb"] = 1;
    options["console"] = false;
    options["file"] = true;
    options["async"] = true;
    options["level"] = "info";
    auto dir = fs::temp_directory_path() / ("lig-timeline-" + std::to_string(getpid()));
    require(fs::create_directory(dir), "测试目录创建失败");
    auto logs = dir / "logs";
    {
        Timeline t(dir, cfg, 1000);
        for (int i = 0; i < 4300; i++)
            t.write(lvl::info, "FILL", 1001, 1002, std::string(1024, 'x'));
        t.write(lvl::debug, "HIDDEN", 1001, 1002, "ignored");
        t.write(lvl::warn, "NDT", 1001, 1001.294, "last\nline");
        t.close();
        require(t.healthy(), "异步写入失败");
    }
    auto text = contents(logs / "localization.log");
    require(
        text.find("[WARN] [NDT] bag_s=1.294000 sensor_time=1001.000000 latency_ms=294.00 last line") !=
                std::string::npos &&
            text.find("HIDDEN") == std::string::npos,
        "时间轴、刷新或等级过滤错误");
    require(fs::exists(logs / "localization.1.log") && fs::exists(logs / "localization.2.log") &&
                !fs::exists(logs / "localization.3.log"),
            "滚动数量错误");
    options["async"] = false;
    options["level"] = "debug";
    {
        Timeline t(dir / "sync", cfg, 0);
        t.write(lvl::debug, "IMU", 0, 0, "test");
    }
    require(contents(dir / "sync/logs/localization.log").find("latency_ms=NA") != std::string::npos,
            "同步日志错误");
    options["file"] = false;
    {
        Timeline t(dir / "silent", cfg, 0);
        t.write(lvl::info, "OUTPUT", 1, 2, "test");
    }
    require(!fs::exists(dir / "silent/logs"), "关闭文件时仍写入");
    options["max_files"] = 0;
    bool rejected = false;
    try {
        Timeline t(dir, cfg, 0);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    require(rejected, "无效滚动参数应被拒绝");
    fs::remove_all(dir);
}
