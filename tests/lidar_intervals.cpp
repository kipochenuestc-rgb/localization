// 只读检查 ROS 2 MCAP 中 PointCloud2 的 CDR 消息头和录包时间。
#include <mcap/reader.hpp>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <cstring>
#include <map>
int main(int argc, char **argv) {
    if (argc < 6) return 1;
    const int64_t origin = std::stoll(argv[1]);
    mcap::ReadMessageOptions opt;
    opt.startTime = origin + int64_t(1e9 * std::stod(argv[2]));
    opt.endTime = origin + int64_t(1e9 * std::stod(argv[3]));
    opt.topicFilter = [](std::string_view name){return name.find("/point_cloud_hasco")==0;};
    std::ofstream out(argv[4]);
    out << "topic,stamp_s,interval_ms,log_s,lag_ms,sequence\n" << std::fixed << std::setprecision(6);
    std::map<std::string, int64_t> last;
    for(int i=5;i<argc;++i) {
        mcap::McapReader reader;
        auto status=reader.open(argv[i]);
        if(!status.ok()) return 2;
        for(auto &entry:reader.readMessages([](auto &s){throw std::runtime_error(s.message);},opt)) {
            const auto &msg=entry.message;
            auto topic=entry.channel->topic;
            if(!entry.schema || entry.schema->name!="sensor_msgs/msg/PointCloud2" ||
               msg.dataSize<12 || msg.data[1]!=std::byte{1}) return 3;
            uint32_t sec, ns;
            std::memcpy(&sec,msg.data+4,4); std::memcpy(&ns,msg.data+8,4);
            int64_t stamp=int64_t(sec)*1000000000+ns;
            out << topic << ',' << (stamp-origin)*1e-9 << ',';
            if(last.count(topic)) out << (stamp-last[topic])*1e-6;
            out << ',' << (int64_t(msg.logTime)-origin)*1e-9 << ','
                << (int64_t(msg.logTime)-stamp)*1e-6 << ',' << msg.sequence << '\n';
            last[topic]=stamp;
        }
    }
    return out && last.size() ? 0 : 4;
}
