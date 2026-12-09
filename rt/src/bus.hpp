// 现场总线适配：tcp sim_master / unix emaster。
#pragma once

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "net.hpp"

namespace bus {

struct AxisState {
    int32_t pos = 0;
    int32_t target = 0;
    int32_t vel = 0;
    int32_t torque = 0;
    uint16_t status = 0;
    uint16_t error = 0;
    uint16_t mode = 8;
};

struct BusState {
    bool valid = false;
    int wkc = 0;
    int wkc_expect = 0;
    std::vector<AxisState> axes;
};

class Bus {
public:
    virtual ~Bus() = default;
    virtual bool open(std::string& err) = 0;
    virtual void close() = 0;
    virtual BusState status() = 0;
    virtual bool send(uint64_t seq, uint64_t ts_ns,
                      const std::vector<int32_t>& q) = 0;
};

// ------------------------------------------------------------------ 解析
inline std::vector<std::string> split_char(const std::string& s, char d) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= s.size()) {
        size_t p = s.find(d, start);
        if (p == std::string::npos) {
            out.push_back(s.substr(start));
            break;
        }
        out.push_back(s.substr(start, p - start));
        start = p + 1;
    }
    return out;
}

inline int64_t to_int(const std::string& s) {
    if (s.empty()) return 0;
    char* end = nullptr;
    long long v = std::strtoll(s.c_str(), &end, 0);
    if (end == s.c_str()) return 0;
    return static_cast<int64_t>(v);
}

inline void parse_kv(const std::string& token, std::map<std::string, std::string>& m) {
    size_t p = token.find('=');
    if (p == std::string::npos) return;
    m[token.substr(0, p)] = token.substr(p + 1);
}

inline BusState parse_status(const std::string& line, int n) {
    BusState st;
    st.axes.assign(static_cast<size_t>(n), AxisState{});
    std::map<std::string, std::string> top;
    std::vector<std::map<std::string, std::string>> axes(
        static_cast<size_t>(n));

    for (const auto& part : split_char(line, '|')) {
        if (part.size() > 3 && part[0] == 'a' &&
            part[1] >= '0' && part[1] <= '9') {
            size_t colon = part.find(':');
            if (colon == std::string::npos) continue;
            int idx = std::atoi(part.substr(1, colon - 1).c_str()) - 1;
            if (idx < 0 || idx >= n) continue;
            for (const auto& kv : split_char(part.substr(colon + 1), ','))
                parse_kv(kv, axes[static_cast<size_t>(idx)]);
            continue;
        }
        // 顶层：空格/逗号分隔
        std::string cur;
        for (char c : part) {
            if (c == ' ' || c == ',') {
                if (!cur.empty()) parse_kv(cur, top);
                cur.clear();
            } else {
                cur.push_back(c);
            }
        }
        if (!cur.empty()) parse_kv(cur, top);
    }

    st.wkc = static_cast<int>(to_int(top.count("wkc") ? top["wkc"] : "0"));
    st.wkc_expect = static_cast<int>(to_int(top.count("wkc_expect")
                                               ? top["wkc_expect"] : "0"));
    bool all = true;
    for (int i = 0; i < n; ++i) {
        auto& a = axes[static_cast<size_t>(i)];
        auto& out = st.axes[static_cast<size_t>(i)];
        if (!a.count("pos")) {
            all = false;
            continue;
        }
        out.pos = static_cast<int32_t>(to_int(a["pos"]));
        out.target = static_cast<int32_t>(
            to_int(a.count("target_pos") ? a["target_pos"] : a["pos"]));
        out.vel = static_cast<int32_t>(
            to_int(a.count("vel") ? a["vel"] : "0"));
        out.torque = static_cast<int32_t>(
            to_int(a.count("torque") ? a["torque"] : "0"));
        out.status = static_cast<uint16_t>(
            to_int(a.count("status") ? a["status"] : "0"));
        out.error = static_cast<uint16_t>(
            to_int(a.count("err") ? a["err"] : "0"));
        out.mode = static_cast<uint16_t>(
            to_int(a.count("mode") ? a["mode"] : "8"));
    }
    st.valid = all;
    return st;
}

// ------------------------------------------------------------------ 帧
#pragma pack(push, 1)
struct EsHeader {
    char magic[2];
    uint8_t version;
    uint8_t flags;
    uint16_t rec_bytes;
    uint16_t axis_count;
    uint64_t seq;
    uint64_t ts_ns;
};
struct EsAxis {
    int8_t mode;
    int8_t flags;
    uint16_t reserved;
    int32_t q;
    int32_t dq;
    int32_t tau;
    int32_t kp;
    int32_t kd;
};
#pragma pack(pop)
static_assert(sizeof(EsHeader) == 24, "ES header 24");
static_assert(sizeof(EsAxis) == 24, "ES axis 24");

inline std::vector<uint8_t> encode_setpoint(uint64_t seq, uint64_t ts_ns,
                                            const std::vector<int32_t>& q) {
    EsHeader h{};
    h.magic[0] = 'E';
    h.magic[1] = 'S';
    h.version = 1;
    h.flags = 0;
    h.axis_count = static_cast<uint16_t>(q.size());
    h.rec_bytes = static_cast<uint16_t>(sizeof(EsHeader) +
                                        sizeof(EsAxis) * q.size());
    h.seq = seq;
    h.ts_ns = ts_ns;
    std::vector<uint8_t> out(h.rec_bytes);
    std::memcpy(out.data(), &h, sizeof(h));
    for (size_t i = 0; i < q.size(); ++i) {
        EsAxis a{};
        a.mode = 8;
        a.q = q[i];
        std::memcpy(out.data() + sizeof(h) + i * sizeof(EsAxis), &a, sizeof(a));
    }
    return out;
}

// ------------------------------------------------------------------ TCP (sim)
class TcpBus : public Bus {
public:
    TcpBus(int cmd_port, int sp_port, int n)
        : cmd_port_(cmd_port), sp_port_(sp_port), n_(n), sp_(BAD_SOCKET) {}

    bool open(std::string& err) override {
        try {
            sp_ = net::connect_tcp("127.0.0.1", sp_port_, 2000);
            return true;
        } catch (const std::exception& e) {
            err = e.what();
            return false;
        }
    }

    void close() override {
        net::close_socket(sp_);
        sp_ = BAD_SOCKET;
    }

    BusState status() override {
        socket_t s = BAD_SOCKET;
        try {
            s = net::connect_tcp("127.0.0.1", cmd_port_, 1000);
        } catch (const std::exception&) {
            BusState bad;
            bad.axes.assign(static_cast<size_t>(n_), AxisState{});
            return bad;
        }
        const char req[] = "status\n";
        net::send_all(s, reinterpret_cast<const uint8_t*>(req), sizeof(req) - 1);
        std::string line;
        net::recv_line(s, line, 1000);
        net::close_socket(s);
        return parse_status(line, n_);
    }

    bool send(uint64_t seq, uint64_t ts_ns,
              const std::vector<int32_t>& q) override {
        if (sp_ == BAD_SOCKET) return false;
        auto rec = encode_setpoint(seq, ts_ns, q);
        return net::send_all(sp_, rec.data(), rec.size());
    }

private:
    int cmd_port_;
    int sp_port_;
    int n_;
    socket_t sp_;
};

#ifndef _WIN32
// ------------------------------------------------------------------ Unix (emaster)
class UnixBus : public Bus {
public:
    UnixBus(const std::string& deployment, int n)
        : cmd_path_("/tmp/emaster-" + deployment + ".sock"),
          sp_path_("/tmp/emaster-" + deployment + "-sp.sock"),
          n_(n), sp_(BAD_SOCKET) {}

    bool open(std::string& err) override {
        try {
            sp_ = net::connect_unix(sp_path_, SOCK_SEQPACKET, 2000);
            return true;
        } catch (const std::exception& e) {
            err = e.what();
            return false;
        }
    }

    void close() override {
        net::close_socket(sp_);
        sp_ = BAD_SOCKET;
    }

    BusState status() override {
        socket_t s = BAD_SOCKET;
        try {
            s = net::connect_unix(cmd_path_, SOCK_STREAM, 1000);
        } catch (const std::exception&) {
            BusState bad;
            bad.axes.assign(static_cast<size_t>(n_), AxisState{});
            return bad;
        }
        const char req[] = "status\n";
        net::send_all(s, reinterpret_cast<const uint8_t*>(req), sizeof(req) - 1);
        std::string line;
        net::recv_line(s, line, 1000);
        net::close_socket(s);
        return parse_status(line, n_);
    }

    bool send(uint64_t seq, uint64_t ts_ns,
              const std::vector<int32_t>& q) override {
        if (sp_ == BAD_SOCKET) return false;
        auto rec = encode_setpoint(seq, ts_ns, q);
        return net::send_record(sp_, rec.data(), rec.size());
    }

private:
    std::string cmd_path_;
    std::string sp_path_;
    int n_;
    socket_t sp_;
};
#endif

}  // namespace bus
