// Phase 0 C++ 实时层骨架（NOT production）。
// 实现 IPC v1 的实时侧语义 + tcp sim / unix emaster 总线适配。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#ifndef _WIN32
#include <time.h>
#endif

#include "bus.hpp"
#include "ipc_v1.hpp"
#include "net.hpp"
#include "shm.hpp"

namespace {

using Clock = std::chrono::steady_clock;

struct Args {
    std::string ipc = "udp";      // udp | shm
    std::string shm_name = "rt";
    int cmd_port = 47850;
    std::string bus = "tcp";
    int sim_cmd_port = 47800;
    int sim_sp_port = 47801;
    std::string deployment;
    int axes = 3;
    double counts_per_deg = 16384.0 * 28.0 / 360.0;
    std::vector<double> q_min;
    std::vector<double> q_max;
    std::vector<double> sign;
    std::vector<double> offset;
    double margin_deg = 3.0;
    double hz = 200.0;
    double telemetry_hz = 50.0;
    double status_hz = 0.0;       // 0 = 与 hz 相同（udp）/ 100 Hz（shm）
    double timeout_ms = 50.0;
    double duration = 60.0;
    bool homed = false;          // 未标零时绝对角无意义，不判绝对限位
    bool quiet = false;
    std::string selftest;
};

std::vector<double> parse_list(const std::string& s) {
    std::vector<double> out;
    for (const auto& part : bus::split_char(s, ',')) {
        if (!part.empty()) out.push_back(std::strtod(part.c_str(), nullptr));
    }
    return out;
}

Args parse_args(int argc, char** argv) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string s = argv[i];
        if (s == "--selftest" && i + 1 < argc) {
            a.selftest = argv[++i];
            continue;
        }
        if (s.rfind("--", 0) != 0)
            throw std::runtime_error("未知参数：" + s);
        size_t eq = s.find('=');
        if (eq == std::string::npos)
            throw std::runtime_error("参数需要 --key=value：" + s);
        std::string k = s.substr(2, eq - 2), v = s.substr(eq + 1);
        if (k == "ipc") a.ipc = v;
        else if (k == "shm-name") a.shm_name = v;
        else if (k == "cmd-port") a.cmd_port = std::stoi(v);
        else if (k == "bus") a.bus = v;
        else if (k == "sim-cmd-port") a.sim_cmd_port = std::stoi(v);
        else if (k == "sim-sp-port") a.sim_sp_port = std::stoi(v);
        else if (k == "deployment") a.deployment = v;
        else if (k == "axes") a.axes = std::stoi(v);
        else if (k == "counts-per-deg") a.counts_per_deg = std::stod(v);
        else if (k == "q-min") a.q_min = parse_list(v);
        else if (k == "q-max") a.q_max = parse_list(v);
        else if (k == "sign") a.sign = parse_list(v);
        else if (k == "offset") a.offset = parse_list(v);
        else if (k == "margin") a.margin_deg = std::stod(v);
        else if (k == "hz") a.hz = std::stod(v);
        else if (k == "telemetry-hz") a.telemetry_hz = std::stod(v);
        else if (k == "status-hz") a.status_hz = std::stod(v);
        else if (k == "timeout-ms") a.timeout_ms = std::stod(v);
        else if (k == "duration") a.duration = std::stod(v);
        else if (k == "homed") a.homed = (v != "0" && v != "false");
        else if (k == "quiet") a.quiet = (v != "0");
        else throw std::runtime_error("未知参数：--" + k);
    }
    if (a.axes < 1 || a.axes > static_cast<int>(ipcv1::MAX_AXES))
        throw std::runtime_error("axes 越界");
    if (a.q_min.empty()) a.q_min = {-170, -90, -135, -180};
    if (a.q_max.empty()) a.q_max = {170, 100, 100, 180};
    while (static_cast<int>(a.q_min.size()) < a.axes) a.q_min.push_back(-170);
    while (static_cast<int>(a.q_max.size()) < a.axes) a.q_max.push_back(170);
    while (static_cast<int>(a.sign.size()) < a.axes) a.sign.push_back(1.0);
    while (static_cast<int>(a.offset.size()) < a.axes) a.offset.push_back(0.0);
    a.q_min.resize(a.axes);
    a.q_max.resize(a.axes);
    a.sign.resize(a.axes);
    a.offset.resize(a.axes);
    for (int i = 0; i < a.axes; ++i)
        if (!(a.q_min[i] < a.q_max[i]))
            throw std::runtime_error("q-min 必须小于 q-max");
    if (a.ipc != "udp" && a.ipc != "shm")
        throw std::runtime_error("ipc 必须是 udp 或 shm");
    if (a.status_hz <= 0)
        a.status_hz = (a.ipc == "shm") ? 100.0 : a.hz;
    if (a.hz <= 0 || a.telemetry_hz <= 0 || a.status_hz <= 0)
        throw std::runtime_error("hz/telemetry-hz/status-hz 必须 > 0");
    return a;
}

class ReferenceRt {
public:
    ReferenceRt(Args args, std::unique_ptr<bus::Bus> bus)
        : a_(std::move(args)), bus_(std::move(bus)) {
        if (a_.ipc == "shm") {
#ifndef _WIN32
            shm_.reset(new shmipc::Region());
            std::string err;
            if (!shm_->create(a_.shm_name, err))
                throw std::runtime_error("shm: " + err);
            shm_->set_schema(ipcv1::SCHEMA_HASH);
            shm_->set_state(state_);
            shm_->set_ready(true);
            has_client_ = true;
#else
            throw std::runtime_error("shm 仅支持 Linux/POSIX");
#endif
        } else {
            udp_ = net::udp_bind(a_.cmd_port);
        }
        dt_us_ = static_cast<int64_t>(1e6 / a_.hz);
        tele_every_ = std::max(1, static_cast<int>(
                                      std::llround(a_.hz / a_.telemetry_hz)));
        status_every_ = std::max(1, static_cast<int>(
                                      std::llround(a_.hz / a_.status_hz)));
        target_.assign(static_cast<size_t>(a_.axes), 0);
    }

    ~ReferenceRt() {
#ifndef _WIN32
        if (shm_) shm_->close();
#endif
        net::close_socket(udp_);
        bus_->close();
    }

    void run(double seconds) {
        auto end = Clock::now() + std::chrono::milliseconds(
                                     static_cast<int64_t>(seconds * 1000));
        auto next = Clock::now();
        while (Clock::now() < end) {
            drain();
            auto now = Clock::now();
            if (now < next) {
                if (a_.ipc == "shm" || a_.hz >= 500) {
                    sleep_until_tp(next);
                } else {
                    auto wait = std::chrono::duration_cast<std::chrono::milliseconds>(
                        next - now).count();
                    net::sleep_ms(static_cast<int>(std::min<int64_t>(wait, 2)));
                }
                continue;
            }
            tick(now);
            next += std::chrono::microseconds(dt_us_);
            if (now - next > std::chrono::microseconds(dt_us_)) {
                ++deadline_miss_;
                next = now + std::chrono::microseconds(dt_us_);
            }
        }
    }

private:
    static void sleep_until_tp(const Clock::time_point& tp) {
#ifndef _WIN32
        auto d = std::chrono::duration_cast<std::chrono::nanoseconds>(
            tp - Clock::now()).count();
        if (d <= 0) return;
        timespec ts{};
        ts.tv_sec = static_cast<time_t>(d / 1000000000);
        ts.tv_nsec = static_cast<long>(d % 1000000000);
        clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);
#else
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            tp - Clock::now()).count();
        net::sleep_ms(static_cast<int>(std::max<int64_t>(ms, 0)));
#endif
    }

    void send_msg(const ipcv1::Message& m) {
        if (a_.ipc == "shm") {
#ifndef _WIN32
            if (!shm_) return;
            auto raw = ipcv1::encode(m);
            if (m.type == ipcv1::TELEMETRY) shm_->write_telemetry(raw);
            else if (m.type == ipcv1::EVENT) shm_->write_event(raw);
#endif
            return;
        }
        if (!has_client_) return;
        auto raw = ipcv1::encode(m);
        net::udp_sendto(udp_, raw.data(), raw.size(), client_);
    }

    void send_hello() {
        last_hello_ = Clock::now();
        ipcv1::Message m;
        m.type = ipcv1::HELLO;
        m.t_mono_ns = net::mono_ns();
        m.hello.min_version = ipcv1::VERSION;
        m.hello.max_version = ipcv1::VERSION;
        m.hello.schema_hash = ipcv1::SCHEMA_HASH;
        m.hello.max_axes = ipcv1::MAX_AXES;
        m.hello.capabilities = ipcv1::CAP_UDP;
        m.hello.command_timeout_ms =
            static_cast<uint32_t>(a_.timeout_ms);
        m.hello.telemetry_hz =
            static_cast<uint32_t>(std::llround(a_.telemetry_hz));
        m.hello.rt_cycle_us = static_cast<uint32_t>(dt_us_);
        send_msg(m);
    }

    void send_event(uint32_t code, uint32_t detail) {
        ipcv1::Message m;
        m.type = ipcv1::EVENT;
        m.seq = static_cast<uint32_t>(tele_seq_);
        m.t_mono_ns = net::mono_ns();
        m.event.event_code = code;
        m.event.detail = detail;
        m.event.t_mono_ns = m.t_mono_ns;
        send_msg(m);
    }

    void set_state(uint16_t s) {
        if (state_ == s) return;
        state_ = s;
#ifndef _WIN32
        if (shm_) shm_->set_state(s);
#endif
        send_event(ipcv1::EV_STATE_CHANGE, s);
        if (!a_.quiet)
            std::cerr << "[rt_cpp] state -> " << s << "\n";
    }

    void fault(uint32_t code) {
        fault_ = code;
        enabled_ = false;
        set_state(ipcv1::STATE_FAULT);
        send_event(ipcv1::EV_FAULT_SET, fault_);
        if (!a_.quiet)
            std::cerr << "[rt_cpp] FAULT 0x" << std::hex << fault_
                      << std::dec << "\n";
    }

    bool limits_ok(const std::vector<int32_t>& counts) const {
        if (!a_.homed) return true;   // 未标零：绝对角无物理意义，不判绝对限位
        for (int i = 0; i < a_.axes; ++i) {
            double q = (counts[static_cast<size_t>(i)] / a_.counts_per_deg -
                        a_.offset[i]) * a_.sign[i];
            if (q < a_.q_min[i] + a_.margin_deg ||
                q > a_.q_max[i] - a_.margin_deg)
                return false;
        }
        return true;
    }

    void handle(const ipcv1::Message& m,
                const sockaddr_in& addr) {
        client_ = addr;
        has_client_ = true;
        if (m.type != ipcv1::COMMAND) return;
        last_cmd_ = Clock::now();
        has_cmd_ = true;
        uint16_t flags = m.flags;

        if (static_cast<int>(m.cmd_axes.size()) != a_.axes) {
            fault(ipcv1::FAULT_CONFIG);
            return;
        }
        if (flags & ipcv1::CMD_ESTOP) {
            fault_ = ipcv1::FAULT_SW_ESTOP;
            enabled_ = false;
            set_state(ipcv1::STATE_ESTOP);
            send_event(ipcv1::EV_ESTOP, fault_);
            return;
        }
        if (flags & ipcv1::CMD_CLEAR_FAULT) {
            if (state_ == ipcv1::STATE_FAULT || state_ == ipcv1::STATE_ESTOP) {
                fault_ = 0;
                enabled_ = false;
                set_state(ipcv1::STATE_IDLE);
                send_event(ipcv1::EV_FAULT_CLEARED, 0);
            }
            return;
        }
        if (state_ == ipcv1::STATE_FAULT || state_ == ipcv1::STATE_ESTOP)
            return;

        bool enable = (flags & ipcv1::CMD_ENABLE) != 0;
        if (!enable) {
            if (enabled_) {
                enabled_ = false;
                set_state(ipcv1::STATE_IDLE);
            } else if (state_ == ipcv1::STATE_INIT) {
                set_state(ipcv1::STATE_IDLE);
            }
            return;
        }

        if (!enabled_) {
            auto st = bus_->status();
            if (!st.valid) {
                fault(ipcv1::FAULT_BUS_LOSS);
                return;
            }
            target_.clear();
            for (const auto& ax : st.axes) target_.push_back(ax.pos);
            enabled_ = true;
            set_state(ipcv1::STATE_ENABLED);
        }
        if (!(flags & ipcv1::CMD_HEARTBEAT)) {
            std::vector<int32_t> next;
            next.reserve(a_.axes);
            for (const auto& ax : m.cmd_axes) next.push_back(ax.q_cmd_counts);
            if (!limits_ok(next)) {
                fault(ipcv1::FAULT_LIMIT);
                return;
            }
            target_ = std::move(next);
        }
    }

    void drain() {
        if (a_.ipc == "shm") {
#ifndef _WIN32
            if (!shm_) return;
            std::vector<uint8_t> buf;
            if (!shm_->read_command(buf)) return;
            try {
                auto m = ipcv1::decode(buf.data(), buf.size());
                if (m.type == ipcv1::COMMAND) {
                    if (has_cmd_msg_ && m.seq == last_cmd_msg_seq_)
                        return;               // 槽里还是上一条，不刷新新鲜度
                    last_cmd_msg_seq_ = m.seq;
                    has_cmd_msg_ = true;
                }
                sockaddr_in zero{};
                handle(m, zero);
            } catch (const std::exception&) {
                // 非法消息：丢弃；生产实现应计数并 fail-closed
            }
#endif
            return;
        }
        uint8_t buf[4096];
        for (;;) {
            sockaddr_in addr{};
            int r = net::udp_recvfrom(udp_, buf, sizeof(buf), addr);
            if (r <= 0) break;
            try {
                auto m = ipcv1::decode(buf, static_cast<size_t>(r));
                handle(m, addr);
            } catch (const std::exception&) {
                // 非法消息：丢弃；生产实现应计数并 fail-closed
            }
        }
    }

    void tick(const Clock::time_point& now) {
        ++cycle_;

        if (enabled_) {
            bool fresh = has_cmd_;
            double age_ms = 0;
            if (has_cmd_) {
                age_ms = std::chrono::duration<double, std::milli>(
                             now - last_cmd_).count();
            }
            if (!fresh || age_ms > a_.timeout_ms) {
                fault(ipcv1::FAULT_WATCHDOG);
            } else {
                bus_->send(cycle_, net::mono_ns(), target_);
            }
        }

        if (cycle_ % status_every_ == 0 || !has_status_) {
            cached_st_ = bus_->status();
            has_status_ = true;
        }
        const auto& st = cached_st_;
        if (enabled_ && !st.valid) fault(ipcv1::FAULT_BUS_LOSS);

#ifndef _WIN32
        if (shm_) shm_->set_heartbeat(net::mono_ns());
#endif

        if (has_client_ && cycle_ % tele_every_ == 0) {
            ipcv1::Message m;
            m.type = ipcv1::TELEMETRY;
            m.seq = static_cast<uint32_t>(tele_seq_++);
            m.t_mono_ns = net::mono_ns();
            m.tel_info.cycle = static_cast<uint32_t>(cycle_);
            m.tel_info.state = state_;
            m.tel_info.wkc = static_cast<uint16_t>(st.wkc);
            m.tel_info.wkc_expect = static_cast<uint16_t>(st.wkc_expect);
            m.tel_info.fault_code = fault_;
            m.tel_info.deadline_miss = static_cast<uint32_t>(deadline_miss_);
            if (has_cmd_) {
                m.tel_info.cmd_age_us = static_cast<uint32_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        now - last_cmd_).count());
            } else {
                m.tel_info.cmd_age_us = 999999;
            }
            m.tel_axes.resize(static_cast<size_t>(a_.axes));
            for (int i = 0; i < a_.axes; ++i) {
                auto& t = m.tel_axes[static_cast<size_t>(i)];
                if (st.valid && i < static_cast<int>(st.axes.size())) {
                    const auto& ax = st.axes[static_cast<size_t>(i)];
                    t.pos_counts = ax.pos;
                    t.target_counts = ax.target;
                    t.vel_counts_s = ax.vel;
                    t.torque_permille = ax.torque;
                    t.status_word = ax.status;
                    t.error_code = ax.error;
                    t.mode = ax.mode;
                } else {
                    t.mode = 8;
                }
            }
            send_msg(m);
        }

        if (a_.ipc != "shm" && has_client_ &&
            now - last_hello_ > std::chrono::seconds(1))
            send_hello();
    }

    Args a_;
    std::unique_ptr<bus::Bus> bus_;
#ifndef _WIN32
    std::unique_ptr<shmipc::Region> shm_;
#endif
    socket_t udp_ = BAD_SOCKET;
    sockaddr_in client_{};
    bool has_client_ = false;
    bus::BusState cached_st_{};
    bool has_status_ = false;
    int status_every_ = 1;
    uint32_t last_cmd_msg_seq_ = 0;
    bool has_cmd_msg_ = false;
    uint16_t state_ = ipcv1::STATE_INIT;
    uint32_t fault_ = 0;
    bool enabled_ = false;
    std::vector<int32_t> target_;
    Clock::time_point last_cmd_{};
    Clock::time_point last_hello_{};
    bool has_cmd_ = false;
    uint64_t cycle_ = 0;
    uint64_t tele_seq_ = 0;
    uint64_t deadline_miss_ = 0;
    int64_t dt_us_ = 5000;
    int tele_every_ = 4;
};

int run_selftest(const std::string& hex) {
    try {
        auto raw = ipcv1::from_hex(hex);
        auto m = ipcv1::decode(raw.data(), raw.size());
        auto out = ipcv1::encode(m);
        std::cout << ipcv1::to_hex(out) << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 2;
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        net::init();
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
    int rc = 0;
    try {
        Args a = parse_args(argc, argv);
        if (!a.selftest.empty()) {
            rc = run_selftest(a.selftest);
        } else {
            std::unique_ptr<bus::Bus> bus;
            if (a.bus == "tcp") {
                bus.reset(new bus::TcpBus(a.sim_cmd_port, a.sim_sp_port, a.axes));
            } else if (a.bus == "unix") {
#ifdef _WIN32
                throw std::runtime_error("unix bus 仅支持 Linux/POSIX");
#else
                if (a.deployment.empty())
                    throw std::runtime_error("unix bus 需要 --deployment");
                bus.reset(new bus::UnixBus(a.deployment, a.axes));
#endif
            } else {
                throw std::runtime_error("未知 bus：" + a.bus);
            }
            std::string err;
            if (!bus->open(err))
                throw std::runtime_error("总线打开失败：" + err);
            ReferenceRt rt(a, std::move(bus));
            if (a.ipc == "shm")
                std::cerr << "[rt_cpp] 就绪 shm:/dev/shm/robotctl-" << a.shm_name
                          << " " << a.hz << " Hz（NOT production）\n";
            else
                std::cerr << "[rt_cpp] 就绪 udp:" << a.cmd_port << " "
                          << a.hz << " Hz（NOT production）\n";
            rt.run(a.duration);
        }
    } catch (const std::exception& e) {
        std::cerr << "rt_cpp: " << e.what() << "\n";
        rc = 1;
    }
    net::quit();
    return rc;
}
