// IPC v1 参考实现（C++17）。字节布局必须与 contracts/ipc/v1 一致。
#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace ipcv1 {

constexpr uint16_t VERSION = 1;
constexpr uint16_t MAX_AXES = 16;
// 与 Python 参考实现一致；布局变化必须升 v2
constexpr uint32_t SCHEMA_HASH = 0xC1300260u;

enum MsgType : uint16_t { COMMAND = 1, TELEMETRY = 2, EVENT = 3, HELLO = 4 };
enum CmdFlags : uint16_t {
    CMD_ENABLE = 1u << 0, CMD_CLEAR_FAULT = 1u << 1,
    CMD_ESTOP = 1u << 2, CMD_HEARTBEAT = 1u << 3,
};
enum State : uint16_t {
    STATE_INIT = 0, STATE_IDLE = 1, STATE_ENABLED = 2,
    STATE_FAULT = 3, STATE_ESTOP = 4,
};
enum Fault : uint32_t {
    FAULT_FOLLOW = 1u << 0, FAULT_OVER_SPEED = 1u << 1,
    FAULT_OVER_CURRENT = 1u << 2, FAULT_OVER_TORQUE = 1u << 3,
    FAULT_WATCHDOG = 1u << 4, FAULT_HW_ESTOP = 1u << 5,
    FAULT_BUS_LOSS = 1u << 6, FAULT_CONFIG = 1u << 7,
    FAULT_SW_ESTOP = 1u << 8, FAULT_LIMIT = 1u << 9,
    FAULT_OTHER = 1u << 15,
};
enum Event : uint32_t {
    EV_FAULT_SET = 1, EV_FAULT_CLEARED = 2, EV_ESTOP = 3,
    EV_STATE_CHANGE = 4, EV_CONFIG = 5, EV_WATCHDOG = 6,
};
enum Cap : uint32_t { CAP_SHM = 1u << 0, CAP_UDP = 1u << 1,
                      CAP_HW_ESTOP = 1u << 2, CAP_BRAKE = 1u << 3 };

#pragma pack(push, 1)
struct Header {
    char magic[4];
    uint16_t version;
    uint16_t msg_type;
    uint32_t seq;
    uint64_t t_mono_ns;
    uint16_t n_axes;
    uint16_t flags;
    uint32_t payload_bytes;
    uint32_t crc32;
};
struct CommandAxis {
    int32_t q_cmd_counts;
    int32_t dq_ff_counts_s;
    int16_t tau_ff_permille;
    int16_t kp;
    int16_t kd;
    uint16_t mode;
    uint32_t flags;
    uint32_t reserved;
};
struct TelemetryInfo {
    uint32_t cycle;
    uint16_t state;
    uint16_t wkc;
    uint16_t wkc_expect;
    uint16_t reserved0;
    uint32_t fault_code;
    uint32_t deadline_miss;
    uint32_t cmd_age_us;
    uint32_t ring_drops;
    uint32_t reserved1;
};
struct TelemetryAxis {
    int32_t pos_counts;
    int32_t target_counts;
    int32_t vel_counts_s;
    int32_t torque_permille;
    uint16_t status_word;
    uint16_t error_code;
    uint16_t mode;
    uint16_t reserved;
};
struct HelloMsg {
    uint16_t min_version;
    uint16_t max_version;
    uint32_t schema_hash;
    uint32_t max_axes;
    uint32_t capabilities;
    uint32_t command_timeout_ms;
    uint32_t telemetry_hz;
    uint32_t rt_cycle_us;
    uint32_t reserved;
};
struct EventMsg {
    uint32_t event_code;
    uint32_t detail;
    uint64_t t_mono_ns;
};
#pragma pack(pop)

static_assert(sizeof(Header) == 32, "Header must be 32 bytes");
static_assert(sizeof(CommandAxis) == 24, "CommandAxis must be 24 bytes");
static_assert(sizeof(TelemetryInfo) == 32, "TelemetryInfo must be 32 bytes");
static_assert(sizeof(TelemetryAxis) == 24, "TelemetryAxis must be 24 bytes");
static_assert(sizeof(HelloMsg) == 32, "HelloMsg must be 32 bytes");
static_assert(sizeof(EventMsg) == 16, "EventMsg must be 16 bytes");

class IpcError : public std::runtime_error {
public:
    explicit IpcError(const std::string& what) : std::runtime_error(what) {}
};

inline uint32_t crc32(const uint8_t* data, size_t n) {
    static uint32_t table[256];
    static bool ready = false;
    if (!ready) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k)
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            table[i] = c;
        }
        ready = true;
    }
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i)
        c = table[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

struct Message {
    uint16_t type = 0;
    uint16_t flags = 0;
    uint32_t seq = 0;
    uint64_t t_mono_ns = 0;
    std::vector<CommandAxis> cmd_axes;
    TelemetryInfo tel_info{};
    std::vector<TelemetryAxis> tel_axes;
    HelloMsg hello{};
    EventMsg event{};
};

inline std::vector<uint8_t> frame(uint16_t type, uint32_t seq, uint64_t t,
                                  uint16_t n_axes, uint16_t flags,
                                  const std::vector<uint8_t>& payload) {
    Header h{};
    std::memcpy(h.magic, "RCIP", 4);
    h.version = VERSION;
    h.msg_type = type;
    h.seq = seq;
    h.t_mono_ns = t;
    h.n_axes = n_axes;
    h.flags = flags;
    h.payload_bytes = static_cast<uint32_t>(payload.size());
    h.crc32 = 0;

    std::vector<uint8_t> out(sizeof(Header) + payload.size());
    std::memcpy(out.data(), &h, sizeof(h));
    if (!payload.empty())
        std::memcpy(out.data() + sizeof(h), payload.data(), payload.size());
    uint32_t c = crc32(out.data(), out.size());
    std::memcpy(out.data() + offsetof(Header, crc32), &c, sizeof(c));
    return out;
}

inline std::vector<uint8_t> encode(const Message& m) {
    if (m.type == COMMAND) {
        if (m.cmd_axes.size() > MAX_AXES)
            throw IpcError("n_axes 超过上限");
        std::vector<uint8_t> p(m.cmd_axes.size() * sizeof(CommandAxis));
        if (!p.empty())
            std::memcpy(p.data(), m.cmd_axes.data(), p.size());
        return frame(COMMAND, m.seq, m.t_mono_ns,
                     static_cast<uint16_t>(m.cmd_axes.size()), m.flags, p);
    }
    if (m.type == TELEMETRY) {
        if (m.tel_axes.size() > MAX_AXES)
            throw IpcError("n_axes 超过上限");
        std::vector<uint8_t> p(sizeof(TelemetryInfo) +
                               m.tel_axes.size() * sizeof(TelemetryAxis));
        std::memcpy(p.data(), &m.tel_info, sizeof(TelemetryInfo));
        if (!m.tel_axes.empty())
            std::memcpy(p.data() + sizeof(TelemetryInfo), m.tel_axes.data(),
                        m.tel_axes.size() * sizeof(TelemetryAxis));
        return frame(TELEMETRY, m.seq, m.t_mono_ns,
                     static_cast<uint16_t>(m.tel_axes.size()), 0, p);
    }
    if (m.type == HELLO) {
        std::vector<uint8_t> p(sizeof(HelloMsg));
        std::memcpy(p.data(), &m.hello, sizeof(HelloMsg));
        return frame(HELLO, m.seq, m.t_mono_ns, 0, 0, p);
    }
    if (m.type == EVENT) {
        std::vector<uint8_t> p(sizeof(EventMsg));
        std::memcpy(p.data(), &m.event, sizeof(EventMsg));
        return frame(EVENT, m.seq, m.t_mono_ns, 0, 0, p);
    }
    throw IpcError("未知消息类型");
}

inline Message decode(const uint8_t* buf, size_t len) {
    if (len < sizeof(Header))
        throw IpcError("消息短于包头");
    Header h;
    std::memcpy(&h, buf, sizeof(h));
    if (std::memcmp(h.magic, "RCIP", 4) != 0)
        throw IpcError("magic 不匹配");
    if (h.version != VERSION)
        throw IpcError("不支持的版本");
    if (h.msg_type < COMMAND || h.msg_type > HELLO)
        throw IpcError("未知消息类型");
    if (h.n_axes > MAX_AXES)
        throw IpcError("n_axes 超过上限");
    if ((h.msg_type == HELLO || h.msg_type == EVENT) && h.n_axes != 0)
        throw IpcError("hello/event 的 n_axes 必须为 0");
    if (h.msg_type != COMMAND && h.flags != 0)
        throw IpcError("只有 command 允许非零 flags");
    if (len != sizeof(Header) + h.payload_bytes)
        throw IpcError("长度不一致");

    std::vector<uint8_t> tmp(buf, buf + len);
    uint32_t zero = 0;
    std::memcpy(tmp.data() + offsetof(Header, crc32), &zero, 4);
    if (crc32(tmp.data(), tmp.size()) != h.crc32)
        throw IpcError("CRC 不匹配");

    const uint8_t* p = buf + sizeof(Header);
    Message m;
    m.type = h.msg_type;
    m.flags = h.flags;
    m.seq = h.seq;
    m.t_mono_ns = h.t_mono_ns;

    if (h.msg_type == COMMAND) {
        if (h.payload_bytes != h.n_axes * sizeof(CommandAxis))
            throw IpcError("command payload 长度错误");
        m.cmd_axes.resize(h.n_axes);
        if (h.n_axes)
            std::memcpy(m.cmd_axes.data(), p, h.payload_bytes);
    } else if (h.msg_type == TELEMETRY) {
        if (h.payload_bytes < sizeof(TelemetryInfo))
            throw IpcError("telemetry payload 太短");
        if (h.payload_bytes != sizeof(TelemetryInfo) +
                                    h.n_axes * sizeof(TelemetryAxis))
            throw IpcError("telemetry payload 长度错误");
        std::memcpy(&m.tel_info, p, sizeof(TelemetryInfo));
        m.tel_axes.resize(h.n_axes);
        if (h.n_axes)
            std::memcpy(m.tel_axes.data(), p + sizeof(TelemetryInfo),
                        h.n_axes * sizeof(TelemetryAxis));
    } else if (h.msg_type == HELLO) {
        if (h.payload_bytes != sizeof(HelloMsg))
            throw IpcError("hello payload 长度错误");
        std::memcpy(&m.hello, p, sizeof(HelloMsg));
    } else if (h.msg_type == EVENT) {
        if (h.payload_bytes != sizeof(EventMsg))
            throw IpcError("event payload 长度错误");
        std::memcpy(&m.event, p, sizeof(EventMsg));
    }
    return m;
}

inline std::vector<uint8_t> from_hex(const std::string& s) {
    auto val = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    if (s.size() % 2) throw IpcError("hex 长度必须为偶数");
    std::vector<uint8_t> out;
    out.reserve(s.size() / 2);
    for (size_t i = 0; i < s.size(); i += 2) {
        int hi = val(s[i]), lo = val(s[i + 1]);
        if (hi < 0 || lo < 0) throw IpcError("非法 hex");
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
    }
    return out;
}

inline std::string to_hex(const std::vector<uint8_t>& b) {
    static const char* d = "0123456789abcdef";
    std::string s;
    s.resize(b.size() * 2);
    for (size_t i = 0; i < b.size(); ++i) {
        s[2 * i] = d[b[i] >> 4];
        s[2 * i + 1] = d[b[i] & 0xF];
    }
    return s;
}

}  // namespace ipcv1
