// IPC v1 共享内存绑定（POSIX）。布局对应 docs/ipc-v1.md §10.1。
#pragma once

#ifndef _WIN32

#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace shmipc {

constexpr const char* MAGIC = "RCIPSHM1";
constexpr uint32_t VERSION = 1;

// 控制块偏移
constexpr size_t OFF_MAGIC = 0;        // 8
constexpr size_t OFF_VERSION = 8;      // u32
constexpr size_t OFF_SCHEMA = 12;      // u32
constexpr size_t OFF_MAX_AXES = 16;    // u32
constexpr size_t OFF_RT_STATE = 20;    // u32
constexpr size_t OFF_RT_PID = 24;      // u32
constexpr size_t OFF_READY = 28;       // u32
constexpr size_t OFF_HB_RT = 32;       // u64
constexpr size_t OFF_HB_PY = 40;       // u64
constexpr size_t OFF_CMD_SEQ = 48;     // u64
constexpr size_t OFF_CMD_LEN = 56;     // u32
constexpr size_t OFF_CMD_CRC = 60;     // u32
constexpr size_t OFF_CMD_BUF = 64;
constexpr size_t CMD_BUF_SIZE = 512;
constexpr size_t OFF_TELEM_HEAD = 576;
constexpr size_t OFF_TELEM_TAIL = 584;
constexpr size_t OFF_TELEM_DROPS = 592;
constexpr size_t OFF_TELEM_SLOT = 600;
constexpr size_t OFF_TELEM_CAP = 604;
constexpr size_t OFF_EVENT_HEAD = 608;
constexpr size_t OFF_EVENT_TAIL = 616;
constexpr size_t OFF_EVENT_DROPS = 624;
constexpr size_t OFF_EVENT_SLOT = 632;
constexpr size_t OFF_EVENT_CAP = 636;

constexpr size_t TELEM_RING = 4096;
constexpr size_t TELEM_SLOT_SIZE = 512;
constexpr size_t TELEM_CAP = 1024;
constexpr size_t EVENT_RING = TELEM_RING + TELEM_SLOT_SIZE * TELEM_CAP;
constexpr size_t EVENT_SLOT_SIZE = 64;
constexpr size_t EVENT_CAP = 256;
constexpr size_t SIZE = EVENT_RING + EVENT_SLOT_SIZE * EVENT_CAP;

class ShmError : public std::runtime_error {
public:
    explicit ShmError(const std::string& what) : std::runtime_error(what) {}
};

inline uint64_t load64(uint64_t* p) {
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}
inline void store64(uint64_t* p, uint64_t v) {
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}

class Region {
public:
    ~Region() { close(); }

    bool create(const std::string& name, std::string& err) {
        path_ = "/dev/shm/robotctl-" + name;
        ::unlink(path_.c_str());
        fd_ = ::open(path_.c_str(), O_CREAT | O_RDWR | O_TRUNC, 0660);
        if (fd_ < 0) {
            err = "open shm 失败";
            return false;
        }
        if (::ftruncate(fd_, static_cast<off_t>(SIZE)) != 0) {
            err = "ftruncate shm 失败";
            return false;
        }
        base_ = static_cast<uint8_t*>(::mmap(nullptr, SIZE, PROT_READ | PROT_WRITE,
                                             MAP_SHARED, fd_, 0));
        if (base_ == MAP_FAILED) {
            base_ = nullptr;
            err = "mmap shm 失败";
            return false;
        }
        std::memset(base_, 0, SIZE);
        std::memcpy(base_ + OFF_MAGIC, MAGIC, 8);
        put32(OFF_VERSION, VERSION);
        put32(OFF_MAX_AXES, 16);
        put32(OFF_RT_PID, static_cast<uint32_t>(::getpid()));
        put32(OFF_TELEM_SLOT, static_cast<uint32_t>(TELEM_SLOT_SIZE));
        put32(OFF_TELEM_CAP, static_cast<uint32_t>(TELEM_CAP));
        put32(OFF_EVENT_SLOT, static_cast<uint32_t>(EVENT_SLOT_SIZE));
        put32(OFF_EVENT_CAP, static_cast<uint32_t>(EVENT_CAP));
        put32(OFF_READY, 0);
        return true;
    }

    void close() {
        if (base_ != nullptr) {
            put32(OFF_READY, 0);
            ::munmap(base_, SIZE);
            base_ = nullptr;
        }
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    void set_schema(uint32_t h) { put32(OFF_SCHEMA, h); }
    void set_state(uint32_t s) { put32(OFF_RT_STATE, s); }
    void set_ready(bool r) { put32(OFF_READY, r ? 1u : 0u); }
    void set_heartbeat(uint64_t ns) { put64(OFF_HB_RT, ns); }

    bool read_command(std::vector<uint8_t>& out) {
        if (base_ == nullptr) return false;
        const uint64_t s1 = load64(u64(OFF_CMD_SEQ));
        if (s1 & 1u) return false;
        const uint32_t len = get32(OFF_CMD_LEN);
        if (len == 0 || len > CMD_BUF_SIZE) return false;
        out.assign(base_ + OFF_CMD_BUF, base_ + OFF_CMD_BUF + len);
        const uint64_t s2 = load64(u64(OFF_CMD_SEQ));
        return s1 == s2;
    }

    bool write_telemetry(const std::vector<uint8_t>& msg) {
        if (base_ == nullptr || msg.size() > TELEM_SLOT_SIZE) return false;
        uint64_t head = load64(u64(OFF_TELEM_HEAD));
        const uint64_t tail = load64(u64(OFF_TELEM_TAIL));
        if (head - tail >= TELEM_CAP) {
            put64(OFF_TELEM_DROPS, get64(OFF_TELEM_DROPS) + 1);
            return false;
        }
        uint8_t* slot = base_ + TELEM_RING +
                        (head % TELEM_CAP) * TELEM_SLOT_SIZE;
        std::memcpy(slot, msg.data(), msg.size());
        store64(u64(OFF_TELEM_HEAD), head + 1);
        return true;
    }

    bool write_event(const std::vector<uint8_t>& msg) {
        if (base_ == nullptr || msg.size() > EVENT_SLOT_SIZE) return false;
        uint64_t head = load64(u64(OFF_EVENT_HEAD));
        const uint64_t tail = load64(u64(OFF_EVENT_TAIL));
        if (head - tail >= EVENT_CAP) {
            put64(OFF_EVENT_DROPS, get64(OFF_EVENT_DROPS) + 1);
            return false;
        }
        uint8_t* slot = base_ + EVENT_RING +
                        (head % EVENT_CAP) * EVENT_SLOT_SIZE;
        std::memcpy(slot, msg.data(), msg.size());
        store64(u64(OFF_EVENT_HEAD), head + 1);
        return true;
    }

private:
    uint8_t* at(size_t off) { return base_ + off; }
    uint64_t* u64(size_t off) { return reinterpret_cast<uint64_t*>(at(off)); }
    void put32(size_t off, uint32_t v) { std::memcpy(at(off), &v, 4); }
    uint32_t get32(size_t off) { uint32_t v; std::memcpy(&v, at(off), 4); return v; }
    void put64(size_t off, uint64_t v) { std::memcpy(at(off), &v, 8); }
    uint64_t get64(size_t off) { uint64_t v; std::memcpy(&v, at(off), 8); return v; }

    std::string path_;
    int fd_ = -1;
    uint8_t* base_ = nullptr;
};

}  // namespace shmipc

#endif  // !_WIN32
