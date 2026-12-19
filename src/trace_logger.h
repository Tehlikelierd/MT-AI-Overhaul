#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <string>

namespace ai {

struct SessionSummaryStats {
    uint64_t polTicks = 0;
    uint64_t dmgBlocked = 0;
    uint64_t mistakes = 0;
    uint64_t slotEvict = 0;
    uint64_t ramContacts = 0;
    uint64_t brakeFights = 0;
    uint64_t stalls = 0;
    uint64_t shiftLoops = 0;
    uint64_t dropped = 0;
};

// Rotates <dir>/<stem>.log -> <stem>-prev1.log -> <stem>-prev2.log -> <stem>-prev3.log via MoveFileExW.
// Returns true as a clean no-op if logPath does not yet exist.
bool RotateTraceLogFiles(const std::string& logPath, int maxBackups = 3);

// Formats compact (< 256 B even with timestamp prefix) SESSION_SUMMARY line.
std::string FormatSessionSummary(const SessionSummaryStats& stats);

// Fixed-capacity lock-free single/multi-producer ring buffer of trace lines.
// Zero heap allocations on Push() so game-thread hot loops stay completely flat.
class TraceRingBuffer {
public:
    static constexpr size_t kCapacity = 512; // power of 2
    static constexpr size_t kMaxLine = 256;

    TraceRingBuffer();

    // Thread-safe non-blocking push (drops oldest/new on full without blocking).
    bool Push(const char* line);

    // Consumer pops one line into outBuf (cap >= kMaxLine). Returns false if empty.
    bool Pop(char* outBuf, size_t cap);

    uint64_t DroppedCount() const { return m_dropped.load(std::memory_order_relaxed); }

private:
    struct Slot {
        std::atomic<uint32_t> ready{0};
        char text[kMaxLine]{};
    };
    std::array<Slot, kCapacity> m_slots;
    std::atomic<uint64_t> m_writeIdx{0};
    std::atomic<uint64_t> m_readIdx{0};
    std::atomic<uint64_t> m_dropped{0};
};

class TraceLogger {
public:
    static TraceLogger& Get();

    bool Start(const std::string& logPath, bool enabled, bool rotateLogs = true);
    void Stop();

    void Logf(const char* fmt, ...);
    void StampMarker(const char* label = "USER MARKER (F10)");

    bool IsEnabled() const { return m_enabled.load(std::memory_order_relaxed); }
    uint64_t LinesWritten() const { return m_linesWritten.load(std::memory_order_relaxed); }
    uint64_t DroppedCount() const { return m_ring.DroppedCount(); }

private:
    void FlushLoop();
    void DrainToFile(void* fileHandle);

    TraceRingBuffer m_ring;
    std::string m_path;
    std::atomic<bool> m_enabled{false};
    std::atomic<bool> m_running{false};
    std::atomic<uint64_t> m_linesWritten{0};
    void* m_thread = nullptr;
};

} // namespace ai
