#include "trace_logger.h"
#include <windows.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace ai {

static std::wstring Utf8ToWideTrace(const std::string& s) {
    if (s.empty()) return {};
    int len = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
    if (len <= 0) return std::wstring(s.begin(), s.end());
    std::wstring w((size_t)len, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), w.data(), len);
    return w;
}

bool RotateTraceLogFiles(const std::string& logPath, int maxBackups) {
    if (logPath.empty()) return false;
    if (maxBackups <= 0) return true;

    std::wstring wLogPath = Utf8ToWideTrace(logPath);
    if (wLogPath.empty()) return false;

    if (GetFileAttributesW(wLogPath.c_str()) == INVALID_FILE_ATTRIBUTES) {
        return true; // clean no-op if log does not yet exist
    }

    size_t slashPos = wLogPath.find_last_of(L"\\/");
    size_t dotPos = wLogPath.find_last_of(L'.');
    std::wstring prefix;
    std::wstring ext;
    if (dotPos != std::wstring::npos && (slashPos == std::wstring::npos || dotPos > slashPos)) {
        prefix = wLogPath.substr(0, dotPos);
        ext = wLogPath.substr(dotPos);
    } else {
        prefix = wLogPath;
    }

    auto makeBackupPath = [&](int idx) -> std::wstring {
        return prefix + L"-prev" + std::to_wstring(idx) + ext;
    };

    std::wstring oldest = makeBackupPath(maxBackups);
    if (GetFileAttributesW(oldest.c_str()) != INVALID_FILE_ATTRIBUTES) {
        DeleteFileW(oldest.c_str());
    }

    for (int i = maxBackups - 1; i >= 1; --i) {
        std::wstring src = makeBackupPath(i);
        std::wstring dst = makeBackupPath(i + 1);
        if (GetFileAttributesW(src.c_str()) != INVALID_FILE_ATTRIBUTES) {
            MoveFileExW(src.c_str(), dst.c_str(), MOVEFILE_REPLACE_EXISTING);
        }
    }

    std::wstring dst1 = makeBackupPath(1);
    return MoveFileExW(wLogPath.c_str(), dst1.c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
}

std::string FormatSessionSummary(const SessionSummaryStats& stats) {
    char buf[256];
    int n = std::snprintf(
        buf, sizeof(buf),
        "SESSION_SUMMARY PolTicks=%llu DmgBlocked=%llu Mistakes=%llu SlotEvict=%llu RamContacts=%llu BrakeFights=%llu Stalls=%llu ShiftLoops=%llu Dropped=%llu",
        (unsigned long long)stats.polTicks,
        (unsigned long long)stats.dmgBlocked,
        (unsigned long long)stats.mistakes,
        (unsigned long long)stats.slotEvict,
        (unsigned long long)stats.ramContacts,
        (unsigned long long)stats.brakeFights,
        (unsigned long long)stats.stalls,
        (unsigned long long)stats.shiftLoops,
        (unsigned long long)stats.dropped);
    if (n <= 0) return {};
    if (n >= (int)sizeof(buf)) n = (int)sizeof(buf) - 1;
    return std::string(buf, (size_t)n);
}

TraceRingBuffer::TraceRingBuffer() = default;

bool TraceRingBuffer::Push(const char* line) {
    if (!line) return false;
    uint64_t w = m_writeIdx.load(std::memory_order_relaxed);
    for (;;) {
        uint64_t r = m_readIdx.load(std::memory_order_acquire);
        if (w - r >= kCapacity) {
            m_dropped.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        if (m_writeIdx.compare_exchange_weak(w, w + 1, std::memory_order_acq_rel, std::memory_order_relaxed)) {
            break;
        }
    }
    Slot& s = m_slots[w & (kCapacity - 1)];
    size_t n = std::strlen(line);
    if (n >= kMaxLine) n = kMaxLine - 1;
    std::memcpy(s.text, line, n);
    s.text[n] = '\0';
    s.ready.store(1, std::memory_order_release);
    return true;
}

bool TraceRingBuffer::Pop(char* outBuf, size_t cap) {
    if (!outBuf || cap == 0) return false;
    uint64_t r = m_readIdx.load(std::memory_order_relaxed);
    uint64_t w = m_writeIdx.load(std::memory_order_acquire);
    if (r >= w) return false;
    Slot& s = m_slots[r & (kCapacity - 1)];
    if (s.ready.load(std::memory_order_acquire) == 0) return false;
    size_t n = std::strlen(s.text);
    if (n >= cap) n = cap - 1;
    std::memcpy(outBuf, s.text, n);
    outBuf[n] = '\0';
    s.ready.store(0, std::memory_order_release);
    m_readIdx.store(r + 1, std::memory_order_release);
    return true;
}

TraceLogger& TraceLogger::Get() {
    static TraceLogger instance;
    return instance;
}

bool TraceLogger::Start(const std::string& logPath, bool enabled, bool rotateLogs) {
    m_path = logPath;
    m_enabled.store(enabled, std::memory_order_release);
    if (!enabled) return true;
    if (m_running.exchange(true, std::memory_order_acq_rel)) return true;

    if (rotateLogs) {
        RotateTraceLogFiles(m_path, 3);
    }

    // Truncate/create fresh session log header
    FILE* f = std::fopen(m_path.c_str(), "wb");
    if (f) {
        SYSTEMTIME st{};
        GetLocalTime(&st);
        std::fprintf(f, "=== Motor Town Police AI Overhaul DLL Trace Log (%04d-%02d-%02d %02d:%02d:%02d) ===\n",
                     st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
        std::fclose(f);
    }

    struct Trampoline {
        static DWORD WINAPI Run(LPVOID ctx) {
            static_cast<TraceLogger*>(ctx)->FlushLoop();
            return 0;
        }
    };
    m_thread = CreateThread(nullptr, 0, &Trampoline::Run, this, 0, nullptr);
    return m_thread != nullptr;
}

void TraceLogger::Stop() {
    if (!m_running.exchange(false, std::memory_order_acq_rel)) return;
    if (m_thread) {
        WaitForSingleObject(static_cast<HANDLE>(m_thread), 2000);
        CloseHandle(static_cast<HANDLE>(m_thread));
        m_thread = nullptr;
    }
}

void TraceLogger::Logf(const char* fmt, ...) {
    if (!m_enabled.load(std::memory_order_relaxed) || !fmt) return;
    char buf[TraceRingBuffer::kMaxLine];
    ULONGLONG ms = GetTickCount64();
    int prefix = std::snprintf(buf, sizeof(buf), "[%08llu] ", (unsigned long long)(ms % 100000000ULL));
    if (prefix < 0) prefix = 0;
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf + prefix, sizeof(buf) - (size_t)prefix, fmt, ap);
    va_end(ap);
    m_ring.Push(buf);
}

void TraceLogger::StampMarker(const char* label) {
    if (!m_enabled.load(std::memory_order_relaxed)) return;
    Logf("=== %s ===", label ? label : "USER MARKER (F10)");
}

void TraceLogger::DrainToFile(void* fileHandle) {
    FILE* f = static_cast<FILE*>(fileHandle);
    if (!f) return;
    char line[TraceRingBuffer::kMaxLine];
    bool wrote = false;
    while (m_ring.Pop(line, sizeof(line))) {
        std::fputs(line, f);
        std::fputc('\n', f);
        m_linesWritten.fetch_add(1, std::memory_order_relaxed);
        wrote = true;
    }
    if (wrote) std::fflush(f);
}

void TraceLogger::FlushLoop() {
    FILE* f = std::fopen(m_path.c_str(), "ab");
    while (m_running.load(std::memory_order_acquire)) {
        Sleep(500);
        if (!f) f = std::fopen(m_path.c_str(), "ab");
        if (f) DrainToFile(f);
    }
    if (f) {
        DrainToFile(f);
        std::fclose(f);
    }
}

} // namespace ai
