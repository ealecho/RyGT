// P-cores for GT7's busy threads. On a hybrid CPU (Intel P/E cores) Windows may run the title's
// main job thread ("Job#0", at full load on one core) or the renderer's recorder on an efficiency
// core, and may throttle them (EcoQoS) when it sees fit. A watcher pins those threads to the
// performance cores, turns power throttling off for them and the process, and raises Job#0 a step.
// Other threads stay free to use every core. RYGT_PCORES=0 turns it off; non-hybrid CPUs are left
// alone.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cwchar>
#include <thread>
#include <unordered_set>
#include <vector>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <tlhelp32.h>

#include "prx/libScePad/include/PadState.hpp"
#include "prx/libScePad/src/CoreBoostTracker.hpp"
#include "prx/libc/include/CpuTopology.hpp"

namespace {

// The threads that set the frame rate (by the renderer's perf monitor): the game's main job
// threads, the renderer's command/fence threads, presentation, and the audio mixer.
constexpr const wchar_t* BusyThreads[] = {
    L"Job#0",
    L"Job#1",
    L"Job#2",
    L"shadGT:GpuRecorder",
    L"shadGT:GpuCommandProcessor",
    L"shadGT:AsyncComputeFences",
    L"shadGT:VkCommands",
    L"shadGT:PresentThread",
    L"SceSndzAudioOutMain",
};

// The power throttling switch (THREAD_POWER_THROTTLING_STATE / PROCESS_POWER_THROTTLING_STATE).
struct PowerThrottling {
    ULONG version;
    ULONG control_mask;
    ULONG state_mask;
};
constexpr ULONG ThrottleExecutionSpeed = 0x1;
constexpr int ThreadPowerThrottlingClass = 3;   // THREAD_INFORMATION_CLASS ThreadPowerThrottling
constexpr int ProcessPowerThrottlingClass = 4;  // PROCESS_INFORMATION_CLASS ProcessPowerThrottling

using GetThreadDescriptionFn = HRESULT(WINAPI*)(HANDLE, PWSTR*);
using SetThreadInformationFn = BOOL(WINAPI*)(HANDLE, int, LPVOID, DWORD);
using SetProcessInformationFn = BOOL(WINAPI*)(HANDLE, int, LPVOID, DWORD);
using GetSystemCpuSetInformationFn = BOOL(WINAPI*)(PSYSTEM_CPU_SET_INFORMATION, ULONG, PULONG, HANDLE, ULONG);

// PERF-RT-187: on multi-LLC hybrid CPUs (e.g., Meteor Lake with Compute-tile P+E cores on LLC=0
// and disconnected SoC-tile LP-E cores on a separate LLC), keep the process on the primary LLC
// shared with the P-cores so worker/driver threads never migrate across an unshared L3 boundary.
std::uint64_t ComputePrimaryLlcMask(std::uint64_t pcoreMask, std::uint64_t processMask) {
    const HMODULE kernel = GetModuleHandleA("kernel32.dll");
    const auto query = kernel
        ? reinterpret_cast<GetSystemCpuSetInformationFn>(reinterpret_cast<void*>(GetProcAddress(kernel, "GetSystemCpuSetInformation")))
        : nullptr;
    if (!query) return 0;
    ULONG length = 0;
    query(nullptr, 0, &length, GetCurrentProcess(), 0);
    if (length == 0) return 0;
    std::vector<unsigned char> buffer(length);
    if (!query(reinterpret_cast<PSYSTEM_CPU_SET_INFORMATION>(buffer.data()), length, &length, GetCurrentProcess(), 0)) {
        return 0;
    }
    std::unordered_set<BYTE> pcoreLlcs;
    for (ULONG offset = 0; offset + sizeof(DWORD) <= length;) {
        const auto* info = reinterpret_cast<const SYSTEM_CPU_SET_INFORMATION*>(buffer.data() + offset);
        if (info->Size == 0 || offset + info->Size > length) break;
        if (info->Type == CpuSetInformation && info->CpuSet.Group == 0 && info->CpuSet.LogicalProcessorIndex < 64) {
            const std::uint64_t bit = std::uint64_t{1} << info->CpuSet.LogicalProcessorIndex;
            if ((pcoreMask & bit) != 0) {
                pcoreLlcs.insert(info->CpuSet.LastLevelCacheIndex);
            }
        }
        offset += info->Size;
    }
    if (pcoreLlcs.empty()) return 0;
    std::uint64_t primaryMask = 0;
    for (ULONG offset = 0; offset + sizeof(DWORD) <= length;) {
        const auto* info = reinterpret_cast<const SYSTEM_CPU_SET_INFORMATION*>(buffer.data() + offset);
        if (info->Size == 0 || offset + info->Size > length) break;
        if (info->Type == CpuSetInformation && info->CpuSet.Group == 0 && info->CpuSet.LogicalProcessorIndex < 64) {
            if (pcoreLlcs.count(info->CpuSet.LastLevelCacheIndex) != 0) {
                primaryMask |= std::uint64_t{1} << info->CpuSet.LogicalProcessorIndex;
            }
        }
        offset += info->Size;
    }
    if (processMask != 0) primaryMask &= processMask;
    return primaryMask;
}

bool IsBusy(const wchar_t* name) {
    for (const wchar_t* busy : BusyThreads)
        if (std::wcscmp(name, busy) == 0) return true;
    return false;
}

std::uint64_t ReadThreadCreationTime(HANDLE thread) {
    FILETIME creation{};
    FILETIME exitTime{};
    FILETIME kernelTime{};
    FILETIME userTime{};
    if (!GetThreadTimes(thread, &creation, &exitTime, &kernelTime, &userTime)) {
        return 0;
    }
    return (static_cast<std::uint64_t>(creation.dwHighDateTime) << 32u) |
           static_cast<std::uint64_t>(creation.dwLowDateTime);
}

void Watch(std::uint64_t mask) {
    const HMODULE kernel = GetModuleHandleA("kernel32.dll");
    const auto describe = reinterpret_cast<GetThreadDescriptionFn>(GetProcAddress(kernel, "GetThreadDescription"));
    const auto set_thread = reinterpret_cast<SetThreadInformationFn>(GetProcAddress(kernel, "SetThreadInformation"));
    const auto set_process = reinterpret_cast<SetProcessInformationFn>(GetProcAddress(kernel, "SetProcessInformation"));
    if (describe == nullptr) return;
    PowerThrottling full_speed{1, ThrottleExecutionSpeed, 0};
    if (set_process != nullptr)
        set_process(GetCurrentProcess(), ProcessPowerThrottlingClass, &full_speed, sizeof(full_speed));

    const DWORD process = GetCurrentProcessId();
    CoreBoostTracker tracker;
    std::unordered_set<std::uint32_t> live;
    constexpr DWORD kActivePollMs = 1000;
    constexpr DWORD kSteadyPollMs = 3000;
    std::uint32_t poll = 0;
    for (;; ++poll) {
        live.clear();
        bool sawNewOrPending = false;
        const HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPTHREAD, 0);
        if (snapshot != INVALID_HANDLE_VALUE) {
            THREADENTRY32 entry{};
            entry.dwSize = sizeof(entry);
            for (BOOL ok = Thread32First(snapshot, &entry); ok; ok = Thread32Next(snapshot, &entry)) {
                if (entry.th32OwnerProcessID != process) continue;
                const auto tid = static_cast<std::uint32_t>(entry.th32ThreadID);
                live.insert(tid);
                if (tracker.NoteSeen(tid)) sawNewOrPending = true;
                if (!tracker.ShouldProbe(tid, poll)) continue;
                const HANDLE thread = OpenThread(THREAD_QUERY_LIMITED_INFORMATION | THREAD_QUERY_INFORMATION |
                    THREAD_SET_INFORMATION | THREAD_SET_LIMITED_INFORMATION, FALSE, entry.th32ThreadID);
                if (thread == nullptr) {
                    tracker.MarkInspectionFailed(tid, poll);
                    continue;
                }
                const std::uint64_t creationTime = ReadThreadCreationTime(thread);
                PWSTR name = nullptr;
                if (SUCCEEDED(describe(thread, &name)) && name != nullptr) {
                    if (name[0] != L'\0') {
                        if (IsBusy(name)) {
                            if (tracker.ShouldApplyBoost(tid, creationTime)) {
                                const bool pinned = SetThreadAffinityMask(thread, static_cast<DWORD_PTR>(mask)) != 0;
                                if (set_thread != nullptr)
                                    set_thread(thread, ThreadPowerThrottlingClass, &full_speed, sizeof(full_speed));
                                if (std::wcscmp(name, L"Job#0") == 0 ||
                                    std::wcscmp(name, L"shadGT:GpuRecorder") == 0 ||
                                    std::wcscmp(name, L"shadGT:GpuCommandProcessor") == 0) {
                                    SetThreadPriority(thread, THREAD_PRIORITY_ABOVE_NORMAL);
                                } else if (std::wcscmp(name, L"SceSndzAudioOutMain") == 0) {
                                    SetThreadPriority(thread, THREAD_PRIORITY_HIGHEST);
                                }
                                std::fprintf(stderr, "[pcores] %ls (tid %lu) -> P-cores 0x%llx%s\n", name, entry.th32ThreadID,
                                    static_cast<unsigned long long>(mask), pinned ? "" : " (not pinned)");
                                std::fflush(stderr);
                            }
                            tracker.MarkBoosted(tid, creationTime, poll);
                        } else {
                            // Named non-busy threads skip normal polls and revalidate periodically
                            // so later scePthreadRename or mid-poll TID reuse is still caught.
                            tracker.MarkNamedNonBusy(tid, creationTime, poll);
                        }
                    } else {
                        // Allow newly created threads a few polls to set their description before settling.
                        tracker.MarkUnnamed(tid, creationTime, poll);
                        if (tracker.ShouldProbe(tid, poll)) sawNewOrPending = true;
                    }
                    LocalFree(name);
                } else {
                    if (name != nullptr) LocalFree(name);
                    tracker.MarkInspectionFailed(tid, poll);
                }
                CloseHandle(thread);
            }
            CloseHandle(snapshot);
            tracker.PruneExited(live);
        }
        Sleep(sawNewOrPending ? kActivePollMs : kSteadyPollMs);
    }
}

}

namespace Pad {

void InstallCoreBoost() {
    static bool done = false;
    if (done) return;
    done = true;
    if (const char* env = std::getenv("RYGT_PCORES"); env != nullptr && env[0] == '0') return;
    const auto& layout = CpuTopology::Get();
    std::uint64_t mask = layout.performant;
    if (layout.process != 0) mask &= layout.process;
    if (!layout.hybrid || mask == 0) return;
    if (const char* llcEnv = std::getenv("RYGT_LLC_AFFINITY"); llcEnv == nullptr || llcEnv[0] != '0') {
        const std::uint64_t primaryLlc = ComputePrimaryLlcMask(mask, layout.process);
        if (primaryLlc != 0 && primaryLlc != layout.process && (primaryLlc & mask) == mask) {
            const bool applied = SetProcessAffinityMask(GetCurrentProcess(), static_cast<DWORD_PTR>(primaryLlc)) != 0;
            std::fprintf(stderr, "[pcores] primary LLC process affinity -> 0x%llx (excluded 0x%llx off-LLC cores)%s\n",
                static_cast<unsigned long long>(primaryLlc),
                static_cast<unsigned long long>(layout.process & ~primaryLlc),
                applied ? "" : " (not applied)");
        }
    }
    std::fprintf(stderr, "[pcores] hybrid CPU: busy threads go to the P-cores 0x%llx (E-cores 0x%llx)\n",
        static_cast<unsigned long long>(mask), static_cast<unsigned long long>(layout.efficient));
    std::fflush(stderr);
    std::thread(Watch, mask).detach();
}

}
