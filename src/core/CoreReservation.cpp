#include "CoreReservation.h"

#include <QtGlobal>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <vector>
#endif

namespace gnss {

#ifdef Q_OS_WIN

bool CoreReservation::reserve()
{
    if (thread_) return true;
    const HANDLE process = GetCurrentProcess();
    ULONG size = 0;
    GetSystemCpuSetInformation(nullptr, 0, &size, process, 0);
    if (size == 0) return false;
    std::vector<char> buf(size);
    if (!GetSystemCpuSetInformation(reinterpret_cast<SYSTEM_CPU_SET_INFORMATION*>(buf.data()), size, &size, process, 0))
        return false;

    // Leave free the last of the most capable processors (a performance core on a hybrid CPU). An efficiency core is
    // no use: Windows kept the GUI thread waiting on the busy performance cores rather than wake it on an idle one.
    std::vector<ULONG> all;
    size_t spare = 0;
    BYTE spareClass = 0;
    for (ULONG off = 0; off < size;) {
        const auto* e = reinterpret_cast<const SYSTEM_CPU_SET_INFORMATION*>(buf.data() + off);
        if (e->Size == 0) break;
        off += e->Size;
        if (e->Type != CpuSetInformation) continue;
        if (e->CpuSet.Allocated && !e->CpuSet.AllocatedToTargetProcess) continue;   // another program's alone
        if (all.empty() || e->CpuSet.EfficiencyClass >= spareClass) {
            spare = all.size();
            spareClass = e->CpuSet.EfficiencyClass;
        }
        all.push_back(e->CpuSet.Id);
    }
    if (all.size() < 2) return false;
    std::vector<ULONG> others = all;
    others.erase(others.begin() + std::ptrdiff_t(spare));

    const HANDLE thread = OpenThread(THREAD_SET_LIMITED_INFORMATION, FALSE, GetCurrentThreadId());
    if (!thread) return false;
    // A thread's own selection overrides the process default set below, so this one may still run anywhere
    if (!SetThreadSelectedCpuSets(thread, all.data(), ULONG(all.size()))
        || !SetProcessDefaultCpuSets(process, others.data(), ULONG(others.size()))) {
        SetThreadSelectedCpuSets(thread, nullptr, 0);
        CloseHandle(thread);
        return false;
    }
    thread_ = thread;
    return true;
}

void CoreReservation::release()
{
    if (!thread_) return;
    SetProcessDefaultCpuSets(GetCurrentProcess(), nullptr, 0);
    SetThreadSelectedCpuSets(HANDLE(thread_), nullptr, 0);
    CloseHandle(HANDLE(thread_));
    thread_ = nullptr;
}

#else

bool CoreReservation::reserve() { return false; }
void CoreReservation::release() {}

#endif

} // namespace gnss
