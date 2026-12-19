/// @file CoreReservation.cpp
/// @brief CoreReservation on Windows CPU Sets, and stand-ins that do nothing on other systems.
///
/// reserve() lists the CPU Sets of the system, chooses the last of the most capable processors (the highest
/// efficiency class) as the one to leave free, gives the calling thread a selection of every processor and makes all
/// the others the process default set, which every thread without a selection of its own follows. release() clears
/// both selections.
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
    // The CPU Sets this process may use: the first call only asks for the size of the list
    const HANDLE process = GetCurrentProcess();
    ULONG size = 0;
    GetSystemCpuSetInformation(nullptr, 0, &size, process, 0);
    if (size == 0) return false;
    std::vector<char> buf(size);
    if (!GetSystemCpuSetInformation(reinterpret_cast<SYSTEM_CPU_SET_INFORMATION*>(buf.data()), size, &size, process, 0))
        return false;

    // Leave free the last of the most capable processors (a performance core on a hybrid CPU). An efficiency core is
    // no use: Windows kept the GUI thread waiting on the busy performance cores rather than wake it on an idle one.
    // The entries have variable size; a higher EfficiencyClass means a more capable processor, and '>=' makes the
    // last of the equals the spare one.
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
    // With one processor there is nothing to keep the other threads on
    if (all.size() < 2) return false;
    std::vector<ULONG> others = all;
    others.erase(others.begin() + std::ptrdiff_t(spare));

    // A real handle of this thread: GetCurrentThread() gives only a pseudo-handle, which would mean whichever thread
    // calls release(). SetThreadSelectedCpuSets needs THREAD_SET_LIMITED_INFORMATION access.
    const HANDLE thread = OpenThread(THREAD_SET_LIMITED_INFORMATION, FALSE, GetCurrentThreadId());
    if (!thread) return false;
    // A thread's own selection overrides the process default set below, so this one may still run anywhere
    if (!SetThreadSelectedCpuSets(thread, all.data(), ULONG(all.size()))
        || !SetProcessDefaultCpuSets(process, others.data(), ULONG(others.size()))) {
        // Undo the thread's selection if the process default could not be set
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
    // An empty list clears a selection: every thread may use every processor again
    SetProcessDefaultCpuSets(GetCurrentProcess(), nullptr, 0);
    SetThreadSelectedCpuSets(HANDLE(thread_), nullptr, 0);
    CloseHandle(HANDLE(thread_));
    thread_ = nullptr;
}

#else

// Other systems: nothing is reserved, and every thread uses every processor
bool CoreReservation::reserve() { return false; }
void CoreReservation::release() {}

#endif

} // namespace gnss
