#pragma once

namespace gnss {

// Keeps the threads of this process off one logical processor, so that the thread that made the reservation always
// finds one free however busy the others are. Live mode reserves one for the GUI thread: its tracking pool and the
// acquisition's global pool would otherwise fill every processor between them and leave the window unresponsive.
// Processing a recording reserves nothing and uses every processor.
//
// While reserved, every other thread of the process, those running now and those started later, keeps to the other
// processors; the reserving thread may still run on any of them. Windows only (CPU Sets, which the scheduler
// honours as a soft affinity); elsewhere, and on a single processor, reserve() does nothing.
class CoreReservation
{
public:
    CoreReservation() = default;
    ~CoreReservation() { release(); }
    CoreReservation(const CoreReservation&) = delete;
    CoreReservation& operator=(const CoreReservation&) = delete;

    // Reserves a processor for the calling thread. False if none was reserved.
    bool reserve();
    // Lets every thread use every processor again
    void release();
    bool isActive() const { return thread_ != nullptr; }

private:
    void* thread_ = nullptr;     // the reserving thread (a Windows HANDLE) while reserved
};

} // namespace gnss
