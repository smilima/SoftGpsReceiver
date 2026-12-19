/// @file CoreReservation.h
/// @brief Keeps the threads of the process off one processor, so that the GUI thread always finds one free.
///
/// LiveEngine holds a CoreReservation. LiveEngine::start(), called on the GUI thread (or the command-line program's
/// main thread), reserves a processor for that thread once the input is streaming, and LiveEngine::stop() releases it.
/// In live mode the tracking pool and the acquisition's use of the global thread pool would otherwise fill every
/// processor between them and leave the window unresponsive. Processing a recording reserves nothing and uses every
/// processor. The Windows implementation uses CPU Sets; on other systems the class does nothing.
#pragma once

namespace gnss {

/// Keeps the threads of this process off one logical processor, so that the thread that made the reservation always
/// finds one free however busy the others are.
///
/// Live mode reserves one for the GUI thread: its tracking pool and the acquisition's global pool would otherwise
/// fill every processor between them and leave the window unresponsive. Processing a recording reserves nothing and
/// uses every processor.
///
/// While reserved, every other thread of the process, those running now and those started later, keeps to the other
/// processors; the reserving thread may still run on any of them. Windows only (CPU Sets, which the scheduler
/// honours as a soft affinity); elsewhere, and on a single processor, reserve() does nothing.
///
/// Not copyable: while reserved it owns a handle of the reserving thread. The destructor releases the reservation.
/// LiveEngine calls reserve() and release() from the thread that starts and stops it.
class CoreReservation
{
public:
    /// Creates an inactive reservation: nothing is reserved until reserve().
    CoreReservation() = default;
    /// Releases the reservation, if one is held.
    ~CoreReservation() { release(); }
    /// Not copyable: the object owns a thread handle while reserved.
    CoreReservation(const CoreReservation&) = delete;
    /// Not copyable: the object owns a thread handle while reserved.
    CoreReservation& operator=(const CoreReservation&) = delete;

    /// Reserves a processor for the calling thread. False if none was reserved.
    /// @return true if a processor is reserved, also when one already was (the first reserving thread keeps it);
    ///         false if none was reserved: not Windows, fewer than two processors available to the process, or a
    ///         CPU Set call failed
    bool reserve();
    /// Lets every thread use every processor again. Does nothing when nothing is reserved.
    void release();
    /// Returns whether a processor is reserved at the moment.
    bool isActive() const { return thread_ != nullptr; }

private:
    void* thread_ = nullptr;     ///< the reserving thread (a Windows HANDLE) while reserved; null otherwise
};

} // namespace gnss
