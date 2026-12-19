/// @file LiveRing.h
/// @brief Ring buffer of complex 16-bit samples between a radio's input thread and everything that reads samples.
///
/// In live mode LiveEngine::start() creates the ring, sized from the rate the input really gives, and shares it
/// (std::shared_ptr) with the input, which writes into it (UhdInput, HackRfInput, SmInput, TcpInput), and with the
/// receiver's SignalSource (SignalSource::attachRing()). Every reader then addresses the samples by their absolute
/// index, as in a recorded file: the tracking channels, the acquisition searches, the level meter and the recorder.
/// ReplayInput needs no ring, as it reads the open file.
///
/// Threading: one writer thread, any number of reader threads, no lock. The writer copies samples in and then
/// publishes them by storing the head with release ordering; readers load the head with acquire ordering. Readers are
/// kept a margin (1/16 of the capacity) away from the slots the writer overwrites next.
#pragma once

#include <QtGlobal>

#include <atomic>
#include <cstdint>
#include <vector>

namespace gnss {

/// Ring buffer of complex 16-bit samples between the thread receiving from the radio and everything that reads them.
///
/// Samples keep their absolute index since the start of the stream, so the code that works on recorded files can
/// address them the same way. One writer; any number of readers. A reader that falls behind by more than the capacity
/// gets fewer samples than it asked for (none at all once its start index has scrolled out) rather than old data.
///
/// Samples are stored as interleaved I, Q int16 values (4 bytes per sample) on the int16 scale: an 8-bit radio's
/// samples are multiplied by 256 before they are written.
class LiveRing
{
public:
    /// Creates a ring of zero samples.
    /// @param capacitySamples complex samples it holds (at least 1024); LiveEngine passes the sample rate times
    ///        LiveSettings::ringSeconds (at least 2 s)
    explicit LiveRing(qint64 capacitySamples);

    /// Appends samples after the newest one. Of more than capacity() samples only the newest capacity() are kept.
    /// @param iq 2 * count int16 values: I0, Q0, I1, Q1, ...
    /// @param count complex samples to append
    /// @note Writer thread only. The samples are copied in before the head moves, so a single write should stay well
    ///       below the margin (capacity / 16) to keep clear of what readers may still be reading.
    void write(const int16_t* iq, qint64 count);
    /// Appends zero samples. For samples lost on the way: keeps the indices of later samples aligned with time.
    /// @param count zero samples to append; nothing happens for count <= 0
    /// @note Writer thread only.
    void writeZeros(qint64 count);

    /// Returns the number of samples written so far, which is also the index of the next sample. Any thread.
    qint64 head() const { return head_.load(std::memory_order_acquire); }
    /// Returns the first index still readable: head() - capacity() + margin, or 0 early in the stream.
    qint64 oldest() const;
    /// Returns the capacity in complex samples.
    qint64 capacity() const { return capacity_; }

    /// Reads samples as float, on the int16 scale they were written in.
    /// @param start absolute index of the first sample wanted
    /// @param count samples wanted
    /// @param outI receives the in-phase values (count floats of room)
    /// @param outQ receives the quadrature values, or null to skip them
    /// @return samples read: 0 if start lies before oldest() or at or after head(), fewer than count if the request
    ///         reaches past head()
    /// @note Any thread.
    int read(qint64 start, int count, float* outI, float* outQ) const;
    /// Copies samples as stored: interleaved int16 I, Q. Used by LiveEngine's recorder.
    /// @param start absolute index of the first sample wanted
    /// @param count samples wanted
    /// @param outIq receives 2 * count int16 values
    /// @return samples copied, by the same rules as read()
    /// @note Any thread.
    int readRaw(qint64 start, int count, int16_t* outIq) const;

private:
    /// Returns how many of the samples wanted can be read now: 0 if start lies before the readable part, at or after
    /// the head, or count <= 0; else min(count, head - start).
    /// @param start absolute index of the first sample wanted (not changed, although passed by reference)
    /// @param count samples wanted
    int available(qint64& start, int count) const;

    qint64 capacity_;    ///< complex samples the buffer holds
    /// Kept out of reach of readers, so that they never touch what is being overwritten (capacity_ / 16 samples)
    qint64 margin_;
    std::vector<int16_t> buf_;        ///< 2 * capacity_ values, I and Q interleaved; sample n sits at n % capacity_
    std::atomic<qint64> head_{0};     ///< samples written since the start; stored by the writer only (release)
};

} // namespace gnss
