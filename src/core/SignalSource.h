/// @file SignalSource.h
/// @brief Sample input of the receiver: a memory-mapped recording, or the live sample ring of a radio.
///
/// Every stage that needs samples (acquisition, tracking, the Raw signal analysis) reads them through
/// SignalSource::read(), by absolute sample index, as floats split into I and Q. The same interface serves a recorded
/// file in any of the SampleFormat layouts and, in live mode, the LiveRing that a radio input fills, so the batch
/// pipeline (Receiver) and the real-time receiver (LiveEngine) share their processing code. Receiver owns the one
/// instance (Receiver::source); in live mode LiveEngine and ReplayInput borrow it.

#pragma once

#include "Settings.h"

#include <QFile>
#include <QString>

#include <atomic>
#include <memory>

namespace gnss {

class LiveRing;

/// Access to IF samples: a memory-mapped recording, or the stream from a radio. All read
/// functions are const and thread-safe so that every tracking channel can read in parallel.
///
/// A file is mapped whole into memory with QFile::map() and decoded on each read(). Samples are numbered from 0 at
/// the first sample after the skipped header bytes. In live mode attachRing() replaces the file with a LiveRing:
/// samples then keep their index since the start of the stream, and only the newest few seconds stay readable
/// (oldestSample() to numSamples() - 1).
///
/// @note open(), close(), attachRing() and setVisibleLimit() change the source and must not run while any other
///       thread reads from it.
class SignalSource
{
public:
    /// Creates a closed source.
    SignalSource() = default;
    /// Unmaps and closes the file, or releases the ring.
    ~SignalSource();
    SignalSource(const SignalSource&) = delete;
    SignalSource& operator=(const SignalSource&) = delete;

    /// Opens and memory-maps a recording, replacing whatever was open before.
    /// @param path File to open read-only.
    /// @param fmt Layout of the samples in the file.
    /// @param skipBytes Header bytes before the first sample (clamped to 0..file size).
    /// @param error Receives a message on failure; may be null.
    /// @return True on success. On failure the source is left closed.
    bool open(const QString& path, SampleFormat fmt, qint64 skipBytes, QString* error);
    /// Unmaps and closes the file, or releases the ring, and clears the visible limit. Safe to call when closed.
    void close();

    /// Serves samples from a live stream instead of a file.
    ///
    /// Closes any open file first. The format becomes SampleFormat::Int16IQ, the ring's own layout.
    /// @param ring Ring the radio input writes to; shared with LiveEngine and the input, kept until close().
    void attachRing(std::shared_ptr<LiveRing> ring);
    /// Makes only the first *limit samples of the file visible, as if the recording were still arriving.
    ///
    /// ReplayInput sets it while it plays the open recording at its real rate, and clears it (null) when it stops.
    /// It limits numSamples() only: read() still returns any sample of the file that it is asked for.
    /// @param limit Atomic sample count updated by the replay thread, or null for the whole file. Must outlive its use.
    void setVisibleLimit(const std::atomic<qint64>* limit) { limit_ = limit; }

    /// Returns whether a file is mapped or a ring attached.
    bool isOpen() const { return data_ != nullptr || ring_ != nullptr; }
    /// Returns whether samples come from a live ring rather than a file.
    bool isLive() const { return ring_ != nullptr; }
    /// Returns the path of the open file (empty for a ring).
    QString path() const { return path_; }
    /// Returns the size of the open file in bytes, header included (0 for a ring).
    qint64 fileSize() const { return fileSize_; }
    /// Returns one past the newest readable sample index: the samples written so far for a ring, the visible limit
    /// during a replay, otherwise every sample of the file.
    qint64 numSamples() const;
    qint64 oldestSample() const;     ///< First sample that can still be read (0 for a file)
    /// Returns the number of samples in the whole file, ignoring any visible limit (0 for a ring).
    qint64 totalFileSamples() const { return numSamples_; }
    /// Returns the sample layout (SampleFormat::Int16IQ for a ring).
    SampleFormat format() const { return fmt_; }
    /// Returns whether the samples are complex (I/Q) rather than real.
    bool isComplex() const { return fmt_ == SampleFormat::Int8IQ || fmt_ == SampleFormat::Int16IQ; }

    /// Reads up to 'count' samples starting at sample index 'start'. The in-phase
    /// (or real) component goes to outI; the quadrature component to outQ when
    /// outQ is non-null (zero for real formats). Returns the number of samples read.
    ///
    /// Values are the raw ADC levels as floats: int8 and int16 unchanged, uint8 centred by subtracting 127.5, and
    /// 2-bit samples mapped to -3, -1, +1, +3.
    /// @param start Absolute index of the first sample (0 = first sample after the skipped header).
    /// @param count Number of samples wanted.
    /// @param outI Receives count floats (only the first return-value ones are written).
    /// @param outQ Receives count floats, or null when the quadrature component is not wanted.
    /// @return Samples read: fewer than count at the end of the data, 0 if start lies outside it (or, for a ring,
    ///         has already been overwritten).
    /// @note Thread-safe: may be called from any number of threads at once.
    int read(qint64 start, int count, float* outI, float* outQ = nullptr) const;

private:
    QFile file_;                        ///< The open recording
    QString path_;                      ///< Its path (empty when closed or live)
    const uchar* data_ = nullptr;       ///< Start of the memory-mapped file, header included; null when not mapped
    qint64 fileSize_ = 0;               ///< File size (bytes)
    qint64 skip_ = 0;                   ///< Header bytes skipped before sample 0
    qint64 numSamples_ = 0;             ///< Samples in the file after the header
    int bytesPerSample_ = 1;            ///< Bytes per (complex) sample, or per byte group of packed samples
    int samplesPerByte_ = 1;            ///< Samples per byte group: 4 for Packed2Real, otherwise 1
    SampleFormat fmt_ = SampleFormat::Int8Real;   ///< Sample layout
    std::shared_ptr<LiveRing> ring_;    ///< Live ring, when attached (then the file members are unused)
    const std::atomic<qint64>* limit_ = nullptr;   ///< Visible-sample limit of a replay, or null
};

} // namespace gnss
