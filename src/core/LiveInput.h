/// @file LiveInput.h
/// @brief Live sample inputs: the LiveInput interface, and the radios, stream and replay that implement it.
///
/// LiveEngine::start() creates one input for the source chosen in Settings > Live (LiveSettings::source):
/// - UhdInput: a USRP through the UHD driver's C API, loaded at run time with QLibrary (UhdInput.cpp).
/// - HackRfInput: a HackRF One through libhackrf, loaded at run time (HackRfInput.cpp).
/// - SmInput: a Signal Hound SM200 through sm_api, loaded at run time; its 50 MS/s stream is cut down to one
///   10 MS/s band by a BandSplitter (SmInput.cpp).
/// - TcpInput: the I/Q stream of the GPSSim simulator over TCP (TcpInput.cpp).
/// - ReplayInput: the open recording, made visible at its real sample rate (ReplayInput.cpp).
///
/// The radio and TCP inputs are used in three steps: open() connects, configures the device and fills info() with the
/// settings it really gives, from which LiveEngine sizes the LiveRing; setRing() hands them the ring; start() starts
/// the stream. Each then writes samples into the ring from a thread of its own (for the HackRF, a thread of
/// libhackrf), filling samples lost on the way with zeros so that every later sample keeps the index that matches its
/// time. ReplayInput has no ring: it moves a limit that SignalSource::setVisibleLimit() applies to the open file, and
/// it alone can be paused and moved to another place in its data.
///
/// Threading: open(), setRing(), start() and stop() run on the thread that starts and stops LiveEngine (the GUI
/// thread). The input's thread writes the ring and the atomic status in LiveInput; LiveEngine's pipeline,
/// acquisition and recorder threads read that status through finished(), failure(), overflows() and lostSamples().
/// LiveEngine creates a new input for every run; an input is not started again after stop().
#pragma once

#include "LiveRing.h"
#include "Settings.h"
#include "SignalSource.h"

#include <QElapsedTimer>
#include <QMutex>
#include <QString>
#include <atomic>
#include <memory>

class QThread;

namespace gnss {

/// Actual radio settings, which can differ from those requested.
///
/// Filled by the input before streaming starts (by open(); by TcpInput from the stream header; by ReplayInput in its
/// constructor) and not changed afterwards, so any thread may read it while streaming.
struct LiveInputInfo
{
    double sampleRate = 0;       ///< Hz, complex samples per second written to the ring
    double centerFreq = 0;       ///< Hz, tuned frequency: the RF frequency at 0 Hz in the samples; 0 for a replay
    double gainDb = 0;           ///< dB, total receive gain; 0 where there is none to report
    int bits = 14;               ///< resolution of the radio's converter, which decides how low a level is too low
    QString description;         ///< one line for the status display
    QString details;             ///< the device's own description, for the log
};

/// Produces samples in real time, on a thread of its own.
///
/// Abstract base of the live inputs. LiveEngine owns the one in use (std::unique_ptr) from start() to stop(). The base
/// holds what every input reports while running: whether it has finished, why it failed, and how many samples were
/// lost. The input's own thread writes these; LiveEngine's threads read them.
class LiveInput
{
public:
    /// Destroys the input; the derived destructors stop the stream and close the device.
    virtual ~LiveInput() = default;
    /// Starts the stream: from now on samples arrive, in the ring or (for a replay) through the visible limit.
    /// @param error receives the reason on failure; may be null
    /// @return false if the stream could not be started
    virtual bool start(QString* error) = 0;
    /// Stops the stream and joins the input's thread. Safe to call more than once, and without start().
    virtual void stop() = 0;

    /// Returns whether no more samples will come: the stream or recording ended, or the input failed.
    bool finished() const { return finished_.load(); }
    /// Returns why the input failed, or an empty string if it has not failed (an ordinary end is not a failure).
    QString failure() const { return failed_.load() ? failure_ : QString(); }
    /// Returns how many times the radio had to discard samples (overflows the device reported).
    qint64 overflows() const { return overflows_.load(); }
    /// Returns how many samples were lost on the way and replaced by zeros in the ring.
    qint64 lostSamples() const { return lost_.load(); }
    /// Returns the settings the input really runs with. Valid once open() has succeeded (for a replay, at once).
    const LiveInputInfo& info() const { return info_; }

protected:
    /// Records a failure and marks the input finished: LiveEngine's pipeline then ends the run with this reason.
    /// Called on the input's own thread (for the HackRF, its watchdog).
    /// @param why the reason, for the user
    void fail(const QString& why)
    {
        // failure_ is written before failed_ is set, and failure() reads it only after seeing failed_
        failure_ = why;
        failed_ = true;
        finished_ = true;
    }

    std::atomic<bool> finished_{false};   ///< set by the input's thread when no more samples will come
    std::atomic<bool> failed_{false};     ///< set by fail(), after failure_ is written
    QString failure_;                     ///< why the input failed; read only once failed_ is true
    std::atomic<qint64> overflows_{0};    ///< overflows the device reported
    std::atomic<qint64> lost_{0};         ///< samples lost on the way, written to the ring as zeros
    LiveInputInfo info_;                  ///< the settings really in use; filled before streaming starts
};

/// Plays the open recording at its real sample rate (or a multiple of it), so that everything downstream sees what
/// it would see from a radio: lets the live mode be tried without any hardware.
///
/// It copies no samples. Its thread raises a limit with the time played (seconds x sample rate x speed), and
/// SignalSource::setVisibleLimit() shows only the samples below that limit, so SignalSource::numSamples() grows as if
/// the recording were arriving. LiveEngine creates no ring for a replay.
///
/// Unlike a radio, a replay can be paused and moved. setPaused() holds the limit where it is, and seek() puts it
/// anywhere in the recording, from where it plays on, or stays while paused. The limit only says how much of the
/// recording is visible: taking the receiver's channels to the new place is LiveEngine's part, so its pipeline thread
/// makes both calls (LiveEngine::seek(), LiveEngine::setPaused()). With setHoldAtEnd() the replay waits at the end of
/// the recording instead of finishing, so that it can be moved back from there.
///
/// Threading: setPaused(), isPaused() and seek() may be called from any thread while the replay runs; they share the
/// position with the replay thread under a mutex. position() and totalSamples() only read.
class ReplayInput : public LiveInput
{
public:
    /// Prepares a replay of the recording open in 'source'.
    /// @param source the source holding the open recording; not owned, must outlive the input
    /// @param s receiver settings: samplingFreq is the recording's rate, live.replaySpeed the speed (at least 0.01)
    ReplayInput(SignalSource* source, const ReceiverSettings& s);
    /// Stops the replay.
    ~ReplayInput() override;
    /// Hides the whole recording and starts the replay thread, which then reveals it at the replay speed.
    /// @param error receives the reason on failure; may be null
    /// @return false if no recording is open (or the source already serves a live stream)
    bool start(QString* error) override;
    /// Joins the replay thread and makes the whole recording visible again.
    void stop() override;

    /// Chooses what the end of the recording does: the input finishes, which ends the live run (the default), or
    /// the replay waits there, still running, until it is moved or stopped. Call before start().
    /// @param hold true to wait at the end
    void setHoldAtEnd(bool hold) { holdAtEnd_ = hold; }
    /// Pauses the replay where it is, or lets it play on from there. Nothing happens if it already is as asked.
    /// @param paused true to pause, false to play
    void setPaused(bool paused);
    /// Returns whether the replay is paused.
    bool isPaused() const;
    /// Moves the replay: only the samples before 'sample' are visible from now on, and it plays on from there
    /// unless it is paused.
    /// @param sample the new position, a sample index; brought into 0..totalSamples()
    void seek(qint64 sample);
    /// Returns the position: the number of samples visible, which is the index of the next one to arrive.
    qint64 position() const { return limit_.load(std::memory_order_acquire); }
    /// Returns the length of the recording in samples. Valid once start() has succeeded.
    qint64 totalSamples() const { return total_; }

private:
    /// Replay thread: raises limit_ every 2 ms to the position played to, until stop() or, unless it waits there,
    /// the end of the recording; then marks the input finished.
    void run();
    /// Returns the position played to: where the replay was paused or last moved, plus what has played since.
    /// @note mutex_ must be held.
    qint64 playedTo() const;

    SignalSource* source_;               ///< the source holding the recording (not owned)
    double fs_;                          ///< Hz, sample rate of the recording
    double speed_;                       ///< replay speed, a multiple of real time (at least 0.01)
    qint64 total_ = 0;                   ///< samples in the recording; set by start(), read-only after
    bool holdAtEnd_ = false;             ///< wait at the end of the recording instead of finishing
    mutable QMutex mutex_;               ///< guards base_, clock_ and paused_
    qint64 base_ = 0;                    ///< position when clock_ was started: at the last start, pause, play or move
    QElapsedTimer clock_;                ///< time played since base_ (not read while paused)
    bool paused_ = false;                ///< paused: the position stays at base_
    std::atomic<qint64> limit_{0};       ///< samples visible so far; written under mutex_, read by source_
    std::atomic<bool> stop_{false};      ///< asks the replay thread to end
    QThread* thread_ = nullptr;          ///< the replay thread, from start() to stop()
};

/// Streams from a USRP through the UHD driver. UHD is loaded when live mode starts, through its C API: its C++ API
/// cannot be used across compilers, the Windows installer is built with MSVC, and the program must also run on
/// computers without UHD.
///
/// open() loads uhd.dll (libuhd elsewhere), resolves the C functions it needs, opens the device and sets the clock
/// source, subdevice, rate, frequency (an LO offset is taken out again by the digital down-converter), gain, antenna
/// and bandwidth, then creates a receive streamer of complex int16 samples (sc16). start() issues a continuous stream
/// command and starts the receive thread (run()) at time-critical priority. Every sample keeps the index that matches
/// its USRP time stamp: a gap after an overflow is filled with zeros.
class UhdInput : public LiveInput
{
public:
    /// Keeps a copy of the live settings; loads nothing yet.
    /// @param s live settings: deviceArgs, clockSource, subdev, sampleRate, centerFreq, loOffset, gainDb, antenna,
    ///        bandwidth and uhdLibrary are used
    explicit UhdInput(const LiveSettings& s);
    /// Stops the stream and frees the streamer, metadata and device handles.
    ~UhdInput() override;

    /// Issues the continuous stream command and starts the receive thread. Needs open() and setRing() first.
    /// @param error receives the reason on failure; may be null
    /// @return false if the USRP is not open, no ring was given or the stream command failed
    bool start(QString* error) override;
    /// Joins the receive thread, then issues the stop stream command.
    void stop() override;

    /// Loads UHD, opens and configures the USRP, creates the receive streamer and fills info() with the rate,
    /// frequency and gain the device really gives.
    /// info() is valid after open(): the ring has to be sized from the rate the device really gives.
    /// @param error receives the reason on failure (with every place UHD was looked for); may be null
    /// @return false if UHD could not be loaded or lacks a function, or the device could not be opened or configured
    bool open(QString* error);
    /// Gives the ring the receive thread writes into. Call after open() and before start().
    void setRing(std::shared_ptr<LiveRing> ring) { ring_ = std::move(ring); }

private:
    // The UHD C functions used, resolved from the loaded library; defined in UhdInput.cpp
    struct Api;
    /// Receive thread: reads packets into the ring until stop() or a failure, which it reports through fail().
    void run();
    /// Returns UHD's own text for the last error (of the device, else of the library), or "UHD error <code>".
    /// @param code the uhd_error returned by the failing call
    QString lastError(int code) const;
    /// Frees the metadata, streamer and device handles that exist.
    void closeDevice();

    LiveSettings cfg_;                  ///< the requested settings
    std::unique_ptr<Api> api_;          ///< the loaded library and its functions
    void* usrp_ = nullptr;              ///< uhd_usrp_handle once open
    void* streamer_ = nullptr;          ///< uhd_rx_streamer_handle
    void* metadata_ = nullptr;          ///< uhd_rx_metadata_handle, filled by every receive call
    size_t maxSamps_ = 0;               ///< samples in one packet (uhd_rx_streamer_max_num_samps)
    std::shared_ptr<LiveRing> ring_;    ///< where the samples go
    std::atomic<bool> stop_{false};     ///< asks the receive thread to end
    QThread* thread_ = nullptr;         ///< the receive thread, from start() to stop()
};

/// Streams from a Signal Hound SM200 over USB. Like UHD, sm_api.dll is loaded when live mode starts. The 50 MS/s
/// stream is split down to one 10 MS/s band centred on zero frequency: L1/E1, or GLONASS channel 0.
///
/// open() loads sm_api.dll, checks that the wanted band lies inside the 41.5 MHz usable at 50 MS/s around the centre
/// frequency (LiveSettings::smCenter), opens the device and starts I/Q streaming as 32-bit float complex samples.
/// The receive thread (run()) passes each block through a BandSplitter (shift to zero frequency, low-pass filter,
/// decimation by 5), which also scales the reference level to int16 full scale, and writes the result to the ring.
class SmInput : public LiveInput
{
public:
    /// Keeps a copy of the live settings; loads nothing yet.
    /// @param s live settings: smLibrary, smCenter and smRefLevel are used
    /// @param glonass true to take the GLONASS band (centred on channel 0, 1602 MHz), false for L1/E1 (1575.42 MHz)
    SmInput(const LiveSettings& s, bool glonass);
    /// Stops the stream and closes the device.
    ~SmInput() override;

    /// Starts the receive thread at time-critical priority. Needs open() and setRing() first.
    /// @return always true
    bool start(QString* error) override;
    /// Joins the receive thread.
    void stop() override;

    /// Loads sm_api, checks the band against the usable bandwidth, opens and configures the SM200 and fills info().
    /// @param error receives the reason on failure; may be null
    /// @return false if the library is missing or lacks a function, the band does not fit, or a device call fails
    bool open(QString* error);
    /// Gives the ring the receive thread writes into. Call after open() and before start().
    void setRing(std::shared_ptr<LiveRing> ring) { ring_ = std::move(ring); }

private:
    // The sm_api functions used, resolved from the loaded library; defined in SmInput.cpp
    struct Api;
    /// Receive thread: reads blocks of I/Q, fills lost samples with zeros, takes the band out and writes it to the
    /// ring, until stop() or a failure.
    void run();

    LiveSettings cfg_;                 ///< the requested settings
    bool glonass_;                     ///< take the GLONASS band rather than L1/E1
    std::unique_ptr<Api> api_;         ///< the loaded library and its functions
    int handle_ = -1;                  ///< SM API device handle once open; -1 when none
    std::shared_ptr<LiveRing> ring_;   ///< where the samples go
    std::atomic<bool> stop_{false};    ///< asks the receive thread to end
    QThread* thread_ = nullptr;        ///< the receive thread, from start() to stop()
};

/// Streams from a HackRF One over USB. Like UHD, libhackrf is loaded when live mode starts. Its 8-bit samples arrive
/// on a thread of the library's own. Its crystal is good to about 20 ppm, 30 kHz at L1: the ppm setting corrects it,
/// or else the acquisition has to search that wide.
///
/// open() loads hackrf.dll, opens the device (the first one found, or the one with the serial number given) and sets
/// the sample rate, baseband filter, frequency, LNA and VGA gains, amplifier and antenna power. There is no digital
/// down-converter: with an LO offset the band sits at an IF of minus the offset. start() starts libhackrf's receive,
/// whose callback onTransfer() scales each transfer to int16 and writes it to the ring, and a watchdog thread
/// (watch()), because libhackrf reports nothing when the device goes away.
class HackRfInput : public LiveInput
{
public:
    /// Keeps a copy of the live settings; loads nothing yet.
    /// @param s live settings: sampleRate, centerFreq, loOffset and the hackrf* settings are used
    explicit HackRfInput(const LiveSettings& s);
    /// Stops the stream, switches the antenna power and amplifier off, and closes the device and libhackrf.
    ~HackRfInput() override;

    /// Starts libhackrf's receive and the watchdog thread. Needs open() and setRing() first.
    /// @param error receives the reason on failure; may be null
    /// @return false if the HackRF is not open, no ring was given or libhackrf could not start receiving
    bool start(QString* error) override;
    /// Joins the watchdog thread, then stops libhackrf's receive.
    void stop() override;

    /// Loads libhackrf, opens and configures the HackRF and fills info(). The sample rate and tuning are corrected
    /// by LiveSettings::hackrfPpm.
    /// @param error receives the reason on failure; may be null
    /// @return false if the rate is outside 2 to 20 MS/s, the library is missing or lacks a function, or a device
    ///         call fails
    bool open(QString* error);
    /// Gives the ring the transfer callback writes into. Call after open() and before start().
    void setRing(std::shared_ptr<LiveRing> ring) { ring_ = std::move(ring); }

private:
    // The libhackrf functions used, resolved from the loaded library; defined in HackRfInput.cpp
    struct Api;
    /// libhackrf's receive callback, on the library's own thread: scales one transfer of int8 I/Q to int16 and
    /// writes it to the ring.
    /// @param transfer the library's hackrf_transfer; its rx_ctx is this input
    /// @return 0, which keeps libhackrf streaming
    static int onTransfer(void* transfer);
    /// Watchdog thread: fails the input when no samples arrive for 3 s or libhackrf no longer streams.
    void watch();
    /// Returns "what: <libhackrf's name for the error>" for an error code.
    /// @param what the step that failed
    /// @param code the libhackrf error code
    QString failure(const QString& what, int code) const;

    LiveSettings cfg_;                   ///< the requested settings
    std::unique_ptr<Api> api_;           ///< the loaded library and its functions
    void* device_ = nullptr;             ///< hackrf_device* once open
    /// initialised_: hackrf_init() succeeded, so hackrf_exit() is due. streaming_: hackrf_start_rx() succeeded, so
    /// hackrf_stop_rx() is due.
    ///@{
    bool initialised_ = false, streaming_ = false;
    ///@}
    std::shared_ptr<LiveRing> ring_;     ///< where the samples go
    std::vector<int16_t> iq_;            ///< conversion buffer, used only on libhackrf's thread
    std::atomic<qint64> received_{0};    ///< samples received so far, which the watchdog watches
    std::atomic<bool> stop_{false};      ///< asks the watchdog to end and the callback to drop what arrives
    QThread* watchdog_ = nullptr;        ///< the watchdog thread, from start() to stop()
};

/// Reads the stream of the GPSSim simulator over TCP. TCP loses nothing, and the simulator waits for a slow reader.
///
/// A QTcpSocket must stay on one thread, so the socket lives on the input's own thread from connection to end, and
/// open() starts that thread already: it connects, reads the 40-byte stream header (sample rate, format, IF) into
/// info() and then waits for start() before writing samples into the ring. int8 samples are multiplied by 256 to the
/// int16 scale. The stream ends when the simulator closes the connection.
class TcpInput : public LiveInput
{
public:
    /// Keeps a copy of the live settings (tcpHost and tcpPort are used).
    explicit TcpInput(const LiveSettings& s);
    /// Joins the thread, which closes the connection.
    ~TcpInput() override;

    /// Lets the thread, connected by open(), start writing samples into the ring.
    /// @return always true
    bool start(QString* error) override;
    /// Joins the thread, which closes the connection.
    void stop() override;

    /// Connects and reads the rate and format from the stream
    /// (on the input's thread, which it starts; it waits until the thread has done so or failed).
    /// @param error receives the reason on failure; may be null
    /// @return false if the connection failed within 3 s, or the stream header is missing or not GPSSim's
    bool open(QString* error);
    /// Gives the ring the thread writes into. Call after open() and before start().
    void setRing(std::shared_ptr<LiveRing> ring) { ring_ = std::move(ring); }

private:
    /// Input thread: connects, reads the header, waits for start(), then copies samples to the ring until stop() or
    /// the end of the stream.
    void run();

    LiveSettings cfg_;                  ///< the requested settings (host and port)
    std::shared_ptr<LiveRing> ring_;    ///< where the samples go; set before start(), read by the thread after it
    std::atomic<bool> opened_{false};   ///< set by the thread once the header is read and info() filled
    std::atomic<bool> ready_{false};    ///< set by start(): the thread may write samples
    std::atomic<bool> stop_{false};     ///< asks the thread to end
    QThread* thread_ = nullptr;         ///< the input thread, from open() to stop()
};

} // namespace gnss
