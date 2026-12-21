/// @file ReplayInput.cpp
/// @brief ReplayInput: the open recording played at its real sample rate, for trying live mode without a radio.
///
/// No samples are copied. The replay thread raises an atomic limit as time passes, and the SignalSource that holds
/// the recording shows only the samples below it (SignalSource::setVisibleLimit()), so LiveEngine sees the recording
/// arrive as if from a radio. When the limit reaches the end of the file the input is finished and the run ends with
/// "End of recording", unless the replay was told to wait there (setHoldAtEnd()).
///
/// The position played to is a base, the position at which the clock was last started, plus what that clock says has
/// played since. Pausing, playing on and moving each set the base and start the clock again, so the replay thread
/// only has to publish the sum.
#include "LiveInput.h"

#include <QElapsedTimer>
#include <QFileInfo>
#include <QMutexLocker>
#include <QThread>

#include <algorithm>

namespace gnss {

// Speeds below 0.01 x real time are raised to it
ReplayInput::ReplayInput(SignalSource* source, const ReceiverSettings& s)
    : source_(source), fs_(s.samplingFreq), speed_(std::max(0.01, s.live.replaySpeed))
{
    // No radio: the rate is the recording's, and there is no tuned frequency
    info_.sampleRate = fs_;
    info_.centerFreq = 0;
    info_.description = QStringLiteral("Replay of %1 at %2x real time").arg(QFileInfo(source->path()).fileName()).arg(speed_);
}

ReplayInput::~ReplayInput()
{
    stop();
}

bool ReplayInput::start(QString* error)
{
    // Only a recording can be replayed: a source already attached to a ring serves a live stream
    if (!source_->isOpen() || source_->isLive()) {
        if (error) *error = QStringLiteral("Open a recording first: replay plays the file that is open.");
        return false;
    }
    total_ = source_->totalFileSamples();
    // Start with nothing visible; the thread reveals the recording from its first sample
    limit_ = 0;
    base_ = 0;
    paused_ = false;
    clock_.start();
    source_->setVisibleLimit(&limit_);
    thread_ = QThread::create([this] { run(); });
    thread_->start();
    return true;
}

void ReplayInput::stop()
{
    stop_ = true;
    if (thread_) {
        thread_->wait();
        delete thread_;
        thread_ = nullptr;
        source_->setVisibleLimit(nullptr);     // everything is available again for ordinary processing
    }
}

qint64 ReplayInput::playedTo() const
{
    // Seconds played x sample rate x speed beyond the base, up to the whole file
    if (paused_) return base_;
    return std::min(total_, base_ + qint64(double(clock_.nsecsElapsed()) * 1e-9 * fs_ * speed_));
}

void ReplayInput::setPaused(bool paused)
{
    QMutexLocker lock(&mutex_);
    if (paused == paused_) return;
    // Either way the position reached becomes the base: pausing keeps it, playing counts on from it
    base_ = playedTo();
    clock_.start();
    paused_ = paused;
    limit_.store(base_, std::memory_order_release);
}

bool ReplayInput::isPaused() const
{
    QMutexLocker lock(&mutex_);
    return paused_;
}

void ReplayInput::seek(qint64 sample)
{
    QMutexLocker lock(&mutex_);
    base_ = std::clamp<qint64>(sample, 0, total_);
    clock_.start();
    limit_.store(base_, std::memory_order_release);
}

void ReplayInput::run()
{
    // Every 2 ms the position played to becomes the number of visible samples. The release store pairs with the
    // acquire load in SignalSource::numSamples(). At the end of the file the replay either ends or, told to wait,
    // goes on publishing the end until it is moved.
    while (!stop_.load()) {
        {
            QMutexLocker lock(&mutex_);
            const qint64 n = playedTo();
            limit_.store(n, std::memory_order_release);
            if (n >= total_ && !holdAtEnd_) break;
        }
        QThread::msleep(2);
    }
    // The end of the file, or stop(): no more samples will come
    finished_ = true;
}

} // namespace gnss
