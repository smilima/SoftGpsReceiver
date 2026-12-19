/// @file ReplayInput.cpp
/// @brief ReplayInput: the open recording played at its real sample rate, for trying live mode without a radio.
///
/// No samples are copied. The replay thread raises an atomic limit as time passes, and the SignalSource that holds
/// the recording shows only the samples below it (SignalSource::setVisibleLimit()), so LiveEngine sees the recording
/// arrive as if from a radio. When the limit reaches the end of the file the input is finished and the run ends with
/// "End of recording".
#include "LiveInput.h"

#include <QElapsedTimer>
#include <QFileInfo>
#include <QThread>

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
    // Start with nothing visible; the thread reveals the recording from its first sample
    limit_ = 0;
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

void ReplayInput::run()
{
    const qint64 total = source_->totalFileSamples();
    QElapsedTimer t;
    t.start();
    // Every 2 ms: visible samples = seconds elapsed x sample rate x speed, up to the whole file. The release store
    // pairs with the acquire load in SignalSource::numSamples().
    while (!stop_.load()) {
        const qint64 n = std::min(total, qint64(double(t.nsecsElapsed()) * 1e-9 * fs_ * speed_));
        limit_.store(n, std::memory_order_release);
        if (n >= total) break;
        QThread::msleep(2);
    }
    // The end of the file, or stop(): no more samples will come
    finished_ = true;
}

} // namespace gnss
