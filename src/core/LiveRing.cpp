/// @file LiveRing.cpp
/// @brief LiveRing: copying samples into and out of the circular buffer, with wrap-around at its end.
///
/// Sample n lives in slot n % capacity. Writes and reads that cross the end of the buffer are split in two copies.
/// The head is stored only after the samples are in place (release ordering) and loaded before reading (acquire), so
/// a reader never sees an index whose samples are not written yet.
#include "LiveRing.h"

#include <algorithm>
#include <cstring>

namespace gnss {

// At least 1024 samples; readers keep 1/16 of the capacity away from the slots the writer fills next
LiveRing::LiveRing(qint64 capacitySamples)
    : capacity_(std::max<qint64>(capacitySamples, 1024)), margin_(capacity_ / 16), buf_(size_t(capacity_) * 2, 0)
{
}

void LiveRing::write(const int16_t* iq, qint64 count)
{
    // Only this thread changes the head, so a relaxed load sees its own last store
    const qint64 h = head_.load(std::memory_order_relaxed);
    qint64 done = 0;
    if (count > capacity_) {
        done = count - capacity_;      // only the newest samples fit
    }
    // Copy in pieces that end at the end of the buffer: 4 bytes per complex sample
    while (done < count) {
        const qint64 at = (h + done) % capacity_;
        const qint64 n = std::min(count - done, capacity_ - at);
        std::memcpy(buf_.data() + 2 * at, iq + 2 * done, size_t(n) * 4);
        done += n;
    }
    // Publish the new samples to the readers
    head_.store(h + count, std::memory_order_release);
}

void LiveRing::writeZeros(qint64 count)
{
    if (count <= 0) return;
    const qint64 h = head_.load(std::memory_order_relaxed);
    // Of a gap longer than the buffer only the last capacity_ samples need clearing
    qint64 todo = std::min(count, capacity_);
    qint64 pos = h + count - todo;
    while (todo > 0) {
        const qint64 at = pos % capacity_;
        const qint64 n = std::min(todo, capacity_ - at);
        std::memset(buf_.data() + 2 * at, 0, size_t(n) * 4);
        pos += n;
        todo -= n;
    }
    head_.store(h + count, std::memory_order_release);
}

qint64 LiveRing::oldest() const
{
    return std::max<qint64>(0, head() - capacity_ + margin_);
}

int LiveRing::available(qint64& start, int count) const
{
    // One load of the head for the whole check, so that the answer is consistent
    const qint64 h = head();
    const qint64 first = std::max<qint64>(0, h - capacity_ + margin_);
    if (start < first || start >= h || count <= 0) return 0;
    return int(std::min<qint64>(count, h - start));
}

int LiveRing::read(qint64 start, int count, float* outI, float* outQ) const
{
    const int n = available(start, count);
    // De-interleave and convert to float, sample by sample
    for (int i = 0; i < n; ++i) {
        const qint64 at = (start + i) % capacity_;
        outI[i] = float(buf_[size_t(2 * at)]);
        if (outQ) outQ[i] = float(buf_[size_t(2 * at + 1)]);
    }
    return n;
}

int LiveRing::readRaw(qint64 start, int count, int16_t* outIq) const
{
    const int n = available(start, count);
    // Copy as stored, in pieces that end at the end of the buffer
    int done = 0;
    while (done < n) {
        const qint64 at = (start + done) % capacity_;
        const int part = int(std::min<qint64>(n - done, capacity_ - at));
        std::memcpy(outIq + 2 * done, buf_.data() + 2 * at, size_t(part) * 4);
        done += part;
    }
    return n;
}

} // namespace gnss
