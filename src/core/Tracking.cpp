/// @file Tracking.cpp
/// @brief Correlators, loop filters, C/N0 estimation and lock detection of the tracking channels.
///
/// Implements TrackingChannel, ChannelTracker and Tracking (declared in Tracking.h). The notable pieces:
/// - correlate(): the inner loop. A 32-bit carrier NCO addresses a 1024-entry sine/cosine table, and a
///   double-precision code NCO samples a padded replica table, so that the early and late replicas can run off
///   either end of the code period without a modulo. It is a template, so that the real/complex and pilot-only/data
///   variants compile without branches inside the loop.
/// - ChannelTracker::step(): one code period. Correlation, Costas PLL with FLL assist, normalised early-minus-late
///   DLL with optional carrier aiding, BOC(1,1) bump jumping on Galileo, the M2M4 C/N0 estimator, the phase lock
///   indicator, and a new FLL pull-in when phase lock stays lost.
/// - Tracking::trackChannel(): the batch loop over a recording, with cancellation and progress.
/// - Tracking::correlationShape(): a slow, exact (double-precision sine and cosine) bank of correlators for display.
///
/// The loop filters follow Kaplan (Understanding GPS/GNSS): natural frequency wn = 8 zeta Bn / (4 zeta^2 + 1) for the
/// 2nd-order PLL and DLL, w0 = Bn / 0.25 for the 1st-order FLL, where Bn is the noise bandwidth set in the settings.
#include "Tracking.h"
#include "CaCode.h"
#include "Constants.h"
#include "GalileoCodes.h"
#include "GlonassCode.h"

#include <QElapsedTimer>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gnss {

namespace {

constexpr int kLutBits = 10;              ///< carrier phase bits that address the sine/cosine table
constexpr int kLutSize = 1 << kLutBits;   ///< entries in the sine/cosine table (1024)

/// Phase lock indicator below which, held this long after pull-in, a channel counts as having lost its carrier.
/// It sits near 0.25 for a signal of 28 dB-Hz and near 0 when the loop slips cycles.
constexpr float kPullInBelowPli = 0.1f;
constexpr int kPullInAfterMs = 50;        ///< time the indicator must stay below kPullInBelowPli (ms)

/// Cosine and sine of the carrier phase, one entry per phase bin of 1/kLutSize cycle. Each entry holds the value at
/// the centre of its bin, so that truncating the phase to kLutBits bits leaves no mean phase bias.
struct CarrierLut
{
    float c[kLutSize];                    ///< cos(2 pi (i + 0.5) / kLutSize)
    float s[kLutSize];                    ///< sin(2 pi (i + 0.5) / kLutSize)
    /// Fills both tables.
    CarrierLut()
    {
        for (int i = 0; i < kLutSize; ++i) {
            const double a = kTwoPi * (i + 0.5) / kLutSize;
            c[i] = float(std::cos(a));
            s[i] = float(std::sin(a));
        }
    }
};

/// Returns the carrier table, built once on first use (a function-local static, so its construction is thread-safe).
/// @return the shared, read-only table
const CarrierLut& lut()
{
    static const CarrierLut l;
    return l;
}

/// Returns the fractional part of x, in [0, 1), also for negative x.
/// @param x a phase or other value
/// @return x - floor(x)
inline double frac(double x) { return x - std::floor(x); }

/// Converts a phase in cycles to the 32-bit fixed point of the carrier NCO, in which 2^32 is one cycle.
/// @param cycles phase (cycles); only its fractional part matters
/// @return phase as a 32-bit unsigned fraction of a cycle
inline uint32_t phaseToFixed(double cycles)
{
    return uint32_t(uint64_t(frac(cycles) * 4294967296.0));
}

/// Early/prompt/late correlation over one block. The carrier NCO is a 32-bit
/// phase accumulator addressing a sine/cosine table; the code NCO is a
/// double-precision phase, sampled with a padded code table so that the
/// early and late replicas can run off either end of the code period.
/// With Data set, a second table supplies an extra prompt correlator (E1-B), and two more correlators watch the
/// pilot half a chip, one table entry, either side of prompt.
///
/// Code phases here are in replica table entries, not chips: one entry is a chip for C/A and GLONASS, half a chip
/// for BOC(1,1).
/// @tparam Complex true for I/Q input; false for real input, where sQ is not read
/// @tparam Data true (Galileo) to also compute the E1-B prompt and the very early and very late pilot correlators
/// @param sI in-phase (or real) samples of the block
/// @param sQ quadrature samples of the block (Complex only)
/// @param n number of samples in the block
/// @param remCode code phase at the first sample (table entries)
/// @param codeStep code phase advance per sample (table entries)
/// @param d early/late offset from prompt (table entries)
/// @param codeP padded replica table of the code that drives the loops (see paddedTable())
/// @param dataP padded E1-B replica table (Data only)
/// @param remCarr carrier phase at the first sample (cycles)
/// @param carrStep carrier phase advance per sample (cycles)
/// @param acc out: [0..5] IE, QE, IP, QP, IL, QL; [6..7] E1-B prompt IB, QB; [8..9] very early I, Q;
///        [10..11] very late I, Q. Entries 6..11 are zero unless Data is set.
template <bool Complex, bool Data>
void correlate(const float* sI, const float* sQ, int n, double remCode, double codeStep, double d,
               const float* codeP, const float* dataP, double remCarr, double carrStep, float acc[12])
{
    const CarrierLut& L = lut();
    // Carrier phase and its advance per sample in the NCO's 32-bit fixed point; the accumulator wraps by itself
    uint32_t ph = phaseToFixed(remCarr);
    const uint32_t dph = uint32_t(uint64_t(std::llround(frac(carrStep) * 4294967296.0)));
    float ie = 0, qe = 0, ip = 0, qp = 0, il = 0, ql = 0, ib = 0, qb = 0, ive = 0, qve = 0, ivl = 0, qvl = 0;
    for (int i = 0; i < n; ++i) {
        // Code phase of this sample. The padded table holds phase p at index floor(p) + 1, hence the + 1.0 (int()
        // truncates towards zero). Early is the replica advanced by d, late the replica delayed by d.
        const double cp = remCode + double(i) * codeStep;
        const float ce = codeP[int(cp + d + 1.0)];
        const float cpv = codeP[int(cp + 1.0)];
        const float cl = codeP[int(cp - d + 1.0)];
        // The top kLutBits of the carrier phase select the table entry
        const unsigned idx = ph >> (32 - kLutBits);
        ph += dph;
        const float c = L.c[idx], sn = L.s[idx];
        // Carrier wipe-off: (I + jQ) * exp(-j phi); a real sample is I with Q = 0
        float bi, bq;
        if (Complex) {
            bi = sI[i] * c + sQ[i] * sn;
            bq = sQ[i] * c - sI[i] * sn;
        } else {
            bi = sI[i] * c;
            bq = -sI[i] * sn;
        }
        // Code wipe-off and accumulation
        ie += ce * bi;  qe += ce * bq;
        ip += cpv * bi; qp += cpv * bq;
        il += cl * bi;  ql += cl * bq;
        if (Data) {
            // E1-B data prompt, and the pilot one table entry (half a chip) early (index + 2) and late (index + 0)
            const float db = dataP[int(cp + 1.0)];
            ib += db * bi; qb += db * bq;
            const float cve = codeP[int(cp + 2.0)], cvl = codeP[int(cp)];
            ive += cve * bi; qve += cve * bq;
            ivl += cvl * bi; qvl += cvl * bq;
        }
    }
    acc[0] = ie; acc[1] = qe; acc[2] = ip; acc[3] = qp; acc[4] = il; acc[5] = ql; acc[6] = ib; acc[7] = qb;
    acc[8] = ive; acc[9] = qve; acc[10] = ivl; acc[11] = qvl;
}

/// Replica table used by the correlators: one value per chip for C/A, two per chip for BOC(1,1).
/// GLONASS uses its single 511-chip code, one value per chip.
/// @param prn satellite id
/// @param dataComponent Galileo only: true for the E1-B (data) code, false for the E1-C (pilot) code
/// @return one code period of +1/-1 values
std::vector<int8_t> replicaTable(int prn, bool dataComponent)
{
    if (isGlonass(prn)) return GlonassCode::chips();
    if (!isGalileo(prn)) return CaCode::chips(prn);
    return GalileoCode::boc11(dataComponent ? GalileoCode::e1b(svidOf(prn)) : GalileoCode::e1c(svidOf(prn)));
}

/// Returns the replica table as floats with one entry added before it and two after, wrapping round:
/// p[k] = table[(k - 1) mod len]. Indexed with floor(phase) + 1, it serves code phases from -1 up to len + 2 table
/// entries, so the early, late and very early/late replicas need no modulo in the correlator loop.
/// @param table one code period, from replicaTable()
/// @return len + 3 values
std::vector<float> paddedTable(const std::vector<int8_t>& table)
{
    const int len = int(table.size());
    std::vector<float> p(len + 3);
    for (int k = 0; k < len + 3; ++k) p[k] = table[(k - 1 + len) % len];
    return p;
}

/// Returns atan(num / den), or +/-pi/2 when den is 0. Being the two-quadrant arctangent, it ignores a sign change of
/// both arguments, which makes the Costas and FLL discriminators insensitive to data bit flips.
/// @param num numerator (Q, or the FLL cross product)
/// @param den denominator (I, or the FLL dot product)
/// @return angle in [-pi/2, pi/2] (rad)
inline double safeAtan(double num, double den)
{
    if (den == 0.0) return num >= 0 ? kPi / 2 : -kPi / 2;
    return std::atan(num / den);
}

} // namespace

void TrackingChannel::reserve(int n)
{
    blockStart.reserve(n); blockSize.reserve(n); codeEpochSample.reserve(n);
    carrFreq.reserve(n); codeFreq.reserve(n); remCarrPhase.reserve(n); remCodePhase.reserve(n);
    IE.reserve(n); IP.reserve(n); IL.reserve(n); QE.reserve(n); QP.reserve(n); QL.reserve(n);
    if (isGalileo(prn)) { IB.reserve(n); QB.reserve(n); }
    pllDisc.reserve(n); fllDisc.reserve(n); dllDisc.reserve(n); carrNco.reserve(n); codeNco.reserve(n);
    cn0.reserve(n); pli.reserve(n); adr.reserve(n); lock.reserve(n);
}

void TrackingChannel::trimFront(int n)
{
    n = std::min(n, int(IP.size()));
    if (n <= 0) return;
    // Empty arrays (IB and QB on GPS and GLONASS) are left alone
    const auto cut = [n](auto& v) { if (!v.empty()) v.erase(v.begin(), v.begin() + n); };
    cut(blockStart); cut(blockSize); cut(codeEpochSample);
    cut(carrFreq); cut(codeFreq); cut(remCarrPhase); cut(remCodePhase);
    cut(IE); cut(IP); cut(IL); cut(QE); cut(QP); cut(QL); cut(IB); cut(QB);
    cut(pllDisc); cut(fllDisc); cut(dllDisc); cut(carrNco); cut(codeNco);
    cut(cn0); cut(pli); cut(adr); cut(lock);
}

void TrackingChannel::truncate(int n)
{
    const size_t keep = size_t(std::max(0, n));
    // Empty arrays (IB and QB on GPS and GLONASS) are shorter than any length and so left alone
    const auto cut = [keep](auto& v) { if (v.size() > keep) v.resize(keep); };
    cut(blockStart); cut(blockSize); cut(codeEpochSample);
    cut(carrFreq); cut(codeFreq); cut(remCarrPhase); cut(remCodePhase);
    cut(IE); cut(IP); cut(IL); cut(QE); cut(QP); cut(QL); cut(IB); cut(QB);
    cut(pllDisc); cut(fllDisc); cut(dllDisc); cut(carrNco); cut(codeNco);
    cut(cn0); cut(pli); cut(adr); cut(lock);
}

void TrackingChannel::summarise(const ReceiverSettings& s)
{
    numMs = int(IP.size());
    valid = numMs > 0;
    // The statistics skip the pull-in transient: entries before bitSyncStartMs, converted to code periods
    const int from = std::min(numMs, std::max(0, s.bitSyncStartMs / periodMs));
    double sc = 0;
    int nl = 0, cnt = 0;
    for (int i = from; i < numMs; ++i) { sc += cn0[i]; nl += lock[i]; ++cnt; }
    meanCn0 = cnt ? sc / cnt : 0;
    lockFraction = cnt ? double(nl) / cnt : 0;
    finalDoppler = numMs ? carrFreq.back() - s.ifFreq : 0;
}

ChannelTracker::ChannelTracker(const ReceiverSettings& s, const AcqResult& acq, qint64 startSample, bool complexInput,
                               TrackingChannel& ch)
    : ch_(ch), fs_(s.samplingFreq), ifFreq_(s.ifFreq), cpx_(complexInput), fllAssistMs_(s.fllAssistMs), pos_(startSample)
{
    ch.prn = acq.prn;
    ch.startSample = startSample;
    ch.initCarrFreq = acq.fineFreq;
    gal_ = isGalileo(ch.prn);
    periodMs_ = gal_ ? kE1CodeMs : 1;
    // The FLL assists for the first fllAssistMs, rounded up to whole code periods
    fllUntil_ = (fllAssistMs_ + periodMs_ - 1) / periodMs_;
    const bool glo = isGlonass(ch.prn);
    codeLength_ = gal_ ? kE1CodeLength : glo ? kGlonassCodeLength : kCaCodeLength;
    chipRate_ = glo ? kGlonassChipRate : kCaChipRate;
    if (glo) {
        // GLONASS separates satellites by frequency: this channel has its own IF and carrier-to-code ratio
        ifFreq_ = s.glonassIf(glonassChannel(ch.prn));
        carrToCode_ = glonassFreq(glonassChannel(ch.prn)) / kGlonassChipRate;
    }
    tableScale_ = gal_ ? 2.0 : 1.0;                       // table entries per chip
    ch.periodMs = periodMs_;
    ch.codeLength = codeLength_;

    // padded code: codeP[k] = table[(k-1) mod length], index = floor(phase) + 1
    // On Galileo codeP_ is the E1-C pilot, which drives the loops, and dataP_ the E1-B data code
    codeP_ = paddedTable(replicaTable(ch.prn, false));
    dataP_ = gal_ ? paddedTable(replicaTable(ch.prn, true)) : std::vector<float>();

    // ---- loop filter coefficients (2nd-order PLL + 1st-order FLL assist, 2nd-order DLL)
    // Natural frequencies (rad/s) from the noise bandwidths Bn (Hz): wn = 8 zeta Bn / (4 zeta^2 + 1) for a 2nd-order
    // loop, w0 = Bn / 0.25 for the 1st-order FLL (Kaplan)
    zp_ = s.pllDamping;
    wnp_ = s.pllBandwidth * 8.0 * zp_ / (4.0 * zp_ * zp_ + 1.0);
    w0f_ = s.fllBandwidth / 0.25;
    zd_ = s.dllDamping;
    wnd_ = s.dllBandwidth * 8.0 * zd_ / (4.0 * zd_ * zd_ + 1.0);
    ch.pllWn = wnp_; ch.pllK1 = 2.0 * zp_ * wnp_; ch.pllK2 = wnp_ * wnp_; ch.fllW0 = w0f_;
    ch.dllWn = wnd_; ch.dllK1 = 2.0 * zd_ * wnd_; ch.dllK2 = wnd_ * wnd_;
    d_ = gal_ ? s.galDllSpacing : s.dllSpacing;
    dopSign_ = s.dopplerSignValue();
    // Discriminator gain. C/A: triangle R = 1 - |t|; BOC(1,1) near the peak: R = 1 - 3|t|
    // With E = R(t - d) and L = R(t + d), (E - L) / (E + L) = t / (1 - d) for C/A and 3t / (1 - 3d) for BOC(1,1), so
    // these gains turn the normalised discriminator into the code error t in chips.
    dllGain_ = gal_ ? (1.0 - 3.0 * d_) / 3.0 : 1.0 - d_;

    // The carrier NCO starts at the acquisition's fine frequency
    carrBase_ = acq.fineFreq;
    carrFreq_ = carrBase_;
    // Code Doppler reaches about 2 chips/s. A narrow DLL would lag it by more than the width of the
    // BOC(1,1) peak, so E1 always uses carrier aiding, from the first epoch on.
    aiding_ = gal_ || s.carrierAiding;
    // Carrier frequency at which the aiding term is zero. On E1 it includes the Doppler that acquisition found common
    // to all satellites (the IF and clock error), which is not passed on to the code NCO.
    aidRef_ = ifFreq_ + (gal_ ? acq.commonDoppler : 0.0);
    codeFreq_ = chipRate_ + (gal_ ? dopSign_ * (carrFreq_ - aidRef_) / carrToCode_ : 0.0);
    // C/N0 window in code periods, at least 20
    cn0Win_ = std::max(20, s.cn0WindowMs / periodMs_);
    pwr_.assign(cn0Win_, 0.0);
    // Room for a block 20 % longer than nominal plus 64 samples; step() grows the buffers if a block needs more
    bufI_.resize(size_t(periodMs_ * fs_ / 1000.0 * 1.2) + 64);
    bufQ_.resize(bufI_.size());
}

bool ChannelTracker::step(const SignalSource& src, qint64 availableSamples)
{
    TrackingChannel& ch = ch_;
    // The block runs from code phase remCode_ to the end of the code period (codeLength_ chips): the samples needed,
    // rounded up. So each block holds one code period and the next starts just past a code epoch.
    const double codeStep = codeFreq_ / fs_;
    const int blk = int(std::ceil((double(codeLength_) - remCode_) / codeStep));
    if (blk <= 0 || pos_ + blk > availableSamples) return false;
    if (size_t(blk) > bufI_.size()) { bufI_.resize(blk); bufQ_.resize(blk); }
    src.read(pos_, blk, bufI_.data(), cpx_ ? bufQ_.data() : nullptr);

    // The replica tables are indexed in table entries, so scale the code phase, its step and the spacing
    const double carrStep = carrFreq_ / fs_;
    const double tRem = remCode_ * tableScale_, tStep = codeStep * tableScale_, tD = d_ * tableScale_;
    float acc[12];
    if (gal_) {
        // Galileo: the pilot drives the loops; the E1-B prompt is kept for the I/NAV symbols
        if (cpx_) correlate<true, true>(bufI_.data(), bufQ_.data(), blk, tRem, tStep, tD, codeP_.data(), dataP_.data(), remCarr_, carrStep, acc);
        else      correlate<false, true>(bufI_.data(), nullptr, blk, tRem, tStep, tD, codeP_.data(), dataP_.data(), remCarr_, carrStep, acc);
        ch.IB.push_back(acc[6]);
        ch.QB.push_back(acc[7]);
    } else {
        if (cpx_) correlate<true, false>(bufI_.data(), bufQ_.data(), blk, tRem, tStep, tD, codeP_.data(), nullptr, remCarr_, carrStep, acc);
        else      correlate<false, false>(bufI_.data(), nullptr, blk, tRem, tStep, tD, codeP_.data(), nullptr, remCarr_, carrStep, acc);
    }
    const float IE = acc[0], QE = acc[1], IP = acc[2], QP = acc[3], IL = acc[4], QL = acc[5];
    const double T = double(blk) / fs_;                  // coherent integration time of this block (s)

    // Record the NCO state the block was correlated with: correlationShape() and the PVT stage use it. The code epoch
    // (code phase 0) lies remCode_ chips, so remCode_ / codeStep samples, before the block start.
    ch.blockStart.push_back(pos_);
    ch.blockSize.push_back(blk);
    ch.codeEpochSample.push_back(double(pos_) - remCode_ / codeStep);
    ch.remCodePhase.push_back(remCode_);
    ch.remCarrPhase.push_back(remCarr_);
    ch.carrFreq.push_back(carrFreq_);
    ch.codeFreq.push_back(codeFreq_);
    ch.adr.push_back(adr_);
    ch.IE.push_back(IE); ch.IP.push_back(IP); ch.IL.push_back(IL);
    ch.QE.push_back(QE); ch.QP.push_back(QP); ch.QL.push_back(QL);

    // advance NCO phases to the start of the next block
    // remCode_ becomes the overshoot past the code epoch (0 to codeStep chips); the accumulated Doppler grows by the
    // carrier frequency offset from the IF times the block length (cycles)
    remCode_ = remCode_ + blk * codeStep - codeLength_;
    remCarr_ = frac(remCarr_ + carrFreq_ * blk / fs_);
    adr_ += (carrFreq_ - ifFreq_) * T;
    pos_ += blk;

    // A block of nothing but zeros is a gap in a live stream (samples lost on the network). The discriminators
    // would read it as a large error and throw the loops out of lock, so hold the NCOs and coast across it.
    const bool gap = IP == 0.0f && QP == 0.0f && IE == 0.0f && IL == 0.0f;

    // ---- carrier loop: Costas PLL with FLL assist during pull-in
    // Costas discriminator e_phi = atan(QP / IP)
    const double ep = gap ? 0.0 : safeAtan(QP, IP);          // rad
    // FLL discriminator: the phase turned between the prompts of two consecutive code periods,
    // e_f = atan(cross / dot) / (2 pi T) Hz. Not on the first period, in a gap, or just after one (no previous prompt).
    double efHz = 0.0;
    if (epoch_ > 0 && !gap && (prevI_ != 0.0f || prevQ_ != 0.0f)) {
        const double cross = double(prevI_) * QP - double(prevQ_) * IP;
        const double dot = double(prevI_) * IP + double(prevQ_) * QP;
        efHz = safeAtan(cross, dot) / (kTwoPi * T);
    }
    prevI_ = IP; prevQ_ = QP;
    // 2nd-order loop filter: v += T (wn^2 e_phi + w0f 2 pi e_f), f = f0 + (v + 2 zeta wn e_phi) / 2 pi, where the FLL
    // term only counts during pull-in. The integrator carrInteg_ is in rad/s.
    const bool fllOn = epoch_ < fllUntil_;
    carrInteg_ += T * (wnp_ * wnp_ * ep + (fllOn ? w0f_ * kTwoPi * efHz : 0.0));
    const double ncoHz = (carrInteg_ + 2.0 * zp_ * wnp_ * ep) / kTwoPi;
    carrFreq_ = carrBase_ + ncoHz;

    // ---- code loop: normalised early-minus-late envelope DLL
    // e_tau = gain (|E| - |L|) / (|E| + |L|) chips, then a 2nd-order loop filter giving chips/s
    const double E = std::hypot(double(IE), double(QE));
    const double Lm = std::hypot(double(IL), double(QL));
    const double ed = (E + Lm) > 0 ? dllGain_ * (E - Lm) / (E + Lm) : 0.0;  // chips
    codeInteg_ += T * wnd_ * wnd_ * ed;
    const double codeNco = codeInteg_ + 2.0 * zd_ * wnd_ * ed;              // chips/s
    // Carrier aiding: code Doppler = carrier Doppler / carrier cycles per chip, with the sign of the IF Doppler
    const double aid = aiding_ ? dopSign_ * (carrFreq_ - aidRef_) / carrToCode_ : 0.0;
    codeFreq_ = chipRate_ + codeNco + aid;

    // ---- BOC(1,1) side peaks. The correlation has smaller peaks half a chip either side of the true one, and the
    // discriminator holds on those too, 0.5 + d/2 chips off. There the correlator nearer the true peak beats the
    // prompt, which never lasts on the true peak, so a sustained win moves the code across ("bump jumping").
    if (gal_ && !gap) {
        constexpr int kBumpEpochs = 30;                      // 120 ms
        const double P = std::hypot(double(IP), double(QP));
        const double Ve = std::hypot(double(acc[8]), double(acc[9]));
        const double Vl = std::hypot(double(acc[10]), double(acc[11]));
        // Each counter rises while its correlator beats both the prompt and the other one, and decays otherwise
        bumpEarly_ = Ve > P && Ve > Vl ? bumpEarly_ + 1 : std::max(0, bumpEarly_ - 1);
        bumpLate_ = Vl > P && Vl > Ve ? bumpLate_ + 1 : std::max(0, bumpLate_ - 1);
        if (bumpEarly_ >= kBumpEpochs || bumpLate_ >= kBumpEpochs) {
            // Jump half a chip towards the winner: a larger code phase advances the replica (early)
            remCode_ += bumpEarly_ >= kBumpEpochs ? 0.5 : -0.5;
            bumpEarly_ = bumpLate_ = 0;
            ++ch.sidePeakJumps;
        }
    }

    ch.pllDisc.push_back(float(ep));
    ch.fllDisc.push_back(float(efHz));
    ch.dllDisc.push_back(float(ed));
    ch.carrNco.push_back(float(ncoHz));
    ch.codeNco.push_back(float(codeNco));

    // ---- C/N0 (M2M4 moment method) and phase lock indicator
    // The prompt powers P = I^2 + Q^2 of the last cn0Win_ code periods sit in a ring. Every 20 code periods, once the
    // ring is full: M2 = mean(P), M4 = mean(P^2), signal power Ps = sqrt(2 M2^2 - M4), noise power Pn = M2 - Ps, and
    // C/N0 = Ps / (Pn T). Between updates the last value is held.
    const double p = double(IP) * IP + double(QP) * QP;
    pwr_[size_t(epoch_ % cn0Win_)] = p;
    if (epoch_ + 1 >= cn0Win_ && (epoch_ + 1) % 20 == 0) {
        double m2 = 0, m4 = 0;
        for (double v : pwr_) { m2 += v; m4 += v * v; }
        m2 /= cn0Win_; m4 /= cn0Win_;
        const double pd = std::sqrt(std::max(0.0, 2.0 * m2 * m2 - m4));
        const double pn = m2 - pd;
        // No noise left in the estimate means a very strong signal (shown as 60 dB-Hz); no signal, 0 dB-Hz
        if (pd > 0 && pn > 0) cn0_ = float(10.0 * std::log10(pd / (pn * T)) + (gal_ ? 3.01 : 0.0));   // the pilot has half the E1 power
        else if (pd > 0) cn0_ = 60.0f;
        else cn0_ = 0.0f;
    }
    // Phase lock indicator cos(2 dphi) = (I^2 - Q^2) / (I^2 + Q^2), from I^2 and Q^2 low-pass filtered with a
    // coefficient of 0.02 per ms (a time constant of about 50 ms); phase lock is declared above 0.6
    const double a = 0.02 * periodMs_;
    sI2_ = (1 - a) * sI2_ + a * double(IP) * IP;
    sQ2_ = (1 - a) * sQ2_ + a * double(QP) * QP;
    const float pli = (sI2_ + sQ2_) > 0 ? float((sI2_ - sQ2_) / (sI2_ + sQ2_)) : 0.0f;
    ch.cn0.push_back(cn0_);
    ch.pli.push_back(pli);
    ch.lock.push_back(pli > 0.6f ? 1 : 0);

    // ---- lost carrier. When an oscillator jumps (a HackRF One against an N200 did, by 0.1 ppm every 15 to 40 s),
    // every Doppler ramps by a hundred Hz or more within half a second: far faster than the PLL can follow. It slips,
    // the code loop holds on, and once the ramp is over the carrier lies out of the PLL's reach for good. So phase
    // lock gone for a while after pull-in starts another pull-in, with the FLL.
    // Only once the current pull-in is over, and not when the FLL assist is switched off (fllAssistMs 0)
    if (epoch_ >= fllUntil_ && fllAssistMs_ > 0) {
        unlocked_ = pli < kPullInBelowPli ? unlocked_ + 1 : 0;
        if (unlocked_ * periodMs_ >= kPullInAfterMs) {
            // The FLL assists again for fllAssistMs from the next code period on
            fllUntil_ = epoch_ + 1 + (fllAssistMs_ + periodMs_ - 1) / periodMs_;
            unlocked_ = 0;
            ++ch.carrierPullIns;
        }
    }
    ++epoch_;
    return true;
}

ChannelTracker::State ChannelTracker::state() const
{
    // Every member that step() changes, and the two counters it keeps in the record
    State st;
    st.pos = pos_;
    st.epoch = epoch_;
    st.fllUntil = fllUntil_;
    st.unlocked = unlocked_;
    st.carrFreq = carrFreq_;
    st.codeFreq = codeFreq_;
    st.remCode = remCode_;
    st.remCarr = remCarr_;
    st.carrInteg = carrInteg_;
    st.codeInteg = codeInteg_;
    st.adr = adr_;
    st.sI2 = sI2_;
    st.sQ2 = sQ2_;
    st.prevI = prevI_;
    st.prevQ = prevQ_;
    st.cn0 = cn0_;
    st.bumpEarly = bumpEarly_;
    st.bumpLate = bumpLate_;
    st.pwr = pwr_;
    st.sidePeakJumps = ch_.sidePeakJumps;
    st.carrierPullIns = ch_.carrierPullIns;
    return st;
}

void ChannelTracker::restore(const State& st, int entries)
{
    pos_ = st.pos;
    epoch_ = st.epoch;
    fllUntil_ = st.fllUntil;
    unlocked_ = st.unlocked;
    carrFreq_ = st.carrFreq;
    codeFreq_ = st.codeFreq;
    remCode_ = st.remCode;
    remCarr_ = st.remCarr;
    carrInteg_ = st.carrInteg;
    codeInteg_ = st.codeInteg;
    adr_ = st.adr;
    sI2_ = st.sI2;
    sQ2_ = st.sQ2;
    prevI_ = st.prevI;
    prevQ_ = st.prevQ;
    cn0_ = st.cn0;
    bumpEarly_ = st.bumpEarly;
    bumpLate_ = st.bumpLate;
    pwr_ = st.pwr;
    // The record goes back with the loops: what was tracked after the state is tracked again
    ch_.truncate(entries);
    ch_.sidePeakJumps = st.sidePeakJumps;
    ch_.carrierPullIns = st.carrierPullIns;
}

void Tracking::trackChannel(const SignalSource& src, const ReceiverSettings& s, const AcqResult& acq,
                            qint64 startSample, TrackingChannel& ch,
                            const std::atomic<bool>* cancel, std::atomic<qint64>* msCounter)
{
    QElapsedTimer timer;
    timer.start();
    const double fs = s.samplingFreq;
    const qint64 totalSamples = src.numSamples();
    ChannelTracker tracker(s, acq, startSample, src.isComplex(), ch);
    const int periodMs = ch.periodMs;

    // Whole ms of signal after startSample, less two code periods of margin (with Doppler a block can be longer than
    // nominal), limited to msToProcess when that is set
    int maxMs = int(double(totalSamples - startSample) / (fs / 1000.0)) - 2 * periodMs;
    if (s.msToProcess > 0) maxMs = std::min(maxMs, s.msToProcess);
    maxMs /= periodMs;                                    // from here on "ms" counts code periods
    if (maxMs <= 0) { ch.status = QStringLiteral("No data"); return; }
    ch.reserve(maxMs);

    // Track until the end, a cancel request, or step() runs out of samples. Progress goes to msCounter in ms of
    // signal, every 200 code periods (relaxed atomics: it is only a progress display).
    int reported = 0;
    for (int ms = 0; ms < maxMs; ++ms) {
        if (cancel && cancel->load(std::memory_order_relaxed)) { ch.status = QStringLiteral("Cancelled"); break; }
        if (!tracker.step(src, totalSamples)) break;
        if (msCounter && (ms - reported) >= 200) {
            msCounter->fetch_add((ms - reported) * periodMs, std::memory_order_relaxed);
            reported = ms;
        }
    }
    // The rest of the progress, counted from what was actually tracked
    if (msCounter) msCounter->fetch_add((int(ch.IP.size()) - reported) * periodMs, std::memory_order_relaxed);

    ch.summarise(s);
    // "Cancelled" stays; otherwise the result decides
    if (ch.status.isEmpty()) ch.status = ch.valid ? QStringLiteral("Tracked") : QStringLiteral("Failed");
    ch.elapsedSec = timer.elapsed() / 1000.0;
}

std::vector<CorrShapePoint> Tracking::correlationShape(const SignalSource& src, const ReceiverSettings& s,
                                                       const TrackingChannel& ch, int ms,
                                                       double span, int taps, int avgMs)
{
    std::vector<CorrShapePoint> out;
    if (!ch.valid || ms < 0 || ms >= ch.numMs || taps < 2) return out;
    const double fs = s.samplingFreq;
    // The pilot (or only) code, unpadded: the index is wrapped explicitly below
    const std::vector<int8_t> table = replicaTable(ch.prn, false);
    const int len = int(table.size());
    const double tableScale = double(len) / ch.codeLength;   // table entries per chip
    // Taps evenly spaced from -span to +span chips
    out.resize(taps);
    for (int t = 0; t < taps; ++t) {
        out[t].offset = -span + 2.0 * span * t / (taps - 1);
        out[t].magnitude = out[t].inPhase = out[t].quadrature = 0;
    }
    // Average over avgMs code periods (fewer at the end of the channel)
    const int last = std::min(ch.numMs, ms + std::max(1, avgMs));
    int used = 0;
    std::vector<float> bi, bq, rI, rQ;
    for (int m = ms; m < last; ++m) {
        // Read the same block again (Q comes back as zeros for real input) and wipe off the carrier with the stored
        // NCO state, using exact sine and cosine rather than the table
        const int blk = ch.blockSize[m];
        bi.resize(blk); bq.resize(blk); rI.resize(blk); rQ.resize(blk);
        if (src.read(ch.blockStart[m], blk, rI.data(), rQ.data()) < blk) break;
        const double carrStep = ch.carrFreq[m] / fs;
        for (int i = 0; i < blk; ++i) {
            const double ph = kTwoPi * (ch.remCarrPhase[m] + i * carrStep);
            const double c = std::cos(ph), sn = std::sin(ph);
            bi[i] = float(rI[i] * c + rQ[i] * sn);
            bq[i] = float(rQ[i] * c - rI[i] * sn);
        }
        const double codeStep = ch.codeFreq[m] / fs;
        // Sign of the tracked prompt, so that data bit flips do not cancel I and Q in the average
        const double sgn = ch.IP[m] >= 0 ? 1.0 : -1.0;
        for (int t = 0; t < taps; ++t) {
            // Correlate with the replica shifted by the tap's offset (positive = advanced = early), wrapping the
            // table index into 0..len-1
            double ai = 0, aq = 0;
            for (int i = 0; i < blk; ++i) {
                const double cp = ch.remCodePhase[m] + i * codeStep + out[t].offset;
                int k = int(std::floor(cp * tableScale)) % len;
                if (k < 0) k += len;
                ai += table[k] * bi[i];
                aq += table[k] * bq[i];
            }
            // The magnitude adds non-coherently; I and Q add coherently after sign normalisation
            out[t].magnitude += std::hypot(ai, aq);
            out[t].inPhase += sgn * ai;
            out[t].quadrature += sgn * aq;
        }
        ++used;
    }
    if (used > 0)
        for (auto& p : out) { p.magnitude /= used; p.inPhase /= used; p.quadrature /= used; }
    return out;
}

} // namespace gnss
