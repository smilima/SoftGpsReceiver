/// @file NavMessage.h
/// @brief Navigation message decoding: data structures for all systems and the GPS LNAV decoder.
///
/// The decoding stage turns the prompt correlator outputs of a tracking channel (TrackingChannel) into navigation
/// data. nav::decodeChannel() is the entry point for every channel: it decodes GPS L1 C/A LNAV itself and hands
/// Galileo channels to inav::decodeChannel() (GalileoNav.h) and GLONASS channels to glo::decodeChannel()
/// (GlonassNav.h). All three fill the same NavChannel. For GPS the steps are:
/// 1. bit synchronisation: a histogram of prompt sign changes modulo 20 ms finds the bit edges, and each bit is the
///    sum of 20 prompt values;
/// 2. preamble search: the TLM preamble 10001011 in either polarity, accepted only when the TLM and HOW words pass
///    the parity check of IS-GPS-200 Table 20-XIV and the HOW holds a valid subframe ID;
/// 3. subframe decoding at the dominant preamble phase: parity of every word, the TLM and HOW fields;
/// 4. the timing reference (the transmit time of every code epoch, from the HOW time of week), and the ephemeris from
///    a consistent set of subframes 1, 2 and 3.
///
/// nav::collectGlobal() then gathers what is common to the constellation from all channels (almanac, health,
/// ionosphere and UTC parameters, special message, NMCT, Galileo system parameters) into a GlobalNavData, and
/// nav::mergeGlobal() accumulates it across live-mode updates. nav::decodeFields() and nav::layoutFor() describe every
/// field of a subframe (bit positions, scale factors, units, interpretation) for the Navigation message page; the
/// bit layouts follow IS-GPS-200 Figures 20-1 and 20-2.
///
/// Callers: Receiver::runNavigation (batch, one channel per worker thread) and LiveEngine::publish (live, on a
/// snapshot of the rolling window). The functions keep no state, so channels can be decoded in parallel.
#pragma once

#include "Constants.h"
#include "Settings.h"
#include "Tracking.h"

#include <QString>
#include <QVector>
#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <vector>

namespace gnss {

// ---------------------------------------------------------------------------
// Field layout definitions (IS-GPS-200 Figures 20-1 and 20-2). Bit positions
// are 1-based within the 300-bit subframe, as in the ICD.
// ---------------------------------------------------------------------------
/// How a navigation message field is shown and interpreted (see NavFieldDef). The values:
/// - Number: a number, the raw value times the scale factor, in the field's units;
/// - Semicircle: an angle or angular rate in semicircles, also shown in radians and degrees;
/// - Code: an enumerated code or flag, shown as the raw integer with an interpretation;
/// - Reserved: reserved or unused bits (nav::decodeFields() shows them in hex);
/// - Parity: parity or check bits: GPS word parity (shown in hex), GLONASS Hamming check bits;
/// - Text: one 8-bit ASCII character (GPS special message).
enum class FieldKind { Number, Semicircle, Code, Reserved, Parity, Text };

/// Definition of one field of a navigation message: where its bits are, how to scale them and how to show them.
/// For GPS (nav::layoutFor) bit positions are 1-based within the 300-bit subframe, as in the ICD. A field may be
/// split over two words: the first segment holds the most significant bits. Galileo (inav::decodeFields) gives s1 as
/// the 1-based position within the 128-bit word; GLONASS (glo::decodeFields) gives s1 as the ICD number of the
/// field's top bit.
struct NavFieldDef
{
    QString key;                 ///< short identifier used by the decoders and interpretations (e.g. "toe")
    QString name;                ///< name shown to the user
    ///@{
    int s1 = 0, l1 = 0;          ///< first segment: start bit s1 and length l1 (bits)
    ///@}
    ///@{
    int s2 = 0, l2 = 0;          ///< optional second segment (LSBs): start bit s2 and length l2; l2 = 0 if none
    ///@}
    bool isSigned = false;       ///< true for signed fields (two's complement; sign and magnitude for GLONASS)
    double scale = 1.0;          ///< scale factor (LSB value) in the field's units
    QString scaleText;           ///< the scale factor as shown, e.g. "2^-31"
    QString units;               ///< units after scaling, e.g. "s", "semicircles"
    FieldKind kind = FieldKind::Number;   ///< how the field is shown and interpreted
    /// Returns the length of the field in bits, both segments together.
    /// @return l1 + l2
    int totalBits() const { return l1 + l2; }
};

/// One field of a received message, decoded for display (nav::decodeFields, inav::decodeFields,
/// glo::decodeFields).
struct DecodedField
{
    NavFieldDef def;             ///< the field's definition
    quint64 raw = 0;             ///< unsigned raw bits
    qint64 rawSigned = 0;        ///< two's complement interpretation
    double value = 0;            ///< scaled value in ICD units
    QString bitString;           ///< the raw bits, MSB first; a space separates the two segments of a split field
    QString valueText;           ///< value formatted for display
    QString interpretation;      ///< plain-language meaning, when there is one (empty otherwise)
};

// ---------------------------------------------------------------------------
/// One 30-bit word of a GPS LNAV subframe: 24 data bits and 6 parity bits (IS-GPS-200 Table 20-XIV).
/// Bits are packed MSB first: bit D1 is the most significant.
struct NavWord
{
    uint32_t raw30 = 0;          ///< received bits D1..D30 (after preamble polarity correction)
    uint32_t data24 = 0;         ///< source data bits d1..d24 (after D30* inversion)
    uint8_t parityRx = 0;        ///< received D25..D30
    uint8_t parityCalc = 0;      ///< computed from d1..d24, D29*, D30*
    bool parityOk = false;       ///< parityCalc equals parityRx
    ///@{
    uint8_t d29s = 0, d30s = 0;  ///< last two bits of the previous word (D29*, D30*); 0 when there is none
    ///@}
};

/// One GPS LNAV subframe: 300 bits (6 s) of ten words, starting with the TLM preamble. Holds the bits in their
/// received and decoded forms, the parity result of every word, and the TLM and HOW fields
/// (IS-GPS-200 Figure 20-2). Created by nav::decodeChannel() and kept in NavChannel::subframes.
struct Subframe
{
    int startBit = 0;            ///< index into the channel's bit stream
    int startMs = 0;             ///< tracking ms index of the first bit of the preamble
    bool inverted = false;       ///< PLL 180-degree ambiguity detected via the preamble
    std::array<uint8_t, 300> rxBits{};     ///< D (received, polarity corrected)
    std::array<uint8_t, 300> dataBits{};   ///< d (source bits; parity bits copied as received)
    std::array<float, 300> softBits{};     ///< 20-ms prompt sums of the 300 bits, polarity corrected
    NavWord words[10];                     ///< the ten words, TLM first
    int parityOkCount = 0;                 ///< words passing the parity check (0..10)
    /// Returns true when all ten words pass the parity check.
    /// @return parityOkCount == 10
    bool allParityOk() const { return parityOkCount == 10; }

    int id = 0;                  ///< subframe ID 1..5
    int towCount = 0;            ///< HOW time-of-week count (6 s units, next subframe)
    double towStart = 0;         ///< time of week at the start of this subframe (s)
    /// HOW alert flag (URA may be worse than indicated), HOW anti-spoof flag, and the TLM integrity status flag.
    ///@{
    bool alert = false, antiSpoof = false, isf = false;
    ///@}
    int tlmMessage = 0;          ///< 14-bit TLM message (TLM bits 9..22)
    ///@{
    int dataId = -1, svId = -1;  ///< subframes 4/5: data ID (2 bits) and SV (page) ID (6 bits); -1 otherwise
    ///@}
    /// Page number, 1..25 for subframes 4/5. Derived from the time of week: the count of 30 s frames since the start
    /// of the week, modulo 25, plus 1.
    int page = 0;
    /// The HOW time agrees with the channel's timing reference (also true when the HOW fails parity or the channel
    /// has no timing reference).
    bool towConsistent = true;

    /// Returns len bits of dataBits starting at 1-based subframe bit start1, MSB first.
    /// @param start1 first bit, 1..300 as numbered in the ICD
    /// @param len number of bits (at most 64)
    /// @return the bits as an unsigned number
    quint64 bits(int start1, int len) const;   // from dataBits, 1-based
};

/// One Galileo I/NAV word: the payload of an even and odd page part.
/// 112 bits come from the even part and 16 from the odd part; the word type is in its first 6 bits.
struct InavWord
{
    int startMs = 0;             ///< tracking index of the first sync symbol of the even part
    bool inverted = false;       ///< carrier 180-degree ambiguity, resolved by the sync pattern
    bool crcOk = false;          ///< the page pair passes its CRC-24Q
    int type = -1;               ///< word type (0..63) from the first 6 bits
    bool hasTow = false;         ///< the word carries a time of week (types 5 and 6, and 0 with Time field '10')
    double tow = 0;              ///< GST time of week at startMs (s), when the word carries it
    std::array<uint8_t, 128> bits{};   ///< the 128 word bits, one per element, word type first

    /// Returns len bits starting at 0-based position start, MSB first.
    /// @param start first bit, 0-based as counted from the word type
    /// @param len number of bits (at most 64)
    /// @return the bits as an unsigned number
    quint64 field(int start, int len) const;   // 0-based, as counted from the word type
};

/// The broadcast ephemeris and clock of one satellite: Keplerian elements with harmonic corrections (IS-GPS-200
/// subframes 1 to 3). Filled by the decoders (assembleEphemeris() in NavMessage.cpp and GalileoNav.cpp) and read by
/// the orbit computation (Ephemeris.h). Times are in seconds of the week, angles in radians.
///
/// For Galileo the fields hold the I/NAV equivalents: sf1..sf3 are all set once words 1 to 5 are in, iode2, iode3 and
/// iodc hold IODnav from words 1, 3 and 4, uraIndex the SISA index, tgd BGD(E1,E5b), svHealth 2*E1-BHS + E1-BDVS.
/// For GLONASS only prn, sf1..sf3 (set together once the immediate data is complete) and svHealth (the health flag,
/// the top bit of Bn) are used; the state vector is in GlonassEphemeris.
struct Ephemeris
{
    int prn = 0;                 ///< satellite id
    ///@{
    bool sf1 = false, sf2 = false, sf3 = false;   ///< subframes 1, 2 and 3 received (parity OK)
    ///@}
    /// Index into NavChannel::subframes of the subframe used for 1, 2 and 3 (element 0 unused); -1 if none.
    int sfIndex[4] = {-1, -1, -1, -1};
    // subframe 1
    /// Subframe 1: weekNumber (10-bit GPS week, mod 1024; Galileo: 12-bit GST week), l2Code (codes on L2), uraIndex
    /// (URA index 0..15), svHealth (6-bit SV health), iodc (10-bit issue of data, clock), l2pFlag (L2 P data flag).
    ///@{
    int weekNumber = 0, l2Code = 0, uraIndex = 0, svHealth = 0, iodc = 0, l2pFlag = 0;
    ///@}
    /// Subframe 1: group delay tgd (s), clock reference time toc (s of week), clock polynomial coefficients af2
    /// (s/s^2), af1 (s/s) and af0 (s).
    ///@{
    double tgd = 0, toc = 0, af2 = 0, af1 = 0, af0 = 0;
    ///@}
    // subframe 2 (angles in radians)
    /// Subframe 2: iode2 (issue of data, ephemeris), fitFlag (curve fit interval flag), aodo (age of data offset, s).
    ///@{
    int iode2 = 0, fitFlag = 0, aodo = 0;
    ///@}
    /// Subframe 2: crs (radius sine correction, m), deltaN (mean motion difference, rad/s), m0 (mean anomaly at toe,
    /// rad), cuc (latitude cosine correction, rad), e (eccentricity), cus (latitude sine correction, rad), sqrtA
    /// (square root of the semi-major axis, m^1/2), toe (ephemeris reference time, s of week).
    ///@{
    double crs = 0, deltaN = 0, m0 = 0, cuc = 0, e = 0, cus = 0, sqrtA = 0, toe = 0;
    ///@}
    // subframe 3
    int iode3 = 0;               ///< subframe 3: issue of data, ephemeris (must equal iode2)
    /// Subframe 3: cic (inclination cosine correction, rad), omega0 (longitude of the ascending node at the start of
    /// the week, rad), cis (inclination sine correction, rad), i0 (inclination at toe, rad), crc (radius cosine
    /// correction, m), omega (argument of perigee, rad), omegaDot (rate of right ascension, rad/s), idot (rate of
    /// inclination, rad/s).
    ///@{
    double cic = 0, omega0 = 0, cis = 0, i0 = 0, crc = 0, omega = 0, omegaDot = 0, idot = 0;
    ///@}

    /// Returns true when subframes 1, 2 and 3 have all been received.
    /// @return sf1 && sf2 && sf3
    bool complete() const { return sf1 && sf2 && sf3; }
    /// Returns true when the ephemeris is complete and its issue-of-data values agree: IODE of subframes 2 and 3
    /// equal, and equal to the 8 LSBs of IODC (GPS) or to the IODnav of word 4 (Galileo).
    /// @return true if complete and consistent
    bool consistent() const
    {
        return complete() && iode2 == iode3 && (isGalileo(prn) ? iodc == iode2 : (iodc & 0xFF) == iode2);
    }
};

/// One GPS almanac entry, from subframe 5 pages 1 to 24 (SV 1..24) or subframe 4 pages 2..5 and 7..10 (SV 25..32);
/// IS-GPS-200 Table 20-VI. Angles in radians, times in seconds.
struct AlmanacEntry
{
    bool valid = false;          ///< an entry with all ten words passing parity has been received
    int svId = 0;                ///< satellite the almanac describes (1..32)
    int health = 0;              ///< 8-bit
    /// Eccentricity e, reference time toa (s of week), inclination offset deltaI from 0.30 semicircles (rad), rate of
    /// right ascension omegaDot (rad/s), sqrtA (m^1/2), longitude of the ascending node omega0 (rad), argument of
    /// perigee omega (rad), mean anomaly m0 (rad), clock bias af0 (s) and drift af1 (s/s).
    ///@{
    double e = 0, toa = 0, deltaI = 0, omegaDot = 0, sqrtA = 0, omega0 = 0, omega = 0, m0 = 0, af0 = 0, af1 = 0;
    ///@}
    int sourcePrn = 0;           ///< satellite that transmitted it
    ///@{
    int page = 0, subframe = 0;  ///< page (1..25) and subframe (4 or 5) it came from
    ///@}
};

/// GPS ionospheric (Klobuchar) and UTC parameters from subframe 4 page 18 (IS-GPS-200 Tables 20-IX and 20-X).
struct IonoUtc
{
    bool valid = false;          ///< page 18 has been received with all words passing parity
    int sourcePrn = 0;           ///< satellite that transmitted it
    /// Klobuchar amplitude coefficients alpha0..alpha3 (s, s/semicircle, s/semicircle^2, s/semicircle^3).
    double alpha[4] = {0, 0, 0, 0};
    /// Klobuchar period coefficients beta0..beta3 (s, s/semicircle, s/semicircle^2, s/semicircle^3).
    double beta[4] = {0, 0, 0, 0};
    ///@{
    double A0 = 0, A1 = 0;       ///< GPS to UTC polynomial: bias A0 (s) and drift A1 (s/s)
    ///@}
    /// UTC reference time tot (s), UTC reference week wnt (8 bits), current leap seconds dtls (s), week of the leap
    /// second wnlsf (8 bits), its day number dn, and the leap seconds after it dtlsf (s).
    ///@{
    int tot = 0, wnt = 0, dtls = 0, wnlsf = 0, dn = 0, dtlsf = 0;
    ///@}
};

/// One subframe 4 or 5 page as received, for the list of pages on the Ephemeris page.
struct PageRecord
{
    int prn = 0;                 ///< satellite that transmitted it
    int subframe = 0;            ///< 4 or 5
    int svId = 0;                ///< SV (page) ID, which says what the page holds (IS-GPS-200 Table 20-V)
    int page = 0;                ///< page number 1..25
    double tow = 0;              ///< time of week at the start of the subframe (s)
    bool parityOk = false;       ///< all ten words passed parity
};

/// GLONASS immediate data: a state vector instead of Keplerian elements, in the PZ-90 frame (metres and seconds)
/// From strings 1 to 4 (and 5 for tauC and fourYear) of the L1OF navigation message; filled by glo::decodeChannel().
struct GlonassEphemeris
{
    bool valid = false;          ///< strings 1 to 4 have been decoded
    /// Frequency channel number (-7..+6), slot number n (string 4), and health Bn (3 bits, string 2; the top bit set
    /// means unhealthy).
    ///@{
    int channel = 0, slot = 0, health = 0;
    ///@}
    /// Day number NT within the four-year interval (string 4), and the four-year interval number N4 (string 5).
    ///@{
    int dayNumber = 0, fourYear = 0;
    ///@}
    double tb = 0;               ///< reference time, seconds of the day in GLONASS time
    /// Position (m), velocity (m/s) and lunisolar acceleration (m/s^2) at tb, X, Y and Z in PZ-90.
    ///@{
    double pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0}, acc[3] = {0, 0, 0};
    ///@}
    /// Satellite clock correction relative to GLONASS time tauN (s), relative frequency offset gammaN, and the
    /// GLONASS time scale correction to UTC(SU) tauC (s).
    ///@{
    double tauN = 0, gammaN = 0, tauC = 0;
    ///@}
};

/// One received GLONASS string, whether or not it passed its check. bits is indexed by ICD bit number, 1..85.
struct GlonassString
{
    int startMs = 0;             ///< tracking index (ms) of the first data symbol, just after the time mark
    int number = 0;              ///< string number m (bits 84..81)
    bool hammingOk = false;      ///< the string passes its Hamming check
    bool inverted = false;       ///< the time mark before it was received inverted
    std::array<uint8_t, 86> bits{};   ///< bits by ICD number (element 0 unused)
    double time = -1;            ///< seconds of the day at its start, once known
};

/// The navigation data decoded from one tracking channel, for any system. Created by nav::decodeChannel() (which
/// forwards to inav::decodeChannel() and glo::decodeChannel()); read by the PVT stage and the GUI pages.
///
/// The bit sync fields describe GPS bit synchronisation; for Galileo they describe page synchronisation and for
/// GLONASS the time mark search (see each field). Indices called "Ms" are tracking indices (code periods).
struct NavChannel
{
    int channel = 0;             ///< channel number, as in TrackingChannel
    int prn = 0;                 ///< satellite id

    // bit synchronisation
    /// GPS: number of prompt sign changes found at each ms modulo 20.
    std::array<int, 20> transitionHist{};
    /// First tracking index used (GPS and Galileo: ReceiverSettings::bitSyncStartMs, clamped and for Galileo in code
    /// periods; GLONASS: the time mark phase).
    int bitSyncStartMs = 0;
    /// ms (mod 20) at which bits start. Galileo: page phase (symbol index mod 250); GLONASS: ms (mod 2000) at which
    /// the time marks start.
    int bitOffset = 0;
    /// GPS: fraction of the sign changes in the chosen bin; Galileo: fraction of the sync matches at the chosen phase.
    double bitSyncConfidence = 0;
    bool bitSyncOk = false;          ///< bit (GPS), page (Galileo) or time mark (GLONASS) synchronisation succeeded
    int firstBitMs = 0;              ///< tracking index of the first bit (GPS), symbol (Galileo) or time mark (GLONASS)
    /// 20-ms integrated prompt. Galileo: the E1-B prompt of each symbol; GLONASS: the Manchester-pair difference of
    /// each data bit, string after string.
    std::vector<float> softBits;
    /// As received (unknown polarity): 1 where the soft bit is positive. GPS and Galileo only.
    std::vector<uint8_t> hardBits;
    double bitSnrDb = 0;             ///< bit (or symbol) SNR from the soft bits: mean^2 / variance of |soft| (dB)
    double estimatedBer = 0;         ///< bit error rate expected for BPSK at that SNR: 0.5 erfc(sqrt(SNR / 2))

    // preamble detection
    /// +/-8 correlation of the bit stream with 10001011, one per bit. Galileo: +/-10 correlation with the sync
    /// pattern 0101100000, one per symbol.
    std::vector<int> preambleCorr;
    std::vector<int> preambleMatches;    ///< positions where the correlation is complete (+8/-8, Galileo +10/-10)
    /// GPS: matches whose TLM and HOW pass parity with a valid subframe ID. Galileo: complete matches at the chosen
    /// page phase.
    std::vector<int> preambleVerified;

    std::vector<Subframe> subframes;     ///< GPS: every subframe slot at the verified preamble phase
    std::vector<InavWord> inavWords;     ///< Galileo only; the bit sync fields then describe page sync
    int inavTowErrors = 0;               ///< words whose TOW disagrees with the page count
    /// Decoded data that passes its check proves the channel was really tracking at that moment, which the
    /// lock indicator cannot do at low C/N0. These are the tracking indices of the words of fully parity-checked GPS
    /// subframes, or of I/NAV words passing the CRC. GLONASS: the strings passing the Hamming check. Sorted.
    std::vector<int> verifiedMs;
    int verifySpan = 10000;              ///< how far from one of them a measurement may lie, in tracking indices
    /// Returns true when a verified tracking index lies within verifySpan of ms.
    /// @param ms tracking index (may be fractional)
    /// @return true if a measurement at ms is backed by data that passed its check
    bool verifiedAt(double ms) const
    {
        const auto it = std::lower_bound(verifiedMs.begin(), verifiedMs.end(), int(ms) - verifySpan);
        return it != verifiedMs.end() && *it <= int(ms) + verifySpan;
    }
    Ephemeris eph;                       ///< GPS or Galileo ephemeris (GLONASS: completeness and health only)
    GlonassEphemeris glo;                ///< GLONASS immediate data
    std::vector<GlonassString> gloStrings;   ///< GLONASS: every string received, passing its check or not

    // timing: transmit time of the code epoch at tracking index refMs
    bool timingValid = false;            ///< refMs and refTow are known
    int refMs = 0;                       ///< tracking index of the reference code epoch
    /// Transmit time at refMs (s): GPS time of week, Galileo GST time of week, GLONASS seconds of the day.
    double refTow = 0;
    double epochSec = 1e-3;              ///< duration of one tracking index
    /// Returns the satellite transmit time of the code epoch at tracking index ms, which may be fractional (s).
    /// Exact as long as no code period is lost, since each lasts exactly epochSec of satellite time.
    /// @param ms tracking index; a fraction interpolates between code epochs
    /// @return transmit time (s), in the time scale of refTow; valid only when timingValid
    double txTimeAtMs(double ms) const { return refTow + (ms - refMs) * epochSec; }

    /// Words passing parity, and words decoded (GPS). For Galileo: I/NAV words passing the CRC, and words decoded;
    /// for GLONASS: strings passing the Hamming check, and strings received.
    ///@{
    int parityOkWords = 0, parityTotalWords = 0;
    ///@}
    QString status;                      ///< outcome in words, e.g. "Ephemeris complete"
};

/// Galileo system parameters from I/NAV words 5, 6 and 10
/// Each group is taken from the first word of its type that passes the CRC.
struct GalileoGlobal
{
    int sourcePrn = 0;                   ///< satellite the ionospheric parameters came from
    bool ionoValid = false;              ///< ai0..ai2 are set (word 5)
    ///@{
    double ai0 = 0, ai1 = 0, ai2 = 0;    ///< effective ionisation level coefficients (for NeQuick)
    ///@}
    bool utcValid = false;               ///< the GST-UTC parameters are set (word 6)
    ///@{
    double A0 = 0, A1 = 0;               ///< GST to UTC polynomial: bias A0 (s) and drift A1 (s/s)
    ///@}
    /// Current leap seconds dtLs (s), UTC reference time t0t (s), its week wn0t, week of the leap second wnLsf, its
    /// day number dn, and the leap seconds after it dtLsf (s).
    ///@{
    int dtLs = 0, t0t = 0, wn0t = 0, wnLsf = 0, dn = 0, dtLsf = 0;
    ///@}
    bool ggtoValid = false;              ///< GPS to Galileo time offset
    ///@{
    double a0g = 0, a1g = 0;             ///< GPS to Galileo time offset: bias a0g (s) and drift a1g (s/s)
    ///@}
    ///@{
    int t0g = 0, wn0g = 0;               ///< reference time t0g (s) and week wn0g (6 bits) of the offset
    ///@}
};

/// Navigation data common to the constellation, collected from all channels by nav::collectGlobal(): the GPS
/// almanac, health and configuration summaries, ionospheric and UTC parameters, special message and NMCT, and the
/// Galileo system parameters. Arrays of 33 are indexed by GPS SV number 1..32 (element 0 unused).
struct GlobalNavData
{
    AlmanacEntry almanac[33];            ///< almanac per SV
    bool sf5p25 = false;                 ///< subframe 5 page 25 received
    ///@{
    int p25Toa = 0, p25Wna = 0;          ///< from subframe 5 page 25: almanac reference time (s) and week (mod 256)
    ///@}
    int health6[33];                     ///< 6-bit health per SV: 1..24 from subframe 5 page 25, 25..32 subframe 4
    bool health6Valid[33];               ///< health6 has been received for this SV
    bool sf4p25 = false;                 ///< subframe 4 page 25 received
    int svConfig[33];                    ///< 4-bit A-S flag and SV configuration per SV (subframe 4 page 25)
    bool svConfigValid[33];              ///< svConfig has been received for this SV
    IonoUtc ionoUtc;                     ///< ionospheric and UTC parameters (subframe 4 page 18)
    QString specialMessage;              ///< 22-character special message (subframe 4 page 17)
    int specialMessagePrn = 0;           ///< satellite that transmitted the special message
    std::map<int, std::vector<int>> nmct;   ///< prn -> [AI, ERD1..ERD30]
    std::vector<PageRecord> pages;           ///< every subframe 4 and 5 page received
    int weekNumber = -1;                     ///< 10-bit week from subframe 1
    GalileoGlobal galileo;                   ///< Galileo system parameters

    /// Clears the arrays that have no member initialisers (health6, svConfig and their valid flags).
    GlobalNavData();
};

namespace nav {

/// Returns the field layout of a GPS LNAV subframe: the TLM and HOW fields, the fields of the subframe (for
/// subframes 4 and 5 those of the page that svId selects), and the parity bits of every word.
/// @param subframeId subframe ID 1..5; anything else gives the header and parity only, the rest marked unknown
/// @param svId SV (page) ID for subframes 4 and 5 (IS-GPS-200 Table 20-V); ignored otherwise
/// @return the fields in order of their first bit, within each part
std::vector<NavFieldDef> layoutFor(int subframeId, int svId);
/// Decodes every field of a subframe for display: raw bits, scaled value and interpretation.
/// @param sf a decoded subframe; its id and svId select the layout
/// @return one entry per field of layoutFor(sf.id, sf.svId)
std::vector<DecodedField> decodeFields(const Subframe& sf);
/// Returns what a subframe 4 or 5 page holds, given its SV (page) ID.
/// @param subframeId 4 or 5 (any other gives an empty string)
/// @param svId SV (page) ID from word 3
/// @return a description such as "Page 18: ionospheric and UTC parameters"
QString pageDescription(int subframeId, int svId);

// textual interpretations
/// Returns the URA range of a URA index, e.g. "2.40 - 3.40 m".
/// @param index URA index 0..15 (clamped)
/// @return the range as text
QString uraText(int index);
/// Returns the nominal URA of a URA index (m): 2^(1 + N/2) up to N = 6, 2^(N - 2) above (N = 15 gives 6144).
/// @param index URA index 0..15 (clamped)
/// @return nominal URA (m)
double uraNominalMeters(int index);
/// Returns the meaning of a 5-bit signal component health code (IS-GPS-200 Table 20-VIII).
/// @param code5 health code; only the 5 LSBs are used
/// @return the meaning, e.g. "All signals OK"
QString signalHealthText(int code5);
/// Returns the meaning of a 3-bit NAV data health indication (IS-GPS-200 Table 20-VII).
/// @param code3 health indication; only the 3 LSBs are used
/// @return the meaning, e.g. "All data OK"
QString navDataHealthText(int code3);
/// Returns the meaning of a 6-bit SV health word (subframe 1, subframe 4/5 page 25): the MSB summarises the NAV data,
/// the 5 LSBs are a signal component code.
/// @param h 6-bit health
/// @return NAV data summary and signal health in words
QString health6Text(int h);
/// Returns the meaning of an 8-bit almanac SV health word: 3 bits NAV data health, 5 bits signal component health.
/// @param h 8-bit health
/// @return NAV data and signal health in words
QString health8Text(int h);
/// Returns the meaning of the 2-bit "codes on L2" field of subframe 1.
/// @param c field value; only the 2 LSBs are used
/// @return "P code ON", "C/A code ON" or "Reserved / invalid"
QString l2CodeText(int c);
/// Returns the meaning of a 4-bit A-S flag and SV configuration code (subframe 4 page 25): A-S on or off, and the
/// satellite block.
/// @param c4 4-bit code: MSB the A-S flag, 3 LSBs the configuration
/// @return e.g. "A-S ON; Block IIF (M-code, L2C, L5)"
QString svConfigText(int c4);
/// Formats a time of week as day and time, e.g. "Tue 13:45:07.250".
/// @param tow time of week (s); wrapped into 0..604800
/// @return day of week and time of day
QString towText(double tow);

// parity per IS-GPS-200 Table 20-XIV; D points to 30 received bits
/// Computes the six parity bits of one word, and the source data bits d1..d24 (D1..D24 inverted when D30* is 1).
/// @param D 30 received bits D1..D30, one per byte (0 or 1)
/// @param d29s bit D29 of the previous word (D29*)
/// @param d30s bit D30 of the previous word (D30*)
/// @param dataOut24 if not null, receives d1..d24, one per byte
/// @return the computed D25..D30, D25 in bit 5; compare with the received D25..D30
uint8_t computeParity(const uint8_t* D, int d29s, int d30s, uint8_t* dataOut24);

/// Decodes the navigation message of one tracked channel: bit synchronisation, preamble search, subframes, timing
/// and ephemeris for GPS; Galileo and GLONASS channels are forwarded to inav::decodeChannel() and
/// glo::decodeChannel().
/// @param trk the tracked channel; GPS needs at least 2000 entries (2 s)
/// @param s receiver settings (bitSyncStartMs: where bit synchronisation starts, in ms)
/// @return the decoded channel; status says how far decoding got
/// @note Pure function: safe to call for different channels on different threads.
NavChannel decodeChannel(const TrackingChannel& trk, const ReceiverSettings& s);
/// Collects the constellation-wide data from all decoded channels: GPS almanac, health, configuration, ionosphere
/// and UTC, special message, NMCT and page list from subframes 4 and 5 that pass parity, the GPS week, and the
/// Galileo system parameters.
/// @param channels the decoded channels
/// @param g out: reset, then filled. Where several GPS subframes carry the same item the last one decoded wins,
///        except the week number, which comes from the first channel with subframe 1; for Galileo the first word
///        found wins.
void collectGlobal(const std::vector<NavChannel>& channels, GlobalNavData& g);
/// Adds what 'fresh' holds to 'total', which keeps everything older. Live mode decodes a rolling window, and pages
/// such as the ionospheric parameters come round only every 12.5 minutes.
/// @param fresh data collected from the latest window
/// @param total the running total; its page list skips pages already held (same satellite, subframe and time) and
///        keeps the last 2000 added
void mergeGlobal(const GlobalNavData& fresh, GlobalNavData& total);

} // namespace nav
} // namespace gnss
