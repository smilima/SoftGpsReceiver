/// @file GlonassNav.h
/// @brief GLONASS L1OF navigation message: time mark search, string decoding, Hamming check and the immediate data.
///
/// GLONASS L1OF navigation message (ICD Edition 5.1). A 2 s string is 1.7 s of data followed by a 0.3 s time mark.
/// Its 85 bits, b85 first, go out relative-coded at 50 bit/s, each bit as a Manchester pair of 10 ms symbols. The
/// mark is 30 of those symbols. Strings 1 to 4 of each 30 s frame hold the satellite's own position, velocity and
/// clock.
///
/// glo::decodeChannel() (called through nav::decodeChannel()) finds the time marks in the 1 ms prompt of a tracked
/// GLONASS channel, which gives the symbol timing, reads every string, checks it with its 8 Hamming check bits, and
/// from strings 1 to 5 builds the timing reference (tk, seconds of the day in GLONASS time) and the immediate data
/// (GlonassEphemeris). The encoding side (setHamming(), modulate(), putField(), putSigned(), encodeFrame()) serves
/// the GLONASS signal generator and the tests (tests/gen_glonass.cpp, tests/test_glonass.cpp).
///
/// Bits are addressed by their ICD number, 1..85, where b85 is sent first and b8..b1 are the check bits. A field is
/// given by the number of its top (most significant) bit and its length; signed fields are sign and magnitude, the
/// top bit being the sign. All functions keep no state and are safe to call from several threads at once.
#pragma once

#include "NavMessage.h"

#include <array>

namespace gnss {
namespace glo {

// String structure (see the file description): 85 bits as 170 symbols of 10 ms, then a 30-symbol time mark
constexpr int kStringBits = 85;         ///< bits in a string, b85..b1
constexpr int kStringSymbols = 200;     ///< of 10 ms, including the time mark
using StringBits = std::array<uint8_t, kStringBits + 1>;    ///< indexed by ICD bit number, 1..85 (element 0 unused)

/// True if the 8 check bits b8..b1 agree with the data
/// Every one of the 8 check sums (each over a check bit and a fixed set of data bits) must be 0; a single bit error
/// is detected but not corrected.
/// @param b a received string
/// @return true when the string passes the check
bool hammingOk(const StringBits& b);
/// Sets b8..b1 from the data bits
/// @param b a string whose data bits b85..b9 are set; b8..b1 are overwritten
void setHamming(StringBits& b);
/// The 200 +/-1 symbols of a string. The relative coding starts from state 0 at b85 (always 0), so each string is
/// coded on its own.
/// Each bit, b85 first, becomes the pair (+1, -1) for a coded 0 or (-1, +1) for a coded 1; the 30 time mark symbols
/// follow, '1' as -1.
/// @param b the string, check bits included
/// @return 170 data symbols then 30 time mark symbols, each lasting 10 ms
std::array<int8_t, kStringSymbols> modulate(const StringBits& b);

/// Writes a field whose top bit is ICD bit 'hi'.
/// @param b the string
/// @param hi ICD number of the field's top bit
/// @param len field length (bits)
/// @param value the unsigned value; only its len low bits are written
void putField(StringBits& b, int hi, int len, quint64 value);
/// Writes a signed field. Signed fields are sign and magnitude: bit 'hi' is the sign (1 = negative), the len - 1 bits
/// below it the magnitude.
/// @param b the string
/// @param hi ICD number of the sign bit
/// @param len field length including the sign (bits)
/// @param value the value in the field's units
/// @param lsb value of the least significant bit, in the same units; the magnitude is rounded to whole LSBs
void putSigned(StringBits& b, int hi, int len, double value, double lsb);

/// The strings of one frame for an ephemeris; frameStart is the time of string 1 in seconds of the day
/// Fills strings 1 to 5: string number, tk, the state vector, Bn, tb, gamma_n, tau_n, slot, day number NT and NA,
/// tau_c and N4; other fields are left 0. The check bits are set.
/// @param e the ephemeris to encode (metres, m/s, m/s^2, seconds)
/// @param frameStart start of the frame (seconds of the day); tk can only express whole multiples of 30 s
/// @return strings 1 to 5 (index 0 is string 1)
std::array<StringBits, 5> encodeFrame(const GlonassEphemeris& e, int frameStart);

/// For display: the fields of a string, and what a string number carries. In the definitions s1 is the ICD number of
/// the top bit and l1 the length.
/// Strings 1 to 5 are broken down into their fields; for the others only the idle bit, the string number and the
/// check bits are given.
/// @param s a received string
/// @return the fields, from b85 down, ending with the Hamming check bits
std::vector<DecodedField> decodeFields(const GlonassString& s);
/// Returns what a string number carries, e.g. "Satellite clock, slot and day number".
/// @param number string number m
/// @return a short description; strings 6 to 15 are "Almanac or spare"
QString stringDescription(int number);

/// Decodes the navigation message of one tracked GLONASS channel: time mark search, strings, Hamming check, timing
/// reference and immediate data.
/// @param trk the tracked channel (GLONASS, 1 ms per tracking index); needs at least 4.3 s of data
/// @param s receiver settings (not used)
/// @return the decoded channel; refTow holds seconds of the day in GLONASS time, not a time of week
NavChannel decodeChannel(const TrackingChannel& trk, const ReceiverSettings& s);

} // namespace glo
} // namespace gnss
