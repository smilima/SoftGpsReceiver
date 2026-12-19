/// @file GalileoNav.h
/// @brief Galileo E1-B I/NAV decoding: page synchronisation, deinterleaving, Viterbi decoding, CRC and word fields.
///
/// I/NAV as broadcast on E1-B (OS SIS ICD sections 4.1.4 and 4.3): 1 s page parts of 10 sync symbols plus 240
/// interleaved, rate 1/2 convolutionally coded symbols. An even and an odd part together carry one 128-bit word
/// protected by a CRC-24Q.
///
/// The symbol rate equals the E1 code rate (one symbol per 4 ms code period), so there is no bit synchronisation:
/// inav::decodeChannel() reads one symbol per tracking index from the E1-B prompt (TrackingChannel::IB), finds the
/// page parts by their sync pattern, keeps the candidate phase whose words pass the CRC most often, and from the
/// words builds the timing reference (GST time of week) and the ephemeris (words 1 to 5). nav::decodeChannel()
/// forwards Galileo channels here; nav::collectGlobal() reads the system parameters of words 5, 6 and 10 from the
/// result. The building blocks (deinterleave(), viterbi(), crc24q()) are public so that the tests and the signal
/// generator (tests/add_galileo.cpp) can check and invert them.
///
/// All functions keep no state and are safe to call from several threads at once.
#pragma once

#include "NavMessage.h"

namespace gnss {
namespace inav {

// Page part structure (see the file description): 10 sync symbols, then 240 coded symbols carrying 120 bits
constexpr int kSyncSymbols = 10;   ///< sync pattern symbols at the start of each page part (0101100000)
constexpr int kCodedSymbols = 240; ///< coded symbols after the sync pattern in each page part
constexpr int kPartBits = 120;     ///< bits in a page part after decoding (rate 1/2), including the 6 tail bits

/// 30 column x 8 row block deinterleaver
/// Undoes the block interleaver of one page part: received symbol r * 30 + c (row r of 8, column c of 30) becomes
/// coded symbol c * 8 + r.
/// @param in kCodedSymbols received soft symbols, in order of reception
/// @param out kCodedSymbols soft symbols in coded order, ready for viterbi()
void deinterleave(const float* in, float* out);
/// Soft-decision Viterbi decoder (k = 7, G1 = 171o, G2 = 133o with the second branch inverted).
/// Positive soft symbols mean logic 0. Each part starts and ends in the zero state.
/// The path metric is the correlation of the soft symbols with the expected +/-1 code symbols (maximised).
/// @param soft 2 * kPartBits soft symbols in coded order (G1 then G2 for each bit), from deinterleave()
/// @param bits out: kPartBits decoded bits (0 or 1), the last 6 being the tail
void viterbi(const float* soft, uint8_t* bits);
/// CRC-24Q remainder of n bits
/// Generator 0x1864CFB, initial value 0, bits processed MSB first. A message followed by its own CRC gives 0.
/// @param bits the bits, one per byte (0 or 1)
/// @param n number of bits
/// @return the 24-bit remainder
uint32_t crc24q(const uint8_t* bits, int n);

/// Decodes the I/NAV message of one tracked Galileo channel: symbols from the E1-B prompt, page synchronisation
/// chosen by the CRC, the words, the timing reference and the ephemeris.
/// @param trk the tracked channel (Galileo); needs at least 4 page parts (4 s) of data
/// @param s receiver settings (bitSyncStartMs: where decoding starts, in ms)
/// @return the decoded channel; the bit sync fields of NavChannel describe page synchronisation
NavChannel decodeChannel(const TrackingChannel& trk, const ReceiverSettings& s);

// For display: the fields of a word with their scale factors, and what a word type carries
/// Returns the fields of a word, for the Navigation message page. Word types 0 to 6 and 10 are broken down into
/// their fields; other types are shown as one data field. NavFieldDef::s1 is the 1-based position within the
/// 128-bit word. Fields longer than 64 bits get only their bit string.
/// @param w a decoded word
/// @return the fields, word type first
std::vector<DecodedField> decodeFields(const InavWord& w);
/// Returns what a word type carries, e.g. "Ephemeris (1/4)".
/// @param type word type 0..63
/// @return a short description; "Not defined in the OS SIS ICD" for unassigned types
QString wordDescription(int type);

} // namespace inav
} // namespace gnss
