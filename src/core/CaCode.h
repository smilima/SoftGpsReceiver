/// @file CaCode.h
/// @brief GPS L1 C/A Gold code generator and the IS-GPS-200 code phase assignment table.
///
/// Generates the 1023-chip C/A code of PRN 1..32 from the G1 and G2 shift registers, both by the hardware method
/// (two G2 phase-selector taps) and by the equivalent G2 delay, so that the two can be checked against each other
/// and against the first ten chips published in IS-GPS-200 Table 3-Ia. Acquisition and Tracking take their replicas
/// from chips(); the C/A code page (CaCodePage) shows the table, the registers and the correlation properties.
///
/// All functions are static, keep no state and are safe on any thread. Each call generates the code afresh.

#pragma once

#include <cstdint>
#include <vector>

namespace gnss {

/// IS-GPS-200 Table 3-Ia: code phase assignments for the C/A code.
///
/// One row of the table, for one PRN. CaCode::info() returns the rows; they live in a static table in CaCode.cpp.
struct CaCodeInfo
{
    int prn;             ///< PRN number, 1..32
    /// @var tap1
    /// First G2 phase selector tap (a G2 stage, numbered 1..10; the code uses the exclusive-or of two stages).
    /// @var tap2
    /// Second G2 phase selector tap.
    int tap1, tap2;      // G2 phase selector taps (exclusive-or of two G2 stages)
    int g2Delay;         ///< Equivalent G2 delay in chips
    int icdOctal;        ///< First 10 chips in octal, as published in the ICD (first chip in the most significant bit)
};

/// GPS L1 C/A code generator (IS-GPS-200 section 3.3.2.3 and Table 3-Ia).
///
/// A namespace-like class of static functions. Logic chips are 0/1 as the registers produce them; "chips" in the
/// +1/-1 form map logic 0 to +1 and logic 1 to -1, the convention used by every correlator in the receiver.
class CaCode
{
public:
    static constexpr int kMaxPrn = 32;      ///< Highest PRN in the table (PRNs 1..32)

    /// Returns the Table 3-Ia row of a PRN.
    /// @param prn PRN number, 1..kMaxPrn.
    /// @return Reference into a static table, valid for the life of the program.
    /// @note Throws std::out_of_range for a PRN outside 1..kMaxPrn.
    static const CaCodeInfo& info(int prn);

    /// Logic chips (0/1) generated with the G2 phase-selector taps (the hardware method).
    /// @param prn PRN number, 1..kMaxPrn (throws std::out_of_range otherwise).
    /// @return One code period, 1023 logic chips, the first chip first.
    static std::vector<uint8_t> bits(int prn);
    /// Logic chips generated from the G2 delay (the equivalent shifted-sequence method).
    /// @param prn PRN number, 1..kMaxPrn (throws std::out_of_range otherwise).
    /// @return One code period, 1023 logic chips; identical to bits(prn) when the table is right.
    static std::vector<uint8_t> bitsByDelay(int prn);
    /// +1/-1 chips: logic 0 -> +1, logic 1 -> -1.
    /// @param prn PRN number, 1..kMaxPrn (throws std::out_of_range otherwise).
    /// @return One code period, 1023 chips of +1 or -1, from bits().
    static std::vector<int8_t> chips(int prn);

    /// Returns one period (1023 chips) of the G1 register output, G1 = 1 + x^3 + x^10, starting from all ones.
    /// @return 1023 logic chips (0/1).
    static std::vector<uint8_t> g1Sequence();
    /// Returns one period (1023 chips) of the G2 register output, G2 = 1 + x^2 + x^3 + x^6 + x^8 + x^9 + x^10,
    /// starting from all ones.
    /// @return 1023 logic chips (0/1).
    static std::vector<uint8_t> g2Sequence();

    /// Packs the first ten logic chips into an integer, the first chip in the most significant of the ten bits.
    /// Printed in octal, it reads as the "first 10 chips" column of Table 3-Ia.
    /// @param bits Logic chips (0/1); fewer than ten are packed as they are.
    /// @return The packed value (0..1023).
    static int firstTenChipsOctal(const std::vector<uint8_t>& bits);

    /// Periodic (circular) correlation of two +/-1 sequences of equal length.
    /// @param a First sequence.
    /// @param b Second sequence, at least as long as a.
    /// @return r[lag] = sum over i of a[i] * b[(i + lag) mod n] for lag = 0..n-1, n = a.size(). Computed directly,
    ///         in O(n^2).
    static std::vector<int> circularCorrelation(const std::vector<int8_t>& a, const std::vector<int8_t>& b);
};

} // namespace gnss
