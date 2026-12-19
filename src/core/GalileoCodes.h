/// @file GalileoCodes.h
/// @brief Galileo E1-B and E1-C primary ranging codes and their BOC(1,1) replicas.
///
/// The E1 codes are memory codes, not the output of a shift register, so they come from the tables of the Galileo
/// OS SIS ICD (Annex C), stored in GalileoCodes.cpp. Acquisition correlates against the BOC(1,1) replicas of both
/// components, and Tracking builds its E1-C (pilot) and E1-B (data) replicas from them. Only the 4 ms primary codes
/// live here: the 25-chip secondary code that the E1-C pilot also carries is not part of them.
///
/// All functions are static, keep no state and are safe on any thread. Each call decodes the code afresh.

#pragma once

#include <cstdint>
#include <vector>

namespace gnss {

/// Galileo E1 Open Service ranging codes (memory codes, so they come from a table).
///
/// A namespace-like class of static functions.
class GalileoCode
{
public:
    /// Returns the E1-B (data component) primary code of a satellite. +1/-1 chips of the 4092-chip primary codes:
    /// logic 0 -> +1, logic 1 -> -1. SVID 1..36.
    /// @param svid Galileo SVID, 1..36 (kGalileoMaxSv). Not checked: any other value reads outside the table.
    /// @return One 4 ms code period, kE1CodeLength (4092) chips of +1 or -1.
    static std::vector<int8_t> e1b(int svid);
    /// Returns the E1-C (pilot component) primary code of a satellite, in the same form as e1b().
    /// @param svid Galileo SVID, 1..36 (kGalileoMaxSv). Not checked: any other value reads outside the table.
    /// @return One 4 ms code period, kE1CodeLength (4092) chips of +1 or -1.
    static std::vector<int8_t> e1c(int svid);

    /// Sine-phased BOC(1,1) replica with two values per chip: a chip c becomes +c, -c.
    /// @param chips +1/-1 chips, normally from e1b() or e1c().
    /// @return Twice as many half-chip values (8184 for an E1 code), at 2 x 1.023 MHz: the code multiplied by a
    ///         square sub-carrier that is +1 in the first half of each chip and -1 in the second.
    static std::vector<int8_t> boc11(const std::vector<int8_t>& chips);
};

} // namespace gnss
