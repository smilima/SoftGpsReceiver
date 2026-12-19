/// @file GlonassCode.h
/// @brief GLONASS L1OF ranging code generator.
///
/// GLONASS L1OF gives every satellite the same 511-chip code at 0.511 Mchip/s (one 1 ms period) and separates the
/// satellites by carrier frequency. Acquisition searches for this one code around each frequency channel's IF, and
/// Tracking uses it as the replica of GLONASS channels. The function is static, keeps no state and is safe on any
/// thread.

#pragma once

#include <cstdint>
#include <vector>

namespace gnss {

/// GLONASS L1OF ranging code, the same for every satellite (ICD Edition 5.1, section 3.3.2.2)
///
/// A namespace-like class with one static function.
class GlonassCode
{
public:
    /// +1/-1 chips of the 511-chip code: logic 0 -> +1, logic 1 -> -1
    /// @return One code period, kGlonassCodeLength (511) chips of +1 or -1, generated afresh on each call.
    static std::vector<int8_t> chips();
};

} // namespace gnss
