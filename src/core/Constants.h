/// @file Constants.h
/// @brief Physical constants, signal parameters and satellite-id helpers shared by the whole receiver.
///
/// Holds the values fixed by the interface control documents: the speed of light, the WGS-84 earth parameters, the
/// GPS L1 C/A carrier and code, GPS week arithmetic, and the Galileo E1 and GLONASS L1OF equivalents.
///
/// It also defines the receiver's single integer satellite id, used for all three systems wherever a satellite is
/// named (acquisition results, tracking channels, navigation data, the GUI tables):
///
/// - GPS: the PRN, 1..32.
/// - Galileo: 100 + SVID, 101..136 (E01 = 101).
/// - GLONASS: 200 + frequency channel + 8, so channels -7..+6 become 201..214.
///
/// Header only, with no dependencies; included throughout src/core and src/gui, directly or through Settings.h.

#pragma once

namespace gnss {

constexpr double kSpeedOfLight   = 299792458.0;          ///< Speed of light in vacuum (m/s), the exact SI value
/// Value of pi mandated by IS-GPS-200 (20.3.3.4.3) for the ephemeris and almanac algorithms. Converts the
/// semicircles of the navigation messages to radians, so that results match the satellite's own computation.
constexpr double kGpsPi          = 3.1415926535898;
constexpr double kPi             = 3.14159265358979323846;   ///< Pi to full double precision, for signal processing
constexpr double kTwoPi          = 2.0 * kPi;            ///< 2 pi (rad per cycle)
/// WGS-84 earth gravitational constant GM (m^3/s^2), the GPS value of IS-GPS-200 Table 20-IV.
constexpr double kMu             = 3.986005e14;
/// WGS-84 earth rotation rate (rad/s), IS-GPS-200 Table 20-IV. Used for the ephemeris and the Sagnac correction.
constexpr double kOmegaEDot      = 7.2921151467e-5;
/// Relativistic clock correction constant F = -2 sqrt(mu) / c^2 (s/m^1/2), IS-GPS-200 20.3.3.3.3.1. The satellite
/// clock correction adds F e sqrt(A) sin(E).
constexpr double kRelF           = -4.442807633e-10;
constexpr double kL1Freq         = 1575.42e6;            ///< L1 carrier (Hz), 154 x 10.23 MHz; also Galileo E1
constexpr double kL1Wavelength   = kSpeedOfLight / kL1Freq;   ///< L1 carrier wavelength (m), about 0.1903 m
constexpr double kCaChipRate     = 1.023e6;              ///< C/A code chip rate (chips/s); also the E1 code rate
constexpr int    kCaCodeLength   = 1023;                 ///< C/A code length (chips), one 1 ms code period
/// L1 carrier cycles per C/A chip (1575.42 MHz / 1.023 MHz). Also the ratio of carrier Doppler to code Doppler:
/// the acquisition page divides a Doppler by it to show the code Doppler (chips/s).
constexpr double kCarrierToCode  = 1540.0;
constexpr double kWgs84A         = 6378137.0;            ///< WGS-84 ellipsoid semi-major axis (m)
constexpr double kWgs84F         = 1.0 / 298.257223563;  ///< WGS-84 ellipsoid flattening (dimensionless)
constexpr int    kSecondsPerWeek = 604800;               ///< Seconds in a GPS week
constexpr int    kHalfWeek       = 302400;               ///< Half a GPS week (s)
constexpr int    kBitsPerSubframe = 300;                 ///< GPS LNAV subframe: 10 words of 30 bits, 6 s
constexpr int    kMsPerBit       = 20;                   ///< GPS LNAV bit length (ms) at 50 bit/s: 20 code periods

// Galileo E1 Open Service (OS SIS ICD Issue 2.1)
constexpr double kMuGal          = 3.986004418e14;       ///< Galileo geocentric gravitational constant (m^3/s^2)
constexpr double kRelFGal        = -4.442807309e-10;     ///< Galileo relativistic constant F (s/m^1/2)
constexpr int    kE1CodeLength   = 4092;                 ///< E1-B/E1-C primary code chips, also 1.023 Mchip/s
constexpr int    kE1CodeMs       = 4;                    ///< E1 primary code period (ms)
/// Symbols in one 1 s I/NAV page part (even or odd) at 250 symbols/s: the 10-symbol synchronisation pattern and
/// 240 encoded symbols.
constexpr int    kInavPartSymbols = 250;

// Satellite ids: a GPS satellite keeps its PRN, a Galileo satellite is 100 + SVID (E01 = 101).
constexpr int    kGalileoIdBase  = 100;                  ///< Added to a Galileo SVID to form its satellite id
constexpr int    kGalileoMaxSv   = 36;                   ///< SVIDs with assigned codes (1..36)

// GLONASS L1OF shares one code and separates satellites by frequency, so a GLONASS id is 200 + channel + 8: the
// frequency channels -7..+6 become 201..214. Satellites on opposite sides of the Earth share a channel.
constexpr int    kGlonassIdBase  = 200;                  ///< Base of the GLONASS satellite ids (see glonassId())
/// @var kGlonassMinChannel
/// Lowest GLONASS L1OF frequency channel number in use (-7).
/// @var kGlonassMaxChannel
/// Highest GLONASS L1OF frequency channel number in use (+6).
constexpr int    kGlonassMinChannel = -7, kGlonassMaxChannel = 6;
constexpr int    kGlonassCodeLength = 511;               ///< GLONASS L1OF code length (chips), one 1 ms period
constexpr double kGlonassChipRate = 0.511e6;             ///< GLONASS L1OF chip rate (chips/s)
constexpr double kGlonassL1Base  = 1602.0e6;             ///< GLONASS L1 carrier of frequency channel 0 (Hz)
constexpr double kGlonassL1Step  = 0.5625e6;             ///< GLONASS L1 spacing between frequency channels (Hz)

/// Returns whether a satellite id belongs to GLONASS (above 200).
/// @param id Satellite id.
/// @return True for a GLONASS id (201..214 in use).
constexpr bool isGlonass(int id) { return id > kGlonassIdBase; }
/// Returns whether a satellite id belongs to Galileo (101..200).
/// @param id Satellite id.
/// @return True for a Galileo id (101..136 in use).
constexpr bool isGalileo(int id) { return id > kGalileoIdBase && id <= kGlonassIdBase; }
/// Returns the satellite id of a GLONASS frequency channel (-7..+6 gives 201..214).
/// @param channel Frequency channel number, -7..+6.
/// @return The satellite id, 200 + channel + 8.
constexpr int glonassId(int channel) { return kGlonassIdBase + channel + 8; }
/// Returns the GLONASS frequency channel of a satellite id; the inverse of glonassId().
/// @param id GLONASS satellite id (201..214).
/// @return The frequency channel number, -7..+6.
constexpr int glonassChannel(int id) { return id - kGlonassIdBase - 8; }
/// Returns the L1 carrier frequency (Hz) of a GLONASS frequency channel: 1602 MHz + channel x 562.5 kHz.
/// @param channel Frequency channel number, -7..+6.
/// @return Carrier frequency (Hz).
constexpr double glonassFreq(int channel) { return kGlonassL1Base + channel * kGlonassL1Step; }
/// Returns the number of a satellite within its own system: the PRN for GPS, the SVID for Galileo, and the frequency
/// channel (-7..+6, not a slot number) for GLONASS.
/// @param id Satellite id of any system.
/// @return PRN, SVID or frequency channel.
constexpr int svidOf(int id) { return isGlonass(id) ? glonassChannel(id) : isGalileo(id) ? id - kGalileoIdBase : id; }

} // namespace gnss
