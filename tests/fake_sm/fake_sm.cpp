/// @file fake_sm.cpp
/// @brief A stand-in sm_api.dll that streams a file, to test the Signal Hound SM200 path (SmInput) without the
/// instrument.
///
/// Stands in for sm_api.dll, to test the Signal Hound path without the instrument. It delivers 50 MS/s of 32-bit
/// complex floats in real time, made from a file of complex int8 samples at 10 MS/s by repeating each five times and
/// shifting it.
///
///     FAKE_SM_FILE       the file
///     FAKE_SM_CENTRE_HZ  frequency the file is centred on
///     FAKE_SM_NO_DEVICE  when set, opening fails as it does with nothing connected
///
/// Repeating samples leaves images of the band 10 MHz away, which the splitter's filter has to remove.
///
/// The shift moves the file's band to where it would lie in the SM200's stream: FAKE_SM_CENTRE_HZ less the centre
/// frequency the receiver sets (Settings > Live, or gnss_cli --sm-center). A recording from gen_glonass, for example,
/// is complex int8 at 10 MS/s centred on 1602 MHz. Only the functions that src/core/SmInput.cpp resolves are exported;
/// the settings it makes are accepted and ignored, apart from the centre frequency. The stream runs from the start of
/// the file at smConfigure() and fails at its end.
///
/// Built on Windows only, with -DGNSS_BUILD_TESTS=ON, as `<build>/fake_sm/sm_api.dll`. Use it by naming that file as
/// the SM API library, for example `gnss_cli --sm --sm-dll <path>`, with FAKE_SM_FILE and FAKE_SM_CENTRE_HZ set. No
/// test program runs it.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>

/// Exports a function from the DLL with C linkage, under its plain SM API name.
#define API extern "C" __declspec(dllexport)

namespace {

constexpr double kRate = 50e6;     ///< output sample rate, complex samples per second (the SM200's native I/Q rate)
constexpr double kScale = 1e-6;    ///< file counts to square root of milliwatts: -120 dBm per count
std::FILE* g_file = nullptr;       ///< FAKE_SM_FILE, open from smOpenDevice() to smCloseDevice()
/// g_center: centre frequency the receiver set, Hz. g_shift: frequency shift applied to the file, Hz,
/// FAKE_SM_CENTRE_HZ - g_center.
///@{
double g_center = 0, g_shift = 0;
///@}
long long g_sent = 0;              ///< output samples delivered since the device was opened
std::chrono::steady_clock::time_point g_start;   ///< when smConfigure() started the stream

} // namespace

/// Opens the "device": the file named by FAKE_SM_FILE.
/// @param device receives the handle, 0
/// @return 0, or -2 when FAKE_SM_NO_DEVICE is set or the file cannot be opened
API int smOpenDevice(int* device)
{
    if (std::getenv("FAKE_SM_NO_DEVICE")) return -2;
    const char* name = std::getenv("FAKE_SM_FILE");
    if (!name || !(g_file = std::fopen(name, "rb"))) return -2;
    *device = 0;
    g_sent = 0;
    return 0;
}
/// Closes the file. @return 0
API int smCloseDevice(int) { if (g_file) std::fclose(g_file); g_file = nullptr; return 0; }
/// Accepts the reference level and ignores it: the samples are scaled by kScale whatever it is. @return 0
API int smSetRefLevel(int, double) { return 0; }
/// Keeps the I/Q centre frequency (Hz), from which smConfigure() works out the shift. @return 0
API int smSetIQCenterFreq(int, double f) { g_center = f; return 0; }
/// Accepts the base sample rate and ignores it. @return 0
API int smSetIQBaseSampleRate(int, int) { return 0; }
/// Accepts the decimation and ignores it: the rate is always kRate. @return 0
API int smSetIQSampleRate(int, int) { return 0; }
/// Accepts the filter bandwidth and ignores it. @return 0
API int smSetIQBandwidth(int, int, double) { return 0; }
/// Accepts the data type and ignores it: the samples are always 32-bit float pairs. @return 0
API int smSetIQDataType(int, int) { return 0; }
/// Starts the stream: works out the shift from FAKE_SM_CENTRE_HZ (0 when not set) and starts the real-time clock.
/// @return 0
API int smConfigure(int, int)
{
    const char* c = std::getenv("FAKE_SM_CENTRE_HZ");
    g_shift = (c ? std::atof(c) : 0.0) - g_center;
    g_start = std::chrono::steady_clock::now();
    return 0;
}
/// Returns the stream's sample rate (50 MS/s) and bandwidth (41.5 MHz), in Hz. @return 0
API int smGetIQParameters(int, double* rate, double* bw) { *rate = kRate; *bw = 41.5e6; return 0; }
/// Returns the text of an error: "Unable to open device", whatever the status.
API const char* smGetErrorString(int) { return "Unable to open device"; }

/// Delivers the next block of the stream once real time has reached its end.
///
/// Each complex int8 sample of the file is held for five output samples (10 MS/s becomes 50 MS/s), scaled by kScale
/// and turned by the shift with a rotating phasor, which is computed afresh at the start of each call so its rounding
/// error does not build up.
/// @param buf receives @p n interleaved complex 32-bit floats (I, Q), in square root of milliwatts
/// @param n complex samples wanted
/// @param ns if given, receives the block's time stamp: ns of stream time from the first sample, not since the epoch
/// @param loss if given, set to 0: nothing is lost
/// @param remaining if given, set to 0
/// @return 0, or -3 at the end of the file (the block is then incomplete)
/// @note The trigger buffer and purge arguments are ignored.
API int smGetIQ(int, void* buf, int n, double*, int, int64_t* ns, int, int* loss, int* remaining)
{
    // The block exists once real time has passed its last sample
    std::this_thread::sleep_until(g_start + std::chrono::nanoseconds((long long)((g_sent + n) / kRate * 1e9)));
    float* out = static_cast<float*>(buf);
    // The file sample being repeated; kept between calls, as a block need not end on a multiple of five
    static int8_t held[2];
    // Phase step per output sample (rad), and the phasor at the first sample of the block
    const double w = 2 * 3.14159265358979323846 * g_shift / kRate;
    double c = std::cos(w * double(g_sent)), s = std::sin(w * double(g_sent));
    const double cd = std::cos(w), sd = std::sin(w);
    for (int i = 0; i < n; ++i) {
        // A new file sample every fifth output sample, counted over the whole stream
        if ((g_sent + i) % 5 == 0 && std::fread(held, 1, 2, g_file) != 2) return -3;
        const double x = held[0] * kScale, y = held[1] * kScale;
        // (x + jy) times the phasor (c + js), then the phasor advances by one step
        out[2 * i] = float(x * c - y * s);
        out[2 * i + 1] = float(x * s + y * c);
        const double nc = c * cd - s * sd;
        s = c * sd + s * cd;
        c = nc;
    }
    if (ns) *ns = (long long)(g_sent / kRate * 1e9);
    if (loss) *loss = 0;
    if (remaining) *remaining = 0;
    g_sent += n;
    return 0;
}
