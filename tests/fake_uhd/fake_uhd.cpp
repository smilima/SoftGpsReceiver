/// @file fake_uhd.cpp
/// @brief A stand-in uhd.dll that streams a file, to test the USRP path (UhdInput) without a radio.
///
/// A stand-in for uhd.dll, for testing the USRP path without a radio. It exports the same C API (the structures below
/// are copied from the UHD headers) and streams a complex 16-bit file at its real rate, stamping packets with their
/// time like a device does. It also checks what the receiver asks for, and can simulate lost packets.
///
///     FAKE_UHD_FILE     file of interleaved int16 I/Q
///     FAKE_UHD_RATE     its sample rate in Hz (the rate any request is coerced to)
///     FAKE_UHD_DROP_AT  seconds into the stream: report an overflow and lose samples there (several, comma
///                       separated), as when the computer stops reading for a moment
///     FAKE_UHD_DROP_MS  how much is lost each time
///     FAKE_UHD_BLANK_AT, FAKE_UHD_BLANK_SEC  replace the signal by noise for a while, as with the antenna
///                       disconnected
///     FAKE_UHD_NO_DEVICE  when set, opening the device fails as it does with no USRP on the network
///
/// Only the functions that src/core/UhdInput.cpp resolves are exported: making and freeing the device, the streamer
/// and the metadata; the error strings; rate, frequency, gain, antenna, bandwidth, clock source, time and subdevice
/// settings; the stream command, receiving, and reading the metadata. Requests are printed to standard output with
/// the prefix "FAKE_UHD:" so that a run shows what the receiver asked for; only a cpu format other than sc16 is
/// refused. There is one device, a global: every handle the stand-in returns points to it, and the variables are read
/// once, when the device is made. FAKE_UHD_RATE defaults to 1 MS/s, FAKE_UHD_DROP_MS to 0.
///
/// Built on Windows only, with -DGNSS_BUILD_TESTS=ON, as `<build>/fake_uhd/uhd.dll`, a folder of its own rather than
/// beside the programs. Use it by naming that file as the UHD library: Settings > Live in the GUI,
/// `gnss_cli --usrp --uhd <path>`, or test_gui's third form (see test_gui.cpp, which sets FAKE_UHD_FILE and
/// FAKE_UHD_RATE itself).

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

/// Exports a function from the DLL with C linkage, under its plain UHD name.
#define API extern "C" __declspec(dllexport)

/// Return code of every UHD C function (uhd_error in the UHD headers).
using uhd_error = int;
/// The two uhd_error values used: success, and the runtime error every failure here reports.
enum { UHD_ERROR_NONE = 0, UHD_ERROR_RUNTIME = 41 };

/// uhd_stream_args_t: sample formats in memory (cpu, "sc16" = complex int16) and over the wire (otw), and channels.
typedef struct { char* cpu_format; char* otw_format; char* args; size_t* channel_list; int n_channels; } uhd_stream_args_t;
/// uhd_stream_cmd_t: start ('a', continuous) or stop ('o') streaming, now or at a time.
typedef struct { int stream_mode; size_t num_samps; bool stream_now; int64_t time_spec_full_secs; double time_spec_frac_secs; } uhd_stream_cmd_t;
/// uhd_tune_request_t: the frequency wanted, and how the RF LO and the DSP shift share it ('A' auto, 'M' manual).
typedef struct { double target_freq; int rf_freq_policy; double rf_freq; int dsp_freq_policy; double dsp_freq; char* args; } uhd_tune_request_t;
/// uhd_tune_result_t: the frequencies the device actually tuned.
typedef struct { double clipped_rf_freq; double target_rf_freq; double actual_rf_freq; double target_dsp_freq; double actual_dsp_freq; } uhd_tune_result_t;

namespace {

/// The one simulated device: its settings, the file it streams, and the simulated faults.
struct Device
{
    ///@{
    double rate = 1e6, freq = 0, gain = 0;   ///< sample rate (Hz, from FAKE_UHD_RATE), tuned frequency (Hz), gain (dB)
    ///@}
    ///@{
    std::string antenna, clock;              ///< not used: the requests are only printed
    ///@}
    FILE* file = nullptr;                    ///< FAKE_UHD_FILE, open from uhd_usrp_make() to uhd_usrp_free()
    bool streaming = false;                  ///< set by the stream command; receiving does not check it
    std::chrono::steady_clock::time_point start;   ///< when streaming started: sample n is due at start + n / rate
    long long sent = 0;                 ///< samples consumed from the file, including lost ones
    std::vector<double> dropAt;              ///< stream times of the simulated overflows, s (FAKE_UHD_DROP_AT)
    double dropSec = 0;                      ///< samples lost at each, as a duration, s (FAKE_UHD_DROP_MS)
    size_t nextDrop = 0;                     ///< index of the next overflow in dropAt
    ///@{
    double blankAt = -1, blankSec = 0;       ///< start and length of the noise-only stretch, s (-1: none)
    ///@}
    unsigned noise = 12345;                  ///< state of the noise generator (a linear congruential generator)
};

/// What a receive call reports besides the samples (uhd_rx_metadata_handle in UHD).
struct Metadata
{
    int code = 0;             ///< uhd_rx_metadata_error_code_t: 0 none, 0x1 timeout, 0x8 overflow
    bool hasTime = false;     ///< whether the packet has a time stamp
    int64_t full = 0;         ///< time stamp of the first sample: whole seconds of stream time...
    double frac = 0;          ///< ...and the fraction of a second
};

Device g;                     ///< the device; every device, streamer and subdevice handle points to it
std::string lastError;        ///< text of the last failure, for the error-string functions

/// Records a failure for uhd_get_last_error() and returns the error code.
/// @param what the message
/// @return UHD_ERROR_RUNTIME
uhd_error failure(const std::string& what)
{
    lastError = what;
    return UHD_ERROR_RUNTIME;
}

/// Copies a string into a caller's buffer as the UHD string getters do, cut to fit and always terminated.
/// @param s the string
/// @param out the buffer
/// @param len its size in bytes (0: nothing is written)
/// @return UHD_ERROR_NONE
uhd_error copyString(const std::string& s, char* out, size_t len)
{
    if (len == 0) return UHD_ERROR_NONE;
    std::strncpy(out, s.c_str(), len - 1);
    out[len - 1] = 0;
    return UHD_ERROR_NONE;
}

} // namespace

// ---- error and version strings

/// Copies the text of the last failure (uhd_get_last_error). @return UHD_ERROR_NONE
API uhd_error uhd_get_last_error(char* out, size_t len) { return copyString(lastError, out, len); }
/// Copies the text of the device's last failure; the same text as uhd_get_last_error() here. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_last_error(void*, char* out, size_t len) { return copyString(lastError, out, len); }
/// Copies the version, "fake-1.0", which the receiver shows in its details. @return UHD_ERROR_NONE
API uhd_error uhd_get_version_string(char* out, size_t len) { return copyString("fake-1.0", out, len); }

// ---- the device

/// Opens the device: the file named by FAKE_UHD_FILE, with the settings of the other FAKE_UHD_ variables.
/// @param h receives the device handle
/// @param args the device address string, only printed
/// @return UHD_ERROR_NONE, or UHD_ERROR_RUNTIME when FAKE_UHD_NO_DEVICE is set (with the message UHD gives when no
///         USRP answers), FAKE_UHD_FILE is not set, or the file cannot be opened
API uhd_error uhd_usrp_make(void** h, const char* args)
{
    std::printf("FAKE_UHD: usrp_make args=\"%s\"\n", args);
    if (std::getenv("FAKE_UHD_NO_DEVICE")) return failure("LookupError: KeyError: No devices found for ----->\nDevice Address:\n    addr: 192.168.10.2");
    const char* name = std::getenv("FAKE_UHD_FILE");
    if (!name) return failure("FAKE_UHD_FILE not set");
    g.file = std::fopen(name, "rb");
    if (!g.file) return failure(std::string("cannot open ") + name);
    if (const char* r = std::getenv("FAKE_UHD_RATE")) g.rate = std::atof(r);
    // A comma-separated list of times, each read up to the next comma
    if (const char* d = std::getenv("FAKE_UHD_DROP_AT")) {
        std::string s(d);
        size_t pos = 0;
        while (pos < s.size()) {
            g.dropAt.push_back(std::atof(s.c_str() + pos));
            pos = s.find(',', pos);
            if (pos == std::string::npos) break;
            ++pos;
        }
    }
    if (const char* d = std::getenv("FAKE_UHD_DROP_MS")) g.dropSec = std::atof(d) * 1e-3;
    if (const char* d = std::getenv("FAKE_UHD_BLANK_AT")) g.blankAt = std::atof(d);
    if (const char* d = std::getenv("FAKE_UHD_BLANK_SEC")) g.blankSec = std::atof(d);
    *h = &g;
    return UHD_ERROR_NONE;
}

/// Closes the device's file. The other state (the overflow list included) stays for a later uhd_usrp_make().
/// @param h the handle, set to nullptr
/// @return UHD_ERROR_NONE
API uhd_error uhd_usrp_free(void** h)
{
    if (g.file) std::fclose(g.file);
    g.file = nullptr;
    *h = nullptr;
    return UHD_ERROR_NONE;
}

// ---- settings: requests are printed, and reading back gives what the stand-in really does

/// Prints the requested sample rate; the rate stays FAKE_UHD_RATE, as a device coerces a request to what it offers.
/// @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_rx_rate(void*, double rate, size_t chan)
{
    std::printf("FAKE_UHD: set_rx_rate %.1f chan %zu\n", rate, chan);
    return UHD_ERROR_NONE;
}
/// Returns the sample rate, FAKE_UHD_RATE (Hz), in @p out. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_get_rx_rate(void*, size_t, double* out) { *out = g.rate; return UHD_ERROR_NONE; }

/// Prints a tune request (policies as characters: 'A' auto, 'M' manual) and tunes exactly to its target frequency.
/// @param req the request: target, RF and DSP frequencies (Hz) and policies
/// @param res receives the target as both the target and the actual RF frequency; the other fields are left alone
/// @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_rx_freq(void*, uhd_tune_request_t* req, size_t, uhd_tune_result_t* res)
{
    std::printf("FAKE_UHD: tune target %.1f rf policy %c rf %.1f dsp policy %c args \"%s\"\n", req->target_freq,
                req->rf_freq_policy, req->rf_freq, req->dsp_freq_policy, req->args ? req->args : "(null)");
    g.freq = req->target_freq;
    res->target_rf_freq = res->actual_rf_freq = req->target_freq;
    return UHD_ERROR_NONE;
}
/// Returns the tuned frequency (Hz) in @p out. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_get_rx_freq(void*, size_t, double* out) { *out = g.freq; return UHD_ERROR_NONE; }

/// Prints and keeps the requested gain (dB). @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_rx_gain(void*, double gain, size_t, const char* name)
{
    std::printf("FAKE_UHD: gain %.1f name \"%s\"\n", gain, name);
    g.gain = gain;
    return UHD_ERROR_NONE;
}
/// Returns the gain set (dB) in @p out. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_get_rx_gain(void*, size_t, const char*, double* out) { *out = g.gain; return UHD_ERROR_NONE; }
/// Prints the antenna asked for. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_rx_antenna(void*, const char* a, size_t) { std::printf("FAKE_UHD: antenna %s\n", a); return UHD_ERROR_NONE; }
/// Accepts any analogue bandwidth and ignores it. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_rx_bandwidth(void*, double, size_t) { return UHD_ERROR_NONE; }
/// Prints the clock source asked for. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_clock_source(void*, const char* c, size_t) { std::printf("FAKE_UHD: clock %s\n", c); return UHD_ERROR_NONE; }
/// Accepts the device time and ignores it: the time stamps count from the stream command anyway. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_time_now(void*, int64_t, double, size_t) { return UHD_ERROR_NONE; }
/// Copies a short device description, as the receiver shows it. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_get_pp_string(void*, char* out, size_t len) { return copyString("  Device: Fake USRP2/N200\n  RX dboard: none", out, len); }
/// Accepts the subdevice and ignores it. @return UHD_ERROR_NONE
API uhd_error uhd_usrp_set_rx_subdev_spec(void*, void*, size_t) { return UHD_ERROR_NONE; }
/// Prints the subdevice specification asked for and returns a handle for it. @return UHD_ERROR_NONE
API uhd_error uhd_subdev_spec_make(void** h, const char* m) { std::printf("FAKE_UHD: subdev %s\n", m); *h = &g; return UHD_ERROR_NONE; }
/// Clears a subdevice handle. @return UHD_ERROR_NONE
API uhd_error uhd_subdev_spec_free(void** h) { *h = nullptr; return UHD_ERROR_NONE; }

// ---- streamer and metadata objects

/// Returns a streamer handle (the device itself). @return UHD_ERROR_NONE
API uhd_error uhd_rx_streamer_make(void** h) { *h = &g; return UHD_ERROR_NONE; }
/// Clears a streamer handle. @return UHD_ERROR_NONE
API uhd_error uhd_rx_streamer_free(void** h) { *h = nullptr; return UHD_ERROR_NONE; }
/// Allocates a Metadata, which uhd_rx_streamer_recv() fills. @return UHD_ERROR_NONE
API uhd_error uhd_rx_metadata_make(void** h) { *h = new Metadata; return UHD_ERROR_NONE; }
/// Frees a Metadata and clears its handle. @return UHD_ERROR_NONE
API uhd_error uhd_rx_metadata_free(void** h) { delete static_cast<Metadata*>(*h); *h = nullptr; return UHD_ERROR_NONE; }
/// Returns the last receive's error code (0, 0x1 timeout, 0x8 overflow) in @p out. @return UHD_ERROR_NONE
API uhd_error uhd_rx_metadata_error_code(void* h, int* out) { *out = static_cast<Metadata*>(h)->code; return UHD_ERROR_NONE; }
/// Returns in @p out whether the last receive has a time stamp (true whenever it delivered samples).
/// @return UHD_ERROR_NONE
API uhd_error uhd_rx_metadata_has_time_spec(void* h, bool* out) { *out = static_cast<Metadata*>(h)->hasTime; return UHD_ERROR_NONE; }
/// Returns the time stamp of the last receive's first sample: whole seconds and fraction of stream time.
/// @return UHD_ERROR_NONE
API uhd_error uhd_rx_metadata_time_spec(void* h, int64_t* full, double* frac)
{
    *full = static_cast<Metadata*>(h)->full;
    *frac = static_cast<Metadata*>(h)->frac;
    return UHD_ERROR_NONE;
}

// ---- streaming

/// Prints the stream arguments and accepts them if the samples are to arrive as sc16 (complex int16).
/// @param a the stream arguments; channel_list must hold at least one entry
/// @return UHD_ERROR_NONE, or UHD_ERROR_RUNTIME for another cpu format
API uhd_error uhd_usrp_get_rx_stream(void*, uhd_stream_args_t* a, void*)
{
    std::printf("FAKE_UHD: stream cpu=%s otw=%s args=\"%s\" channels=%d chan0=%zu\n", a->cpu_format, a->otw_format, a->args,
                a->n_channels, a->channel_list[0]);
    if (std::string(a->cpu_format) != "sc16") return failure("expected sc16");
    return UHD_ERROR_NONE;
}
/// Returns the samples per packet, 363, in @p out; UhdInput reads eight packets' worth at a time.
/// @return UHD_ERROR_NONE
API uhd_error uhd_rx_streamer_max_num_samps(void*, size_t* out) { *out = 363; return UHD_ERROR_NONE; }

/// Starts ('a') or stops ('o') the stream. Either restarts the clock: stream time 0 is now, at the file's current
/// position.
/// @param cmd the command; only the mode is used, and it is printed with stream_now
/// @return UHD_ERROR_NONE
API uhd_error uhd_rx_streamer_issue_stream_cmd(void*, const uhd_stream_cmd_t* cmd)
{
    std::printf("FAKE_UHD: stream command '%c' now=%d\n", cmd->stream_mode, cmd->stream_now);
    g.streaming = cmd->stream_mode == 'a';
    g.start = std::chrono::steady_clock::now();
    g.sent = 0;
    return UHD_ERROR_NONE;
}

/// Delivers the next samples of the file once real time has reached them, as a device does.
///
/// In this order: at the next simulated overflow time, waits FAKE_UHD_DROP_MS (the receiver "stopped reading"),
/// skips that much of the file and reports an overflow with no samples; the next packet's time stamp then shows the
/// gap. If the samples asked for are not due within @p timeout, waits the timeout and reports a timeout. Otherwise
/// sleeps until they are due and reads up to @p samps of them. At the end of the file it waits the timeout and
/// reports a timeout every call, as a device that stopped sending. In the blanking window a whole buffer is replaced by
/// noise. Samples delivered carry their stream time (sent / rate) as the time stamp.
/// @param buffs buffs[0] receives @p samps complex int16 samples (4 bytes each) at most
/// @param samps samples wanted
/// @param md the Metadata to fill
/// @param timeout longest wait, s
/// @param got receives the number of samples delivered (0 with an overflow or a timeout)
/// @return UHD_ERROR_NONE: problems are reported in the metadata, as UHD does
API uhd_error uhd_rx_streamer_recv(void*, void** buffs, size_t samps, void** md, double timeout, bool, size_t* got)
{
    Metadata& m = *static_cast<Metadata*>(*md);
    *got = 0;
    m.code = 0;
    m.hasTime = false;
    // Simulated overflow: the time is lost waiting, and the samples it covers are skipped in the file
    const double now = g.sent / g.rate;
    if (g.nextDrop < g.dropAt.size() && now >= g.dropAt[g.nextDrop]) {
        ++g.nextDrop;
        const long long lost = (long long)(g.dropSec * g.rate);
        std::this_thread::sleep_for(std::chrono::duration<double>(g.dropSec));
        _fseeki64(g.file, lost * 4, SEEK_CUR);
        g.sent += lost;
        m.code = 0x8;                      // overflow
        return UHD_ERROR_NONE;
    }
    // The samples of this buffer exist once real time has passed them
    const auto due = g.start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                   std::chrono::duration<double>((g.sent + (long long)samps) / g.rate));
    const auto wait = due - std::chrono::steady_clock::now();
    if (wait > std::chrono::duration<double>(timeout)) {
        std::this_thread::sleep_for(std::chrono::duration<double>(timeout));
        m.code = 0x1;                      // timeout
        return UHD_ERROR_NONE;
    }
    if (wait.count() > 0) std::this_thread::sleep_until(due);
    const size_t n = std::fread(buffs[0], 4, samps, g.file);
    // End of the file: nothing more arrives
    if (n == 0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(timeout));
        m.code = 0x1;
        return UHD_ERROR_NONE;
    }
    // Blanking, judged by the buffer's first sample: uniform noise of -1024 to 1023 counts in I and Q
    const double t = g.sent / g.rate;
    if (g.blankAt >= 0 && t >= g.blankAt && t < g.blankAt + g.blankSec) {
        int16_t* s = static_cast<int16_t*>(buffs[0]);
        for (size_t i = 0; i < 2 * n; ++i) {
            g.noise = g.noise * 1103515245u + 12345u;
            s[i] = int16_t(int((g.noise >> 16) & 0x7FF) - 1024);
        }
    }
    m.hasTime = true;
    m.full = (int64_t)t;
    m.frac = t - (double)m.full;
    g.sent += (long long)n;
    *got = n;
    return UHD_ERROR_NONE;
}
