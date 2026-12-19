/// @file UhdInput.cpp
/// @brief UhdInput: a USRP through the UHD C API, loaded at run time with QLibrary.
///
/// The program is not built against UHD. It declares the few types and values of the UHD C API it needs (below),
/// loads uhd.dll (libuhd on Linux) when live mode starts, and resolves each uhd_* function by name, so that it builds
/// and runs without UHD and with whichever compiler built UHD. The receive thread reads packets of complex int16
/// samples (sc16) into the ring and uses their time stamps to keep every sample at the index that matches its time:
/// samples the USRP dropped after an overflow are replaced by zeros.
#include "LiveInput.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QLibrary>
#include <QThread>

#include <cmath>
#include <cstdint>
#include <vector>

namespace gnss {

namespace {

// ---------------------------------------------------------------------------
// The part of the UHD C API used here, from uhd/usrp/usrp.h, uhd/types/tune_request.h, tune_result.h, metadata.h and
// uhd/usrp/subdev_spec.h. These layouts are the same from UHD 3.15 up to the current 4.x releases, which is what
// allows a program to use the driver without being built against it.
// ---------------------------------------------------------------------------
/// uhd_error: the result of every UHD C call.
using uhd_error = int;
/// UHD_ERROR_NONE: the call succeeded.
constexpr uhd_error kUhdNoError = 0;

/// uhd_usrp_handle: an open device.
using UsrpHandle = void*;
/// uhd_rx_streamer_handle: a receive stream.
using StreamerHandle = void*;
/// uhd_rx_metadata_handle: what the last receive call reported (errors, time stamp).
using MetadataHandle = void*;
/// uhd_subdev_spec_handle: a subdevice specification.
using SubdevHandle = void*;

/// uhd_stream_mode_t values used here: kStreamStart starts continuous streaming, kStreamStop stops it.
enum { kStreamStart = 97, kStreamStop = 111 };
/// uhd_tune_request_policy_t values used here: kPolicyAuto lets UHD choose the frequency, kPolicyManual uses the
/// one given in the request.
enum { kPolicyAuto = 65, kPolicyManual = 77 };
/// uhd_rx_metadata_error_code_t values used here: kMdNone (no error), kMdTimeout (no packet arrived within the
/// timeout), kMdOverflow (samples were dropped on the way: the next time stamp tells how many).
enum {
    kMdNone = 0x0, kMdTimeout = 0x1, kMdOverflow = 0x8
};

/// uhd_stream_args_t: what a receive stream delivers.
struct StreamArgs
{
    char* cpu_format;         ///< sample format in memory: "sc16", complex int16
    char* otw_format;         ///< sample format over the wire: "sc16"
    char* args;               ///< further stream arguments: none
    size_t* channel_list;     ///< the device channels streamed: channel 0
    int n_channels;           ///< number of entries in channel_list
};

/// uhd_stream_cmd_t: starts or stops a stream.
struct StreamCmd
{
    int stream_mode;              ///< a uhd_stream_mode_t
    size_t num_samps;             ///< samples to stream, for the finite modes; 0 here
    bool stream_now;              ///< act at once rather than at the time below
    int64_t time_spec_full_secs;  ///< when to act, whole seconds of device time
    double time_spec_frac_secs;   ///< and the fraction of a second
};

/// uhd_tune_request_t: how to tune the RF front end (LO) and the digital down-converter (DSP).
struct TuneRequest
{
    double target_freq;       ///< Hz, the frequency wanted at zero frequency in the samples
    int rf_freq_policy;       ///< a uhd_tune_request_policy_t for the LO
    double rf_freq;           ///< Hz, the LO frequency when its policy is manual
    int dsp_freq_policy;      ///< a uhd_tune_request_policy_t for the down-converter
    double dsp_freq;          ///< Hz, the down-converter's shift when its policy is manual
    char* args;               ///< further tuning arguments: none
};

/// uhd_tune_result_t: what the tuning gave, all in Hz. Filled by the tune call but not used here.
struct TuneResult
{
    double clipped_rf_freq;   ///< the target frequency, clipped to the range of the front end
    double target_rf_freq;    ///< the LO frequency aimed at
    double actual_rf_freq;    ///< the LO frequency reached
    double target_dsp_freq;   ///< the down-converter shift aimed at
    double actual_dsp_freq;   ///< the down-converter shift reached
};

} // namespace

/// The UHD C functions used, resolved by name from the loaded library by UhdInput::open(). Each member is the uhd_
/// function named next to it in open(); only get_version_string may be missing.
struct UhdInput::Api
{
    QLibrary lib;                                                                  ///< uhd.dll, once loaded
    uhd_error (*usrp_make)(UsrpHandle*, const char*) = nullptr;                    ///< opens a device by its address
    uhd_error (*usrp_free)(UsrpHandle*) = nullptr;                                 ///< closes a device
    uhd_error (*get_last_error)(char*, size_t) = nullptr;                          ///< the library's last error text
    uhd_error (*usrp_last_error)(UsrpHandle, char*, size_t) = nullptr;             ///< a device's last error text
    uhd_error (*rx_streamer_make)(StreamerHandle*) = nullptr;                      ///< creates a streamer handle
    uhd_error (*rx_streamer_free)(StreamerHandle*) = nullptr;                      ///< frees it
    uhd_error (*rx_metadata_make)(MetadataHandle*) = nullptr;                      ///< creates a metadata handle
    uhd_error (*rx_metadata_free)(MetadataHandle*) = nullptr;                      ///< frees it
    uhd_error (*get_rx_stream)(UsrpHandle, StreamArgs*, StreamerHandle) = nullptr; ///< sets up the receive stream
    uhd_error (*max_num_samps)(StreamerHandle, size_t*) = nullptr;                 ///< samples per packet
    /// receives samples: buffers, samples wanted, metadata, timeout (s), one packet only, samples received
    uhd_error (*rx_recv)(StreamerHandle, void**, size_t, MetadataHandle*, double, bool, size_t*) = nullptr;
    uhd_error (*issue_stream_cmd)(StreamerHandle, const StreamCmd*) = nullptr;     ///< starts or stops streaming
    uhd_error (*set_rx_rate)(UsrpHandle, double, size_t) = nullptr;                ///< asks for a sample rate (Hz)
    uhd_error (*get_rx_rate)(UsrpHandle, size_t, double*) = nullptr;               ///< the sample rate given (Hz)
    uhd_error (*set_rx_freq)(UsrpHandle, TuneRequest*, size_t, TuneResult*) = nullptr;   ///< tunes
    uhd_error (*get_rx_freq)(UsrpHandle, size_t, double*) = nullptr;               ///< the frequency tuned (Hz)
    uhd_error (*set_rx_gain)(UsrpHandle, double, size_t, const char*) = nullptr;   ///< sets the gain (dB)
    uhd_error (*get_rx_gain)(UsrpHandle, size_t, const char*, double*) = nullptr;  ///< the gain set (dB)
    uhd_error (*set_rx_antenna)(UsrpHandle, const char*, size_t) = nullptr;        ///< selects an antenna port
    uhd_error (*set_rx_bandwidth)(UsrpHandle, double, size_t) = nullptr;           ///< sets the analogue filter (Hz)
    uhd_error (*set_clock_source)(UsrpHandle, const char*, size_t) = nullptr;      ///< selects the reference clock
    uhd_error (*set_time_now)(UsrpHandle, int64_t, double, size_t) = nullptr;      ///< sets the device time
    uhd_error (*get_pp_string)(UsrpHandle, char*, size_t) = nullptr;               ///< the device's description
    uhd_error (*set_rx_subdev_spec)(UsrpHandle, SubdevHandle, size_t) = nullptr;   ///< selects the subdevice
    uhd_error (*subdev_spec_make)(SubdevHandle*, const char*) = nullptr;           ///< parses a subdevice spec
    uhd_error (*subdev_spec_free)(SubdevHandle*) = nullptr;                        ///< frees it
    uhd_error (*md_error_code)(MetadataHandle, int*) = nullptr;                    ///< the receive call's error code
    uhd_error (*md_has_time_spec)(MetadataHandle, bool*) = nullptr;                ///< whether it has a time stamp
    uhd_error (*md_time_spec)(MetadataHandle, int64_t*, double*) = nullptr;        ///< the time stamp (s + fraction)
    uhd_error (*get_version_string)(char*, size_t) = nullptr;   ///< UHD's version text (optional)
};

UhdInput::UhdInput(const LiveSettings& s) : cfg_(s), api_(new Api) {}

UhdInput::~UhdInput()
{
    stop();
    closeDevice();
}

QString UhdInput::lastError(int code) const
{
    // The device's own error text when there is a device, else the library's
    char text[1024] = {0};
    if (usrp_ && api_->usrp_last_error) api_->usrp_last_error(usrp_, text, sizeof(text));
    if (!text[0] && api_->get_last_error) api_->get_last_error(text, sizeof(text));
    const QString s = QString::fromLocal8Bit(text).trimmed();
    return s.isEmpty() ? QStringLiteral("UHD error %1").arg(code) : s;
}

/// Loads the UHD library, trying in turn: the configured path, bin/uhd.dll under UHD_PKG_PATH, the usual install
/// folders (Windows), and "uhd" on the system search path. A candidate given as an absolute path is skipped if it
/// does not exist; for one that does, its folder is put first on PATH so that uhd.dll's own dependencies are found.
/// @param lib the QLibrary to load
/// @param configured the path from Settings > Live (LiveSettings::uhdLibrary); empty to skip it
/// @param tried receives one line per candidate that failed to load, with the reason
/// @return true once a candidate has loaded
static bool loadLibrary(QLibrary& lib, const QString& configured, QString* tried)
{
    QStringList candidates;
    if (!configured.isEmpty()) candidates << configured;
    const QByteArray pkg = qgetenv("UHD_PKG_PATH");
    if (!pkg.isEmpty()) candidates << QDir(QString::fromLocal8Bit(pkg)).filePath(QStringLiteral("bin/uhd.dll"));
#ifdef Q_OS_WIN
    candidates << QStringLiteral("C:/Program Files/UHD/bin/uhd.dll") << QStringLiteral("C:/Program Files (x86)/UHD/bin/uhd.dll");
#endif
    candidates << QStringLiteral("uhd");     // the system search path: PATH, or libuhd.so on Linux
    for (const QString& c : candidates) {
        const QFileInfo fi(c);
        if (fi.isAbsolute() && !fi.exists()) continue;
#ifdef Q_OS_WIN
        // uhd.dll's own dependencies sit next to it
        if (fi.isAbsolute())
            qputenv("PATH", QDir::toNativeSeparators(fi.absolutePath()).toLocal8Bit() + ';' + qgetenv("PATH"));
#endif
        lib.setFileName(c);
        if (lib.load()) return true;
        tried->append(QStringLiteral("\n  %1: %2").arg(c, lib.errorString()));
    }
    return false;
}

bool UhdInput::open(QString* error)
{
    // ---- load UHD and resolve every function but the optional version query
    QString tried;
    if (!loadLibrary(api_->lib, cfg_.uhdLibrary, &tried)) {
        if (error)
            *error = QStringLiteral("The UHD driver was not found. Install UHD from https://files.ettus.com/binaries/uhd/ "
                                    "or set the path of uhd.dll in Settings > Live.%1").arg(tried);
        return false;
    }
    QStringList missing;
    const auto get = [&](auto& fn, const char* name) {
        fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(api_->lib.resolve(name));
        if (!fn) missing << QLatin1String(name);
    };
    Api& a = *api_;
    get(a.usrp_make, "uhd_usrp_make");
    get(a.usrp_free, "uhd_usrp_free");
    get(a.get_last_error, "uhd_get_last_error");
    get(a.usrp_last_error, "uhd_usrp_last_error");
    get(a.rx_streamer_make, "uhd_rx_streamer_make");
    get(a.rx_streamer_free, "uhd_rx_streamer_free");
    get(a.rx_metadata_make, "uhd_rx_metadata_make");
    get(a.rx_metadata_free, "uhd_rx_metadata_free");
    get(a.get_rx_stream, "uhd_usrp_get_rx_stream");
    get(a.max_num_samps, "uhd_rx_streamer_max_num_samps");
    get(a.rx_recv, "uhd_rx_streamer_recv");
    get(a.issue_stream_cmd, "uhd_rx_streamer_issue_stream_cmd");
    get(a.set_rx_rate, "uhd_usrp_set_rx_rate");
    get(a.get_rx_rate, "uhd_usrp_get_rx_rate");
    get(a.set_rx_freq, "uhd_usrp_set_rx_freq");
    get(a.get_rx_freq, "uhd_usrp_get_rx_freq");
    get(a.set_rx_gain, "uhd_usrp_set_rx_gain");
    get(a.get_rx_gain, "uhd_usrp_get_rx_gain");
    get(a.set_rx_antenna, "uhd_usrp_set_rx_antenna");
    get(a.set_rx_bandwidth, "uhd_usrp_set_rx_bandwidth");
    get(a.set_clock_source, "uhd_usrp_set_clock_source");
    get(a.set_time_now, "uhd_usrp_set_time_now");
    get(a.get_pp_string, "uhd_usrp_get_pp_string");
    get(a.set_rx_subdev_spec, "uhd_usrp_set_rx_subdev_spec");
    get(a.subdev_spec_make, "uhd_subdev_spec_make");
    get(a.subdev_spec_free, "uhd_subdev_spec_free");
    get(a.md_error_code, "uhd_rx_metadata_error_code");
    get(a.md_has_time_spec, "uhd_rx_metadata_has_time_spec");
    get(a.md_time_spec, "uhd_rx_metadata_time_spec");
    if (!missing.isEmpty()) {
        if (error) *error = QStringLiteral("%1 lacks %2. Is it a UHD 3.15 or later library?").arg(a.lib.fileName(), missing.join(", "));
        return false;
    }
    a.get_version_string = reinterpret_cast<decltype(a.get_version_string)>(a.lib.resolve("uhd_get_version_string"));

    // True if a call succeeded; otherwise puts "what: <UHD's error text>" in *error
    const auto check = [&](uhd_error e, const QString& what) {
        if (e == kUhdNoError) return true;
        if (error) *error = QStringLiteral("%1: %2").arg(what, lastError(e));
        return false;
    };

    // ---- open the device; then the reference clock (only when not the internal one) and the subdevice, if given
    const QByteArray args = cfg_.deviceArgs.toLocal8Bit();
    if (!check(a.usrp_make(&usrp_, args.constData()), QStringLiteral("Opening USRP \"%1\"").arg(cfg_.deviceArgs))) {
        usrp_ = nullptr;
        return false;
    }
    if (!cfg_.clockSource.isEmpty() && cfg_.clockSource != QLatin1String("internal")) {
        if (!check(a.set_clock_source(usrp_, cfg_.clockSource.toLocal8Bit().constData(), 0), QStringLiteral("Selecting the clock source")))
            return false;
    }
    if (!cfg_.subdev.isEmpty()) {
        SubdevHandle spec = nullptr;
        if (!check(a.subdev_spec_make(&spec, cfg_.subdev.toLocal8Bit().constData()), QStringLiteral("Subdevice \"%1\"").arg(cfg_.subdev)))
            return false;
        const uhd_error e = a.set_rx_subdev_spec(usrp_, spec, 0);
        a.subdev_spec_free(&spec);
        if (!check(e, QStringLiteral("Selecting subdevice \"%1\"").arg(cfg_.subdev))) return false;
    }
    // ---- the rate: the device gives the nearest it can (the N200 divides 100 MHz by an integer), so read it back
    if (!check(a.set_rx_rate(usrp_, cfg_.sampleRate, 0), QStringLiteral("Setting the sample rate"))) return false;
    if (!check(a.get_rx_rate(usrp_, 0, &info_.sampleRate), QStringLiteral("Reading the sample rate"))) return false;

    // With an LO offset the digital down-converter moves the band back to the centre, so the samples stay at zero IF
    // (the LO is set by hand to centre + offset, and the down-converter's shift is left to UHD)
    QByteArray tuneArgs("");
    TuneRequest req{};
    req.target_freq = cfg_.centerFreq;
    req.rf_freq_policy = cfg_.loOffset != 0.0 ? kPolicyManual : kPolicyAuto;
    req.rf_freq = cfg_.centerFreq + cfg_.loOffset;
    req.dsp_freq_policy = kPolicyAuto;
    req.dsp_freq = 0;
    req.args = tuneArgs.data();
    TuneResult res{};
    if (!check(a.set_rx_freq(usrp_, &req, 0, &res), QStringLiteral("Tuning"))) return false;
    if (!check(a.get_rx_freq(usrp_, 0, &info_.centerFreq), QStringLiteral("Reading the tuned frequency"))) return false;

    // ---- gain (read back; a failure to read it is not an error), antenna and analogue bandwidth if given, and the
    // device time set to 0 so that the packets' time stamps count from here
    if (!check(a.set_rx_gain(usrp_, cfg_.gainDb, 0, ""), QStringLiteral("Setting the gain"))) return false;
    a.get_rx_gain(usrp_, 0, "", &info_.gainDb);
    if (!cfg_.antenna.isEmpty() && !check(a.set_rx_antenna(usrp_, cfg_.antenna.toLocal8Bit().constData(), 0), QStringLiteral("Selecting antenna \"%1\"").arg(cfg_.antenna)))
        return false;
    if (cfg_.bandwidth > 0 && !check(a.set_rx_bandwidth(usrp_, cfg_.bandwidth, 0), QStringLiteral("Setting the bandwidth"))) return false;
    if (!check(a.set_time_now(usrp_, 0, 0.0, 0), QStringLiteral("Setting the device time"))) return false;

    // ---- the receive stream: complex int16 in memory and over the wire, from channel 0
    if (!check(a.rx_streamer_make(&streamer_), QStringLiteral("Creating the receive streamer"))) return false;
    if (!check(a.rx_metadata_make(&metadata_), QStringLiteral("Creating the metadata"))) return false;
    QByteArray cpu("sc16"), otw("sc16"), sargs("");
    size_t channel = 0;
    StreamArgs sa{cpu.data(), otw.data(), sargs.data(), &channel, 1};
    if (!check(a.get_rx_stream(usrp_, &sa, streamer_), QStringLiteral("Opening the receive stream"))) return false;
    if (!check(a.max_num_samps(streamer_, &maxSamps_), QStringLiteral("Reading the packet size"))) return false;

    // ---- describe it: UHD's version and the device's own description for the log, one line for the display
    char version[128] = {0};
    if (a.get_version_string) a.get_version_string(version, sizeof(version));
    char pp[4096] = {0};
    a.get_pp_string(usrp_, pp, sizeof(pp));
    info_.details = QStringLiteral("UHD %1 (%2)\n%3").arg(QString::fromLatin1(version), a.lib.fileName(), QString::fromLocal8Bit(pp).trimmed());
    info_.description = QStringLiteral("USRP %1, %2 MS/s at %3 MHz, gain %4 dB")
                            .arg(cfg_.deviceArgs).arg(info_.sampleRate / 1e6, 0, 'f', 3)
                            .arg(info_.centerFreq / 1e6, 0, 'f', 6).arg(info_.gainDb, 0, 'f', 1);
    return true;
}

bool UhdInput::start(QString* error)
{
    if (!usrp_ || !ring_) {
        if (error) *error = QStringLiteral("USRP not open");
        return false;
    }
    // Continuous streaming, from now
    StreamCmd cmd{};
    cmd.stream_mode = kStreamStart;
    cmd.num_samps = 0;
    cmd.stream_now = true;
    const uhd_error e = api_->issue_stream_cmd(streamer_, &cmd);
    if (e != kUhdNoError) {
        if (error) *error = QStringLiteral("Starting the stream: %1").arg(lastError(e));
        return false;
    }
    thread_ = QThread::create([this] { run(); });
    thread_->start(QThread::TimeCriticalPriority);    // the network buffers only ride out short delays
    return true;
}

void UhdInput::stop()
{
    stop_ = true;
    if (thread_) {
        // The receive thread notices within one receive timeout (0.5 s); then the device stops streaming
        thread_->wait();
        delete thread_;
        thread_ = nullptr;
        StreamCmd cmd{};
        cmd.stream_mode = kStreamStop;
        cmd.stream_now = true;
        api_->issue_stream_cmd(streamer_, &cmd);
    }
}

void UhdInput::closeDevice()
{
    if (metadata_) api_->rx_metadata_free(&metadata_);
    if (streamer_) api_->rx_streamer_free(&streamer_);
    if (usrp_) api_->usrp_free(&usrp_);
    metadata_ = streamer_ = usrp_ = nullptr;
}

void UhdInput::run()
{
    // Up to 8 packets per receive call
    const size_t chunk = std::max<size_t>(maxSamps_, 1) * 8;
    std::vector<int16_t> buf(chunk * 2);
    void* buffs[1] = {buf.data()};
    const double rate = info_.sampleRate;
    bool haveStart = false;
    double t0 = 0;
    int silent = 0;
    while (!stop_.load()) {
        // Wait at most 0.5 s for samples
        size_t got = 0;
        const uhd_error e = api_->rx_recv(streamer_, buffs, chunk, &metadata_, 0.5, false, &got);
        if (e != kUhdNoError) {
            fail(QStringLiteral("Receiving: %1").arg(lastError(e)));
            return;
        }
        int code = kMdNone;
        api_->md_error_code(metadata_, &code);
        if (code == kMdOverflow) {
            overflows_.fetch_add(1);      // the next packet's time stamp tells how much was lost
        } else if (code == kMdTimeout) {
            if (++silent >= 10) {         // 5 s without a single packet
                fail(QStringLiteral("The USRP stopped sending samples"));
                return;
            }
            continue;
        } else if (code != kMdNone) {
            fail(QStringLiteral("Receive error, metadata code 0x%1").arg(code, 0, 16));
            return;
        }
        if (got == 0) continue;
        silent = 0;

        bool hasTime = false;
        api_->md_has_time_spec(metadata_, &hasTime);
        if (hasTime) {
            // Device time of the first sample received; the first packet's is the stream's time zero
            int64_t full = 0;
            double frac = 0;
            api_->md_time_spec(metadata_, &full, &frac);
            const double t = double(full) + frac;
            if (!haveStart) { t0 = t; haveStart = true; }
            // Keep every sample at the index that matches its time, so a dropped packet does not shift later ones
            const qint64 gap = std::llround((t - t0) * rate) - ring_->head();
            if (gap > 0) {
                ring_->writeZeros(gap);
                lost_.fetch_add(gap);
            }
        }
        ring_->write(buf.data(), qint64(got));
    }
}

} // namespace gnss
