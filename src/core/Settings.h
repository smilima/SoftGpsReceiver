/// @file Settings.h
/// @brief Every parameter of the receiver: input format, acquisition, tracking, navigation and live mode.
///
/// ReceiverSettings is a plain value type copied freely: the batch Receiver holds one (Receiver::settings), the
/// settings dialog edits a copy, LiveEngine takes a copy when a live run starts, and every stage reads the copy it was
/// given. ReceiverSettings::parseFileName() reads the sampling rate, IF and sample format from a recording's name;
/// ReceiverSettings::save() and load() keep the processing and live parameters in QSettings between sessions (the
/// input-file parameters are not stored).
///
/// Also here: the enums for sample format, Doppler sign, constellations and live source, and satName(), the display
/// name of a satellite id.
#pragma once

#include "Constants.h"

#include <QString>
#include <QVector>

class QSettings;

namespace gnss {

/// Layout of the samples in a recording.
///
/// - Int8Real: signed 8-bit real samples.
/// - UInt8Real: unsigned 8-bit real samples, offset binary (read as value - 127.5).
/// - Int16Real: signed 16-bit real samples, little endian.
/// - Int8IQ: signed 8-bit complex samples, I and Q interleaved.
/// - Int16IQ: signed 16-bit complex samples, I and Q interleaved; also the format of the radio and GPSSim streams.
/// - Packed2Real: 2-bit real samples, four per byte with the first sample in the low bits,
///   two's complement adjusted (00 = +1, 01 = +3, 10 = -3, 11 = -1).
enum class SampleFormat { Int8Real = 0, UInt8Real, Int16Real, Int8IQ, Int16IQ, Packed2Real };
/// Returns a readable name of a sample format for the log and the Overview page, e.g. "int8 real".
/// @param f The format.
/// @return The name; "?" for a value outside the enum.
QString sampleFormatName(SampleFormat f);

/// Sign relationship between the IF carrier offset and the true Doppler.
///
/// "Inverted" occurs with high-side LO injection in the front end. Stored in QSettings by number.
/// - Auto: detected by the position solution from the velocity residuals; tracking uses +1 (Normal).
/// - Normal: carrier above the IF means the satellite approaches.
/// - Inverted: the spectrum is mirrored, so the IF offset has the opposite sign of the Doppler.
enum class DopplerSign { Auto = 0, Normal, Inverted };

/// Which signals are searched, tracked and used in the position fix.
///
/// Stored in QSettings by number. GLONASS is never combined with the others: its recordings are centred on its own
/// band.
/// - GpsGalileo: GPS L1 C/A and Galileo E1 together (the default).
/// - GpsOnly: GPS L1 C/A only.
/// - GalileoOnly: Galileo E1 only.
/// - GlonassOnly: GLONASS L1OF only.
enum class Constellations { GpsGalileo = 0, GpsOnly, GalileoOnly, GlonassOnly };

/// Returns the display name of a satellite id: "PRN 5" for GPS, "E30" for Galileo, "R+1" or "R-7" (the frequency
/// channel) for GLONASS (see the satellite ids in Constants.h).
/// @param id Satellite id.
/// @return The name.
QString satName(int id);

/// Where live samples come from: a USRP through UHD, the open recording played back at its real rate, an SM200,
/// GPSSim's stream, or a HackRF One.
///
/// Stored in QSettings by number.
/// - Usrp: a USRP through the UHD driver (UhdInput).
/// - Replay: the open recording, read at its real rate (ReplayInput).
/// - SignalHound: a Signal Hound SM200 (SmInput).
/// - GpsSim: the GPSSim simulator's stream over TCP (TcpInput).
/// - HackRf: a HackRF One (HackRfInput).
enum class LiveSourceKind { Usrp = 0, Replay, SignalHound, GpsSim, HackRf };

/// Parameters of live mode: the radio, its driver, and how the real-time receiver buffers and updates.
///
/// Part of ReceiverSettings (ReceiverSettings::live); read by LiveEngine and the live inputs when a live run starts,
/// edited on the Live tab of the settings dialog (Settings > Live) and stored in the QSettings group "live".
struct LiveSettings
{
    LiveSourceKind source = LiveSourceKind::Usrp;   ///< Which input supplies the samples

    // ---------------- USRP
    QString deviceArgs = QStringLiteral("addr=192.168.10.2");   ///< UHD device arguments, e.g. the N200's address
    QString subdev;                     ///< UHD subdevice specification; empty = device default
    QString antenna;                    ///< Receive antenna port; empty = device default
    QString clockSource = QStringLiteral("internal");   ///< UHD clock source; "internal" keeps the device's own
    QString uhdLibrary;                 ///< path of uhd.dll; empty = search the usual places

    // ---------------- Signal Hound SM200, streaming 41.5 MHz at 50 MS/s
    QString smLibrary;                  ///< path of sm_api.dll; empty = next to the program, then the system path
    double smCenter = 1590e6;           ///< SM200 centre frequency (Hz). 1585 MHz would cut into GLONASS channel +6
    double smRefLevel = -40.0;          ///< SM200 reference level (dBm, full scale)
    /// Frequency the USRP or HackRF is tuned to (Hz). The USRP's stream stays centred on it whatever the LO offset;
    /// the HackRF tunes centerFreq + loOffset.
    double centerFreq = 1575.42e6;
    /// USRP or HackRF sample rate (Hz); the N200 offers 100 MHz divided by an integer.
    double sampleRate = 5e6;
    double gainDb = 30.0;               ///< USRP receive gain (dB)
    double bandwidth = 0.0;             ///< USRP receive bandwidth (Hz); 0 = leave the daughterboard filter alone
    double loOffset = 0.0;              ///< Hz, tunes the LO away from the band centre to keep its DC spike out

    // ---------------- HackRF One. It shares the centre frequency, sample rate and LO offset above; with no
    // down-converter of its own, an LO offset moves the band to that IF.
    QString hackrfSerial;               ///< Serial number, or its last digits; empty = the first one found
    QString hackrfLibrary;              ///< path of hackrf.dll; empty = next to the program, then the system path
    int hackrfLnaGain = 32;             ///< LNA gain (dB), 0 to 40 in steps of 8
    /// VGA gain (dB), 0 to 62 in steps of 2. Less leaves an antenna's noise under one step.
    int hackrfVgaGain = 40;
    bool hackrfAmp = false;             ///< the 14 dB RF amplifier, for a passive antenna
    /// 3.3 V on the antenna port, for an active antenna. Never into another radio.
    bool hackrfAntennaPower = false;
    double hackrfPpm = 0.0;             ///< error of the HackRF's crystal (ppm), positive when it runs fast

    // ---------------- GPSSim simulator, over TCP
    QString tcpHost = QStringLiteral("127.0.0.1");   ///< Host running GPSSim
    int tcpPort = 5555;                 ///< GPSSim's TCP port

    // ---------------- Processing
    int ringSeconds = 10;               ///< sample buffer (s of signal; at least 2)
    /// tracking history kept per channel (s; at least one whole GPS frame: LiveEngine raises it to 36 s)
    int windowSeconds = 60;
    int historySeconds = 600;           ///< position fixes kept (s of solutions)
    int updateMs = 1000;                ///< navigation solution and display update period (ms; at least 50)
    int acqIntervalSec = 10;            ///< interval of the search for satellites not being tracked (s)
    double replaySpeed = 1.0;           ///< replay only: multiple of real time (at least 0.01)

    // ---------------- Recording
    bool record = false;                ///< Also write the live samples to a file (radio and GPSSim sources)
    QString recordDir;                  ///< Directory of the recordings; empty = the current directory
};

/// All parameters of the receiver, for the batch pipeline and live mode alike.
///
/// The default rates and format are those of the recording "GPSdata-DiscreteComponents-fs38_192-if9_55.bin" (see
/// README.md). save() and load() store the processing parameters and the constellations in the QSettings group
/// "receiver" and the live ones in "live". Not stored: file name, format, sampling rate, IF, skipBytes, msToProcess,
/// the PRN and SVID lists and the Doppler hint.
struct ReceiverSettings
{
    // ---------------- Input file
    QString fileName;                   ///< Path of the open recording; empty when none is open
    SampleFormat format = SampleFormat::Int8Real;   ///< Sample layout of the recording
    double samplingFreq = 38.192e6;     ///< Sampling rate (Hz)
    /// Intermediate frequency of the L1 carrier in the samples (Hz); for a GLONASS-only file that of channel 0.
    /// May be negative with complex samples.
    double ifFreq = 9.55e6;
    qint64 skipBytes = 0;               ///< Bytes skipped at the start of the file (a header)
    int msToProcess = 0;                ///< Signal tracked per channel (ms); 0 = whole file. Live mode sets 0
    Constellations constellations = Constellations::GpsGalileo;   ///< Systems searched, tracked and solved

    // ---------------- Acquisition
    QVector<int> acqPrns;               ///< GPS PRNs to search (empty = 1..32); the constructor fills in 1..32
    QVector<int> acqGalSvids;           ///< Galileo SVIDs to search (empty = all); LiveEngine lists the untracked ones
    bool acqHasDopplerHint = false;     ///< the receiver clock offset is already known ... (set by LiveEngine)
    double acqDopplerHint = 0.0;        ///< ... as this Doppler common to all satellites (Hz)
    int galNonCoherent = 8;             ///< number of 4-ms E1 correlations summed non-coherently
    int acqStartMs = 0;                 ///< where in the file the acquisition block starts (ms after the skipped bytes)
    double acqSearchBand = 10000.0;     ///< +/- Hz around the IF
    double acqStep = 500.0;             ///< Doppler bin width (Hz)
    int acqNonCoherent = 4;             ///< number of 1-ms correlations summed non-coherently
    double acqThreshold = 2.5;          ///< peak / second-peak ratio above which a satellite counts as acquired
    int fineFreqMs = 40;                ///< data used for fine frequency estimation (ms)

    // ---------------- Tracking
    int numChannels = 12;               ///< Channels per constellation (the strongest acquired satellites)
    double dllBandwidth = 2.0;          ///< DLL loop bandwidth (Hz)
    double dllDamping = 0.7;            ///< DLL damping ratio
    double dllSpacing = 0.5;            ///< early/late offset from prompt (chips)
    double galDllSpacing = 0.15;        ///< same for E1 (chips): the BOC(1,1) peak is much narrower
    double pllBandwidth = 20.0;         ///< PLL loop bandwidth (Hz)
    double pllDamping = 0.7;            ///< PLL damping ratio
    double fllBandwidth = 10.0;         ///< FLL loop bandwidth, Hz (FLL assist during pull-in)
    /// FLL assist duration (ms), at the start of a channel and again at each new carrier pull-in; 0 = no FLL
    int fllAssistMs = 500;
    bool carrierAiding = false;         ///< carrier aiding of the DLL (Galileo channels always use it)
    int cn0WindowMs = 100;              ///< M2M4 C/N0 estimator window (ms)

    // ---------------- Navigation
    /// ignore pull-in transient before this (ms into each channel): bit sync and the position epochs start here
    int bitSyncStartMs = 1000;
    int navSolPeriodMs = 500;           ///< Interval between measurement epochs of the position solution (ms)
    double elevationMask = 5.0;         ///< Satellites below this elevation are left out of the fix (degrees)
    double minCn0 = 25.0;               ///< dB-Hz required to use a channel in a fix
    bool useIono = true;                ///< Apply the Klobuchar ionosphere model (when its parameters were decoded)
    bool useTropo = true;               ///< Apply the Saastamoinen troposphere model
    bool useEarthRotation = true;       ///< Correct for the Earth's rotation during signal flight (Sagnac)
    bool elevationWeighting = false;    ///< Weight measurements by sin^2(elevation) instead of equally
    DopplerSign dopplerSign = DopplerSign::Auto;   ///< Sign of the IF Doppler, or Auto to detect it

    LiveSettings live;                  ///< Live mode parameters

    /// Creates the default settings, with the GPS PRN list 1..32.
    ReceiverSettings();

    /// Returns the samples in one C/A code period, 1 ms (rounded).
    /// @return samplingFreq / 1000, rounded to the nearest integer.
    int samplesPerCode() const;
    /// Tells whether the samples are complex (I/Q).
    /// @return True for Int8IQ and Int16IQ.
    bool isComplex() const;
    /// Returns the bytes per (complex) sample; 1 for packed samples (four of them share a byte).
    /// @return 1, 2 or 4.
    int bytesPerSample() const;
    /// Returns the GPS PRNs to search: acqPrns, or 1..32 when it is empty.
    /// @return The PRN list, never empty.
    QVector<int> prnList() const;
    /// Returns the Doppler sign as a number: +1 / -1 (Auto -> +1).
    /// @return -1.0 for Inverted, otherwise +1.0.
    double dopplerSignValue() const;
    /// Tells whether GPS is searched, tracked and solved.
    /// @return True for GpsGalileo and GpsOnly.
    bool useGps() const { return constellations == Constellations::GpsGalileo || constellations == Constellations::GpsOnly; }
    /// Tells whether Galileo is searched, tracked and solved.
    /// @return True for GpsGalileo and GalileoOnly.
    bool useGalileo() const { return constellations == Constellations::GpsGalileo || constellations == Constellations::GalileoOnly; }
    /// Tells whether GLONASS is searched, tracked and solved (GLONASS-only).
    /// @return True for GlonassOnly.
    bool useGlonass() const { return constellations == Constellations::GlonassOnly; }
    /// Returns the IF of a satellite's carrier (Hz): ifFreq for GPS and Galileo, glonassIf() of its frequency channel
    /// for GLONASS.
    /// @param id Satellite id.
    /// @return The IF (Hz).
    double carrierIf(int id) const { return isGlonass(id) ? glonassIf(glonassChannel(id)) : ifFreq; }
    /// Returns the IF of a GLONASS frequency channel (Hz). In a GLONASS-only file the IF is that of channel 0;
    /// otherwise it is that of L1, and channel 0 lies 1602 - 1575.42 MHz above it.
    /// @param channel Frequency channel, -7 to +6; each step is 0.5625 MHz.
    /// @return The IF (Hz).
    double glonassIf(int channel) const
    {
        return ifFreq + (useGlonass() ? 0.0 : kGlonassL1Base - kL1Freq) + channel * kGlonassL1Step;
    }

    /// Extract the sampling and IF frequencies from a file name such as
    /// "GPSdata-DiscreteComponents-fs38_192-if9_55.bin" (values in MHz).
    ///
    /// "fs" and "if" may be followed by "_", "-" or "=", then the number, whose decimal point may be written "_", "."
    /// or "p"; neither may follow a letter. Numbers below 10 000 are in MHz, larger ones in Hz. A minus after the
    /// separator is a sign: "if_-0_25" or "if=-0.25" is -0.25 MHz, while "if-0_25" is +0.25 MHz. The format is guessed
    /// from words in the name, ignoring case: "2bit"; "int16" or "i16" (I/Q with "iq" or "complex"); "uint8" or "u8";
    /// otherwise int8 (I/Q with "iq" or "complex").
    /// @param path File path; only its file name is read.
    /// @param fs   Receives the sampling rate (Hz) when the name holds it; may be null.
    /// @param fif  Receives the IF (Hz) when the name holds it; may be null.
    /// @param fmt  If not null, always receives the format guessed from the name.
    /// @return True only when both the sampling rate and the IF were found.
    static bool parseFileName(const QString& path, double* fs, double* fif, SampleFormat* fmt = nullptr);

    /// Returns a one-line summary of the main settings (rates, format, channels, loop bandwidths) for the log.
    /// @return The summary text.
    QString summary() const;
    /// Stores the processing and live parameters in the groups "receiver" and "live" of qs.
    /// @param qs Settings store, e.g. the application's QSettings.
    void save(QSettings& qs) const;
    /// Loads the parameters stored by save(); a missing key keeps its default value (not the current one).
    /// @param qs Settings store.
    void load(QSettings& qs);
};

} // namespace gnss
