/// @file PositionPage.cpp
/// @brief Implementation of the "Position" tab (gui::PositionPage).
///
/// Lays out gnss::PvtOutput: the summary statistics computed by the solver over all valid fixes, the time series of
/// the fixes, every fix in a table, and for one fix the record of its weighted least-squares (Gauss-Newton)
/// iterations. Also writes the fixes to CSV (the solutions table as shown) and KML, and opens the mean position on
/// openstreetmap.org in the system browser, and shows the run's date and time in a time zone of the user's choice.

#include "PositionPage.h"
#include "ui_PositionPage.h"
#include "DataTable.h"
#include "PlotWidget.h"
#include "core/Constants.h"
#include "core/Geodesy.h"

#include <QDesktopServices>
#include <QFile>
#include <QFileDialog>
#include <QMessageBox>
#include <QSettings>
#include <QSignalBlocker>
#include <QTextStream>
#include <QUrl>
#include <cmath>

using namespace gnss;

namespace gui {

PositionPage::PositionPage(QWidget* parent) : PageBase(parent), ui(new Ui::PositionPage)
{
    ui->setupUi(this);
    // Summary form : plots = 1 : 4; iterations : matrices = 1 : 1
    ui->summarySplitter->setStretchFactor(0, 1);
    ui->summarySplitter->setStretchFactor(1, 4);
    ui->lsqSplitter->setStretchFactor(0, 1);
    ui->lsqSplitter->setStretchFactor(1, 1);
    // The summary's value labels (object names ending in "Value") wrap and can be selected for copying
    for (QLabel* l : findChildren<QLabel*>())
        if (l->objectName().endsWith("Value")) {
            l->setWordWrap(true);
            l->setTextInteractionFlags(Qt::TextSelectableByMouse);
        }
    ui->solutionsTable->setColumns({tr("Epoch"), tr("Valid"), tr("GPS TOW (s)"), tr("Receiver clock (s)"), tr("Sats"),
                                    tr("Latitude (deg)"), tr("Longitude (deg)"), tr("Height (m)"), tr("X (m)"), tr("Y (m)"),
                                    tr("Z (m)"), tr("E (m)"), tr("N (m)"), tr("U (m)"), tr("Clock bias (m)"),
                                    tr("Clock drift (m/s)"), tr("GDOP"), tr("PDOP"), tr("HDOP"), tr("VDOP"), tr("TDOP"),
                                    tr("vE (m/s)"), tr("vN (m/s)"), tr("vU (m/s)"), tr("Residual RMS (m)"), tr("Iterations")});
    ui->iterTable->setColumns({tr("Iteration"), tr("Sats"), tr("X (m)"), tr("Y (m)"), tr("Z (m)"), tr("Bias (m)"),
                               tr("dX (m)"), tr("dY (m)"), tr("dZ (m)"), tr("dBias (m)"), tr("|dx| (m)"),
                               tr("Pre-fit residual RMS (m)"), tr("Latitude"), tr("Longitude"), tr("Height (m)")});
    ui->designTable->setColumns({tr("PRN"), tr("dr/dX"), tr("dr/dY"), tr("dr/dZ"), tr("dr/db"), tr("Residual (m)"),
                                 tr("Weight"), tr("Elevation"), tr("dr/d(Galileo bias)")});
    ui->cofactorTable->setColumns({QString(), tr("E"), tr("N"), tr("U"), tr("clock")});
    // Time zones: UTC, the computer's own, then every zone the system knows by its IANA name; the last choice is
    // remembered
    towLabel_ = ui->enuPlot->xLabel();
    ui->timeZoneCombo->addItem(tr("UTC"), QByteArray("UTC"));
    ui->timeZoneCombo->addItem(tr("Local time (%1)").arg(QString::fromUtf8(QTimeZone::systemTimeZoneId())),
                               QByteArray("local"));
    for (const QByteArray& id : QTimeZone::availableTimeZoneIds())
        if (!id.startsWith("UTC")) ui->timeZoneCombo->addItem(QString::fromUtf8(id), id);
    const QByteArray saved = QSettings().value("position/timeZone", QByteArray("UTC")).toByteArray();
    ui->timeZoneCombo->setCurrentIndex(std::max(ui->timeZoneCombo->findData(saved), 0));
    ui->timeZoneCombo->setMaxVisibleItems(20);
    connect(ui->timeZoneCombo, &QComboBox::currentIndexChanged, this, [this] {
        QSettings().setValue("position/timeZone", ui->timeZoneCombo->currentData().toByteArray());
        showTimes();
    });
    // A week the user chose is remembered as its number of rollovers, for the next recording that leaves it open. Its
    // leap seconds move the time axes, so the plots are drawn again.
    connect(ui->weekCombo, &QComboBox::currentIndexChanged, this, [this] {
        if (ui->weekCombo->isEnabled() && ui->weekCombo->currentIndex() >= 0)
            QSettings().setValue("position/weekRollovers", ui->weekCombo->currentData().toInt() / 1024);
        if (readable(Receiver::StageSolved) && rx_->pvt.nValid > 0) {
            for (PlotWidget* p : {ui->horizontalPlot, ui->enuPlot, ui->biasPlot, ui->driftPlot, ui->dopPlot,
                                  ui->satsPlot, ui->velocityPlot})
                p->clear();
            fillPlots();
        }
        showTimes();
    });
    // The slider and the spin box are linked in the form; the spin box drives the least-squares tab
    connect(ui->epochSpin, &QSpinBox::valueChanged, this, &PositionPage::showEpoch);
    connect(ui->exportCsvButton, &QPushButton::clicked, this, &PositionPage::exportCsv);
    connect(ui->exportKmlButton, &QPushButton::clicked, this, &PositionPage::exportKml);
    // Opens the mean position in the system browser on openstreetmap.org, with a marker, at zoom level 17
    connect(ui->mapButton, &QPushButton::clicked, this, [this] {
        if (!readable(Receiver::StageSolved) || rx_->pvt.nValid == 0) return;
        const double lat = rx_->pvt.meanLlh.lat * 180.0 / kPi, lon = rx_->pvt.meanLlh.lon * 180.0 / kPi;
        QDesktopServices::openUrl(QUrl(QStringLiteral("https://www.openstreetmap.org/?mlat=%1&mlon=%2#map=17/%1/%2")
                                           .arg(lat, 0, 'f', 7).arg(lon, 0, 'f', 7)));
    });
    // Double-clicking a fix shows it on the "Least-squares detail" tab (index 2); the row key is the fix's index
    connect(ui->solutionsTable, &QTableWidget::cellDoubleClicked, this, [this](int r, int) {
        const QVariant k = ui->solutionsTable->keyOfRow(r);
        if (!k.isValid()) return;
        ui->epochSpin->setValue(k.toInt());
        ui->tabs->setCurrentIndex(2);
    });
}

PositionPage::~PositionPage()
{
    delete ui;
}

void PositionPage::refresh()
{
    // Clear everything first, so the page is blank while there is no position solution
    for (PlotWidget* p : {ui->horizontalPlot, ui->enuPlot, ui->biasPlot, ui->driftPlot, ui->dopPlot, ui->satsPlot,
                          ui->velocityPlot, ui->convergencePlot})
        p->clear();
    for (DataTable* t : {ui->solutionsTable, ui->iterTable, ui->designTable, ui->cofactorTable}) {
        t->beginFill(0);
        t->endFill();
    }
    const bool ok = readable(Receiver::StageSolved) && rx_->pvt.nValid > 0;
    for (QPushButton* b : {ui->mapButton, ui->exportCsvButton, ui->exportKmlButton}) b->setEnabled(ok);
    // The summary is filled either way: without a fix it shows why
    fillSummary();
    fillWeeks();
    if (!ok) {
        showTimes();
        return;
    }
    fillPlots();
    showTimes();
    fillSolutions();
    setEpochs(rx_->pvt.sols);
    // Draw explicitly: setEpochs() emits nothing
    showEpoch();
}

void PositionPage::fillSummary()
{
    QList<QLabel*> vals = {ui->latValue, ui->lonValue, ui->heightValue, ui->ecefValue, ui->utmValue, ui->stdValue,
                           ui->cepValue, ui->dopValue, ui->velValue, ui->biasValue, ui->driftValue, ui->ifValue,
                           ui->signValue, ui->timeValue, ui->dateValue};
    // No valid fix: show the solver's error once decoding is done and no stage is running, otherwise "-"
    if (!readable(Receiver::StageSolved) || rx_->pvt.nValid == 0) {
        const QString msg = readable(Receiver::StageDecoded) && !workerRunning() && !rx_->pvt.error.isEmpty()
                                ? rx_->pvt.error : QStringLiteral("-");
        for (QLabel* l : vals) l->setText(msg);
        return;
    }
    const PvtOutput& p = rx_->pvt;
    // Mean position: decimal degrees and degrees/minutes/seconds, ellipsoidal height, ECEF and UTM
    ui->latValue->setText(tr("%1° (%2)").arg(p.meanLlh.lat * 180 / kPi, 0, 'f', 8).arg(geo::formatDms(p.meanLlh.lat, true)));
    ui->lonValue->setText(tr("%1° (%2)").arg(p.meanLlh.lon * 180 / kPi, 0, 'f', 8).arg(geo::formatDms(p.meanLlh.lon, false)));
    ui->heightValue->setText(tr("%1 m").arg(p.meanLlh.h, 0, 'f', 2));
    ui->ecefValue->setText(tr("X %1\nY %2\nZ %3 m").arg(p.meanPos.x, 0, 'f', 2).arg(p.meanPos.y, 0, 'f', 2).arg(p.meanPos.z, 0, 'f', 2));
    ui->utmValue->setText(tr("%1%2  E %3  N %4").arg(p.utm.zone).arg(p.utm.band).arg(p.utm.easting, 0, 'f', 2).arg(p.utm.northing, 0, 'f', 2));
    // Scatter of the fixes about the mean: standard deviations, then CEP50 (median horizontal distance), 2DRMS and
    // SEP50 (median 3-D distance)
    ui->stdValue->setText(tr("%1 / %2 / %3 m").arg(p.stdE, 0, 'f', 2).arg(p.stdN, 0, 'f', 2).arg(p.stdU, 0, 'f', 2));
    ui->cepValue->setText(tr("%1 / %2 / %3 m").arg(p.cep50, 0, 'f', 2).arg(p.drms2, 0, 'f', 2).arg(p.sep50, 0, 'f', 2));
    ui->dopValue->setText(tr("%1 / %2 / %3").arg(p.meanSats, 0, 'f', 1).arg(p.meanPdop, 0, 'f', 2).arg(p.meanHdop, 0, 'f', 2));
    // Mean of the E/N/U velocities over the fixes with a valid velocity
    double ve = 0, vn = 0, vu = 0;
    int nv = 0;
    for (const auto& s : p.sols)
        if (s.velValid) { ve += s.velEnu.x; vn += s.velEnu.y; vu += s.velEnu.z; ++nv; }
    if (nv) ui->velValue->setText(tr("%1 / %2 / %3 m/s").arg(ve / nv, 0, 'f', 3).arg(vn / nv, 0, 'f', 3).arg(vu / nv, 0, 'f', 3));
    // Slope of the clock bias in m/s and, divided by c, as a fractional frequency error in parts per billion
    QString biasText = tr("%1 m/s = %2 ppb (sample clock frequency error)").arg(p.biasDrift, 0, 'f', 3)
                           .arg(p.biasDrift / kSpeedOfLight * 1e9, 0, 'f', 2);
    if (p.nGps > 0 && p.nGalileo > 0)
        biasText += tr("; Galileo-GPS bias %1 m (%2 GPS + %3 Galileo satellites)").arg(p.meanIsb, 0, 'f', 2).arg(p.nGps).arg(p.nGalileo);
    ui->biasValue->setText(biasText);
    ui->driftValue->setText(tr("%1 m/s").arg(p.meanDrift, 0, 'f', 3));
    // IF as seen by the solution: the nominal IF plus the common frequency offset of all satellites
    ui->ifValue->setText(tr("%1 MHz (nominal %2 MHz, offset %3 Hz)").arg(p.effectiveIf / 1e6, 0, 'f', 6)
                             .arg(rx_->settings.ifFreq / 1e6, 0, 'f', 6).arg(p.commonFreqOffset, 0, 'f', 1));
    // Doppler sign in use, whether it was chosen automatically, and the velocity residual RMS of either sign
    ui->signValue->setText(tr("%1 (%2; velocity RMS %3 / %4 m/s for normal / inverted)")
                               .arg(p.dopplerSign > 0 ? tr("normal") : tr("inverted")).arg(p.signAuto ? tr("auto") : tr("manual"))
                               .arg(p.signRms[0], 0, 'f', 3).arg(p.signRms[1], 0, 'f', 3));
    ui->timeValue->setText(tr("week %1 (mod 1024), TOW %2 s (%3)").arg(p.weekNumber).arg(p.firstGpsTime, 0, 'f', 3)
                               .arg(nav::towText(p.firstGpsTime)));
}

void PositionPage::fillPlots()
{
    const PvtOutput& p = rx_->pvt;
    // Time series over the valid fixes; the velocity and drift series only where the velocity is valid (time tv).
    // Time is GPS time of week, or UTC seconds of the week once the week is known (see utcShift()).
    const double shift = utcShift();
    QVector<double> t, e, n, u, b, d, gd, pd, hd, vd, td, ns, rms, ve, vn, vu, tv;
    for (const auto& s : p.sols) {
        if (!s.valid) continue;
        t << s.gpsTime - shift;
        e << s.enu.x; n << s.enu.y; u << s.enu.z;
        b << s.bias;
        gd << s.gdop; pd << s.pdop; hd << s.hdop; vd << s.vdop; td << s.tdop;
        ns << s.nUsed;
        rms << s.rms;
        if (s.velValid) { tv << s.gpsTime - shift; d << s.drift; ve << s.velEnu.x; vn << s.velEnu.y; vu << s.velEnu.z; }
    }
    // Horizontal scatter: North against East about the mean position, with the CEP50 and 2DRMS circles and axes
    // through the mean
    PlotWidget* h = ui->horizontalPlot;
    h->addSeries(tr("fixes"), e, n, PlotWidget::Points, ink::blue);
    h->series(0).sorted = false;
    h->series(0).pointSize = 4;
    h->addCircle(0, 0, p.cep50, ink::red, tr("CEP50 %1 m").arg(p.cep50, 0, 'f', 2));
    h->addCircle(0, 0, p.drms2, ink::orange, tr("2DRMS %1 m").arg(p.drms2, 0, 'f', 2));
    h->addHLine(0, ink::grey, QString(), Qt::DotLine);
    h->addVLine(0, ink::grey, QString(), Qt::DotLine);
    ui->enuPlot->addSeries(tr("East"), t, e, PlotWidget::LinesPoints, ink::blue, 1.2);
    ui->enuPlot->addSeries(tr("North"), t, n, PlotWidget::LinesPoints, ink::green, 1.2);
    ui->enuPlot->addSeries(tr("Up"), t, u, PlotWidget::LinesPoints, ink::red, 1.2);
    for (int i = 0; i < 3; ++i) ui->enuPlot->series(i).pointSize = 2;
    ui->biasPlot->addSeries(tr("bias"), t, b, PlotWidget::LinesPoints, ink::violet, 1.5);
    ui->biasPlot->series(0).pointSize = 2;
    // The fitted bias slope, drawn as a line from the first bias value over the whole run
    if (!t.isEmpty()) {
        QVector<double> lt{t.first(), t.last()}, lb{b.first(), b.first() + p.biasDrift * (t.last() - t.first())};
        ui->biasPlot->addSeries(tr("fit: %1 m/s").arg(p.biasDrift, 0, 'f', 3), lt, lb, PlotWidget::Lines, ink::orange, 1.0);
    }
    ui->driftPlot->addSeries(tr("Doppler-derived drift"), tv, d, PlotWidget::LinesPoints, ink::brown, 1.5);
    ui->driftPlot->series(0).pointSize = 2;
    ui->dopPlot->addSeries(tr("GDOP"), t, gd, PlotWidget::Lines, ink::black, 1.5);
    ui->dopPlot->addSeries(tr("PDOP"), t, pd, PlotWidget::Lines, ink::blue, 1.5);
    ui->dopPlot->addSeries(tr("HDOP"), t, hd, PlotWidget::Lines, ink::green, 1.5);
    ui->dopPlot->addSeries(tr("VDOP"), t, vd, PlotWidget::Lines, ink::red, 1.5);
    ui->dopPlot->addSeries(tr("TDOP"), t, td, PlotWidget::Lines, ink::violet, 1.5);
    ui->dopPlot->setYIncludesZero(true);
    ui->dopPlot->autoScale();
    // Satellite count (steps) and residual RMS (m) share one axis
    ui->satsPlot->addSeries(tr("satellites used"), t, ns, PlotWidget::Steps, ink::blue, 1.5);
    ui->satsPlot->addSeries(tr("residual RMS (m)"), t, rms, PlotWidget::Lines, ink::red, 1.2);
    ui->satsPlot->setYIncludesZero(true);
    ui->satsPlot->autoScale();
    ui->velocityPlot->addSeries(tr("vE"), tv, ve, PlotWidget::LinesPoints, ink::blue, 1.2);
    ui->velocityPlot->addSeries(tr("vN"), tv, vn, PlotWidget::LinesPoints, ink::green, 1.2);
    ui->velocityPlot->addSeries(tr("vU"), tv, vu, PlotWidget::LinesPoints, ink::red, 1.2);
    for (int i = 0; i < 3; ++i) ui->velocityPlot->series(i).pointSize = 2;
}

void PositionPage::fillWeeks()
{
    // Offers the weeks and selects one; the user can change it only while the choice is open. Called once the list is
    // known, so that a list that has not changed stays as it is, even while the user has it open.
    const auto offer = [this](const QVector<ComboItem>& weeks, int selected, bool open) {
        const QSignalBlocker block(ui->weekCombo);
        fillCombo(ui->weekCombo, weeks);
        const int i = ui->weekCombo->findData(selected);
        if (i >= 0) ui->weekCombo->setCurrentIndex(i);
        ui->weekCombo->setEnabled(open);
    };
    weekBasis_.clear();
    if (!readable(Receiver::StageSolved) || rx_->pvt.nValid == 0) {
        offer({}, 0, false);
        return;
    }
    const PvtOutput& p = rx_->pvt;
    bool glonass = false;
    for (int ch : p.usableChannels) glonass |= isGlonass(rx_->nav[size_t(ch)].prn);
    if (glonass) {
        weekBasis_ = tr("not shown: the fixes are on GLONASS time");
        offer({}, 0, false);
        return;
    }
    if (p.weekNumber < 0) {
        weekBasis_ = tr("unknown: no GPS week was decoded");
        offer({}, 0, false);
        return;
    }
    // Every full week the 10-bit week can stand for, also in the future: a simulated signal may be from there
    QVector<int> weeks;
    for (int k = 0; k < geo::kWeekPeriods; ++k) weeks << p.weekNumber % 1024 + 1024 * k;
    // The latest of the weeks left whose first fix is not in the future (or the first of them if all are), with a day
    // of grace for the computer's clock
    const auto latestPast = [&weeks, &p] {
        const QDateTime now = QDateTime::currentDateTimeUtc().addDays(1);
        int latest = weeks.first();
        for (int w : weeks)
            if (geo::gpsToDateTime(w, p.firstGpsTime) <= now) latest = w;
        return latest;
    };
    const auto utcOf = [&p](int week) {
        const QDateTime gps = geo::gpsToDateTime(week, p.firstGpsTime);
        return gps.addSecs(-geo::leapSeconds(gps));
    };
    // What settles it: a Galileo week, then the leap seconds GPS broadcasts, then the clock when live from a radio
    int settled = -1;
    QString open = tr("chosen above, as the recording does not say which");
    for (int ch : p.usableChannels) {
        const NavChannel& n = rx_->nav[size_t(ch)];
        if (isGalileo(n.prn) && n.eph.weekNumber > 0 && n.eph.weekNumber % 1024 == p.weekNumber % 1024) {
            settled = n.eph.weekNumber + 1024;
            weekBasis_ = tr("from the Galileo week");
            break;
        }
    }
    if (settled < 0 && rx_->gnav.ionoUtc.valid) {
        QVector<int> match;
        for (int w : weeks)
            if (geo::leapSeconds(geo::gpsToDateTime(w, p.firstGpsTime)) == rx_->gnav.ionoUtc.dtls) match << w;
        if (match.size() == 1) {
            settled = match.first();
            weekBasis_ = tr("from the %1 leap seconds GPS broadcasts").arg(rx_->gnav.ionoUtc.dtls);
        } else if (!match.isEmpty()) {
            // Today's leap seconds fit a future week too, as later ones are not known: those weeks stay to choose from
            weeks = match;
            open = tr("chosen above from the dates that fit the %1 leap seconds GPS broadcasts").arg(rx_->gnav.ionoUtc.dtls);
        }
    }
    const LiveSourceKind source = rx_->settings.live.source;
    if (settled < 0 && rx_->source.isLive() && source != LiveSourceKind::Replay && source != LiveSourceKind::GpsSim) {
        settled = latestPast();
        weekBasis_ = tr("from the computer's clock");
    }
    const auto item = [&](int week) {
        return ComboItem{tr("%1 (%2)").arg(week).arg(utcOf(week).toString("yyyy-MM-dd")), week};
    };
    if (settled >= 0) {
        offer({item(settled)}, settled, false);
        return;
    }
    // Left open: the user chooses, starting at the rollovers chosen last, or at the latest not in the future
    const int last = QSettings().value("position/weekRollovers", -1).toInt();
    QVector<ComboItem> items;
    int pick = latestPast();
    for (int w : weeks) {
        items.push_back(item(w));
        if (w / 1024 == last) pick = w;
    }
    offer(items, pick, true);
    weekBasis_ = open;
}

double PositionPage::utcShift() const
{
    if (ui->weekCombo->count() == 0 || !readable(Receiver::StageSolved)) return 0;
    return geo::leapSeconds(geo::gpsToDateTime(ui->weekCombo->currentData().toInt(), rx_->pvt.firstGpsTime));
}

QTimeZone PositionPage::timeZone() const
{
    const QByteArray id = ui->timeZoneCombo->currentData().toByteArray();
    if (id == "local") return QTimeZone::systemTimeZone();
    const QTimeZone zone(id);
    return id == "UTC" || !zone.isValid() ? QTimeZone(QTimeZone::UTC) : zone;
}

void PositionPage::showTimes()
{
    const QList<PlotWidget*> timePlots = {ui->enuPlot, ui->biasPlot, ui->driftPlot, ui->dopPlot, ui->satsPlot,
                                          ui->velocityPlot};
    // No fix: fillSummary() has said why. No week: GPS time of week on the axes, and the reason as the date.
    const bool fix = readable(Receiver::StageSolved) && rx_->pvt.nValid > 0;
    if (!fix || ui->weekCombo->count() == 0) {
        for (PlotWidget* plot : timePlots) {
            plot->setXTickText({});
            plot->setXLabel(towLabel_);
        }
        if (fix) ui->dateValue->setText(weekBasis_);
        return;
    }
    const PvtOutput& p = rx_->pvt;
    const int week = ui->weekCombo->currentData().toInt();
    // The time axes count UTC seconds from the start of the GPS week (fillPlots()): GPS time of week less the leap
    // seconds of the first fix
    const QDateTime weekStart = geo::gpsToDateTime(week, 0);
    const double shift = utcShift();
    const QTimeZone zone = timeZone();
    const auto at = [weekStart, zone](double utcSeconds) {
        return weekStart.addMSecs(qint64(std::llround(utcSeconds * 1000))).toTimeZone(zone);
    };
    double lastTow = p.firstGpsTime;
    for (const NavSolution& s : p.sols)
        if (s.valid) lastTow = s.gpsTime;
    const QDateTime first = at(p.firstGpsTime - shift), last = at(lastTow - shift);
    // The zone: UTC, or its name and its offset from UTC at the first fix
    QString zoneText = QStringLiteral("UTC");
    if (zone.timeSpec() != Qt::UTC) {
        const int off = first.offsetFromUtc();
        zoneText = QStringLiteral("%1, UTC%2%3:%4").arg(QString::fromUtf8(zone.id())).arg(off < 0 ? '-' : '+')
                       .arg(std::abs(off) / 3600, 2, 10, QLatin1Char('0'))
                       .arg(std::abs(off) % 3600 / 60, 2, 10, QLatin1Char('0'));
    }
    const QString span = first.date() == last.date()
                             ? tr("%1 %2 to %3").arg(first.toString("yyyy-MM-dd"), first.toString("hh:mm:ss"),
                                                     last.toString("hh:mm:ss"))
                             : tr("%1 to %2").arg(first.toString("yyyy-MM-dd hh:mm:ss"),
                                                  last.toString("yyyy-MM-dd hh:mm:ss"));
    ui->dateValue->setText(tr("%1 (%2)\nGPS week %3, %4").arg(span, zoneText).arg(week).arg(weekBasis_));
    // The time axes show clock time; values between whole seconds (the hover read-out) keep their milliseconds
    const QString label = tr("Time (%1)").arg(zoneText);
    for (PlotWidget* plot : timePlots) {
        plot->setXTickText([at](double utcSeconds) {
            const QDateTime t = at(utcSeconds);
            return t.toString(t.time().msec() ? QStringLiteral("hh:mm:ss.zzz") : QStringLiteral("hh:mm:ss"));
        });
        plot->setXLabel(label);
    }
}

void PositionPage::fillSolutions()
{
    DataTable* t = ui->solutionsTable;
    const auto& sols = rx_->pvt.sols;
    t->beginFill(int(sols.size()));
    for (int r = 0; r < int(sols.size()); ++r) {
        const NavSolution& s = sols[size_t(r)];
        t->setNum(r, 0, s.index, 0);
        t->setKey(r, r);
        // An invalid fix shows its reason in red and only the receiver clock time
        t->setText(r, 1, s.valid ? tr("yes") : s.message, s.valid ? goodColor() : badColor());
        t->setNum(r, 3, s.rxTime, 6);
        if (!s.valid) continue;
        t->setNum(r, 2, s.gpsTime, 6);
        t->setNum(r, 4, s.nUsed, 0);
        t->setNum(r, 5, s.llh.lat * 180 / kPi, 9);
        t->setNum(r, 6, s.llh.lon * 180 / kPi, 9);
        t->setNum(r, 7, s.llh.h, 3);
        t->setNum(r, 8, s.pos.x, 3);
        t->setNum(r, 9, s.pos.y, 3);
        t->setNum(r, 10, s.pos.z, 3);
        t->setNum(r, 11, s.enu.x, 3);
        t->setNum(r, 12, s.enu.y, 3);
        t->setNum(r, 13, s.enu.z, 3);
        t->setNum(r, 14, s.bias, 3);
        if (s.velValid) t->setNum(r, 15, s.drift, 4);
        t->setNum(r, 16, s.gdop, 3);
        t->setNum(r, 17, s.pdop, 3);
        t->setNum(r, 18, s.hdop, 3);
        t->setNum(r, 19, s.vdop, 3);
        t->setNum(r, 20, s.tdop, 3);
        if (s.velValid) {
            t->setNum(r, 21, s.velEnu.x, 4);
            t->setNum(r, 22, s.velEnu.y, 4);
            t->setNum(r, 23, s.velEnu.z, 4);
        }
        t->setNum(r, 24, s.rms, 3);
        t->setNum(r, 25, double(s.iterations.size()), 0);
    }
    t->endFill();
}

void PositionPage::showEpoch()
{
    for (DataTable* t : {ui->iterTable, ui->designTable, ui->cofactorTable}) {
        t->beginFill(0);
        t->endFill();
    }
    ui->convergencePlot->clear();
    if (!readable(Receiver::StageSolved)) return;
    const int i = ui->epochSpin->value();
    if (i < 0 || i >= int(rx_->pvt.sols.size())) return;
    const NavSolution& s = rx_->pvt.sols[size_t(i)];
    ui->epochInfoLabel->setText(s.valid ? tr("GPS TOW %1 s, %2 satellites, %3 iterations, GDOP %4")
                                              .arg(s.gpsTime, 0, 'f', 4).arg(s.nUsed).arg(s.iterations.size()).arg(s.gdop, 0, 'f', 3)
                                        : tr("invalid: %1").arg(s.message));

    // Iterations table: the state after each iteration (ECEF position and clock bias, m), its correction, the step
    // length |dx| (m) and the pre-fit residual RMS (m)
    DataTable* it = ui->iterTable;
    it->beginFill(int(s.iterations.size()));
    QVector<double> cx, cy;
    for (int r = 0; r < int(s.iterations.size()); ++r) {
        const LsqIteration& li = s.iterations[size_t(r)];
        it->setNum(r, 0, li.iter, 0);
        it->setNum(r, 1, li.nSats, 0);
        it->setNum(r, 2, li.pos.x, 4);
        it->setNum(r, 3, li.pos.y, 4);
        it->setNum(r, 4, li.pos.z, 4);
        it->setNum(r, 5, li.bias, 4);
        it->setSci(r, 6, li.dpos.x, 6);
        it->setSci(r, 7, li.dpos.y, 6);
        it->setSci(r, 8, li.dpos.z, 6);
        it->setSci(r, 9, li.dbias, 6);
        it->setSci(r, 10, li.stepNorm, 6);
        it->setSci(r, 11, li.rms, 6);
        // Geodetic coordinates only once the estimate is near the earth's surface (more than 6000 km from the
        // centre); the first iterations may start far from it
        if (li.pos.norm() > 6e6) {
            const Geodetic g = geo::ecefToGeodetic(li.pos);
            it->setNum(r, 12, g.lat * 180 / kPi, 8);
            it->setNum(r, 13, g.lon * 180 / kPi, 8);
            it->setNum(r, 14, g.h, 3);
        }
        // Convergence plot: log10 of the step length, floored at 1e-12 m so that a zero step can be drawn
        cx << li.iter;
        cy << std::log10(std::max(1e-12, li.stepNorm));
    }
    it->endFill();
    it->setSortingEnabled(false);
    ui->convergencePlot->addSeries(tr("log10 |dx|"), cx, cy, PlotWidget::LinesPoints, ink::blue, 1.5);
    // The solver stops once the step is below 1e-4 m (and the bias step below 1e-4 m)
    ui->convergencePlot->addHLine(-4, ink::red, tr("convergence threshold 0.1 mm"));
    if (!s.valid) return;

    // Design matrix rows of the satellites used, evaluated at the final position: the unit vector from the
    // satellite to the receiver (the derivative of the range with respect to the receiver's ECEF position), 1 for
    // the clock bias, and 1 in the Galileo bias column for a Galileo satellite when the solution also has
    // non-Galileo satellites (PvtOutput::nGps > 0)
    DataTable* dt = ui->designTable;
    int n = 0;
    for (const auto& o : s.obs) n += o.used ? 1 : 0;
    dt->beginFill(n);
    int r = 0;
    for (const auto& o : s.obs) {
        if (!o.used) continue;
        const Vec3 u = (s.pos - o.satPos) / (s.pos - o.satPos).norm();
        dt->setText(r, 0, satLabel(o.prn));
        dt->setNum(r, 1, u.x, 6);
        dt->setNum(r, 2, u.y, 6);
        dt->setNum(r, 3, u.z, 6);
        dt->setNum(r, 4, 1.0, 1);
        dt->setNum(r, 5, o.residual, 3);
        dt->setNum(r, 6, o.weight, 3);
        dt->setNum(r, 7, o.el * 180 / kPi, 2);
        dt->setNum(r, 8, isGalileo(o.prn) && rx_->pvt.nGps > 0 ? 1.0 : 0.0, 1);
        ++r;
    }
    dt->endFill();

    // Cofactor matrix in the local E/N/U/clock frame, diagonal shaded; its diagonal gives the DOPs
    // (HDOP = sqrt(qEE + qNN), VDOP = sqrt(qUU))
    DataTable* ct = ui->cofactorTable;
    const char* names[4] = {"E", "N", "U", "clock"};
    ct->beginFill(4);
    for (int a = 0; a < 4; ++a) {
        ct->setText(a, 0, QLatin1String(names[a]));
        for (int b = 0; b < 4; ++b)
            ct->setNum(a, 1 + b, s.qEnu[a][b], 4, a == b ? QColor(220, 235, 255) : QColor());
    }
    ct->endFill();
    ct->setSortingEnabled(false);
}

void PositionPage::exportCsv()
{
    if (!readable(Receiver::StageSolved)) return;
    const QString fn = QFileDialog::getSaveFileName(this, tr("Export solutions"), QStringLiteral("solutions.csv"), tr("CSV files (*.csv)"));
    if (fn.isEmpty()) return;
    QFile f(fn);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::warning(this, tr("Export"), f.errorString());
        return;
    }
    // The header and all rows of the solutions table (not only the selection), as UTF-8 text
    f.write(ui->solutionsTable->toCsv(false).toUtf8());
}

void PositionPage::exportKml()
{
    if (!readable(Receiver::StageSolved)) return;
    const QString fn = QFileDialog::getSaveFileName(this, tr("Export KML"), QStringLiteral("track.kml"), tr("KML files (*.kml)"));
    if (fn.isEmpty()) return;
    QFile f(fn);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::warning(this, tr("Export"), f.errorString());
        return;
    }
    // KML 2.2 document: a placemark for the mean position, then one per valid fix. KML coordinates are
    // longitude,latitude,height (deg, deg, m).
    const PvtOutput& p = rx_->pvt;
    QTextStream ts(&f);
    ts << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">\n<Document>\n"
       << "<name>Software GPS receiver solutions</name>\n"
       << "<Placemark><name>Mean position</name><Point><coordinates>"
       << QString::number(p.meanLlh.lon * 180 / kPi, 'f', 9) << ',' << QString::number(p.meanLlh.lat * 180 / kPi, 'f', 9)
       << ',' << QString::number(p.meanLlh.h, 'f', 2) << "</coordinates></Point></Placemark>\n";
    for (const auto& s : p.sols) {
        if (!s.valid) continue;
        ts << "<Placemark><name>" << s.index << "</name><description>TOW " << QString::number(s.gpsTime, 'f', 3)
           << " s, PDOP " << QString::number(s.pdop, 'f', 2) << "</description><Point><coordinates>"
           << QString::number(s.llh.lon * 180 / kPi, 'f', 9) << ',' << QString::number(s.llh.lat * 180 / kPi, 'f', 9) << ','
           << QString::number(s.llh.h, 'f', 2) << "</coordinates></Point></Placemark>\n";
    }
    ts << "</Document>\n</kml>\n";
}

} // namespace gui
