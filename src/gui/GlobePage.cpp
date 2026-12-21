/// @file GlobePage.cpp
/// @brief Implementation of the "Globe" tab (gui::GlobePage).
///
/// Turns one fix of gnss::PvtOutput into what GlobeWidget draws: the receiver's latitude and longitude, and for each
/// satellite its ECEF position, its orbit's plane and a tooltip with its geometry and signal. The satellites the
/// almanac predicts but nobody tracks are added hollow, as on the Satellites page's sky plot.

#include "GlobePage.h"
#include "ui_GlobePage.h"
#include "GlobeWidget.h"
#include "core/Constants.h"
#include "core/Ephemeris.h"
#include "core/Geodesy.h"

#include <QSignalBlocker>

using namespace gnss;

namespace gui {

GlobePage::GlobePage(QWidget* parent) : PageBase(parent), ui(new Ui::GlobePage)
{
    ui->setupUi(this);
    // The slider and the spin box are linked in the form; the spin box drives the page
    connect(ui->epochSpin, &QSpinBox::valueChanged, this, &GlobePage::showEpoch);
    connect(ui->centreButton, &QPushButton::clicked, ui->globe, &GlobeWidget::centreOnReceiver);
    connect(ui->orbitsCheck, &QCheckBox::toggled, ui->globe, &GlobeWidget::setOrbitsVisible);
    connect(ui->sightCheck, &QCheckBox::toggled, ui->globe, &GlobeWidget::setSightLinesVisible);
    connect(ui->predictedCheck, &QCheckBox::toggled, ui->globe, &GlobeWidget::setPredictedVisible);
    // The globe's right-click menu switches the same things: the boxes follow it
    connect(ui->globe, &GlobeWidget::displayChanged, this, [this] {
        const QSignalBlocker a(ui->orbitsCheck), b(ui->sightCheck), c(ui->predictedCheck);
        ui->orbitsCheck->setChecked(ui->globe->orbitsVisible());
        ui->sightCheck->setChecked(ui->globe->sightLinesVisible());
        ui->predictedCheck->setChecked(ui->globe->predictedVisible());
    });
    // A click marks a satellite; a second click on the marked one unmarks it
    connect(ui->globe, &GlobeWidget::satelliteClicked, this,
            [this](int prn) { selectPrn(ui->globe->selectedPrn() == prn ? 0 : prn); });
}

GlobePage::~GlobePage()
{
    delete ui;
}

const NavSolution* GlobePage::currentSolution() const
{
    if (!readable(Receiver::StageSolved)) return nullptr;
    const int i = ui->epochSpin->value();
    if (i < 0 || i >= int(rx_->pvt.sols.size())) return nullptr;
    const NavSolution* s = &rx_->pvt.sols[size_t(i)];
    return s->valid ? s : nullptr;
}

void GlobePage::refresh()
{
    if (!readable(Receiver::StageSolved) || rx_->pvt.sols.empty()) {
        ui->globe->setData({});
        ui->globe->clearReceiver();
        ui->epochInfoLabel->setText(tr("(no position solution)"));
        return;
    }
    setEpochRange(ui->epochSpin, ui->epochSlider, int(rx_->pvt.sols.size()));
    // Redraw explicitly: the spin box emits nothing when its value did not change
    showEpoch();
}

void GlobePage::clearContents()
{
    PageBase::clearContents();
    ui->globe->clear();
}

void GlobePage::setInteractive(bool on)
{
    ui->epochSlider->setEnabled(on);
    ui->epochSpin->setEnabled(on);
}

void GlobePage::selectPrn(int prn)
{
    ui->globe->setSelectedPrn(prn);
}

void GlobePage::showEpoch()
{
    const NavSolution* sol = currentSolution();
    if (!sol) {
        ui->globe->setData({});
        ui->globe->clearReceiver();
        ui->epochInfoLabel->setText(tr("(invalid epoch)"));
        return;
    }
    const double toDeg = 180 / kPi;
    ui->epochInfoLabel->setText(tr("GPS TOW %1 s (%2), %3 satellites used, receiver at %4°, %5°, %6 m")
                                    .arg(sol->gpsTime, 0, 'f', 3).arg(nav::towText(sol->gpsTime)).arg(sol->nUsed)
                                    .arg(sol->llh.lat * toDeg, 0, 'f', 5).arg(sol->llh.lon * toDeg, 0, 'f', 5)
                                    .arg(sol->llh.h, 0, 'f', 1));
    ui->globe->setReceiver(sol->llh.lat * toDeg, sol->llh.lon * toDeg, sol->llh.h);

    // Satellites observed at this fix: filled, in their colour when used and grey when not, each with its orbit and,
    // above the horizon, its line of sight. The orbit's plane holds the position and the velocity in space: the
    // ECEF velocity plus the earth's rotation, w x r.
    QVector<GlobeWidget::Sat> sats;
    QVector<int> shown;
    for (const SatObservation& o : sol->obs) {
        if (o.geomRange <= 0) continue;
        GlobeWidget::Sat s;
        s.prn = o.prn;
        s.pos = o.satPos;
        const Vec3 v = o.satVel + Vec3(-kOmegaEDot * o.satPos.y, kOmegaEDot * o.satPos.x, 0);
        s.orbitNormal = Vec3(o.satPos.y * v.z - o.satPos.z * v.y, o.satPos.z * v.x - o.satPos.x * v.z,
                             o.satPos.x * v.y - o.satPos.y * v.x);
        s.color = o.used ? prnColor(o.prn) : QColor(150, 150, 150);
        s.filled = true;
        s.sightLine = o.el > 0;
        s.tip = tr("elevation %1°, azimuth %2°\nrange %3 km, C/N0 %4 dB-Hz\n%5")
                    .arg(o.el * toDeg, 0, 'f', 1).arg(o.az * toDeg, 0, 'f', 1).arg(o.geomRange / 1e3, 0, 'f', 0)
                    .arg(o.cn0, 0, 'f', 1).arg(o.used ? tr("used in the fix") : o.status);
        sats.push_back(s);
        shown << o.prn;
    }
    // GPS satellites with a valid almanac that are not tracked, at the fix's GPS time, wherever they are: hollow, with
    // no orbit or line of sight
    const GlobalNavData& g = rx_->gnav;
    for (int sv = 1; sv <= 32; ++sv) {
        if (!g.almanac[sv].valid || shown.contains(sv)) continue;
        GlobeWidget::Sat s;
        s.prn = sv;
        s.pos = orbit::almanacPosition(g.almanac[sv], sol->gpsTime);
        double az = 0, el = 0;
        geo::azimuthElevation(sol->pos, s.pos, &az, &el);
        s.color = QColor(120, 120, 120);
        s.filled = false;
        s.tip = tr("predicted from the almanac (not tracked)\nelevation %1°, azimuth %2°")
                    .arg(el * toDeg, 0, 'f', 1).arg(az * toDeg, 0, 'f', 1);
        sats.push_back(s);
    }
    ui->globe->setData(sats);
}

} // namespace gui
