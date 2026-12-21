/// @file NavMessagePage.cpp
/// @brief Implementation of the "Navigation message" tab (gui::NavMessagePage).
///
/// Lays out the navigation data decoded for one channel: GPS LNAV subframes (IS-GPS-200 section 20.3), Galileo I/NAV
/// words (OS SIS ICD section 4.3) and GLONASS strings (GLONASS ICD). The field definitions, raw values, scaling and
/// interpretations come from gnss::nav::decodeFields, gnss::inav::decodeFields and gnss::glo::decodeFields; this file
/// only fills the tables, colours each field consistently in the bit map and the fields table, and keeps the tables'
/// columns and titles in step with the satellite system shown.

#include "NavMessagePage.h"
#include "ui_NavMessagePage.h"
#include "DataTable.h"
#include "core/Constants.h"
#include "core/GlonassNav.h"
#include "core/GalileoNav.h"

#include <QComboBox>
#include <QFont>
#include <QHeaderView>
#include <QLabel>
#include <QSignalBlocker>
#include <cstdlib>

using namespace gnss;

namespace gui {

namespace {

/// Formats a value as a binary string.
/// @param v the value; only its low n bits are meaningful.
/// @param n number of digits, zero-padded on the left.
/// @return the n binary digits, most significant first.
QString bin(uint32_t v, int n)
{
    return QStringLiteral("%1").arg(v, n, 2, QLatin1Char('0'));
}

/// Describes what a GPS subframe carries, for the Content column of the subframes table.
/// @param sf a decoded subframe; for subframes 4 and 5 its page and SV (page) ID name the page.
/// @return a short text such as "Ephemeris (part 1)" or "Page 18: ionospheric and UTC parameters".
QString contentOf(const Subframe& sf)
{
    switch (sf.id) {
    case 1: return QStringLiteral("Week, SV accuracy & health, clock correction");
    case 2: return QStringLiteral("Ephemeris (part 1)");
    case 3: return QStringLiteral("Ephemeris (part 2)");
    case 4:
    case 5: return QStringLiteral("Page %1: %2").arg(sf.page).arg(nav::pageDescription(sf.id, sf.svId));
    default: return QStringLiteral("Invalid subframe ID");
    }
}

/// Returns the background colour of a field, used alike in the bit map and the fields table.
///
/// Parity bits are mid grey, the parity-solving bits t (key "t") pale yellow, other reserved bits light grey and the
/// preamble orange. Every other field gets a pastel hue that steps by 53 degrees per field, so neighbouring fields
/// differ visibly.
/// @param f the field definition.
/// @param idx the field's position in the list of decoded fields.
/// @return the colour.
QColor fieldColor(const NavFieldDef& f, int idx)
{
    switch (f.kind) {
    case FieldKind::Parity: return QColor(205, 205, 205);
    case FieldKind::Reserved: return f.key == "t" ? QColor(250, 240, 190) : QColor(235, 235, 235);
    default: break;
    }
    if (f.key == "preamble") return QColor(255, 190, 120);
    return QColor::fromHsv((idx * 53) % 360, 70, 250);
}

/// Counts the units a channel has received: GPS subframes, Galileo words or GLONASS strings.
/// @param n the channel.
/// @return the number of units, which are the rows of the left table.
int unitCount(const NavChannel& n)
{
    return int(isGlonass(n.prn) ? n.gloStrings.size() : isGalileo(n.prn) ? n.inavWords.size() : n.subframes.size());
}

/// Finds the sample at which a unit starts. In a live run it names the unit: its place in the list and its tracking
/// entry change as the oldest entries are dropped.
/// @param rx the receiver.
/// @param n the channel, one of rx.nav.
/// @param index the unit's position in the channel's list.
/// @return the first sample of the unit's first tracking entry, or -1 when there is none.
qint64 startSample(const Receiver& rx, const NavChannel& n, int index)
{
    if (index < 0 || index >= unitCount(n)) return -1;
    const size_t i = size_t(index);
    const int k = isGlonass(n.prn) ? n.gloStrings[i].startMs : isGalileo(n.prn) ? n.inavWords[i].startMs : n.subframes[i].startMs;
    const int ch = channelIndex(rx.trk, n.prn);
    if (ch < 0 || k < 0 || k >= int(rx.trk[size_t(ch)].blockStart.size())) return -1;
    return rx.trk[size_t(ch)].blockStart[size_t(k)];
}

} // namespace

NavMessagePage::NavMessagePage(QWidget* parent) : PageBase(parent), ui(new Ui::NavMessagePage)
{
    ui->setupUi(this);
    // Left list : right detail = 2 : 3; on the right, words : bit map : fields = 2 : 2 : 4
    ui->splitter->setStretchFactor(0, 2);
    ui->splitter->setStretchFactor(1, 3);
    ui->rightSplitter->setStretchFactor(0, 2);
    ui->rightSplitter->setStretchFactor(1, 2);
    ui->rightSplitter->setStretchFactor(2, 4);
    setSubframeColumns(false);
    // Bit map: 30 columns, one per bit of a word; the row headers name the word, and cells are not selectable
    QStringList bc;
    for (int i = 1; i <= 30; ++i) bc << QString::number(i);
    ui->bitmapTable->setColumns(bc);
    ui->bitmapTable->verticalHeader()->setVisible(true);
    ui->bitmapTable->setSelectionMode(QAbstractItemView::NoSelection);
    ui->fieldsTable->setColumns({tr("Field"), tr("Word"), tr("Bits"), tr("Length"), tr("Raw bits"), tr("Raw (unsigned)"),
                                 tr("Raw (signed)"), tr("Scale"), tr("Value"), tr("Units"), tr("Interpretation")});
    connect(ui->channelCombo, &QComboBox::currentIndexChanged, this, &NavMessagePage::showChannel);
    // A row's key is its unit's index in the channel's list, which stays right when the user sorts the table
    connect(ui->subframesTable, &QTableWidget::currentCellChanged, this, [this](int r, int, int, int) {
        const QVariant k = ui->subframesTable->keyOfRow(r);
        if (k.isValid()) showSubframe(k.toInt());
    });
}

NavMessagePage::~NavMessagePage()
{
    delete ui;
}
void NavMessagePage::refresh()
{
    // The selector keeps its satellite, though channels come and go on a live stream
    QVector<ComboItem> channels;
    if (readable(Receiver::StageDecoded))
        for (const NavChannel& n : rx_->nav)
            channels.push_back({QStringLiteral("Ch %1 - %2").arg(n.channel).arg(satName(n.prn)), n.prn});
    fillCombo(ui->channelCombo, channels);
    // Draw explicitly: fillCombo() emits nothing
    showChannel();
}

void NavMessagePage::selectPrn(int prn)
{
    const int i = ui->channelCombo->findData(prn);
    if (i >= 0) ui->channelCombo->setCurrentIndex(i);
}

void NavMessagePage::setSubframeColumns(bool galileo)
{
    if (galileo) {
        // Galileo I/NAV: one row per 128-bit word (even + odd page part), checked by CRC-24Q
        ui->subframesGroup->setTitle(tr("I/NAV words (select one)"));
        ui->wordsGroup->setTitle(tr("Word: CRC-24Q over the even and odd page parts"));
        ui->bitmapGroup->setTitle(tr("Bit map of the 128-bit word (colour = field, hover for its name, stronger colour = word failed the CRC)"));
        ui->subframesTable->setColumns({tr("#"), tr("Start ms"), tr("Word type"), tr("TOW at start (s)"), tr("Time of week"),
                                        tr("CRC"), tr("Polarity"), tr("Content")});
        ui->wordsTable->setColumns({tr("Type"), tr("Content"), tr("Word bits"), tr("Hex"), tr("Status")});
    } else {
        // GPS LNAV: one row per 300-bit subframe; the words table lists its ten 30-bit words
        ui->subframesGroup->setTitle(tr("Subframes (select one)"));
        ui->wordsGroup->setTitle(tr("Words: parity check per IS-GPS-200 Table 20-XIV (d = D xor D30*)"));
        ui->bitmapGroup->setTitle(tr("Bit map of source data bits (colour = field, hover for its name, grey = parity, stronger colour = word failed parity)"));
        ui->subframesTable->setColumns({tr("#"), tr("Start ms"), tr("Start bit"), tr("SF ID"), tr("Page"), tr("TOW count"),
                                        tr("TOW at start (s)"), tr("Time of week"), tr("Parity"), tr("Polarity"), tr("Alert"),
                                        tr("A-S"), tr("ISF"), tr("TOW consistent"), tr("Content")});
        ui->wordsTable->setColumns({tr("Word"), tr("Name"), tr("Received D1..D30"), tr("Source data d1..d24"), tr("Hex (d1-d24)"),
                                    tr("D29* D30*"), tr("Parity received"), tr("Parity computed"), tr("Status")});
    }
}

const NavChannel* NavMessagePage::chosenChannel() const
{
    const int ci = readable(Receiver::StageDecoded) ? channelIndex(rx_->nav, ui->channelCombo->currentData().toInt()) : -1;
    return ci < 0 ? nullptr : &rx_->nav[size_t(ci)];
}

void NavMessagePage::selectUnit(const NavChannel& n)
{
    if (unitCount(n) == 0) return;
    // In live mode the unit shown before the refresh is found again by its samples, and on another channel the one
    // sent at the same time. Once it has been dropped, the nearest is the oldest.
    int index = 0;
    const bool keep = liveMode() && unitSample_ >= 0;
    if (keep) {
        qint64 best = -1;
        for (int i = 0; i < unitCount(n); ++i) {
            const qint64 s = startSample(*rx_, n, i);
            if (s < 0) continue;
            const qint64 d = std::llabs(s - unitSample_);
            if (best < 0 || d < best) { best = d; index = i; }
        }
    }
    // Silent, as showSubframe() is called here; and in live mode without scrolling to the row, which would take the
    // table away from where the user has scrolled it
    DataTable* t = ui->subframesTable;
    const QSignalBlocker block(t);
    t->setAutoScroll(!keep);
    t->selectRow(std::max(0, t->rowOfKey(index)));
    t->setAutoScroll(true);
    showSubframe(index);
}

void NavMessagePage::showChannel()
{
    DataTable* subframes_ = ui->subframesTable;
    DataTable* words_ = ui->wordsTable;
    DataTable* bitmap_ = ui->bitmapTable;
    DataTable* fields_ = ui->fieldsTable;
    QLabel* header_ = ui->headerLabel;
    // Start from empty tables, so that an early return leaves nothing stale on screen
    subframes_->beginFill(0);
    subframes_->endFill();
    for (DataTable* t : {words_, bitmap_, fields_}) { t->beginFill(0); t->endFill(); }
    header_->clear();
    const NavChannel* chosen = chosenChannel();
    if (!chosen) return;
    const NavChannel& n = *chosen;
    if (!isGlonass(n.prn)) setSubframeColumns(isGalileo(n.prn));
    if (isGlonass(n.prn)) {
        // GLONASS: one row per 2 s string, with titles and columns of its own
        ui->subframesGroup->setTitle(tr("Strings (select one)"));
        ui->wordsGroup->setTitle(tr("String: Hamming check over the data bits"));
        ui->bitmapGroup->setTitle(tr("Bit map of the string, b85 first, 30 to a row (colour = field, hover for its name, stronger colour = failed its check)"));
        subframes_->setColumns({tr("#"), tr("Start ms"), tr("String"), tr("Time (s of day)"), tr("Hamming"), tr("Polarity"), tr("Content")});
        words_->setColumns({tr("Bits b85..b1"), tr("Check bits b8..b1"), tr("Status")});
        header_->setText(tr("   %1: %2 of %3 strings pass the Hamming check. %4")
                             .arg(satName(n.prn)).arg(n.parityOkWords).arg(n.parityTotalWords).arg(n.status));
        // Columns: index (red if the check failed), tracking ms of the string's first data bit, string number m,
        // GLONASS time of day at its start (once timing is known), Hamming result, polarity, what the string carries
        subframes_->beginFill(int(n.gloStrings.size()));
        for (int i = 0; i < int(n.gloStrings.size()); ++i) {
            const GlonassString& s = n.gloStrings[size_t(i)];
            subframes_->setNum(i, 0, i, 0, s.hammingOk ? QColor() : badColor());
            subframes_->setKey(i, i);
            subframes_->setNum(i, 1, s.startMs, 0);
            subframes_->setNum(i, 2, s.number, 0);
            subframes_->setText(i, 3, s.time >= 0 ? QString::number(s.time, 'f', 0) : QStringLiteral("-"));
            subframes_->setText(i, 4, s.hammingOk ? tr("OK") : tr("FAIL"), s.hammingOk ? goodColor() : badColor());
            subframes_->setText(i, 5, s.inverted ? tr("inverted") : tr("normal"));
            subframes_->setText(i, 6, glo::stringDescription(s.number));
        }
        subframes_->endFill();
        selectUnit(n);
        return;
    }
    if (isGalileo(n.prn)) {
        header_->setText(tr("   %1: %2 of %3 I/NAV words pass the CRC. %4")
                             .arg(satName(n.prn)).arg(n.parityOkWords).arg(n.parityTotalWords).arg(n.status));
        // Columns: index (red if the CRC failed), start in ms (startMs counts 4 ms code periods), word type, GST time
        // of week at the word's start for the types that carry it, CRC, polarity, what the word type carries
        subframes_->beginFill(int(n.inavWords.size()));
        for (int i = 0; i < int(n.inavWords.size()); ++i) {
            const InavWord& w = n.inavWords[size_t(i)];
            const QColor bg = w.crcOk ? QColor() : badColor();
            subframes_->setNum(i, 0, i, 0, bg);
            subframes_->setKey(i, i);
            subframes_->setNum(i, 1, w.startMs * kE1CodeMs, 0);
            subframes_->setNum(i, 2, w.type, 0);
            subframes_->setText(i, 3, w.hasTow ? QString::number(w.tow, 'f', 0) : QStringLiteral("-"));
            subframes_->setText(i, 4, w.hasTow ? nav::towText(w.tow) : QStringLiteral("-"));
            subframes_->setText(i, 5, w.crcOk ? tr("OK") : tr("FAIL"), w.crcOk ? goodColor() : badColor());
            subframes_->setText(i, 6, w.inverted ? tr("inverted") : tr("normal"));
            subframes_->setText(i, 7, inav::wordDescription(w.type));
        }
        subframes_->endFill();
        selectUnit(n);
        return;
    }
    // GPS LNAV subframes
    header_->setText(tr("   PRN %1: %2 subframes, %3/%4 words pass parity. %5")
                         .arg(n.prn).arg(n.subframes.size()).arg(n.parityOkWords).arg(n.parityTotalWords).arg(n.status));
    // Columns: index (red unless all ten words pass parity), tracking ms of the preamble's first bit, index in the
    // channel's bit stream, subframe ID, page (subframes 4/5), HOW TOW count (6 s units, refers to the next
    // subframe), time of week at this subframe's start in s and as day/time, words passing parity, polarity, HOW
    // alert, anti-spoof and integrity status flags, whether the TOW fits the subframe's position, content
    subframes_->beginFill(int(n.subframes.size()));
    for (int i = 0; i < int(n.subframes.size()); ++i) {
        const Subframe& sf = n.subframes[size_t(i)];
        const QColor bg = sf.allParityOk() ? QColor() : badColor();
        subframes_->setNum(i, 0, i, 0, bg);
        subframes_->setKey(i, i);
        subframes_->setNum(i, 1, sf.startMs, 0);
        subframes_->setNum(i, 2, sf.startBit, 0);
        subframes_->setNum(i, 3, sf.id, 0);
        subframes_->setText(i, 4, sf.page ? QString::number(sf.page) : QStringLiteral("-"));
        subframes_->setNum(i, 5, sf.towCount, 0);
        subframes_->setNum(i, 6, sf.towStart, 0);
        subframes_->setText(i, 7, nav::towText(sf.towStart));
        subframes_->setText(i, 8, QStringLiteral("%1/10").arg(sf.parityOkCount), sf.allParityOk() ? goodColor() : badColor());
        subframes_->setText(i, 9, sf.inverted ? tr("inverted") : tr("normal"));
        subframes_->setText(i, 10, sf.alert ? tr("ALERT") : tr("-"), sf.alert ? badColor() : QColor());
        subframes_->setText(i, 11, sf.antiSpoof ? tr("on") : tr("off"));
        subframes_->setText(i, 12, sf.isf ? tr("1") : tr("0"));
        subframes_->setText(i, 13, sf.towConsistent ? tr("yes") : tr("NO"), sf.towConsistent ? QColor() : badColor());
        subframes_->setText(i, 14, contentOf(sf));
    }
    subframes_->endFill();
    selectUnit(n);
}

void NavMessagePage::showSubframe(int index)
{
    DataTable* words_ = ui->wordsTable;
    DataTable* bitmap_ = ui->bitmapTable;
    DataTable* fields_ = ui->fieldsTable;
    const NavChannel* chosen = chosenChannel();
    if (!chosen) return;
    const NavChannel& n = *chosen;
    unitSample_ = startSample(*rx_, n, index);
    if (isGlonass(n.prn)) {
        showGlonassString(n, index);
        return;
    }
    if (isGalileo(n.prn)) {
        showInavWord(n, index);
        return;
    }
    if (index < 0 || index >= int(n.subframes.size())) return;
    const Subframe& sf = n.subframes[size_t(index)];

    // words
    // One row per 30-bit word: received bits D1..D30 (polarity corrected), source data bits d1..d24 (D1..D24
    // inverted when D30* of the previous word is 1), the same in hex, D29* D30*, received and computed parity
    // D25..D30 and the result. Rows of words that fail parity are red; bit columns use a monospaced font.
    words_->beginFill(10);
    QFont mono(QStringLiteral("Consolas"));
    mono.setStyleHint(QFont::Monospace);
    for (int w = 0; w < 10; ++w) {
        const NavWord& nw = sf.words[w];
        const QColor bg = nw.parityOk ? QColor() : badColor();
        words_->setNum(w, 0, w + 1, 0, bg);
        words_->setText(w, 1, w == 0 ? tr("TLM") : (w == 1 ? tr("HOW") : tr("Word %1").arg(w + 1)), bg);
        words_->setText(w, 2, bin(nw.raw30, 30), bg);
        words_->setText(w, 3, bin(nw.data24, 24), bg);
        words_->setText(w, 4, QStringLiteral("0x%1").arg(nw.data24, 6, 16, QLatin1Char('0')).toUpper(), bg);
        words_->setText(w, 5, QStringLiteral("%1 %2").arg(nw.d29s).arg(nw.d30s), bg,
                        nw.d30s ? tr("D30* = 1: data bits d1..d24 are the complement of D1..D24") : tr("D30* = 0: data bits transmitted as-is"));
        words_->setText(w, 6, bin(nw.parityRx, 6), bg);
        words_->setText(w, 7, bin(nw.parityCalc, 6), bg);
        words_->setText(w, 8, nw.parityOk ? tr("OK") : tr("FAIL"), nw.parityOk ? goodColor() : badColor());
        for (int c = 2; c <= 7; ++c)
            if (QTableWidgetItem* it = words_->item(w, c)) it->setFont(mono);
    }
    words_->endFill();

    // fields
    // owner[b] is the index of the field that subframe bit b + 1 belongs to (-1: none). A field may have a second
    // segment elsewhere in the subframe (IODC, M_0, e, sqrt(A), ...), which belongs to it as well.
    const auto fields = nav::decodeFields(sf);
    std::vector<int> owner(300, -1);
    for (int i = 0; i < int(fields.size()); ++i) {
        const NavFieldDef& f = fields[size_t(i)].def;
        for (int b = 0; b < f.l1; ++b) owner[size_t(f.s1 - 1 + b)] = i;
        for (int b = 0; b < f.l2; ++b) owner[size_t(f.s2 - 1 + b)] = i;
    }
    // bit map
    // 10 rows (words, headed "1 TLM", "2 HOW", "3".."10") by 30 columns (bit within the word). Each cell holds a
    // source data bit d, coloured by its field and darkened when its word failed parity; the tooltip gives the bit
    // number within the subframe, the word, the bit within the word and the field name.
    bitmap_->setUpdatesEnabled(false);
    bitmap_->beginFill(10);
    QStringList vh;
    for (int w = 0; w < 10; ++w) vh << (w == 0 ? tr("1 TLM") : (w == 1 ? tr("2 HOW") : QString::number(w + 1)));
    bitmap_->setVerticalHeaderLabels(vh);
    for (int w = 0; w < 10; ++w)
        for (int b = 0; b < 30; ++b) {
            const int pos = 30 * w + b;
            const int o = owner[size_t(pos)];
            const QColor c = o >= 0 ? fieldColor(fields[size_t(o)].def, o) : QColor(255, 255, 255);
            const QString tip = o >= 0 ? QStringLiteral("Bit %1 (word %2, bit %3)\n%4").arg(pos + 1).arg(w + 1).arg(b + 1)
                                                .arg(fields[size_t(o)].def.name)
                                       : QStringLiteral("Bit %1").arg(pos + 1);
            bitmap_->setText(w, b, QString::number(sf.dataBits[size_t(pos)]), sf.words[w].parityOk ? c : c.darker(130), tip);
            bitmap_->item(w, b)->setTextAlignment(Qt::AlignCenter);
        }
    bitmap_->endFill(false);
    for (int c = 0; c < 30; ++c) bitmap_->setColumnWidth(c, 26);
    bitmap_->setUpdatesEnabled(true);

    // Fields table, one row per field of the subframe's layout: name (in its bit map colour), word(s), bit
    // range(s) within the subframe (1-based, two ranges for a split field), length, raw bits, raw value unsigned and
    // (for signed fields) two's complement, scale factor (LSB), value in ICD units, units, interpretation. A parity
    // field whose interpretation reports a failure is red.
    fields_->beginFill(int(fields.size()));
    for (int i = 0; i < int(fields.size()); ++i) {
        const DecodedField& d = fields[size_t(i)];
        const NavFieldDef& f = d.def;
        const QColor c = fieldColor(f, i);
        fields_->setText(i, 0, f.name, c);
        const int w1 = (f.s1 - 1) / 30 + 1;
        const int w2 = f.l2 > 0 ? (f.s2 - 1) / 30 + 1 : w1;
        fields_->setText(i, 1, w1 == w2 ? QString::number(w1) : QStringLiteral("%1 + %2").arg(w1).arg(w2));
        fields_->setText(i, 2, f.l2 > 0 ? QStringLiteral("%1-%2, %3-%4").arg(f.s1).arg(f.s1 + f.l1 - 1).arg(f.s2).arg(f.s2 + f.l2 - 1)
                                        : QStringLiteral("%1-%2").arg(f.s1).arg(f.s1 + f.l1 - 1));
        fields_->setNum(i, 3, f.totalBits(), 0);
        fields_->setText(i, 4, d.bitString);
        if (QTableWidgetItem* it = fields_->item(i, 4)) it->setFont(mono);
        fields_->setNum(i, 5, double(d.raw), 0);
        fields_->setText(i, 6, f.isSigned ? QString::number(d.rawSigned) : QStringLiteral("-"));
        fields_->setText(i, 7, f.scaleText);
        fields_->setText(i, 8, d.valueText);
        fields_->setText(i, 9, f.units);
        fields_->setText(i, 10, d.interpretation, f.kind == FieldKind::Parity && d.interpretation.contains("FAIL") ? badColor() : QColor());
    }
    fields_->endFill();
}

void NavMessagePage::showGlonassString(const NavChannel& n, int index)
{
    if (index < 0 || index >= int(n.gloStrings.size())) return;
    DataTable* words_ = ui->wordsTable;
    DataTable* bitmap_ = ui->bitmapTable;
    DataTable* fields_ = ui->fieldsTable;
    const GlonassString& s = n.gloStrings[size_t(index)];
    QFont mono(QStringLiteral("Consolas"));
    mono.setStyleHint(QFont::Monospace);
    // bits[] is indexed by ICD bit number 1..85; the string is written b85 first, as transmitted
    QString all, check;
    for (int b = glo::kStringBits; b >= 1; --b) all += QLatin1Char(s.bits[size_t(b)] ? '1' : '0');
    for (int b = 8; b >= 1; --b) check += QLatin1Char(s.bits[size_t(b)] ? '1' : '0');
    words_->beginFill(1);
    words_->setText(0, 0, all);
    words_->setText(0, 1, check);
    words_->setText(0, 2, s.hammingOk ? tr("OK") : tr("FAIL"), s.hammingOk ? goodColor() : badColor());
    words_->item(0, 0)->setFont(mono);
    words_->item(0, 1)->setFont(mono);
    words_->endFill();

    // owner[b] is the field that ICD bit b belongs to; a GLONASS field definition gives its top bit s1 and length
    // l1, so it covers bits s1 down to s1 - l1 + 1
    const auto fields = glo::decodeFields(s);
    std::vector<int> owner(size_t(glo::kStringBits) + 1, -1);
    for (int i = 0; i < int(fields.size()); ++i)
        for (int b = 0; b < fields[size_t(i)].def.l1; ++b) owner[size_t(fields[size_t(i)].def.s1 - b)] = i;
    // Bit map: 85 bits, b85 first, 30 to a row: rows start at b85, b55 and b25
    constexpr int kRows = 3;
    bitmap_->setUpdatesEnabled(false);
    bitmap_->beginFill(kRows);
    bitmap_->setVerticalHeaderLabels({QStringLiteral("b85"), QStringLiteral("b55"), QStringLiteral("b25")});
    for (int pos = 0; pos < glo::kStringBits; ++pos) {
        const int b = glo::kStringBits - pos, o = owner[size_t(b)];
        const QColor c = o >= 0 ? fieldColor(fields[size_t(o)].def, o) : QColor(255, 255, 255);
        const QString tip = o >= 0 ? QStringLiteral("b%1\n%2").arg(b).arg(fields[size_t(o)].def.name) : QStringLiteral("b%1").arg(b);
        bitmap_->setText(pos / 30, pos % 30, QString::number(s.bits[size_t(b)]), s.hammingOk ? c : c.darker(130), tip);
        bitmap_->item(pos / 30, pos % 30)->setTextAlignment(Qt::AlignCenter);
    }
    bitmap_->endFill(false);
    for (int c = 0; c < 30; ++c) bitmap_->setColumnWidth(c, 26);
    bitmap_->setUpdatesEnabled(true);

    // Fields table: the Word column holds the string number, Bits the ICD bit range from the top bit down, and
    // Scale the LSB value as a number (the GLONASS definitions carry no scale text)
    fields_->beginFill(int(fields.size()));
    for (int i = 0; i < int(fields.size()); ++i) {
        const DecodedField& d = fields[size_t(i)];
        const NavFieldDef& f = d.def;
        fields_->setText(i, 0, f.name, fieldColor(f, i));
        fields_->setText(i, 1, QString::number(s.number));
        fields_->setText(i, 2, f.l1 > 1 ? QStringLiteral("b%1-b%2").arg(f.s1).arg(f.s1 - f.l1 + 1) : QStringLiteral("b%1").arg(f.s1));
        fields_->setNum(i, 3, f.l1, 0);
        fields_->setText(i, 4, d.bitString);
        fields_->item(i, 4)->setFont(mono);
        fields_->setNum(i, 5, double(d.raw), 0);
        fields_->setText(i, 6, f.isSigned ? QString::number(d.rawSigned) : QStringLiteral("-"));
        fields_->setText(i, 7, QString::number(f.scale, 'g', 6));
        fields_->setText(i, 8, d.valueText);
        fields_->setText(i, 9, f.units);
        fields_->setText(i, 10, d.interpretation);
    }
    fields_->endFill();
}

// One I/NAV word: 128 bits laid out like a GPS subframe, 30 to a row
void NavMessagePage::showInavWord(const NavChannel& n, int index)
{
    if (index < 0 || index >= int(n.inavWords.size())) return;
    DataTable* words_ = ui->wordsTable;
    DataTable* bitmap_ = ui->bitmapTable;
    DataTable* fields_ = ui->fieldsTable;
    const InavWord& w = n.inavWords[size_t(index)];
    const QColor bg = w.crcOk ? QColor() : badColor();
    QFont mono(QStringLiteral("Consolas"));
    mono.setStyleHint(QFont::Monospace);

    // Words table, one row: type, what it carries, the 128 bits, 32 hex digits and the CRC result
    QString bitText, hex;
    for (int b = 0; b < 128; ++b) bitText += QLatin1Char(w.bits[size_t(b)] ? '1' : '0');
    for (int b = 0; b < 128; b += 4) hex += QString::number(w.field(b, 4), 16).toUpper();
    words_->beginFill(1);
    words_->setNum(0, 0, w.type, 0, bg);
    words_->setText(0, 1, inav::wordDescription(w.type), bg);
    words_->setText(0, 2, bitText, bg);
    words_->setText(0, 3, QStringLiteral("0x") + hex, bg);
    words_->setText(0, 4, w.crcOk ? tr("CRC OK") : tr("CRC FAIL"), w.crcOk ? goodColor() : badColor());
    if (QTableWidgetItem* it = words_->item(0, 2)) it->setFont(mono);
    words_->endFill();

    // owner[b] is the field that word bit b + 1 belongs to; I/NAV field starts s1 are 1-based from the first bit of
    // the word type
    const auto fields = inav::decodeFields(w);
    std::vector<int> owner(128, -1);
    for (int i = 0; i < int(fields.size()); ++i)
        for (int b = 0; b < fields[size_t(i)].def.l1; ++b) owner[size_t(fields[size_t(i)].def.s1 - 1 + b)] = i;

    // Bit map: 5 rows of 30 bits (the last one partly filled); each row is headed by the number of its first bit
    const int rows = 5;
    bitmap_->setUpdatesEnabled(false);
    bitmap_->beginFill(rows);
    QStringList vh;
    for (int r = 0; r < rows; ++r) vh << QString::number(r * 30 + 1);
    bitmap_->setVerticalHeaderLabels(vh);
    for (int pos = 0; pos < 128; ++pos) {
        const int o = owner[size_t(pos)];
        const QColor c = o >= 0 ? fieldColor(fields[size_t(o)].def, o) : QColor(255, 255, 255);
        const QString tip = o >= 0 ? QStringLiteral("Bit %1\n%2").arg(pos + 1).arg(fields[size_t(o)].def.name)
                                   : QStringLiteral("Bit %1").arg(pos + 1);
        bitmap_->setText(pos / 30, pos % 30, QString::number(w.bits[size_t(pos)]), w.crcOk ? c : c.darker(130), tip);
        bitmap_->item(pos / 30, pos % 30)->setTextAlignment(Qt::AlignCenter);
    }
    bitmap_->endFill(false);
    for (int c = 0; c < 30; ++c) bitmap_->setColumnWidth(c, 26);
    bitmap_->setUpdatesEnabled(true);

    // Fields table: the Word column holds the word type. The raw value of fields wider than 64 bits (the 80-bit
    // almanac block of word 10, the spare bits of word 0, the undecoded data of other types) does not fit and shows
    // as "-".
    fields_->beginFill(int(fields.size()));
    for (int i = 0; i < int(fields.size()); ++i) {
        const DecodedField& d = fields[size_t(i)];
        const NavFieldDef& f = d.def;
        fields_->setText(i, 0, f.name, fieldColor(f, i));
        fields_->setText(i, 1, QString::number(w.type));
        fields_->setText(i, 2, QStringLiteral("%1-%2").arg(f.s1).arg(f.s1 + f.l1 - 1));
        fields_->setNum(i, 3, f.totalBits(), 0);
        fields_->setText(i, 4, d.bitString);
        if (QTableWidgetItem* it = fields_->item(i, 4)) it->setFont(mono);
        fields_->setText(i, 5, f.totalBits() <= 64 ? QString::number(d.raw) : QStringLiteral("-"));
        fields_->setText(i, 6, f.isSigned ? QString::number(d.rawSigned) : QStringLiteral("-"));
        fields_->setText(i, 7, f.scaleText);
        fields_->setText(i, 8, d.valueText);
        fields_->setText(i, 9, f.units);
        fields_->setText(i, 10, d.interpretation);
    }
    fields_->endFill();
}

} // namespace gui
