/// @file DataTable.cpp
/// @brief Implementation of DataTable: cells that sort numbers by value, row keys, CSV text, copy and export.

#include "DataTable.h"
#include "Theme.h"

#include <QApplication>
#include <QClipboard>
#include <QContextMenuEvent>
#include <QFile>
#include <QFileDialog>
#include <QHeaderView>
#include <QKeyEvent>
#include <QMenu>
#include <QScrollBar>
#include <QStyledItemDelegate>
#include <QTextStream>
#include <cmath>

namespace gui {

namespace {

/// Item data role holding a cell's numeric value for sorting (set by setNum() and setSci()). Any role from
/// Qt::UserRole up is free for the application.
constexpr int kSortRole = Qt::UserRole + 10;
/// Item data role holding a row's key, on its column 0 cell (setKey()).
constexpr int kKeyRole = Qt::UserRole + 11;

/// Table cell that sorts by its numeric value when both cells compared have one, and by text otherwise.
/// QTableWidgetItem alone compares the texts, which would put "10" before "9".
class SortItem : public QTableWidgetItem
{
public:
    using QTableWidgetItem::QTableWidgetItem;
    /// Compares with another cell of the same column, for sorting.
    /// @param o The other cell.
    /// @return true if this cell sorts before o.
    bool operator<(const QTableWidgetItem& o) const override
    {
        const QVariant a = data(kSortRole), b = o.data(kSortRole);
        if (a.isValid() && b.isValid()) return a.toDouble() < b.toDouble();
        return text() < o.text();
    }
};

/// Draws the cells: their backgrounds, which pages give for the light theme, in the theme in use, and the text in a
/// colour that can be read on them.
class CellDelegate : public QStyledItemDelegate
{
public:
    using QStyledItemDelegate::QStyledItemDelegate;

protected:
    /// Sets what the style needs to draw a cell.
    /// @param option Where to set it.
    /// @param index The cell.
    void initStyleOption(QStyleOptionViewItem* option, const QModelIndex& index) const override
    {
        QStyledItemDelegate::initStyleOption(option, index);
        if (option->backgroundBrush.style() == Qt::NoBrush) return;
        const QColor back = Theme::cell(option->backgroundBrush.color());
        option->backgroundBrush = back;
        const QColor text = Theme::current().text;
        option->palette.setColor(QPalette::Text, Theme::contrast(text, back) >= 4.5 ? text : Theme::textOn(back));
    }
};

} // namespace

DataTable::DataTable(QWidget* parent) : QTableWidget(parent)
{
    setAlternatingRowColors(true);
    setSelectionBehavior(QAbstractItemView::SelectRows);
    setEditTriggers(QAbstractItemView::NoEditTriggers);
    verticalHeader()->setDefaultSectionSize(fontMetrics().height() + 6);   // compact rows: one line of text
    verticalHeader()->setVisible(false);   // no row numbers
    horizontalHeader()->setHighlightSections(false);
    horizontalHeader()->setSectionsMovable(true);   // the user may drag columns into another order
    setWordWrap(false);
    setItemDelegate(new CellDelegate(this));
}

void DataTable::setColumns(const QStringList& headers)
{
    QStringList old;
    for (int c = 0; c < columnCount(); ++c)
        old << (horizontalHeaderItem(c) ? horizontalHeaderItem(c)->text() : QString());
    if (old == headers) return;
    forgetScroll();                 // another table: it starts at its top left
    setColumnCount(int(headers.size()));
    setHorizontalHeaderLabels(headers);
}

void DataTable::forgetScroll()
{
    scroll_ = QPoint();
}

void DataTable::beginFill(int rows)
{
    // With sorting on, a row would move as soon as its cell in the sort column is set
    setSortingEnabled(false);
    // An empty table has nothing to scroll, so its position says nothing: pages empty a table before they fill it
    if (rowCount() > 0) scroll_ = QPoint(horizontalScrollBar()->value(), verticalScrollBar()->value());
    clearContents();
    setRowCount(rows);
}

void DataTable::endFill(bool resizeColumns)
{
    if (resizeColumns) resizeColumnsToContents();
    setSortingEnabled(sortable_);   // sorts the rows again by the column the user chose
    if (rowCount() == 0 || scroll_.isNull()) return;
    updateGeometries();             // the scroll bars take their new ranges now, not at the next layout
    horizontalScrollBar()->setValue(scroll_.x());
    verticalScrollBar()->setValue(scroll_.y());
}

QTableWidgetItem* DataTable::item_(int r, int c)
{
    // Cells are created on first use: as SortItem, so that they sort numbers by value
    QTableWidgetItem* it = item(r, c);
    if (!it) {
        it = new SortItem();
        setItem(r, c, it);
    }
    return it;
}

void DataTable::setText(int r, int c, const QString& text, const QColor& bg, const QString& tip)
{
    QTableWidgetItem* it = item_(r, c);
    it->setText(text);
    if (bg.isValid()) it->setBackground(bg);
    if (!tip.isEmpty()) it->setToolTip(tip);
}

void DataTable::setNum(int r, int c, double v, int prec, const QColor& bg)
{
    QTableWidgetItem* it = item_(r, c);
    it->setText(std::isfinite(v) ? QString::number(v, 'f', prec) : QStringLiteral("-"));
    // the value itself, for numeric sorting
    it->setData(kSortRole, v);
    it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
    if (bg.isValid()) it->setBackground(bg);
}

void DataTable::setSci(int r, int c, double v, int prec, const QColor& bg)
{
    QTableWidgetItem* it = item_(r, c);
    it->setText(std::isfinite(v) ? QString::number(v, 'g', prec) : QStringLiteral("-"));
    it->setData(kSortRole, v);
    it->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
    if (bg.isValid()) it->setBackground(bg);
}

void DataTable::setKey(int r, const QVariant& key)
{
    item_(r, 0)->setData(kKeyRole, key);
}

QVariant DataTable::keyOfRow(int r) const
{
    const QTableWidgetItem* it = item(r, 0);
    return it ? it->data(kKeyRole) : QVariant();
}

QVariant DataTable::currentKey() const
{
    const int r = currentRow();
    return r >= 0 ? keyOfRow(r) : QVariant();
}

int DataTable::rowOfKey(const QVariant& key) const
{
    for (int r = 0; r < rowCount(); ++r)
        if (keyOfRow(r) == key) return r;
    return -1;
}

QString DataTable::toCsv(bool selectionOnly) const
{
    QString out;
    QTextStream ts(&out);
    // CSV quoting: a field with a comma or a double quote goes in quotes, inner quotes doubled
    auto esc = [](QString s) {
        if (s.contains(',') || s.contains('"')) s = '"' + s.replace('"', "\"\"") + '"';
        return s;
    };
    QStringList hdr;
    for (int c = 0; c < columnCount(); ++c)
        hdr << esc(horizontalHeaderItem(c) ? horizontalHeaderItem(c)->text() : QString());
    ts << hdr.join(',') << '\n';
    for (int r = 0; r < rowCount(); ++r) {
        // A row counts as selected if any of its cells is (rows are selected whole)
        if (selectionOnly) {
            bool sel = false;
            for (int c = 0; c < columnCount() && !sel; ++c)
                if (item(r, c) && item(r, c)->isSelected()) sel = true;
            if (!sel) continue;
        }
        QStringList row;
        for (int c = 0; c < columnCount(); ++c) row << esc(item(r, c) ? item(r, c)->text() : QString());
        ts << row.join(',') << '\n';
    }
    return out;
}

void DataTable::copySelection()
{
    // Tab-separated text pastes into a spreadsheet as cells. Every comma becomes a tab, including commas inside a
    // quoted field.
    QApplication::clipboard()->setText(toCsv(true).replace(',', '\t'));
}

void DataTable::exportCsv()
{
    const QString fn = QFileDialog::getSaveFileName(this, tr("Export table"), QString(), tr("CSV files (*.csv)"));
    if (fn.isEmpty()) return;
    QFile f(fn);
    if (f.open(QIODevice::WriteOnly | QIODevice::Text)) f.write(toCsv(false).toUtf8());
}

void DataTable::keyPressEvent(QKeyEvent* e)
{
    // The platform's copy key (Ctrl+C on Windows)
    if (e->matches(QKeySequence::Copy)) { copySelection(); return; }
    QTableWidget::keyPressEvent(e);
}

void DataTable::contextMenuEvent(QContextMenuEvent* e)
{
    QMenu m(this);
    m.addAction(tr("Copy selected rows"), this, &DataTable::copySelection);
    m.addAction(tr("Copy whole table"), this, [this] { QApplication::clipboard()->setText(toCsv(false).replace(',', '\t')); });
    m.addAction(tr("Export to CSV..."), this, &DataTable::exportCsv);
    m.addSeparator();
    m.addAction(tr("Resize columns"), this, [this] { resizeColumnsToContents(); });
    m.exec(e->globalPos());
}

} // namespace gui
