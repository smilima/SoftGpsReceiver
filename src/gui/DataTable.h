/// @file DataTable.h
/// @brief Read-only results table used by every page: numeric sorting, row keys, copy and CSV export.
///
/// DataTable is promoted from QTableWidget in the pages' .ui forms. A page fills it in its refresh() with
/// beginFill(), setText() / setNum() / setSci() / setKey() for each cell, and endFill(). GUI thread only.

#pragma once

#include <QColor>
#include <QPoint>
#include <QStringList>
#include <QTableWidget>
#include <QVariant>

namespace gui {

/// QTableWidget with numeric sorting, copy (Ctrl+C) and CSV export.
///
/// Rows are selected whole and cannot be edited; the user may sort by any column (numbers by value, text by its
/// characters) and reorder the columns. Each row can carry a key, such as a satellite id, so that the page
/// finds the row again after the user has sorted the table. The right-click menu copies the selected rows or the
/// whole table (tab-separated, for a spreadsheet), exports it to CSV and fits the columns to their contents.
///
/// Background colours are given as the light theme has them; the cells are drawn in the theme in use (Theme::cell()),
/// with text that can be read on them.
class DataTable : public QTableWidget
{
    Q_OBJECT
public:
    /// Creates an empty table with alternating row colours, whole-row selection, no editing, compact rows without
    /// row numbers, movable columns and no word wrap.
    /// @param parent Parent widget.
    explicit DataTable(QWidget* parent = nullptr);

    /// Sets the number of columns and their header texts; does nothing if the table has them already.
    /// @param headers One header text per column.
    void setColumns(const QStringList& headers);
    /// Starts filling the table: switches sorting off (so that rows do not move while their cells are set), deletes
    /// every cell and sets the number of rows. The header texts stay.
    /// @param rows Number of rows the table will have.
    void beginFill(int rows);
    /// Ends filling: optionally fits the columns to their contents, and switches sorting back on, which sorts the
    /// rows by the column the user chose. The table is scrolled back to where it was before it was refilled, so a page
    /// that a live run refreshes stays where the user is reading.
    /// @param resizeColumns true to fit every column's width to its contents.
    void endFill(bool resizeColumns = true);
    /// Makes the next fill start at the top left instead of where the table was scrolled to.
    void forgetScroll();

    /// Sets the text of a cell, creating the cell if needed.
    /// @param r Row.
    /// @param c Column.
    /// @param text The text; the cell sorts by it (character codes, not the locale).
    /// @param bg Background colour; invalid to leave it as it is.
    /// @param tip Tooltip; empty to leave it as it is.
    void setText(int r, int c, const QString& text, const QColor& bg = QColor(), const QString& tip = QString());
    /// Sets a cell to a number with a fixed number of decimals ("-" if not finite), right-aligned and sorted by value.
    /// @param r Row.
    /// @param c Column.
    /// @param v The value.
    /// @param prec Decimals.
    /// @param bg Background colour; invalid to leave it as it is.
    void setNum(int r, int c, double v, int prec, const QColor& bg = QColor());
    /// Sets a cell to a number with prec significant digits ('g' format, "-" if not finite), right-aligned and
    /// sorted by value.
    /// @param r Row.
    /// @param c Column.
    /// @param v The value.
    /// @param prec Significant digits.
    /// @param bg Background colour; invalid to leave it as it is.
    void setSci(int r, int c, double v, int prec = 8, const QColor& bg = QColor());
    /// Attaches a key to a row (stored on its column 0 cell, which it creates if needed). The key moves with the row
    /// when the table is sorted.
    /// @param r Row.
    /// @param key Any value that identifies the row, e.g. a satellite id or an index into the page's data.
    void setKey(int r, const QVariant& key);              // stored on column 0
    /// Returns the key of a row.
    /// @param r Row as displayed (after sorting).
    /// @return The key, or an invalid QVariant if the row has none.
    QVariant keyOfRow(int r) const;
    /// Returns the key of the current row.
    /// @return The key, or an invalid QVariant if there is no current row or it has no key.
    QVariant currentKey() const;
    /// Finds the row that carries a key.
    /// @param key The key to look for.
    /// @return The row as displayed, or -1 if no row has that key.
    int rowOfKey(const QVariant& key) const;

    /// Returns the table as CSV text: a header line, then one line per row in the displayed order. Columns are in
    /// their original order even if the user moved them. Fields containing a comma or a double quote are quoted,
    /// with inner quotes doubled.
    /// @param selectionOnly true for only the rows that have a selected cell.
    /// @return The CSV text, lines ending in '\n'.
    QString toCsv(bool selectionOnly) const;

public slots:
    /// Copies the selected rows, with the header line, to the clipboard as tab-separated text (Ctrl+C or the menu).
    void copySelection();
    /// Asks for a file name and writes the whole table there as CSV in UTF-8.
    void exportCsv();

protected:
    /// Copies the selected rows on the standard copy key (Ctrl+C); passes every other key to QTableWidget.
    void keyPressEvent(QKeyEvent* e) override;
    /// Shows the menu: copy selected rows, copy whole table, export to CSV, resize columns.
    void contextMenuEvent(QContextMenuEvent* e) override;

private:
    /// Returns the cell at (r, c), creating it (as a cell that sorts numbers by value) if it does not exist yet.
    QTableWidgetItem* item_(int r, int c);
    bool sortable_ = true;      ///< Sorting is switched back on by endFill(); always true at present.
    QPoint scroll_;             ///< Scroll bar values (horizontal, vertical) from before the last fill.
};

} // namespace gui
