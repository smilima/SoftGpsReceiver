/// @file PopOutWindow.h
/// @brief A window of its own for one plot of a page, so it can be viewed larger; closing it puts the plot back.
///
/// The right-click menu of every PlotWidget and SkyPlotWidget offers "Open in its own window" (addMenuAction()).
/// popOut() then moves the plot itself, not a copy, into a new PopOutWindow and leaves a placeholder in its place on
/// the page, so the page keeps filling the plot as before, also during a live run. Closing the window, or "Put it
/// back" on the placeholder, returns the plot to the same place in the same layout or splitter.

#pragma once

#include <QPointer>
#include <QWidget>

class QMenu;

namespace gui {

class PageBase;

/// A top-level window holding one plot taken out of its page, until it is closed.
///
/// The window belongs to the main window (it stays in front of it and goes with it) and deletes itself when closed,
/// after putting the plot back. A plot can go out and come back at any time, also during a live run, which locks its
/// view in its page and out of it alike (PageBase::setPlotsLocked()). MainWindow refreshes the page of every open
/// PopOutWindow with each live snapshot, not only the page on view, so that the plot keeps up.
class PopOutWindow : public QWidget
{
    Q_OBJECT
public:
    /// Moves a plot out of its page into a new window of its own and shows the window.
    ///
    /// A placeholder takes the plot's place in its layout (any kind, nested or not) or splitter. The window is
    /// titled after the tabs that hold the plot and the plot's title, such as "Tracking - Channel detail - Prompt
    /// I/Q", and opens about twice the plot's size, within the screen.
    /// @param plot A PlotWidget or SkyPlotWidget on a page.
    /// @return The window; the existing one if the plot is out already; nullptr if the plot is in no layout or
    /// splitter, where it stays.
    static PopOutWindow* popOut(QWidget* plot);
    /// Returns the window a plot is shown in while it is out of its page.
    /// @param plot The plot.
    /// @return The window, or nullptr if the plot is in its page.
    static PopOutWindow* of(const QWidget* plot);
    /// Adds the item that moves a plot between its page and a window of its own to the plot's right-click menu:
    /// "Open in its own window" while it is in its page, "Put back in the page" while it is out. The move happens
    /// once the menu has closed.
    /// @param menu The plot's menu.
    /// @param plot The plot.
    static void addMenuAction(QMenu& menu, QWidget* plot);

    /// Puts the plot back if it is still out, then frees the window.
    ~PopOutWindow() override;
    /// Returns the plot shown in the window.
    /// @return The plot, or nullptr once it is back in its page.
    QWidget* plot() const { return plot_; }
    /// Returns the page the plot came from.
    /// @return The page, or nullptr if the plot is in no page or the page is gone.
    PageBase* page() const;

protected:
    /// Puts the plot back in its page before the window closes (and deletes itself).
    /// @param e The close event; always accepted.
    void closeEvent(QCloseEvent* e) override;

private:
    /// Builds the window around a plot that has just been taken out of its page. Only popOut() makes one.
    /// @param plot The plot, which the window's layout takes.
    /// @param placeholder The widget now in the plot's place in the page.
    /// @param page The page of the plot, or nullptr.
    /// @param title The window title.
    /// @param owner The main window, which owns the window.
    PopOutWindow(QWidget* plot, QWidget* placeholder, PageBase* page, const QString& title, QWidget* owner);
    /// Puts the plot back where the placeholder is, in the same layout cell or splitter slot, and deletes the
    /// placeholder. Does nothing once the plot is back, or when the placeholder is
    /// gone (the page was deleted first: the plot then goes with this window).
    void putBack();

    QPointer<QWidget> plot_;           ///< The plot, while it is in this window.
    QPointer<QWidget> placeholder_;    ///< What stands in for the plot on its page.
    QPointer<PageBase> page_;          ///< The page the plot came from.
};

} // namespace gui
