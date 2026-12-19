/// @file PopOutWindow.cpp
/// @brief Implementation of PopOutWindow: moving a plot between its page and a window of its own.

#include "PopOutWindow.h"

#include "GuiUtil.h"

#include <QCloseEvent>
#include <QFrame>
#include <QLabel>
#include <QLayout>
#include <QMenu>
#include <QPushButton>
#include <QScreen>
#include <QShortcut>
#include <QSplitter>
#include <QStackedWidget>
#include <QTabWidget>
#include <QVBoxLayout>

namespace gui {

namespace {

/// Swaps one widget for another in the splitter or layout of the first one's parent, in the same place: the same
/// splitter slot, or the same layout item (grid cell, stretch, alignment), however deeply the layout is nested.
/// The widget taken out keeps its parent when it was in a layout, and loses it when it was in a splitter.
/// @param from The widget in place now.
/// @param to The widget to put in its place.
/// @return true if `from` was found and replaced.
bool swapWidgets(QWidget* from, QWidget* to)
{
    QWidget* holder = from->parentWidget();
    if (auto* splitter = qobject_cast<QSplitter*>(holder)) {
        const int i = splitter->indexOf(from);
        if (i < 0) return false;
        splitter->replaceWidget(i, to);
        return true;
    }
    if (!holder || !holder->layout()) return false;
    // replaceWidget() searches the nested layouts too; the item it returns, which held `from`, is the caller's
    QLayoutItem* old = holder->layout()->replaceWidget(from, to);
    delete old;
    return old != nullptr;
}

/// Names a plot for its window title: the tabs that hold it, outermost first, then its title, such as
/// "Tracking - Channel detail - Prompt I/Q".
/// @param plot The plot, still in its page.
/// @return The name; "Plot" if there is no tab and no title.
QString plotName(const QWidget* plot)
{
    QStringList parts;
    const QString title = plot->property("title").toString();
    if (!title.isEmpty()) parts << title;
    // A tab's page is a child of the tab widget's QStackedWidget
    for (const QWidget* w = plot; w && w->parentWidget(); w = w->parentWidget()) {
        auto* stack = qobject_cast<QStackedWidget*>(w->parentWidget());
        auto* tabs = stack ? qobject_cast<QTabWidget*>(stack->parentWidget()) : nullptr;
        if (tabs && tabs->indexOf(const_cast<QWidget*>(w)) >= 0)
            parts.prepend(tabs->tabText(tabs->indexOf(const_cast<QWidget*>(w))).remove(QLatin1Char('&')));
    }
    return parts.isEmpty() ? PopOutWindow::tr("Plot") : parts.join(QStringLiteral(" - "));
}

} // namespace

PopOutWindow* PopOutWindow::popOut(QWidget* plot)
{
    if (!plot) return nullptr;
    if (PopOutWindow* w = of(plot)) {
        w->raise();
        w->activateWindow();
        return w;
    }
    // Read while the plot is still in its page
    const QString name = plotName(plot);
    QWidget* owner = plot->window();
    PageBase* page = nullptr;
    for (QWidget* w = plot->parentWidget(); w && !page; w = w->parentWidget()) page = qobject_cast<PageBase*>(w);

    // The placeholder: a framed note with a button that brings the plot back. It asks for the room the plot asked
    // for, so the rest of the page keeps its layout.
    auto* placeholder = new QFrame;
    placeholder->setObjectName(QStringLiteral("popOutPlaceholder"));
    placeholder->setFrameShape(QFrame::StyledPanel);
    placeholder->setSizePolicy(plot->sizePolicy());
    placeholder->setMinimumSize(plot->minimumSize());
    auto* note = new QLabel(tr("This plot is open in a window of its own."), placeholder);
    note->setAlignment(Qt::AlignCenter);
    auto* back = new QPushButton(tr("Put it back"), placeholder);
    auto* lay = new QVBoxLayout(placeholder);
    lay->addStretch();
    lay->addWidget(note);
    lay->addWidget(back, 0, Qt::AlignHCenter);
    lay->addStretch();
    // Moving a widget hides it, so whether the page shows the plot is read first; the placeholder and then the plot
    // in its window are shown or hidden to match (a page may hide a plot it has nothing for)
    const bool shown = !plot->isHidden();
    if (!swapWidgets(plot, placeholder)) {
        delete placeholder;
        return nullptr;
    }
    placeholder->setVisible(shown);

    auto* window = new PopOutWindow(plot, placeholder, page, name, owner);
    plot->setVisible(shown);
    connect(back, &QPushButton::clicked, window, &QWidget::close);
    window->show();
    return window;
}

PopOutWindow* PopOutWindow::of(const QWidget* plot)
{
    if (!plot) return nullptr;
    auto* w = qobject_cast<PopOutWindow*>(plot->window());
    return w && w->plot_ == plot ? w : nullptr;
}

void PopOutWindow::addMenuAction(QMenu& menu, QWidget* plot)
{
    // Queued: the plot changes parent only after the menu, and the mouse event that opened it, are done with it
    if (PopOutWindow* w = of(plot)) {
        menu.addAction(tr("Put back in the page"), w, [w] {
            QMetaObject::invokeMethod(w, [w] { w->close(); }, Qt::QueuedConnection);
        });
    } else {
        QPointer<QWidget> p(plot);
        menu.addAction(tr("Open in its own window"), plot, [p] {
            QMetaObject::invokeMethod(p, [p] { if (p) popOut(p); }, Qt::QueuedConnection);
        });
    }
}

PopOutWindow::PopOutWindow(QWidget* plot, QWidget* placeholder, PageBase* page, const QString& title, QWidget* owner)
    : QWidget(owner, Qt::Window), plot_(plot), placeholder_(placeholder), page_(page)
{
    setAttribute(Qt::WA_DeleteOnClose);
    setWindowTitle(title);
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(4, 4, 4, 4);
    lay->addWidget(plot);
    // Read-only whenever its page is: the placeholder, a child of the page, is told when that changes
    plot->setEnabled(placeholder->isEnabled());
    placeholder->installEventFilter(this);
    // Escape closes the window, like a dialog
    auto* esc = new QShortcut(QKeySequence::Cancel, this);
    connect(esc, &QShortcut::activated, this, &QWidget::close);
    // About twice the size the plot had in the page, within 90 % of the screen and at least 640 x 480
    QSize size = plot->size() * 2;
    if (owner && owner->screen()) size = size.boundedTo(owner->screen()->availableGeometry().size() * 0.9);
    resize(size.expandedTo(QSize(640, 480)));
}

PopOutWindow::~PopOutWindow()
{
    putBack();
}

PageBase* PopOutWindow::page() const
{
    return page_;
}

void PopOutWindow::closeEvent(QCloseEvent* e)
{
    putBack();
    e->accept();
}

bool PopOutWindow::eventFilter(QObject* watched, QEvent* e)
{
    if (watched == placeholder_ && e->type() == QEvent::EnabledChange && plot_)
        plot_->setEnabled(placeholder_->isEnabled());
    return QWidget::eventFilter(watched, e);
}

void PopOutWindow::putBack()
{
    if (!plot_ || !placeholder_) return;
    QWidget* plot = plot_;
    plot_ = nullptr;
    placeholder_->removeEventFilter(this);
    plot->setEnabled(true);     // enabled or not with its page again
    // Shown or hidden as it is now: the page may have hidden or shown it meanwhile
    const bool shown = !plot->isHidden();
    if (!swapWidgets(placeholder_, plot))
        plot->setParent(placeholder_->parentWidget());   // at least back in the page, which still owns it
    plot->setVisible(shown);
    delete placeholder_.data();
}

} // namespace gui
