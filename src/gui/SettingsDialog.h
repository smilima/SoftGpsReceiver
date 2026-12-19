/// @file SettingsDialog.h
/// @brief The Settings dialog: edits a copy of the receiver settings (input, acquisition, tracking, navigation, live).
///
/// MainWindow::onSettings() opens it modally with the current gnss::ReceiverSettings and, on OK, takes settings()
/// and saves them. The form is SettingsDialog.ui, with one tab per group of settings.

#pragma once

#include "core/Settings.h"

#include <QDialog>

QT_BEGIN_NAMESPACE
namespace Ui { class SettingsDialog; }
QT_END_NAMESPACE

namespace gui {

/// Modal dialog that shows the receiver settings in the widgets of SettingsDialog.ui and returns the edited copy.
///
/// Frequencies are shown in MHz and kept in Hz. The combo boxes list their items in enum order, so a combo box's
/// index is the enum value. On the Live tab each radio's settings, and the processing settings, sit in a checkable
/// group that opens or closes them; the group of the chosen live source opens by itself. Restore Defaults shows the
/// default settings but keeps the sampling frequency, IF and sample format the dialog shows at that moment.
class SettingsDialog : public QDialog
{
    Q_OBJECT
public:
    /// Builds the dialog and shows the given settings.
    /// @param s The settings to edit; copied, so that the fields the dialog does not show are kept (settings()).
    /// @param parent Parent widget (the main window).
    explicit SettingsDialog(const gnss::ReceiverSettings& s, QWidget* parent = nullptr);
    /// Deletes the Designer form.
    ~SettingsDialog() override;
    /// Returns the settings as the dialog shows them: the copy given to the constructor with every field the dialog
    /// edits replaced. A GPS PRN list such as "1-5,9" is expanded and limited to PRNs 1 to 32; an empty or invalid list
    /// means all 32.
    /// @return The edited settings.
    gnss::ReceiverSettings settings() const;

private:
    /// Shows settings in the widgets (also used by Restore Defaults) and opens the group of the chosen live source.
    /// @param s The settings to show.
    void load(const gnss::ReceiverSettings& s);
    /// Updates the line of derived values under the sampling and IF frequencies: samples per millisecond, samples
    /// per C/A chip, IF / fs and fs / 4. Called when either frequency changes.
    void updateDerived();
    /// Opens the group of settings of the live source chosen in the Live source combo box (the processing group for a
    /// replay, for its replay speed). Called when the choice changes and by load().
    void openSourceGroup();

    Ui::SettingsDialog* ui;              ///< Widgets of SettingsDialog.ui; owned, deleted in the destructor.
    gnss::ReceiverSettings base_;        ///< The settings given to the constructor; settings() starts from them.
};

} // namespace gui
