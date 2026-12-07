///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// This compact dialog manages plugin repositories and package updates. Plugin
// activation deliberately remains in PluginConfigDialog because enabling a
// loaded plugin and selecting a package version are independent decisions.

#ifndef slic3r_GUI_PluginUpdateDialog_hpp_
#define slic3r_GUI_PluginUpdateDialog_hpp_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <wx/colour.h>

#include "RepositoryUpdatesDialogBase.hpp"

class wxBoxSizer;
class wxButton;
class wxFlexGridSizer;
class wxGridBagSizer;
class wxPanel;
class wxScrolledWindow;
class wxTextCtrl;

namespace Slic3r {
class PluginUpdater;
struct PluginAvailable;
struct PluginSync;
}

namespace Slic3r::GUI {

class PluginActivationDraft;

class PluginUpdateDialog : public RepositoryUpdatesDialogBase {
public:
    PluginUpdateDialog(wxWindow *parent, PluginUpdater &updater);
    ~PluginUpdateDialog() override;

private:
    void rebuild();
    void add_plugin_row(const PluginSync &plugin, wxFlexGridSizer &grid);
    void add_repository();
    // Ask for a local plugin folder and submit it to the updater for import.
    void load_package_directory();
    // Ask for a local plugin ZIP and submit it to the updater for import.
    void load_package_archive();
    void check_updates();
    void choose_version(const std::string &plugin_id);
    void install_latest(const std::string &plugin_id);
    void uninstall(const std::string &plugin_id);
    void clear_cache(const std::string &plugin_id);
    void begin_plugin_operation(const wxString &message);
    void finish_plugin_operation();
    void apply_plugin_operation_state();
    bool has_pending_changes() const;
    bool prepare_restart() const;
    bool save_changes();
    void save();
    // Do nothing without pending changes. Stop without restarting if the project and
    // preset checks or the save fail. Otherwise request a restart at exit.
    void save_and_restart();

    PluginUpdater &m_updater;
    std::unique_ptr<PluginActivationDraft> m_activation_draft;
    // All controls live below this panel, hidden until reconstruction finishes.
    wxPanel *m_content = nullptr;
    wxBoxSizer *m_main_sizer = nullptr;
    wxTextCtrl *m_repository_url = nullptr;
    wxButton *m_save_button = nullptr;
    wxButton *m_save_and_restart_button = nullptr;
    std::vector<wxWindow *> m_repository_action_controls;
    // Apply semantic backgrounds after the application themes ordinary controls.
    std::vector<std::pair<wxWindow *, wxColour>> m_version_colours;
};

// Lists every package version after its changelog has been loaded. Selecting a
// row downloads and validates that package immediately, but only records the
// requested version for installation during the next application startup.
class ChoosePluginVersionDialog : public RepositoryUpdatesDialogBase {
public:
    ChoosePluginVersionDialog(wxWindow *parent,
                              PluginUpdater &updater,
                              std::string plugin_id,
                              PluginActivationDraft &activation_draft);
    ~ChoosePluginVersionDialog() override;

private:
    void build();
    void schedule_version(const PluginAvailable &version);

    PluginUpdater &m_updater;
    std::string m_plugin_id;
    PluginActivationDraft &m_activation_draft;
    wxScrolledWindow *m_scroll = nullptr;
};

} // namespace Slic3r::GUI

#endif // slic3r_GUI_PluginUpdateDialog_hpp_
