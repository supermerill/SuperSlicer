///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// The dialog exposes the same repository lifecycle as vendor updates: add a
// description, fetch the release catalogue, then select a release to download
// and cache it for the next startup. A local folder or ZIP can be imported
// first and selected instead.
// It never touches a plugin DLL owned by this running process.
// Package buttons open the version selector. In the overview, ABI icons refer
// to the displayed version; coloured backgrounds refer only to a selection
// and distinguish its live identity from an installation pending restart.
// add_plugin_row() builds each overview row; its version tooltip names the slicer version of
// the startup selection, or of the displayed available version otherwise.
// Clicking the row button calls choose_version(), which loads release notes and opens
// ChoosePluginVersionDialog in its callback.
//     ChoosePluginVersionDialog::build() lists each build, explains disabled choices and
//     binds each button to schedule_version(), which passes the exact package and slicer
//     versions to the updater for the next startup.
//
// rebuild() binds the import buttons and registers them as repository controls.
//     load_package_directory() / load_package_archive() ask for a local package.
//         begin_plugin_operation() disables repository controls while the import runs.
//         PluginUpdater caches the selection without installing it.
//         repository_operation_callback() returns to the GUI thread.
//             finish_plugin_operation() recalculates which controls are enabled.
//             The callback then reports any error and rebuilds the package list.
// save_and_restart()
//     prepare_restart() checks for unsaved project and preset changes.
//     save_changes() saves pending plugin changes if closing is allowed.
//     EndModal() ends the dialog after saving succeeds.
//     GUI_App::restart_application() requests a restart at exit, or reports an
//         executable check failure and keeps the main window open.

#include "PluginUpdateDialog.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/dirdlg.h>
#include <wx/filedlg.h>
#include <wx/gbsizer.h>
#include <wx/msgdlg.h>
#include <wx/notebook.h>
#include <wx/panel.h>
#include <wx/scrolwin.h>
#include <wx/sizer.h>
#include <wx/statbmp.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/wupdlock.h>

#include "libslic3r/Api/host/Orchestrator.hpp"
#include "libslic3r/Api/host/Plugin.hpp"
#include "libslic3r/Plugins/PluginActivationConfig.hpp"
#include "libslic3r/Updater/PluginUpdater.hpp"
#include "libslic3r/Semver.hpp"
#include "libslic3r/Utils.hpp"

#include "I18N.hpp"
#include "GUI.hpp"
#include "GUI_App.hpp"
#include "PluginConfigDialog.hpp"
#include "Plater.hpp"
#include "UpdaterErrorMessages.hpp"
#include "format.hpp"
#include "wxExtensions.hpp"

namespace Slic3r::GUI {

namespace {

// Choose the compact status shown in the Upgrade column. The complete reason
// stays in the tooltip so the table remains easy to scan.
wxString plugin_package_load_label(const PluginPackageLoadReport &report);

// Format every issue recorded during startup, including the package path and
// plugin id when available. Multiple failures are kept because one package may
// register several plugin instances independently.
wxString plugin_package_load_tooltip(const PluginPackageLoadReport &report);

struct PackagePluginSummary {
    std::vector<std::string> ids;
    const PluginPackageLoadReport *report = nullptr;
};

PackagePluginSummary package_plugin_summary(const std::string &package_id)
{
    PackagePluginSummary summary;
    summary.report = Orchestrator::instance().plugin_package_load_report(package_id);
    if (summary.report == nullptr)
        return summary;

    std::set<std::string> ids(summary.report->registered_plugin_ids.begin(),
                              summary.report->registered_plugin_ids.end());
    for (const PluginPackageLoadIssue &issue : summary.report->issues)
        if (!issue.plugin_id.empty())
            ids.insert(issue.plugin_id);
    summary.ids.assign(ids.begin(), ids.end());
    return summary;
}

const PluginPackageLoadIssue *package_plugin_issue(const PluginPackageLoadReport *report,
                                                   const std::string &plugin_id)
{
    if (report == nullptr)
        return nullptr;
    for (const PluginPackageLoadIssue &issue : report->issues)
        if (issue.plugin_id == plugin_id)
            return &issue;
    return nullptr;
}

wxCheckBoxState plugin_activation_state(size_t active_count, size_t total_count)
{
    if (active_count == 0)
        return wxCHK_UNCHECKED;
    if (active_count == total_count)
        return wxCHK_CHECKED;
    return wxCHK_UNDETERMINED;
}

wxString plugin_display_name(const std::string &plugin_id)
{
    const Plugin *plugin = Orchestrator::instance().get_plugin(plugin_id);
    if (plugin == nullptr)
        return from_u8(plugin_id);

    const std::string translated_name =
        into_u8(I18N::translate_in_domain(plugin->get_name(), plugin->get_translation_domain()));
    if (translated_name.empty() || translated_name == plugin_id)
        return from_u8(plugin_id);
    return format(_L("%1% (%2%)"), from_u8(translated_name), from_u8(plugin_id));
}

wxString plugin_issue_tooltip(const PluginPackageLoadIssue &issue)
{
    wxString tooltip = from_u8(issue.detail);
    if (issue.system_error != 0)
        tooltip += format(_L("\nSystem error code: %1%."), issue.system_error);
    return tooltip;
}

wxString plugin_package_load_label(const PluginPackageLoadReport &report)
{
    if (report.issues.empty())
        return _L("Loaded");
    switch (report.issues.front().code) {
    case PluginPackageLoadErrorCode::PackageMissing:             return _L("Package missing");
    case PluginPackageLoadErrorCode::DependencyMissing:          return _L("Missing dependency");
    case PluginPackageLoadErrorCode::MissingAbiExport:
    case PluginPackageLoadErrorCode::ApiHeaderVersionMismatch:   return _L("Plugin API mismatch");
    case PluginPackageLoadErrorCode::PythonRuntimeUnavailable:   return _L("Python runtime missing");
    case PluginPackageLoadErrorCode::PythonReadFailed:
    case PluginPackageLoadErrorCode::PythonCompileFailed:
    case PluginPackageLoadErrorCode::PythonImportFailed:
    case PluginPackageLoadErrorCode::PythonRegistrationFailed:   return _L("Python error");
    case PluginPackageLoadErrorCode::InvalidPackage:             return _L("Invalid package");
    case PluginPackageLoadErrorCode::LibraryOpenFailed:          return _L("Load failed");
    case PluginPackageLoadErrorCode::MissingRegistrationExport:
    case PluginPackageLoadErrorCode::RegistrationFailed:
    case PluginPackageLoadErrorCode::NoPluginsRegistered:
    case PluginPackageLoadErrorCode::ConfiguredPluginMissing:    return _L("Registration failed");
    }
    return _L("Load failed");
}

wxString plugin_package_load_tooltip(const PluginPackageLoadReport &report)
{
    wxString tooltip = format(_L("Package: %1%\nPath: %2%"),
                              from_u8(report.package_id), from_u8(report.package_path));
    for (const PluginPackageLoadIssue &issue : report.issues) {
        tooltip += "\n\n";
        if (!issue.plugin_id.empty())
            tooltip += format(_L("Plugin: %1%\n"), from_u8(issue.plugin_id));
        tooltip += from_u8(issue.detail);
        if (issue.system_error != 0)
            tooltip += format(_L("\nSystem error code: %1%."), issue.system_error);
    }
    tooltip += "\n\n";
    tooltip += _L("Choose another version or reinstall the package to repair it.");
    return tooltip;
}

} // namespace

class PluginActivationDraft
{
public:
    PluginActivationDraft()
    {
        if (!has_data_dir()) {
            m_error = "The configuration directory is not initialized.";
            return;
        }

        m_config_path = plugin_activation_config_path(boost::filesystem::path(data_dir()));
        if (!read_plugin_activation_config(m_config_path, m_initial_config, m_error))
            return;
        // The persisted request can have been rejected at startup. Display the
        // effective inactive state until the user repairs its dependencies.
        for (const auto &[id, reason] : Orchestrator::instance().blocked_plugin_activations())
            m_initial_config.activated[id] = false;
        m_loaded = true;
    }

    bool available() const { return m_loaded; }
    bool dirty() const { return !m_changes.empty(); }
    const std::string &error() const { return m_error; }

    // Installation requests are persisted by the updater immediately. Compare
    // its selected set with the opening snapshot, including removed packages;
    // cache downloads and compatibility refreshes alone are not changes.
    // If the activation file could not be read when the dialog opened, there is no snapshot to compare.
    bool installation_changed(const std::vector<PluginSync> &plugins) const
    {
        if (!m_loaded)
            return false;
        size_t selected_count = 0;
        for (const PluginSync &plugin : plugins) {
            if (!plugin.is_installed)
                continue;
            ++selected_count;
            const std::map<std::string, PluginInstalledVersion>::const_iterator initial =
                m_initial_config.installed.find(plugin.description.id);
            if (initial == m_initial_config.installed.end() ||
                initial->second.package_version != plugin.installed_version.package_version ||
                initial->second.slicer_version != plugin.installed_version.slicer_version)
                return true;
        }
        return selected_count != m_initial_config.installed.size();
    }

    bool is_active(const std::string &plugin_id) const
    {
        const std::map<std::string, bool>::const_iterator change = m_changes.find(plugin_id);
        if (change != m_changes.end())
            return change->second;

        const std::map<std::string, bool>::const_iterator configured =
            m_initial_config.activated.find(plugin_id);
        return configured != m_initial_config.activated.end() ?
            configured->second : Orchestrator::instance().is_plugin_active(plugin_id);
    }

    size_t active_count(const std::vector<std::string> &plugin_ids) const
    {
        size_t count = 0;
        for (const std::string &plugin_id : plugin_ids)
            if (is_active(plugin_id))
                ++count;
        return count;
    }

    void set_active(const std::string &plugin_id,
                   const std::string &package_id,
                   bool active)
    {
        if (!m_loaded)
            return;
        // Toggling back to the initial effective value cancels the draft edit.
        const std::map<std::string, bool>::const_iterator configured = m_initial_config.activated.find(plugin_id);
        const bool initially_active = configured != m_initial_config.activated.end() ?
            configured->second : Orchestrator::instance().is_plugin_active(plugin_id);
        if (active == initially_active && Orchestrator::instance().blocked_plugin_activations().count(plugin_id) == 0) {
            m_changes.erase(plugin_id);
            m_package_ids.erase(plugin_id);
            return;
        }
        m_changes[plugin_id] = active;
        m_package_ids[plugin_id] = package_id;
    }

    void set_package_active(const std::string &package_id,
                            const std::vector<std::string> &plugin_ids,
                            bool active)
    {
        std::vector<std::string> current;
        for (const Plugin *plugin : Orchestrator::instance().registered_plugins())
            if (is_active(plugin->get_id())) current.push_back(plugin->get_id());
        const std::vector<std::string> selected = change_plugin_activation(
            wxGetActiveWindow(), current, plugin_ids, active);
        for (const Plugin *plugin : Orchestrator::instance().registered_plugins()) {
            const bool enabled = std::find(selected.begin(), selected.end(), plugin->get_id()) != selected.end();
            const std::string owner = plugin->get_package_root().empty() ? std::string() :
                boost::filesystem::path(plugin->get_package_root()).filename().string();
            set_active(plugin->get_id(), owner, enabled);
        }
        // Missing registrations have no row in the registry loop, but a refused
        // activation must still clear their persisted request in this draft.
        for (const std::string &id : plugin_ids)
            if (Orchestrator::instance().get_plugin(id) == nullptr)
                set_active(id, package_id, false);
    }

    bool save(std::string &error_message) const
    {
        if (!m_loaded) {
            error_message = m_error;
            return false;
        }
        if (m_changes.empty())
            return true;

        PluginActivationConfig config;
        if (!read_plugin_activation_config(m_config_path, config, error_message))
            return false;
        for (const auto &[id, reason] : Orchestrator::instance().blocked_plugin_activations())
            config.activated[id] = false;

        for (const auto &[plugin_id, active] : m_changes) {
            config.activated[plugin_id] = active;
            if (!active) {
                config.plugin_packages.erase(plugin_id);
                continue;
            }

            const std::map<std::string, std::string>::const_iterator package =
                m_package_ids.find(plugin_id);
            if (package != m_package_ids.end() && !package->second.empty())
                config.plugin_packages[plugin_id] = package->second;
        }

        std::vector<std::string> loaded_active_ids;
        for (const auto &[plugin_id, active] : config.activated)
            if (active && Orchestrator::instance().get_plugin(plugin_id) != nullptr)
                loaded_active_ids.emplace_back(plugin_id);
        if (!Orchestrator::instance().validate_plugin_activation(loaded_active_ids, error_message))
            return false;

        return write_plugin_activation_config(m_config_path, config, error_message);
    }

private:
    boost::filesystem::path m_config_path;
    PluginActivationConfig m_initial_config;
    std::map<std::string, bool> m_changes;
    std::map<std::string, std::string> m_package_ids;
    std::string m_error;
    bool m_loaded = false;
};

PluginUpdateDialog::PluginUpdateDialog(wxWindow *parent, PluginUpdater &updater)
    : RepositoryUpdatesDialogBase(parent, _L("Plugin Package Manager"))
    , m_updater(updater)
    , m_activation_draft(std::make_unique<PluginActivationDraft>())
{
    m_updater.reload_all_plugins();
    wxGetApp().update_config_option_translations();
    rebuild();
    CentreOnParent();
    // Recreate scaled icons and reapply semantic colours after theme changes.
    Bind(wxEVT_SYS_COLOUR_CHANGED, [this](wxSysColourChangedEvent &event) {
        event.Skip();
        rebuild();
    });
#ifdef __WXMSW__
    Bind(wxEVT_DPI_CHANGED, [this](wxDPIChangedEvent &event) {
        event.Skip();
        rebuild();
    });
#endif
}

PluginUpdateDialog::~PluginUpdateDialog() = default;

void PluginUpdateDialog::rebuild()
{
    // Balance Freeze/Thaw even when construction or icon loading throws.
    const wxWindowUpdateLocker update_lock(this);
    const bool first_build = m_main_sizer == nullptr;
    if (first_build) {
        m_content = new wxPanel(this, wxID_ANY);
        wxBoxSizer *frame = new wxBoxSizer(wxVERTICAL);
        frame->Add(m_content, 1, wxEXPAND | wxRESERVE_SPACE_EVEN_IF_HIDDEN);
        SetSizer(frame);
        m_main_sizer = new wxBoxSizer(wxVERTICAL);
        m_content->SetSizer(m_main_sizer);
    }
    // Freeze only protects existing native windows reliably. Hiding their
    // common parent also keeps newly created controls invisible at (0, 0).
    m_content->Hide();
    const ScopeGuard show_content([this] { m_content->Show(); });
    m_repository_action_controls.clear();
    m_version_colours.clear();
    m_save_button = nullptr;
    m_save_and_restart_button = nullptr;
    m_main_sizer->Clear(true);

    wxBoxSizer *repository_sizer = new wxBoxSizer(wxHORIZONTAL);
    m_repository_url = new wxTextCtrl(m_content, wxID_ANY);
    wxButton *add_button = new wxButton(m_content, wxID_ANY, _L("Add repository"));
    wxButton *load_button = new wxButton(m_content, wxID_ANY, _L("Load plugin folder"));
    wxButton *load_zip_button = new wxButton(m_content, wxID_ANY, _L("Load plugin ZIP"));
    wxButton *check_button = new wxButton(m_content, wxID_ANY, _L("Check for updates"));
    repository_sizer->Add(m_repository_url, 1, wxRIGHT, 6);
    repository_sizer->Add(add_button, 0, wxRIGHT, 6);
    repository_sizer->Add(load_button, 0, wxRIGHT, 6);
    repository_sizer->Add(load_zip_button, 0, wxRIGHT, 6);
    repository_sizer->Add(check_button, 0);
    m_main_sizer->Add(repository_sizer, 0, wxEXPAND | wxALL, 10);
    bind_repository_action(*add_button, [this](wxCommandEvent &) {
        add_repository();
    });
    bind_repository_action(*load_button, [this](wxCommandEvent &) {
        load_package_directory();
    });
    bind_repository_action(*load_zip_button, [this](wxCommandEvent &) {
        load_package_archive();
    });
    bind_repository_action(*check_button, [this](wxCommandEvent &) {
        check_updates();
    });
    m_repository_action_controls.emplace_back(m_repository_url);
    m_repository_action_controls.emplace_back(add_button);
    m_repository_action_controls.emplace_back(load_button);
    m_repository_action_controls.emplace_back(load_zip_button);
    m_repository_action_controls.emplace_back(check_button);

    wxFlexGridSizer *grid = new wxFlexGridSizer(7, 8, 10);
    grid->AddGrowableCol(1, 1);
    grid->Add(new wxStaticText(m_content, wxID_ANY, _L("Package")));
    grid->Add(new wxStaticText(m_content, wxID_ANY, _L("Description")));
    grid->Add(new wxStaticText(m_content, wxID_ANY, _L("Active plugins")));
    grid->Add(new wxStaticText(m_content, wxID_ANY, _L("Selected version")));
    grid->Add(FromDIP(20), FromDIP(1));
    grid->Add(new wxStaticText(m_content, wxID_ANY, _L("Upgrade")));
    grid->Add(new wxStaticText(m_content, wxID_ANY, _L("Uninstall")));

    const std::vector<PluginSync> plugins = m_updater.plugins();
    for (const PluginSync &plugin : plugins)
        add_plugin_row(plugin, *grid);
    if (plugins.empty()) {
        grid->Add(new wxStaticText(m_content, wxID_ANY, _L("No plugin repository is configured.")));
        for (int index = 0; index < 6; ++index)
            grid->AddSpacer(0);
    }
    m_main_sizer->Add(grid, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);

    wxBoxSizer *buttons = new wxBoxSizer(wxHORIZONTAL);
    wxButton *save = new wxButton(m_content, wxID_SAVE, _L("Save"));
    m_save_button = save;
    wxButton *save_and_restart = new wxButton(m_content, wxID_OK, _L("Save and restart"));
    m_save_and_restart_button = save_and_restart;
    wxButton *cancel = new wxButton(m_content, wxID_CANCEL, _L("Cancel"));
    buttons->AddStretchSpacer();
    buttons->Add(save, 0, wxRIGHT, 6);
    buttons->Add(save_and_restart, 0, wxRIGHT, 6);
    buttons->Add(cancel, 0);
    bind_repository_action(*save, [this](wxCommandEvent &) { this->save(); });
    bind_repository_action(*save_and_restart, [this](wxCommandEvent &) { this->save_and_restart(); });
    cancel->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { EndModal(wxID_CANCEL); });
    m_repository_action_controls.emplace_back(save);
    m_repository_action_controls.emplace_back(save_and_restart);
    m_main_sizer->Add(buttons, 0, wxEXPAND | wxALL, 10);
    apply_plugin_operation_state();
    // Newly created native controls start at (0, 0). Position them before
    // theming, which can cause synchronous native redraws and focus events.
    if (first_build)
        GetSizer()->Fit(this);
    Layout();
    m_content->Layout();
    wxGetApp().UpdateDlgDarkUI(this);
    // Keep semantic status colours and readable dark text after theme updates.
    for (const auto &[window, colour] : m_version_colours) {
        window->SetBackgroundColour(colour);
        window->SetForegroundColour(*wxBLACK);
    }
    Layout();
    m_content->Layout();
    Refresh();
}

void PluginUpdateDialog::add_plugin_row(const PluginSync &plugin,
                                        wxFlexGridSizer &grid)
{
    const std::string &plugin_id = plugin.description.id;
    const PluginAvailable *best = plugin.best_available();
    const bool has_compatible_version = best != nullptr;
    const wxString display_name = from_u8(
        plugin.description.full_name.empty() ? plugin_id : plugin.description.full_name);

    wxPanel *package_panel = new wxPanel(m_content, wxID_ANY);
    wxBoxSizer *package_sizer = new wxBoxSizer(wxHORIZONTAL);
    wxButton *package_button = new wxButton(package_panel, wxID_ANY, display_name);
    package_sizer->Add(package_button, 1, wxEXPAND);
    package_panel->SetSizer(package_sizer);
    if (plugin.is_bundled_exact()) {
        package_button->Enable(false);
        package_panel->SetToolTip(
            _L("This system package is supplied and synchronized by the application."));
    } else if (plugin.available_packages.empty()) {
        package_button->Enable(false);
        package_panel->SetToolTip(_L("No plugin package version is available in the local cache or repository."));
    } else {
        package_button->SetToolTip(_L("Choose a plugin package version and review its changelog."));
        bind_repository_action(*package_button, [this, plugin_id](wxCommandEvent &) { choose_version(plugin_id); });
        m_repository_action_controls.emplace_back(package_panel);
    }
    grid.Add(package_panel, 0, wxALIGN_CENTER_VERTICAL | wxEXPAND);
    grid.Add(new wxStaticText(m_content, wxID_ANY, from_u8(plugin.description.description)),
             0, wxALIGN_CENTER_VERTICAL | wxEXPAND);

    const PackagePluginSummary package_summary = package_plugin_summary(plugin_id);
    if (package_summary.ids.empty()) {
        // Runtime-only packages can load successfully without registering
        // plugins. Do not present that case as a loading failure.
        const bool loaded_empty = package_summary.report != nullptr &&
            package_summary.report->state == PluginPackageLoadState::Loaded;
        const wxString label = !plugin.is_installed ? _L("Not installed") :
            (loaded_empty ? _L("No plugins") : _L("Not loaded"));
        wxStaticText *unknown = new wxStaticText(m_content, wxID_ANY, label);
        if (plugin.is_installed && package_summary.report != nullptr && !package_summary.report->issues.empty())
            unknown->SetToolTip(plugin_package_load_tooltip(*package_summary.report));
        else
            unknown->SetToolTip(!plugin.is_installed ?
                _L("Install this package and restart to list its plugins.") :
                (loaded_empty ? _L("This package does not register any plugins.") :
                 _L("No plugin list is available because this package has not been loaded.")));
        grid.Add(unknown, 0, wxALIGN_CENTER_VERTICAL);
    } else {
        const size_t active_count = m_activation_draft->active_count(package_summary.ids);
        wxCheckBox *active = new wxCheckBox(
            m_content, wxID_ANY, wxString::Format("%zu/%zu", active_count, package_summary.ids.size()),
            wxDefaultPosition, wxDefaultSize,
            wxCHK_3STATE);
        active->Set3StateValue(plugin_activation_state(active_count, package_summary.ids.size()));
        active->SetToolTip(format(_L("%1% of %2% plugins are active."), active_count,
                                  package_summary.ids.size()));
        active->Enable(m_activation_draft->available());
        active->Bind(wxEVT_CHECKBOX, [this, plugin_id, ids = package_summary.ids](wxCommandEvent &) {
            run_repository_gui_action([this, plugin_id, ids] {
                // Mixed is only a summary. Toggle from the draft's state,
                // independently of the native three-state checkbox cycle.
                const bool enabled = m_activation_draft->active_count(ids) != ids.size();
                m_activation_draft->set_package_active(plugin_id, ids, enabled);
                rebuild();
            });
        });
        if (m_activation_draft->available())
            m_repository_action_controls.emplace_back(active);
        grid.Add(active, 0, wxALIGN_CENTER_VERTICAL);
    }

    // Compatibility describes the displayed package, independently of whether
    // it is selected or already present in the active directory.
    const PluginAvailable *displayed = best != nullptr ? best :
        (plugin.available_packages.empty() ? nullptr : &plugin.available_packages.front());
    const PluginApiCompatibility *abi = plugin.is_installed ? &plugin.installed_metadata.compatibility :
        (displayed != nullptr ? &displayed->metadata.compatibility : nullptr);
    wxString version_label;
    if (plugin.is_installed)
        version_label = from_u8(plugin.installed_version.package_version);
    else if (displayed != nullptr)
        version_label = format(_L("Available: %1%"), displayed->package_version);
    else
        version_label = _L("Not installed");
    wxPanel *version_panel = new wxPanel(m_content, wxID_ANY);
    wxBoxSizer *version_sizer = new wxBoxSizer(wxHORIZONTAL);
    wxStaticText *version_text = new wxStaticText(version_panel, wxID_ANY, version_label,
                                                wxDefaultPosition, wxDefaultSize, wxALIGN_CENTER);
    version_sizer->Add(version_text, 1, wxALIGN_CENTER_VERTICAL | wxALL, FromDIP(5));
    version_panel->SetSizer(version_sizer);
    wxString installation_tooltip = plugin.is_installed ?
        (plugin.installation_pending() ? _L("Installation scheduled for the next restart.") : _L("Installed version.")) :
        (displayed != nullptr ? _L("Available version; not selected for installation.") : _L("Not installed"));
    if (plugin.is_installed || displayed != nullptr)
        installation_tooltip += "\n" + format(_L("Built with slicer %1%."),
            plugin.is_installed ? plugin.installed_version.slicer_version : displayed->slicer_version);
    version_panel->SetToolTip(installation_tooltip);
    version_text->SetToolTip(installation_tooltip);
    if (plugin.is_installed && abi->status != PluginApiCompatibilityStatus::NotChecked) {
        const wxColour colour = !abi->compatible() ? wxColour(250, 127, 127) :
            (plugin.installation_pending() ? wxColour(255, 225, 127) : wxColour(127, 250, 127));
        m_version_colours.emplace_back(version_panel, colour);
        m_version_colours.emplace_back(version_text, colour);
    }
    grid.Add(version_panel, 0, wxALIGN_CENTER_VERTICAL | wxEXPAND);

    if (abi != nullptr) {
        const bool unknown = abi->status == PluginApiCompatibilityStatus::NotChecked;
        const ScalableBitmap bitmap(this, unknown ? "question_gray" : (abi->compatible() ? "tick_mark" : "cross_red"), 16);
        wxStaticBitmap *indicator = new wxStaticBitmap(m_content, wxID_ANY, bitmap.bmp());
        indicator->SetMinSize(FromDIP(wxSize(20, 20)));
        wxString tooltip = unknown ? _L("Not verified") : (abi->compatible() ? _L("Compatible") : _L("Incompatible"));
        indicator->SetName(tooltip);
        if (!abi->message().empty())
            tooltip += "\n" + from_u8(abi->message());
        indicator->SetToolTip(tooltip);
        grid.Add(indicator, 0, wxALIGN_CENTER);
    } else {
        grid.Add(FromDIP(20), FromDIP(20));
    }

    // The upgrade cell reports repository state when there is no immediate
    // install action. This avoids presenting a permanently disabled command as
    // if an update were available.
    const bool has_load_issues = plugin.load_report.has_value() && !plugin.load_report->issues.empty();
    // Offer the upgrade button for an installed non-bundled package with a newer compatible version
    // when it has no repository or its repository synced. When offered, append the load failure to
    // the button tooltip instead of the cell text, because upgrading replaces the failed package.
    const bool offers_upgrade = plugin.can_upgrade && has_compatible_version &&
        (plugin.description.config_update_rest.empty() || plugin.sync_state == RepositorySyncState::Succeeded);
    wxWindow *upgrade_control = nullptr;
    if (plugin.is_bundled_exact()) {
        upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("Bundled with application"));
        upgrade_control->SetToolTip(
            _L("This exact package version is installed automatically when the application starts."));
    } else if (has_load_issues && !offers_upgrade) {
        upgrade_control = new wxStaticText(m_content, wxID_ANY,
                                           plugin_package_load_label(*plugin.load_report));
        upgrade_control->SetToolTip(plugin_package_load_tooltip(*plugin.load_report));
    } else if (!plugin.is_installed && has_compatible_version && !best->local_directory.empty()) {
        wxButton *install = new wxButton(
            m_content, wxID_ANY, format(_L("Install %1% (local)"), best->package_version));
        install->SetToolTip(
            _L("Install the compatible plugin package already available in the local cache after restarting the application."));
        bind_repository_action(*install, [this, plugin_id](wxCommandEvent &) {
            install_latest(plugin_id);
        });
        m_repository_action_controls.emplace_back(install);
        upgrade_control = install;
    } else if (plugin.description.config_update_rest.empty()) {
        if (plugin.can_upgrade && has_compatible_version) {
            wxButton *upgrade = new wxButton(
                m_content, wxID_ANY, format(_L("Upgrade to %1%"), best->package_version));
            upgrade->SetToolTip(
                _L("Install this cached version after restarting the application."));
            bind_repository_action(*upgrade, [this, plugin_id](wxCommandEvent &) {
                install_latest(plugin_id);
            });
            m_repository_action_controls.emplace_back(upgrade);
            upgrade_control = upgrade;
        } else if (!plugin.available_packages.empty() && !has_compatible_version) {
            upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("No compatible plugin"));
            upgrade_control->SetToolTip(
                _L("The local cache contains plugin packages, but none have compatible ABI requirements."));
        } else {
            upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("Local plugin"));
            upgrade_control->SetToolTip(
                _L("This plugin has no repository and therefore cannot be checked for online updates."));
        }
    } else if (plugin.sync_state == RepositorySyncState::Succeeded) {
        if (plugin.available_packages.empty()) {
            upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("No package available"));
            upgrade_control->SetToolTip(
                _L("This plugin repository does not provide any package version."));
        } else if (!has_compatible_version) {
            wxButton *check = new wxButton(m_content, wxID_ANY, _L("Review available versions"));
            check->SetToolTip(_L("Review package availability and ABI compatibility."));
            bind_repository_action(*check, [this, plugin_id](wxCommandEvent &) { choose_version(plugin_id); });
            m_repository_action_controls.emplace_back(check);
            upgrade_control = check;
        } else if (!plugin.is_installed || plugin.can_upgrade) {
            wxButton *upgrade = new wxButton(
                m_content, wxID_ANY,
                plugin.is_installed ? format(_L("Upgrade to %1%"), best->package_version) :
                                      format(_L("Install %1%"), best->package_version));
            upgrade->SetToolTip(
                _L("Install this cached version after restarting the application."));
            bind_repository_action(*upgrade, [this, plugin_id](wxCommandEvent &) {
                install_latest(plugin_id);
            });
            m_repository_action_controls.emplace_back(upgrade);
            upgrade_control = upgrade;
        } else {
            upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("No verified update available"));
        }
    } else if (plugin.sync_state == RepositorySyncState::InProgress) {
        upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("Synch with github ..."));
    } else if (plugin.sync_state == RepositorySyncState::Failed) {
        wxString label = from_u8(updater_error_short_label(plugin.sync_error));
        if (label.empty())
            label = _L("Synchronization failed");
        upgrade_control = new wxStaticText(m_content, wxID_ANY, label);
        wxString tooltip = from_u8(format_updater_error(plugin.sync_error));
        if (!plugin.available_packages.empty() && !has_compatible_version) {
            tooltip += "\n\n";
            tooltip += _L("The local cache also contains no plugin package with compatible ABI requirements.");
        }
        upgrade_control->SetToolTip(tooltip);
    } else {
        upgrade_control = new wxStaticText(m_content, wxID_ANY, _L("Unchecked"));
        upgrade_control->SetToolTip(
            _L("This plugin may have a new package available online. Click 'Check for updates' to check."));
    }
    if (has_load_issues && offers_upgrade)
        upgrade_control->SetToolTip(upgrade_control->GetToolTipText() + "\n\n" +
                                    plugin_package_load_tooltip(*plugin.load_report));
    grid.Add(upgrade_control, 0, wxALIGN_CENTER_VERTICAL | wxEXPAND);

    wxString remove_label;
    if (plugin.is_bundled_exact())
        remove_label = _L("System package");
    else if (plugin.is_installed)
        remove_label = _L("Uninstall");
    else if (plugin.has_cache)
        remove_label = _L("Clear cache");
    else
        remove_label = _L("Not installed");
    wxButton *remove_button = new wxButton(m_content, wxID_ANY, remove_label);
    if (plugin.is_bundled_exact()) {
        remove_button->Enable(false);
        remove_button->SetToolTip(
            _L("This package is managed by the application and cannot be removed manually."));
    } else if (plugin.is_installed) {
        remove_button->SetToolTip(
            _L("Schedule this plugin for removal when the application next starts."));
        bind_repository_action(*remove_button, [this, plugin_id](wxCommandEvent &) {
            uninstall(plugin_id);
        });
        m_repository_action_controls.emplace_back(remove_button);
    } else if (plugin.has_cache) {
        remove_button->SetToolTip(
            _L("Remove every cached package and repository file for this plugin."));
        bind_repository_action(*remove_button, [this, plugin_id](wxCommandEvent &) {
            clear_cache(plugin_id);
        });
        m_repository_action_controls.emplace_back(remove_button);
    } else {
        remove_button->Enable(false);
    }
    grid.Add(remove_button, 0, wxALIGN_CENTER_VERTICAL | wxEXPAND);
}

void PluginUpdateDialog::add_repository()
{
    const std::string url = m_repository_url->GetValue().utf8_string();
    if (url.empty())
        return;
    begin_plugin_operation(_L("Adding the plugin repository, please wait"));
    m_updater.download_new_repo(
        url, repository_operation_callback<UpdaterError>(
                 *this, [](PluginUpdateDialog &dialog, UpdaterError error) {
                     dialog.finish_plugin_operation();
                     if (!error.succeeded())
                         wxMessageBox(
                             from_u8(format_updater_error(error)), _L("Plugin Package Manager"), wxICON_ERROR, &dialog);
                     else
                         dialog.m_updater.reload_all_plugins();
                     wxGetApp().update_config_option_translations();
                     dialog.rebuild();
                 }));
}

void PluginUpdateDialog::load_package_directory()
{
    wxDirDialog dialog(this, _L("Choose a plugin package folder"));
    if (dialog.ShowModal() != wxID_OK)
        return;

    begin_plugin_operation(_L("Loading the plugin package, please wait"));
    m_updater.cache_plugin_directory(
        boost::filesystem::path(dialog.GetPath().utf8_string()),
        repository_operation_callback<UpdaterError>(
            *this, [](PluginUpdateDialog &dialog, UpdaterError error) {
                dialog.finish_plugin_operation();
                if (!error.succeeded())
                    dialog.show_repository_error(format_updater_error(error));
                dialog.rebuild();
            }));
}

void PluginUpdateDialog::load_package_archive()
{
    wxFileDialog dialog(this, _L("Choose a plugin package ZIP"), wxEmptyString, wxEmptyString,
                        _L("Plugin packages (*.zip)|*.zip"), wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() != wxID_OK)
        return;

    begin_plugin_operation(_L("Loading the plugin package, please wait"));
    m_updater.cache_plugin_archive(
        boost::filesystem::path(dialog.GetPath().utf8_string()),
        repository_operation_callback<UpdaterError>(
            *this, [](PluginUpdateDialog &dialog, UpdaterError error) {
                dialog.finish_plugin_operation();
                if (!error.succeeded())
                    dialog.show_repository_error(format_updater_error(error));
                dialog.rebuild();
            }));
}

void PluginUpdateDialog::check_updates()
{
    begin_plugin_operation(_L("Checking plugin repositories, please wait"));
    m_updater.sync_async(
        repository_operation_callback<int>(
            *this, [](PluginUpdateDialog &dialog, int) {
                dialog.finish_plugin_operation();
                dialog.rebuild();
            }),
        true);
    rebuild();
}

void PluginUpdateDialog::choose_version(const std::string &plugin_id)
{
    const std::optional<PluginSync> plugin = m_updater.plugin(plugin_id);
    if (!plugin || plugin->is_bundled_exact())
        return;

    // Changelog failures do not hide otherwise usable packages. The chooser
    // opens after every request has finished and leaves missing notes blank.
    begin_plugin_operation(_L("Loading package and repository changelogs, please wait"));
    m_updater.load_changelogs(
        plugin_id,
        repository_operation_callback<bool>(
            *this, [plugin_id](PluginUpdateDialog &dialog, bool) {
                dialog.finish_plugin_operation();
                // Remove the closed child dialog before rebuilding/theming
                // its parent, so its controls are not traversed again.
                {
                    ChoosePluginVersionDialog chooser(&dialog,
                                                  dialog.m_updater,
                                                  plugin_id,
                                                  *dialog.m_activation_draft);
                    chooser.ShowModal();
                }
                dialog.rebuild();
            }));
}

void PluginUpdateDialog::install_latest(const std::string &plugin_id)
{
    const std::optional<PluginSync> plugin = m_updater.plugin(plugin_id);
    if (plugin && plugin->is_bundled_exact())
        return;
    const PluginAvailable *best = plugin ? plugin->best_available() : nullptr;
    if (best == nullptr)
        return;
    const PluginAvailable version = *best;
    begin_plugin_operation(_L("Preparing the plugin installation. Please wait."));
    m_updater.install_plugin(
        plugin_id, version,
        repository_operation_callback<UpdaterError>(
            *this, [](PluginUpdateDialog &dialog, UpdaterError error) {
                dialog.finish_plugin_operation();
                if (!error.succeeded())
                    wxMessageBox(
                        from_u8(format_updater_error(error)), _L("Plugin Package Manager"), wxICON_ERROR, &dialog);
                else
                    wxMessageBox(_L("The selected plugin version will be installed after restarting the application."),
                                 _L("Plugin Package Manager"), wxICON_INFORMATION, &dialog);
                dialog.rebuild();
            }));
}

void PluginUpdateDialog::uninstall(const std::string &plugin_id)
{
    const std::optional<PluginSync> plugin = m_updater.plugin(plugin_id);
    if (!plugin || !plugin->is_installed || plugin->is_bundled_exact())
        return;
    const wxString display_name = from_u8(
        plugin->description.full_name.empty() ? plugin_id : plugin->description.full_name);
    if (wxMessageBox(
            format(_L("Are you sure you want to uninstall this plugin:\n%1%?"), display_name),
            _L("Uninstall plugin"), wxYES_NO | wxNO_DEFAULT | wxICON_WARNING, this) != wxYES)
        return;

    begin_plugin_operation(_L("Scheduling the plugin removal, please wait"));
    m_updater.uninstall_plugin(
        plugin_id, repository_operation_callback<UpdaterError>(
                       *this, [](PluginUpdateDialog &dialog, UpdaterError error) {
                           dialog.finish_plugin_operation();
                           if (!error.succeeded()) {
                               wxMessageBox(from_u8(format_updater_error(error)),
                                            _L("Plugin Package Manager"),
                                            wxICON_ERROR,
                                            &dialog);
                           } else {
                               wxMessageBox(_L("The plugin will be uninstalled after restarting the application."),
                                            _L("Plugin Package Manager"),
                                            wxICON_INFORMATION,
                                            &dialog);
                           }
                           dialog.rebuild();
                       }));
}

void PluginUpdateDialog::clear_cache(const std::string &plugin_id)
{
    const std::optional<PluginSync> plugin = m_updater.plugin(plugin_id);
    if (!plugin || plugin->is_bundled_exact() || plugin->is_installed || !plugin->has_cache)
        return;
    const wxString display_name = from_u8(
        plugin->description.full_name.empty() ? plugin_id : plugin->description.full_name);
    if (wxMessageBox(
            format(_L("Are you sure you want to remove all cached files for this plugin:\n%1%?"), display_name),
            _L("Clear plugin cache"), wxYES_NO | wxNO_DEFAULT | wxICON_WARNING, this) != wxYES)
        return;

    begin_plugin_operation(_L("Clearing the plugin cache, please wait"));
    m_updater.clear_cache_plugin(
        plugin_id, repository_operation_callback<UpdaterError>(
                       *this, [](PluginUpdateDialog &dialog, UpdaterError error) {
                           dialog.finish_plugin_operation();
                           if (!error.succeeded())
                               wxMessageBox(
                                   from_u8(format_updater_error(error)), _L("Plugin Package Manager"), wxICON_ERROR, &dialog);
                           dialog.rebuild();
                       }));
}

void PluginUpdateDialog::begin_plugin_operation(const wxString &message)
{
    begin_repository_operation(nullptr, message);
    apply_plugin_operation_state();
}

void PluginUpdateDialog::finish_plugin_operation()
{
    finish_repository_operation(nullptr);
    apply_plugin_operation_state();
}

void PluginUpdateDialog::apply_plugin_operation_state()
{
    const bool enable_actions = !repository_operation_in_progress() &&
                                !m_updater.repository_change_in_progress();
    for (wxWindow *control : m_repository_action_controls)
        control->Enable(enable_actions);
    // The shared action toggle must not re-enable either save action without
    // a net change in activation or requested package installations.
    const bool save_enabled = enable_actions && has_pending_changes();
    if (m_save_button != nullptr)
        m_save_button->Enable(save_enabled);
    if (m_save_and_restart_button != nullptr)
        m_save_and_restart_button->Enable(save_enabled);
}

bool PluginUpdateDialog::has_pending_changes() const
{
    return m_activation_draft->dirty() || m_activation_draft->installation_changed(m_updater.plugins());
}

bool PluginUpdateDialog::prepare_restart() const
{
    if (wxGetApp().plater() == nullptr)
        return true;

    const int saved_project = wxGetApp().plater()->save_project_if_dirty(
        format_wxstr(_L("Closing %1%. Current project is modified."), SLIC3R_APP_NAME));
    if (saved_project == wxID_CANCEL)
        return false;

    if (saved_project == wxID_NO && wxGetApp().plater()->is_presets_dirty())
        return wxGetApp().check_and_save_current_preset_changes(
            format_wxstr(_L("Closing %1%"), SLIC3R_APP_NAME),
            format_wxstr(_L("Closing %1% while some presets are modified."), SLIC3R_APP_NAME));

    return true;
}

void PluginUpdateDialog::save_and_restart()
{
    if (!has_pending_changes()) {
        return;
    }
    if (!prepare_restart())
        return;

    if (!save_changes())
        return;

    BOOST_LOG_TRIVIAL(info) << "Plugin activation configuration saved to '"
                            << plugin_activation_config_path(boost::filesystem::path(data_dir())).string()
                            << "'.";
    EndModal(wxID_OK);
    wxGetApp().restart_application();
}

bool PluginUpdateDialog::save_changes()
{
    std::string error_message;
    if (!m_activation_draft->save(error_message)) {
        show_repository_error(error_message);
        return false;
    }

    return true;
}

void PluginUpdateDialog::save()
{
    if (!has_pending_changes() || !save_changes())
        return;

    BOOST_LOG_TRIVIAL(info) << "Plugin activation configuration saved to '"
                            << plugin_activation_config_path(boost::filesystem::path(data_dir())).string() << "'.";
    EndModal(wxID_OK);
}

ChoosePluginVersionDialog::ChoosePluginVersionDialog(wxWindow *parent,
                                                     PluginUpdater &updater,
                                                     std::string plugin_id,
                                                     PluginActivationDraft &activation_draft)
    : RepositoryUpdatesDialogBase(
          parent,
          format(_L("Manage Plugin Package \"%1%\""),
                 [&updater, &plugin_id]() {
                     const std::optional<PluginSync> plugin = updater.plugin(plugin_id);
                     return from_u8(plugin && !plugin->description.full_name.empty()
                                        ? plugin->description.full_name
                                        : plugin_id);
                 }()))
    , m_updater(updater)
    , m_plugin_id(std::move(plugin_id))
    , m_activation_draft(activation_draft)
{
    build();
    CentreOnParent();
}

ChoosePluginVersionDialog::~ChoosePluginVersionDialog() = default;

void ChoosePluginVersionDialog::build()
{
    wxBoxSizer *main_sizer = new wxBoxSizer(wxVERTICAL);
    wxNotebook *notebook = new wxNotebook(this, wxID_ANY);

    wxPanel *versions_page = new wxPanel(notebook, wxID_ANY);
    wxBoxSizer *versions_sizer = new wxBoxSizer(wxVERTICAL);
    versions_sizer->Add(new wxStaticText(
        versions_page, wxID_ANY,
        _L("Choose the plugin package to install after restarting the application.")),
        0, wxALL, 10);

    // The scrollable table keeps long changelogs usable without making the
    // dialog taller than the screen. Its rows borrow no updater data: button
    // callbacks retain a complete PluginAvailable value.
    m_scroll = new wxScrolledWindow(versions_page, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxVSCROLL);
    wxGridBagSizer *grid = new wxGridBagSizer(8, 16);
    grid->AddGrowableCol(2, 1);
    grid->Add(new wxStaticText(m_scroll, wxID_ANY, _L("Plugin version")), wxGBPosition(0, 0));
    grid->Add(new wxStaticText(m_scroll, wxID_ANY, _L("Built with slicer")), wxGBPosition(0, 1));
    grid->Add(new wxStaticText(m_scroll, wxID_ANY, _L("Changelog")), wxGBPosition(0, 2));

    const std::optional<PluginSync> plugin = m_updater.plugin(m_plugin_id);
    int row = 1;
    if (plugin) {
        for (const PluginAvailable &version : plugin->available_packages) {
            // The build in the installation directory can differ from the next startup's selection.
            const bool installed = plugin->live_version &&
                plugin->live_version->package_version == version.package_version &&
                plugin->live_version->slicer_version == version.slicer_version;
            const bool selected = plugin->is_installed &&
                plugin->installed_version.package_version == version.package_version &&
                plugin->installed_version.slicer_version == version.slicer_version;
            const PluginApiCompatibility &abi = selected ? plugin->installed_metadata.compatibility : version.metadata.compatibility;
            const bool compatible = abi.compatible();
            const bool unchecked = abi.status == PluginApiCompatibilityStatus::NotChecked;
            const wxColour colour = unchecked ? m_scroll->GetBackgroundColour() :
                (compatible ? wxColour(127, 250, 127) : wxColour(250, 127, 127));
            const bool local = !version.local_directory.empty();
            wxString diagnostic = unchecked ? _L("ABI not checked.") :
                (compatible ? _L("Compatible ABI requirements.") : from_u8(abi.message()));
            // A compatible cached copy remains selectable even when the release no longer has a usable link.
            if (!selected && !local) {
                switch (version.release_status) {
                case PluginReleaseStatus::Missing: diagnostic = _L("No package matches this platform."); break;
                case PluginReleaseStatus::Ambiguous: diagnostic = _L("Several files have the required package name."); break;
                case PluginReleaseStatus::Conflict: diagnostic = _L("Releases with the same tag list different files."); break;
                case PluginReleaseStatus::InvalidUrl: diagnostic = _L("The package download URL is invalid."); break;
                case PluginReleaseStatus::NotRelease: diagnostic = _L("This version is no longer available."); break;
                case PluginReleaseStatus::Available: diagnostic = _L("Download and check the ABI before installation."); break;
                }
            }

            // A disabled button cannot show its own tooltip on Windows, so the parent panel
            // carries the diagnostic.
            wxPanel *selection_panel = new wxPanel(m_scroll, wxID_ANY);
            wxBoxSizer *selection_sizer = new wxBoxSizer(wxVERTICAL);
            selection_panel->SetSizer(selection_sizer);
            selection_panel->SetBackgroundColour(colour);
            selection_panel->SetToolTip(diagnostic);
            if (installed || selected)
                selection_sizer->AddStretchSpacer();
            if (selected) {
                // Show a label because this build is already selected for the next startup.
                wxStaticText *number = new wxStaticText(selection_panel, wxID_ANY, from_u8(version.package_version));
                number->SetBackgroundColour(colour);
                number->SetToolTip(diagnostic);
                selection_sizer->Add(number, 0, wxALIGN_CENTER_HORIZONTAL);
            } else {
                wxButton *select = new wxButton(selection_panel, wxID_ANY, from_u8(version.package_version));
                selection_sizer->Add(select, installed ? 0 : 1, wxEXPAND);
                select->Enable((compatible || unchecked) &&
                    (local || version.release_status == PluginReleaseStatus::Available));
                select->SetBackgroundColour(colour);
                select->SetToolTip(diagnostic);
                if (!local && version.release_status == PluginReleaseStatus::Available && unchecked)
                    select->SetLabel(format(_L("Download and check %1%"), version.package_version));
                bind_repository_action(*select, [this, version](wxCommandEvent &) {
                    schedule_version(version);
                });
            }
            if (installed || selected) {
                const wxString label = installed ? wxString(L"\u2713 ") + _L("Installed") : _L("Scheduled");
                wxStaticText *status = new wxStaticText(selection_panel, wxID_ANY, label);
                status->SetFont(status->GetFont().Bold());
                status->SetBackgroundColour(colour);
                status->SetToolTip(diagnostic);
                selection_sizer->Add(status, 0, wxALIGN_CENTER_HORIZONTAL);
                selection_sizer->AddStretchSpacer();
            }
            grid->Add(selection_panel, wxGBPosition(row, 0), wxDefaultSpan, wxEXPAND);

            wxStaticText *slicer = new wxStaticText(m_scroll, wxID_ANY, from_u8(version.slicer_version));
            if (installed)
                slicer->SetFont(slicer->GetFont().Bold());
            slicer->SetToolTip(format(_L("Built with slicer %1%. Current version: %2%. This is not an ABI requirement."),
                                      version.slicer_version, SLIC3R_VERSION_FULL));
            grid->Add(slicer, wxGBPosition(row, 1), wxDefaultSpan, wxALIGN_CENTER_VERTICAL);

            wxStaticText *notes = new wxStaticText(m_scroll, wxID_ANY,
                version.notes_source == PluginChangelogSource::None && version.notes.empty() ?
                    _L("No changelog available.") : from_u8(version.notes));
            wxString notes_tooltip = version.notes_source == PluginChangelogSource::Package ?
                _L("Provided in the plugin package.") :
                (version.notes_source == PluginChangelogSource::Repository ? _L("Repository history.") : wxString());
            if (!version.notes_error.empty()) {
                if (!notes_tooltip.empty())
                    notes_tooltip += "\n";
                notes_tooltip += from_u8(version.notes_error);
            }
            if (!notes_tooltip.empty())
                notes->SetToolTip(notes_tooltip);
            notes->Wrap(450);
            grid->Add(notes, wxGBPosition(row, 2), wxDefaultSpan, wxALIGN_CENTER_VERTICAL | wxEXPAND);
            ++row;
        }
    }

    m_scroll->SetScrollRate(0, 30);
    m_scroll->SetSizer(grid);
    grid->FitInside(m_scroll);
    m_scroll->SetMinSize(wxSize(760, std::min(500, grid->GetMinSize().GetHeight() + 20)));
    versions_sizer->Add(m_scroll, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);
    versions_page->SetSizer(versions_sizer);
    notebook->AddPage(versions_page, _L("Versions"), true);

    const PackagePluginSummary package_summary = package_plugin_summary(m_plugin_id);
    if (!package_summary.ids.empty()) {
        wxPanel *plugins_page = new wxPanel(notebook, wxID_ANY);
        wxBoxSizer *plugins_sizer = new wxBoxSizer(wxVERTICAL);
        plugins_sizer->Add(new wxStaticText(
            plugins_page, wxID_ANY,
            _L("Plugins provided by the currently loaded package. Activation changes apply after restarting.")),
            0, wxALL, 10);

        if (package_summary.report != nullptr) {
            bool has_package_issue = false;
            for (const PluginPackageLoadIssue &issue : package_summary.report->issues)
                has_package_issue = has_package_issue || issue.plugin_id.empty();
            if (has_package_issue) {
                wxStaticText *diagnostic = new wxStaticText(
                    plugins_page, wxID_ANY, _L("The package has load errors."));
                diagnostic->SetForegroundColour(*wxRED);
                diagnostic->SetToolTip(plugin_package_load_tooltip(*package_summary.report));
                plugins_sizer->Add(diagnostic, 0, wxEXPAND | wxLEFT | wxRIGHT | wxBOTTOM, 10);
            }
        }

        wxScrolledWindow *plugin_scroll = new wxScrolledWindow(
            plugins_page, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxVSCROLL);
        wxFlexGridSizer *plugin_grid = new wxFlexGridSizer(3, 8, 12);
        plugin_grid->AddGrowableCol(1, 1);
        wxCheckBox *all_active = new wxCheckBox(
            plugin_scroll, wxID_ANY, _L("Active"), wxDefaultPosition, wxDefaultSize,
            wxCHK_3STATE);
        const size_t active_count = m_activation_draft.active_count(package_summary.ids);
        all_active->Set3StateValue(plugin_activation_state(active_count, package_summary.ids.size()));
        all_active->Enable(m_activation_draft.available());
        plugin_grid->Add(all_active, 0, wxALIGN_CENTER_VERTICAL);
        plugin_grid->Add(new wxStaticText(plugin_scroll, wxID_ANY, _L("Plugin")),
                         0, wxALIGN_CENTER_VERTICAL);
        plugin_grid->Add(new wxStaticText(plugin_scroll, wxID_ANY, _L("State")),
                         0, wxALIGN_CENTER_VERTICAL);

        std::vector<wxCheckBox *> plugin_checkboxes;
        // All individual handlers share the complete row list once construction
        // finishes, so a dependency change refreshes siblings as well.
        const std::shared_ptr<std::vector<std::pair<std::string, wxCheckBox *>>> activation_rows =
            std::make_shared<std::vector<std::pair<std::string, wxCheckBox *>>>();
        plugin_checkboxes.reserve(package_summary.ids.size());
        for (const std::string &plugin_id : package_summary.ids) {
            wxCheckBox *active = new wxCheckBox(plugin_scroll, wxID_ANY, wxEmptyString);
            active->SetValue(m_activation_draft.is_active(plugin_id));
            active->Enable(m_activation_draft.available());
            plugin_checkboxes.emplace_back(active);
            activation_rows->emplace_back(plugin_id, active);

            wxStaticText *name = new wxStaticText(
                plugin_scroll, wxID_ANY, plugin_display_name(plugin_id));
            name->SetToolTip(from_u8(plugin_id));
            plugin_grid->Add(active, 0, wxALIGN_CENTER_VERTICAL);
            plugin_grid->Add(name, 0, wxALIGN_CENTER_VERTICAL | wxEXPAND);

            const PluginPackageLoadIssue *issue =
                package_plugin_issue(package_summary.report, plugin_id);
            wxStaticText *state = new wxStaticText(
                plugin_scroll, wxID_ANY, issue == nullptr ? _L("Installed") : _L("Error"));
            if (issue != nullptr)
                state->SetToolTip(plugin_issue_tooltip(*issue));
            plugin_grid->Add(state, 0, wxALIGN_CENTER_VERTICAL);

            active->Bind(wxEVT_CHECKBOX,
                         [this, plugin_id, package_id = m_plugin_id, all_active, activation_rows](wxCommandEvent &event) {
                             run_repository_gui_action([this, plugin_id, package_id, all_active, activation_rows, &event] {
                                 m_activation_draft.set_package_active(package_id, {plugin_id}, event.IsChecked());
                                 for (const auto &[id, checkbox] : *activation_rows)
                                     checkbox->SetValue(m_activation_draft.is_active(id));
                                 const PackagePluginSummary summary = package_plugin_summary(package_id);
                                 const size_t count = m_activation_draft.active_count(summary.ids);
                                 all_active->Set3StateValue(plugin_activation_state(count, summary.ids.size()));
                             });
                         });
        }

        all_active->Bind(wxEVT_CHECKBOX,
                         [this, package_id = m_plugin_id, ids = package_summary.ids,
                          rows = plugin_checkboxes, all_active](wxCommandEvent &) {
                             run_repository_gui_action([this, package_id, ids, rows, all_active] {
                                 // All active -> disable all; mixed or inactive -> enable all.
                                 const bool enabled = m_activation_draft.active_count(ids) != ids.size();
                                 m_activation_draft.set_package_active(package_id, ids, enabled);
                                 for (size_t index = 0; index < rows.size(); ++index)
                                     rows[index]->SetValue(m_activation_draft.is_active(ids[index]));
                                 all_active->Set3StateValue(plugin_activation_state(m_activation_draft.active_count(ids), ids.size()));
                             });
                         });

        plugin_scroll->SetScrollRate(0, 30);
        plugin_scroll->SetSizer(plugin_grid);
        plugin_grid->FitInside(plugin_scroll);
        plugin_scroll->SetMinSize(wxSize(760, std::min(500, plugin_grid->GetMinSize().GetHeight() + 20)));
        plugins_sizer->Add(plugin_scroll, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);
        plugins_page->SetSizer(plugins_sizer);
        notebook->AddPage(plugins_page, _L("Plugins"), false);
    }

    main_sizer->Add(notebook, 1, wxEXPAND | wxLEFT | wxRIGHT, 10);

    wxStdDialogButtonSizer *buttons = CreateStdDialogButtonSizer(wxCLOSE);
    main_sizer->Add(buttons, 0, wxEXPAND | wxALL, 10);
    SetSizerAndFit(main_sizer);
}

void ChoosePluginVersionDialog::schedule_version(const PluginAvailable &version)
{
    begin_repository_operation(m_scroll, version.local_directory.empty() ?
        _L("Downloading the plugin package. Please wait.") : _L("Preparing the plugin installation. Please wait."));
    m_updater.install_plugin(
        m_plugin_id, version,
        repository_operation_callback<UpdaterError>(
            *this, [](ChoosePluginVersionDialog &dialog, UpdaterError error) {
                dialog.finish_repository_operation(dialog.m_scroll);
                if (!error.succeeded()) {
                    wxMessageBox(from_u8(format_updater_error(error)), _L("Plugin Package Manager"), wxICON_ERROR, &dialog);
                    // Rebuild from the current model on any error; an imported
                    // package then shows its updated ABI state.
                    dialog.GetSizer()->Clear(true);
                    dialog.build();
                    return;
                }
                wxMessageBox(_L("The selected plugin version will be installed after restarting the application."),
                             _L("Plugin Package Manager"), wxICON_INFORMATION, &dialog);
                dialog.EndModal(wxID_OK);
            }));
}

} // namespace Slic3r::GUI
