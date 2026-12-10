///|/ Copyright (c) SuperSlicer 2026 Durand R?mi @supermerill
///|/ Copyright (c) Prusa Research 2020 - 2023 David Kocík @kocikdav, Lukáš Matěna @lukasmatena, Vojtěch Bubník @bubnikv
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

// Lets GUI callers open a separate slicer or G-code viewer without waiting for it.
// The new-instance helpers log launch failures and return no status.
// Use start_new_slicer to open a slicer with optional files.
// Use start_new_gcodeviewer to open a viewer with an optional known file.
// Use start_new_gcodeviewer_open_file to ask for a G-code file first.
// For example, open an empty slicer with Slic3r::GUI::start_new_slicer();
// GUI_App::restart_application() builds the command with restart_command_line, adds the project
// option if needed, and stores the command before closing. Releasing the single-instance lock
// before start_command_line avoids handing the new process's arguments to the closing instance.
// On Windows, GUI_App::OnExit() releases the checker; on Linux and macOS, the main window's
// close handler tries to remove the lock file.

#ifndef GUI_PROCESS_HPP
#define GUI_PROCESS_HPP

#include <string>
#include <vector>
class wxWindow;
class wxString;

namespace Slic3r {
namespace GUI {

// Start a new slicer instance, optionally with a file to open.
// Set single_instance to ask the child to hand its arguments to an already running
// instance when it finds one. When false, the child uses its own preference.
// Set delete_after_load to ask the child to delete the passed file(s) after trying
// to load them; ignored when no file is passed.
void start_new_slicer(const wxString *path_to_open = nullptr, bool single_instance = false, bool delete_after_load = false);
// Start a new slicer instance with the given files in order and the same options as above.
void start_new_slicer(const std::vector<wxString>& files, bool single_instance = false, bool delete_after_load = false);

// Start a new G-code viewer instance, optionally with a file to open.
void start_new_gcodeviewer(const wxString *path_to_open = nullptr);
// Open a file dialog, ask the user to select a new G-code to open, start a new G-code viewer.
void start_new_gcodeviewer_open_file(wxWindow *parent = nullptr);

// Return the running executable, then --datadir and the active data directory. On Linux,
// use the package named by the APPIMAGE environment variable when set. Log and return an
// empty list if the executable is not a regular file. Entries are UTF-8 on Windows and
// native bytes elsewhere.
std::vector<std::string> restart_command_line();

// Start the executable in the first entry without waiting, with the remaining
// entries as arguments. The list must be nonempty and use UTF-8 on Windows
// or native bytes elsewhere. Log and return false if no process was created.
bool start_command_line(const std::vector<std::string> &command_line);

} // namespace GUI
} // namespace Slic3r

#endif // GUI_PROCESS_HPP
