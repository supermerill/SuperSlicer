///|/ Copyright (c) SuperSlicer 2026 Durand R?mi @supermerill
///|/ Copyright (c) Prusa Research 2020 - 2023 David Kocík @kocikdav, Vojtěch Bubník @bubnikv
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "Process.hpp"

#include "libslic3r/Config/AppConfig.hpp"
#include "libslic3r/Utils.hpp"

#include "slic3r/GUI/GUI.hpp"
// for file_wildcards()
#include "slic3r/GUI/GUI_App.hpp"
// localization
#include "slic3r/GUI/I18N.hpp"

#include <cstdlib>
#include <iostream>
#include <fstream>

#include <boost/filesystem.hpp>
#include <boost/log/trivial.hpp>
#ifdef _WIN32
    #include <boost/nowide/convert.hpp>
#endif

#ifdef __APPLE__
    #include <boost/process/spawn.hpp>
    #include <boost/process/args.hpp>
#endif

#include <wx/stdpaths.h>

// Starts a separate slicer or G-code viewer for GUI callers, with optional files to open. First
// choose the executable and build an owned list with the executable followed by its arguments.
// The list stores UTF-8 on Windows and native bytes on macOS and other Unix systems. Windows
// normally uses sibling executables. For slicer launches, it falls back to the running executable
// if the sibling slicer is missing and the running executable exists. macOS uses the slicer
// executable for both modes to avoid multiple executables in the notarized app bundle. Linux uses
// the value of APPIMAGE whenever the variable is set, or a sibling executable otherwise.
// A restart instead checks the running executable (or APPIMAGE on Linux) before the GUI closes,
// and builds the command with the active data directory. GUI_App adds the project option when
// there is a project to reopen. Both flows use the same launcher to start the process without
// waiting. Windows passes wide strings to wxWidgets, macOS uses Boost.Process because wxExecute
// fails there, and other Unix systems pass narrow strings to wxWidgets and give the child its
// own process group.
//
//   start_new_gcodeviewer_open_file: ask which G-code file to open.
//     start_new_gcodeviewer: request a viewer with that file.
//   start_new_gcodeviewer / start_new_slicer: request a separate process with optional files.
//     start_new_slicer_or_gcodeviewer: send both kinds of requests through the same launcher.
//       build_new_instance_command_line: select the executable and append the files,
//         requested options, and active data directory.
//       start_command_line: pass the arguments to the platform launcher and log failure.
//   GUI_App::restart_application: prepare a restart before asking the main window to close.
//     restart_command_line: verify the executable and build the command for the same data directory.
//   GUI_App::OnExit: release the single-instance checker before launching a pending restart.
//     start_command_line: pass the saved arguments to the platform launcher and log failure.

namespace Slic3r {
namespace GUI {

enum class NewSlicerInstanceType {
	Slicer,
	GCodeViewer
};

// Ask for an existing G-code file and open it in a new viewer if selected.
void start_new_gcodeviewer_open_file(wxWindow *parent);

// Start a viewer without waiting, optionally opening one file.
void start_new_gcodeviewer(const wxString *path_to_open);

// Start a slicer without waiting, optionally opening the given file.
void start_new_slicer(const wxString *path_to_open, bool single_instance, bool delete_after_load);

// Start a slicer without waiting, passing all the given files in order.
void start_new_slicer(const std::vector<wxString>& files, bool single_instance, bool delete_after_load);

// Start the requested mode with one file, or no files if the pointer is null.
static void start_new_slicer_or_gcodeviewer(NewSlicerInstanceType instance_type, const wxString *path_to_open, bool single_instance, bool delete_after_load);

// Build and launch the command for the requested mode and file list without waiting.
static void start_new_slicer_or_gcodeviewer(NewSlicerInstanceType instance_type, const std::vector<wxString> &paths_to_open, bool single_instance, bool delete_after_load);

// Return the executable followed by its arguments, in UTF-8 on Windows and native bytes
// on macOS and other Unix systems. Request single-instance mode only for the slicer.
// Request deletion after loading only when files are passed.
static std::vector<std::string> build_new_instance_command_line(NewSlicerInstanceType instance_type, const std::vector<wxString> &paths_to_open, bool single_instance, bool delete_after_load);

// Build the command for the running executable or Linux AppImage and the active data
// directory. Check that the executable path names a regular file; log and return empty on failure.
std::vector<std::string> restart_command_line();

// Start the executable in the first entry without waiting, with the remaining entries as arguments.
// The list must not be empty and must contain UTF-8 on Windows or native bytes on macOS
// and other Unix systems. Return false and log an error if the process cannot be started.
bool start_command_line(const std::vector<std::string> &command_line);

void start_new_gcodeviewer_open_file(wxWindow *parent)
{
    wxFileDialog dialog(parent ? parent : wxGetApp().GetTopWindow(),
        _L("Open G-code file:"),
        from_u8(wxGetApp().app_config->get_last_dir()), wxString(),
        file_wildcards(FT_GCODE), wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() == wxID_OK) {
        wxString path = dialog.GetPath();
		start_new_gcodeviewer(&path);
    }
}

void start_new_gcodeviewer(const wxString *path_to_open)
{
	start_new_slicer_or_gcodeviewer(NewSlicerInstanceType::GCodeViewer, path_to_open, false, false);
}

void start_new_slicer(const wxString *path_to_open, bool single_instance/*=false*/, bool delete_after_load/*=false*/)
{
	start_new_slicer_or_gcodeviewer(NewSlicerInstanceType::Slicer, path_to_open, single_instance, delete_after_load);
}

void start_new_slicer(const std::vector<wxString>& files, bool single_instance/*=false*/, bool delete_after_load/*=false*/)
{
	start_new_slicer_or_gcodeviewer(NewSlicerInstanceType::Slicer, files, single_instance, delete_after_load);
}

static void start_new_slicer_or_gcodeviewer(NewSlicerInstanceType instance_type, const wxString *path_to_open, bool single_instance, bool delete_after_load)
{
	std::vector<wxString> paths;
	if (path_to_open != nullptr)
		paths.emplace_back(path_to_open->wc_str());
	start_new_slicer_or_gcodeviewer(instance_type, paths, single_instance, delete_after_load);
}

static void start_new_slicer_or_gcodeviewer(NewSlicerInstanceType instance_type, const std::vector<wxString> &paths_to_open, bool single_instance, bool delete_after_load)
{
	start_command_line(build_new_instance_command_line(instance_type, paths_to_open, single_instance, delete_after_load));
}

static std::vector<std::string> build_new_instance_command_line(NewSlicerInstanceType instance_type, const std::vector<wxString> &paths_to_open, bool single_instance, bool delete_after_load)
{
	std::vector<std::string> command_line;
	command_line.reserve(paths_to_open.size() + 6);
#ifdef _WIN32
	const wxString current_executable = wxStandardPaths::Get().GetExecutablePath();
	wxString path;
	wxFileName::SplitPath(current_executable, &path, nullptr, nullptr, wxPATH_NATIVE);
	// Ask Windows for the module path if wxWidgets did not give an existing directory.
	if (!boost::filesystem::is_directory(boost::filesystem::wpath(path.ToStdWstring()))) {
		BOOST_LOG_TRIVIAL(info) << "Fail to find directory \"" << path << "\", trying another method.";
		std::vector<wchar_t> pathBuf;
		DWORD copied = 0;
		do {
			pathBuf.resize(pathBuf.size() + MAX_PATH);
			copied = GetModuleFileName(0, pathBuf.data(), pathBuf.size());
		} while (copied >= pathBuf.size());
		pathBuf.resize(copied);
		std::wstring path2(pathBuf.begin(), pathBuf.end());
		boost::filesystem::wpath boostpath(path2);
		BOOST_LOG_TRIVIAL(info) << "get current path: \"" << into_u8(path2) << "\" which is in dir \""<< boostpath.parent_path().wstring() <<"\"";
		path = boostpath.parent_path().wstring();
	}
	path += "\\";
	path += (instance_type == NewSlicerInstanceType::Slicer) ? SLIC3R_APP_CMD ".exe" : GCODEVIEWER_APP_CMD ".exe";
	if (instance_type == NewSlicerInstanceType::Slicer &&
		!boost::filesystem::exists(boost::filesystem::wpath(path.ToStdWstring())) &&
		boost::filesystem::exists(boost::filesystem::wpath(current_executable.ToStdWstring()))) {
		BOOST_LOG_TRIVIAL(info) << "Cannot find slicer executable \"" << into_u8(path)
		                        << "\", using current executable \"" << into_u8(current_executable) << "\" instead.";
		path = current_executable;
	}
	command_line.push_back(into_u8(path));
#else
	const boost::filesystem::path bin_path = into_path(wxStandardPaths::Get().GetExecutablePath());
#if defined(__APPLE__)
	command_line.push_back((bin_path.parent_path() / SLIC3R_APP_CMD).string());
	if (instance_type == NewSlicerInstanceType::GCodeViewer)
		command_line.emplace_back("--gcodeviewer");
#else
#ifdef __linux__
	// Start the AppImage package rather than the executable inside it.
	if (const char *appimage_binary = std::getenv("APPIMAGE")) {
		command_line.emplace_back(appimage_binary);
		if (instance_type == NewSlicerInstanceType::GCodeViewer)
			command_line.emplace_back("--gcodeviewer");
	}
#endif // __linux__
	// Run the sibling executable directly if APPIMAGE was not set or is not supported on this platform.
	if (command_line.empty())
		command_line.push_back((bin_path.parent_path() / (instance_type == NewSlicerInstanceType::Slicer ? SLIC3R_APP_CMD : GCODEVIEWER_APP_CMD)).string());
#endif // Linux or Unix
#endif // Win32
	for (const wxString &file : paths_to_open)
		command_line.push_back(into_u8(file));
	if (instance_type == NewSlicerInstanceType::Slicer && single_instance)
		command_line.emplace_back("--single-instance");
	if (delete_after_load && !paths_to_open.empty())
		command_line.emplace_back("--delete-after-load=1");
	command_line.emplace_back("--datadir");
	command_line.push_back(Slic3r::data_dir());
	return command_line;
}

std::vector<std::string> restart_command_line()
{
	boost::filesystem::path executable = Slic3r::binary_file();
#ifdef __linux__
	if (const char *appimage_binary = std::getenv("APPIMAGE"))
		executable = appimage_binary;
#endif
#ifdef _WIN32
	const std::string executable_arg = boost::nowide::narrow(executable.c_str());
#else
	const std::string executable_arg = executable.string();
#endif
	boost::system::error_code error;
	if (!boost::filesystem::is_regular_file(executable, error)) {
		BOOST_LOG_TRIVIAL(error) << "Cannot restart: executable \"" << executable_arg << "\" is not a regular file.";
		return {};
	}
	return { executable_arg, "--datadir", Slic3r::data_dir() };
}

bool start_command_line(const std::vector<std::string> &command_line)
{
	const std::string &executable = command_line.front();
#ifdef _WIN32
	std::vector<std::wstring> wide_command_line;
	wide_command_line.reserve(command_line.size());
	for (const std::string &arg : command_line)
		wide_command_line.push_back(boost::nowide::widen(arg.c_str()));
	std::vector<const wchar_t*> args;
	args.reserve(command_line.size() + 1);
	// args borrows pointers into wide_command_line, which stays alive until wxExecute returns.
	for (const std::wstring &arg : wide_command_line)
		args.push_back(arg.c_str());
	args.push_back(nullptr);
	BOOST_LOG_TRIVIAL(info) << "Trying to spawn a new slicer '" << executable << "'";
	// Don't use wxEXEC_HIDE_CONSOLE: the slicer would show its splash screen but
	// hang in the background without opening its main window.
	if (wxExecute(const_cast<wchar_t**>(args.data()), wxEXEC_ASYNC) > 0)
		return true;
#elif defined(__APPLE__)
	BOOST_LOG_TRIVIAL(info) << "Trying to spawn a new slicer \"" << executable << "\"";
	try {
		const std::vector<std::string> args(command_line.begin() + 1, command_line.end());
		// boost::process::spawn makes the child ignore SIGCHLD. The child resets it
		// to the default at startup (GUI_Init.cpp) so waitpid() works for its subprocesses.
		boost::process::spawn(boost::filesystem::path(executable), args);
		return true;
	}
	catch (const std::exception &ex) {
		BOOST_LOG_TRIVIAL(error) << "Failed to spawn a new slicer \"" << executable << "\": " << ex.what();
		return false;
	}
#else
	std::vector<const char*> args;
	args.reserve(command_line.size() + 1);
	// args borrows pointers into command_line, which stays alive until wxExecute returns.
	for (const std::string &arg : command_line)
		args.push_back(arg.c_str());
	args.push_back(nullptr);
	BOOST_LOG_TRIVIAL(info) << "Trying to spawn a new slicer \"" << executable << "\"";
	if (wxExecute(const_cast<char**>(args.data()), wxEXEC_ASYNC | wxEXEC_MAKE_GROUP_LEADER) > 0)
		return true;
#endif
#ifndef __APPLE__
	BOOST_LOG_TRIVIAL(error) << "Failed to spawn a new slicer \"" << executable << "\"";
	return false;
#endif
}

} // namespace GUI
} // namespace Slic3r
