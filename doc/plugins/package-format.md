# Building and distributing SuperSlicer plugins

Publish one ZIP per target, one ZIP covering several targets, or a pure Python
ZIP. Use the same package identity in all variants of a build. A package can
provide several plugins: name the ZIP after the **package**, not a provider.

## Name and identity

```text
<id>_<package_version>_<slicer_version>_<variant>.zip
polyholes_1.0.2.7_2.7.64_windows_x86_64.zip
```

* Use a nonempty id containing only ASCII letters, digits, `_`, `-` and `.`.
  Internal dots are valid (`python.polyholes`), but do not use leading,
  trailing or consecutive dots. Do not end an id with `.slicer_version`:
  `activated.ini` uses that suffix to identify the slicer version for a package.
* Use two to four decimal components per version, optionally followed by
  `-prerelease` and `+build` (dot-separated ASCII letters, digits and hyphens).
  For example, `1.0.2.7` is one package version. `2.7.64` identifies the slicer
  used to build it, **not** the minimum compatible host. Preserve exact spelling,
  including case and `+` metadata, even when two versions sort equally. Native
  builds allow at most 63 bytes per version in the embedded metadata. Windows
  limits each numeric package version component to 65535.
* The variant is `universal` or one target below. Match the **process**:
  an x86_64 slicer under ARM emulation still needs x86_64 code.

| Target directories and suffixes | Entry in each directory |
| --- | --- |
| `windows_x86_64`, `windows_arm64` | `plugin.dll` |
| `linux_x86_64`, `linux_arm64` | `plugin.so` |
| `macos_x86_64`, `macos_arm64` | `plugin.dylib` |

## Build the ZIP

In the SuperSlicer source tree, `src/plugins_cpp/CMakeLists.txt` includes
the [CMake packaging functions](../../src/plugins_cpp/PluginPackage.cmake)
for its subdirectories. In your plugin's `CMakeLists.txt`, define the native
library target `my_target` before calling:

```cmake
slic3r_package_plugin(my_target my_plugin VERSION 1.2.0
    NAME "My plugin" DESCRIPTION "My slicing extension."
    UPDATE_REST "example/my_plugin")
```

Build `my_target_package` in each target environment, not just `my_target`.
CMake probes the compiler target, not the build machine. Select `-A ARM64`
for Visual Studio ARM64 (not ARM64EC),
a matching toolchain and sysroot for Linux cross-compilation, or a single
`CMAKE_OSX_ARCHITECTURES` value (`x86_64` or `arm64`) per macOS build.
Find the ZIP in `${SLIC3R_BUILD_RESOURCES_DIR}/plugins` for that configuration.
The target names describe the format, not a guarantee of working host builds
on every target.

Keep the generated files at the ZIP root, without a containing directory:

* `description.ini`: `[plugin]` includes `id`, display metadata and, for
  updates, `config_update_rest` (GitHub `owner/repository`).
* `version.ini`: `[plugin]` contains `package_version` and `slicer_version`.
  Keep the generated `[abi]` and any `[contracts]` requirements. Do not add a
  platform field. See [ABI generation and compatibility](package-abi.md).
* `CHANGELOG` names an optional JSON file relative to the current source
  directory. CMake validates it and packages it as `changelog.json`. CMake
  also copies `locale/` from that source directory if present.

Use relative paths separated by `/` and only regular files and directories.
Do not use symlinks, empty components, `.` or `..`, backslashes, colons, NUL
bytes, or components ending in a dot or space. Windows device names such as
`CON`, `NUL`, `COM1` and `LPT1` are reserved even with extensions.
Identical directory entries may repeat. Duplicate files, file/directory
conflicts and ASCII case collisions are forbidden, including in parent
directories and after flattening the selected target into the package root.

### Specific native ZIP

```text
polyholes_1.0.2.7_2.7.64_linux_arm64.zip
  description.ini
  version.ini
  bin/linux_arm64/plugin.so
  bin/linux_arm64/libhelper.so
```

Include only the named target. Put private shared libraries beside the entry
library, not at the ZIP root. `PRIVATE_LIBRARIES` takes CMake library targets;
`FILES` lists common files or directories relative to the native library's
output directory. Windows can resolve neighboring DLLs.
On Unix arrange loader paths and any required library names yourself; copying
a library does not configure the loader. Test on each actual target.

### Universal native ZIP

If you build only Windows x64 and Linux ARM64, copy the two specific ZIPs
to the SuperSlicer source root and run this command there:

```sh
python -B src/plugins_cpp/assemble_plugin.py -o dist polyholes_1.0.2.7_2.7.64_windows_x86_64.zip polyholes_1.0.2.7_2.7.64_linux_arm64.zip
```

```text
dist/polyholes_1.0.2.7_2.7.64_universal.zip
  description.ini
  version.ini
  bin/windows_x86_64/plugin.dll
  bin/windows_x86_64/helper.dll
  bin/linux_arm64/plugin.so
  bin/linux_arm64/libhelper.so
```

Supply one or more distinct specific native ZIPs for the same id and version
pair. Both INIs must agree in sections, keys and values, including ABI and
contract requirements. Other common files must match byte for byte. The tool
uses the Python standard library and its sibling manifest module, holds the
contents in memory and replaces the output only on success. Run it again with
just one input to drop the other target. It does not compile or run plugins.

`universal` does not mean every CPU is present. This example cannot run on
macOS. A multi-slice Mach-O library still advertises only the directory it is
packaged under. Never use `bin/universal/` or put files directly under `bin/`.

### Pure Python ZIP

```text
python.polyholes_1.0.0_2.7.64_universal.zip
  description.ini
  version.ini
  plugin.py
```

Pure Python packages always use `universal`, with `plugin.py` at the root
and no `bin/`. Do not mix script and native entries.
The [Python examples](../../src/plugins_python/CMakeLists.txt) use
`slic3r_package_python_plugin`. Although the ABI analyzer follows local
imports, this function copies only the entry script as `plugin.py`. Include
any required helper modules separately in the ZIP. Do not name a helper
`<id>.py` at the root: the loader prefers that name over `plugin.py`.

Execution also needs the application's matching **native
Python bridge**, whose ZIP has a target library and common `python/` modules,
not a root `plugin.py`. Its ABI covers native code and all generated bindings.
Without the bridge a portable script cannot run. A bridge reserved by the
application must come from its bundled ZIP, not a manual import or stale cache.

## Publish a GitHub release

1. Publish a release in the configured repository with tag
   `1.0.2.7=2.7.64` (`package_version=slicer_version`). Attach the ZIPs above
   as release assets with their full names. GitHub source archives do not count.
2. To publish the same package version built with slicer `3.0.0`, create a
   separate release `1.0.2.7=3.0.0` and use `3.0.0` in its manifests and names.
   The manager lists version pairs, not architectures.
3. Check each release independently. The updater chooses the exact target name
   first, then `universal` only if that name is absent. Duplicate winning names
   are ambiguous. A failed transfer, corrupt ZIP, missing target inside the ZIP
   or incompatible ABI is not a reason to retry another asset for that pair.
   A manually selected pair is not replaced by another build. Automatic updates
   do not prefer a matching host version or treat an equal plugin version alone
   as an upgrade. Replacing an incompatible installation is a separate case.

## Install or reinstall

Use a fresh data directory separate from older builds. Old unsuffixed ZIPs,
flat installations, script folders and activation settings are not migrated.
Keep the old data for reference. Obtain newly packaged ZIPs rather than
renaming old ones. Start the new build to populate bundled defaults, then
recheck previously disabled plugins: a target without activation settings
starts from the defaults.

Import a trusted local ZIP in the plugin manager or select a release from its
repository. Import alone caches the package. Select the desired version pair
for installation and restart so SuperSlicer can discover the providers.
If you need to enable any of them, save the activation changes and restart
again. Check the active pair and provider behavior. Repeat for each process
target, even for scripts.

Under the data directory, `cache/plugins/<target>/<id>/<package_version>=<slicer_version>/`
holds each cached build.
Only common resources and the selected `bin/<target>/` contents enter the
cache, with that prefix removed. Startup installs the selected files under
`plugins/<target>/<id>/` and uses `plugins/<target>/activated.ini`. No foreign
architecture is substituted. For example, either Linux-capable ZIP above
installs `plugin.so` and `libhelper.so` beside `version.ini` on Linux ARM64.
