"""Publish the staged files and directory trees selected by PluginPackage.cmake.

Usage: package_python_zip.py DIRECTORY OUTPUT MEMBER [MEMBER ...]

    write_package: write a temporary ZIP beside OUTPUT, rename it after a
        successful close, and remove any temporary file left by a failure.

With the same compressor, only the ordered member names and contents determine
the archive bytes, so rebuilding the staging tree does not invalidate an image.
Only files have entries, so empty directories are omitted. Each timestamp is
midnight on January 1, 1980, the earliest date the ZIP format can represent.
"""

from pathlib import Path
import sys
import zipfile


def write_package(directory, output, members):
    """Write regular files with fixed permissions and dates.

    Reject symlinks on the root and walked entries, and replace OUTPUT only
    after closing the ZIP.
    """
    if directory.is_symlink():
        raise ValueError(f"Unexpected link: {directory}")
    temporary = output.with_suffix(".zip.tmp")
    try:
        with zipfile.ZipFile(temporary, "w") as archive:
            for path in (directory / name for name in members):
                if path.is_symlink():
                    raise ValueError(f"Unexpected link: {path}")
                paths = sorted(path.rglob("*")) if path.is_dir() else [path]
                for entry in paths:
                    if entry.is_symlink():
                        raise ValueError(f"Unexpected link: {entry}")
                    if entry.is_dir():
                        continue
                    # Preserve the path relative to the package root, including the native target.
                    name = entry.relative_to(directory).as_posix()
                    info = zipfile.ZipInfo(name)
                    info.create_system = 3
                    info.external_attr = 0o100644 << 16
                    archive.writestr(info, entry.read_bytes(), zipfile.ZIP_DEFLATED, 6)
        temporary.replace(output)
    finally:
        temporary.unlink(missing_ok=True)


if __name__ == "__main__":
    write_package(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3:])
