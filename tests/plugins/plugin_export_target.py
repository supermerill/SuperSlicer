"""Find the host's plugin directory name for CLI export tests.

    probe_plugin_target -> run the host with --help and a fresh data directory, keeping host.log
                        -> read the sole target directory created under plugins/

With a fresh writable --datadir, startup loads plugins and creates
plugins/<target>/activated.ini before handling --help. The directory name comes from the
executable's compiled target, which Python cannot reliably predict under emulation.
"""
from pathlib import Path
import subprocess


def probe_plugin_target(host: Path, root: Path, environment: dict) -> str:
    """Run the host in a new root/probe directory and return the sole target directory name.

    Keep host.log in root/probe and time out after 120 seconds. Raise AssertionError naming
    host.log on a non-zero exit or unexpected layout; let I/O, launch, and timeout errors
    propagate.
    """
    probe = root / "probe"
    probe.mkdir()
    log_path = probe / "host.log"
    with log_path.open("wb") as log:
        run = subprocess.run([str(host.resolve()), "--datadir", str(probe), "--help"],
                             stdout=log, stderr=subprocess.STDOUT, env=environment, timeout=120)
    if run.returncode:
        raise AssertionError(f"Plugin target probe exited with {run.returncode}; see {log_path}")
    plugins = probe / "plugins"
    entries = list(plugins.iterdir()) if plugins.is_dir() else []
    if len(entries) != 1 or not entries[0].is_dir():
        found = [entry.name for entry in entries] if plugins.is_dir() else "missing or not a directory"
        raise AssertionError(f"Expected one target directory in {plugins}, found {found}; see {log_path}")
    return entries[0].name
