#!/usr/bin/env python3
"""
build.py — Build SimpleLog for Windows or Linux (same flags as SimpleCAD's build.py).

Usage:
    python build.py [--venv] [--exe] [--shortcut] [--platform windows|linux]

Flags:
    --venv        Create/recreate the .venv and install dependencies
    --exe         Run PyInstaller to produce a single-file executable
    --shortcut    Create a desktop shortcut/launcher with icon
    (no flags)    Creates .venv only

The FTDI D2XX driver itself (ftd2xx.dll / libftd2xx.so) comes with FTDI's driver installation
and is not bundled; without it the FTDI source reports that it is not available.
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).parent
VENV = ROOT / ".venv"
ICONS = ROOT / "icons"
ENTRY = ROOT / "SimpleLog.py"

# pip requirement -> (import name, what it is used for)
PACKAGES = {
    "pyinstaller>=6.22": ("PyInstaller", "building the executable"),
    "numpy>=2.3": ("numpy", "sample memory and decoding"),
    "PyQt5>=5.15.11": ("PyQt5", "user interface"),
    "qt-modern-style>=2.0.1": ("qt_modern_style", "styling"),
    "pyserial>=3.5": ("serial", "COM port source"),
    "ftd2xx>=1.3.8": ("ftd2xx", "FTDI D2XX source (needs FTDI's D2XX driver)"),
    "scipy>=1.16": ("scipy", "math channel filters (Butterworth)"),
    "pillow>=11": ("PIL", "screenshots at full JPG quality"),
}
OPTIONAL = {"ftd2xx"}               # may fail to import without the FTDI driver
REQUIREMENTS = list(PACKAGES)
HIDDEN = ["ftd2xx", "serial.tools.list_ports", "scipy.signal", "PIL.Image"]   # ftd2xx: imported when needed
COPY_METADATA = ["numpy", "qt-modern-style", "pyserial"]


def detect_platform(override):
    if override:
        return override.lower()
    return "windows" if os.name == "nt" else "linux"


def venv_python(os_name):
    return VENV / ("Scripts/python.exe" if os_name == "windows" else "bin/python")


def run(*args, **kwargs):
    subprocess.run(args, check=True, **kwargs)


def create_venv(os_name):
    print(f"[venv] Creating .venv for {os_name}...")
    run(sys.executable, "-m", "venv", str(VENV))
    py = venv_python(os_name)
    run(str(py), "-m", "pip", "install", "--upgrade", "pip")
    run(str(py), "-m", "pip", "install", *REQUIREMENTS)
    check_requirements(os_name)
    print("[venv] Done.")


def check_requirements(os_name):
    py = venv_python(os_name)
    code = (
        "import importlib, importlib.metadata as md, sys\n"
        "bad = 0\n"
        "for spec, mod, why, optional in %r:\n"
        "    pkg = spec.split('>')[0].split('=')[0].split('<')[0]\n"
        "    try:\n"
        "        importlib.import_module(mod)\n"
        "        print(f'  ok   {pkg:<18} {md.version(pkg):<10} {why}')\n"
        "    except Exception as ex:\n"
        "        if optional:\n"
        "            print(f'  warn {pkg:<18} {type(ex).__name__}: {ex}')\n"
        "        else:\n"
        "            bad += 1; print(f'  FAIL {pkg:<18} {type(ex).__name__}: {ex}')\n"
        "sys.exit(1 if bad else 0)\n"
    ) % ([(spec, mod, why, mod in OPTIONAL) for spec, (mod, why) in PACKAGES.items()],)
    print("[venv] Checking the installed packages...")
    if subprocess.run([str(py), "-c", code]).returncode:
        sys.exit("[venv] A required package is missing or cannot be imported (see above).")


def build_exe(os_name):
    py = venv_python(os_name)
    sep = ";" if os_name == "windows" else ":"
    qms = next(VENV.glob("Lib/site-packages/qt_modern_style" if os_name == "windows"
                         else "lib/python*/site-packages/qt_modern_style"), None)
    cmd = [str(py), "-m", "PyInstaller", "--onefile", "--noconsole", "--name", "SimpleLog",
           "--add-data", f"{ICONS}{sep}icons", "--icon", str(ICONS / "simplelog.ico"), str(ENTRY)]
    check_requirements(os_name)
    for m in HIDDEN:
        cmd += ["--hidden-import", m]
    for m in COPY_METADATA:
        cmd += ["--copy-metadata", m]
    if qms and qms.exists():
        cmd += ["--add-data", f"{qms}{sep}qt_modern_style"]
    else:
        print("[exe] WARNING: qt_modern_style not found, styles.qss may be missing")
    print(f"[exe] Building executable for {os_name}...")
    run(*cmd, cwd=str(ROOT))
    print(f"[exe] Output: {ROOT / 'dist' / 'SimpleLog'}")


def create_shortcut_windows():
    ps1 = ROOT / "_make_shortcut.ps1"
    ps1.write_text(
        f'$ws = New-Object -ComObject WScript.Shell\n'
        f'$s = $ws.CreateShortcut("{ROOT / "SimpleLog.lnk"}")\n'
        f'$s.TargetPath = "{ROOT / "dist" / "SimpleLog.exe"}"\n'
        f'$s.IconLocation = "{ICONS / "simplelog.ico"}"\n'
        f'$s.WorkingDirectory = "{ROOT}"\n'
        f'$s.Save()\n')
    run("powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(ps1))
    ps1.unlink()
    print(f"[shortcut] Created: {ROOT / 'SimpleLog.lnk'}")


def create_shortcut_linux():
    desktop = Path(os.path.expanduser("~/Desktop/SimpleLog.desktop"))
    desktop.write_text(
        "[Desktop Entry]\nName=SimpleLog\n"
        f"Exec=bash {ROOT / 'run.sh'}\nIcon={ICONS / 'simplelog.png'}\n"
        "Terminal=false\nType=Application\nCategories=Science;Electronics;\n")
    desktop.chmod(0o755)
    print(f"[shortcut] Created: {desktop}")


def main():
    parser = argparse.ArgumentParser(description="Build SimpleLog")
    parser.add_argument("--venv", action="store_true", help="Create .venv and install deps")
    parser.add_argument("--exe", action="store_true", help="Build executable with PyInstaller")
    parser.add_argument("--shortcut", action="store_true", help="Create desktop shortcut")
    parser.add_argument("--platform", dest="os_name", choices=["windows", "linux"])
    args = parser.parse_args()
    os_name = detect_platform(args.os_name)
    if args.venv or not (args.venv or args.exe or args.shortcut):
        create_venv(os_name)
    if args.exe:
        build_exe(os_name)
    if args.shortcut:
        create_shortcut_windows() if os_name == "windows" else create_shortcut_linux()


if __name__ == "__main__":
    main()
