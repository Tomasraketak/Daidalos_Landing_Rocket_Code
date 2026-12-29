"""
Firmware version checks and Arduino IDE 2 launcher for the Daidalos diagnostic GUI.

Pure standard library (no PyQt6 import), so unit tests run headless without Qt.
"""
from __future__ import annotations

import glob
import json
import ntpath
import os
import re
import shlex
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ARIADNA_ROOT = os.path.abspath(os.path.join(HERE, ".."))

# Diagnostic board key -> (display name, folder under Ariadna_V2, sketch filename)
MCU_SKETCHES: dict[str, tuple[str, str, str]] = {
    "M": ("Master MCU", "Master_MCU", "Master_MCU.ino"),
    "P": ("Position MCU", "Position_MCU", "Position_MCU.ino"),
    "G": ("Navigation MCU", "Navigation_MCU", "Navigation_MCU.ino"),
}

_FW_RE = re.compile(r"^\s*#\s*define\s+ARIADNA_FW_VERSION\s+(\d+)\b", re.MULTILINE)
_GV_RE = re.compile(r"^\s*#\s*define\s+DG_VERSION\s+(\d+)\b", re.MULTILINE)


def fmt_fw(ver: int | None) -> str:
    """Format an integer firmware version (e.g. 344 -> '3.44')."""
    if ver is None or ver <= 0:
        return "—"
    return f"{ver / 100:.2f}"


def sketch_path(board_key: str, ariadna_root: str = ARIADNA_ROOT) -> str:
    """Canonical absolute path to the .ino sketch for board_key ('M', 'P', or 'G')."""
    _, folder, filename = MCU_SKETCHES[board_key]
    return os.path.realpath(os.path.join(ariadna_root, folder, filename))


def _read_define(path: str, rx: re.Pattern[str]) -> int | None:
    try:
        with open(path, encoding="utf-8") as f:
            m = rx.search(f.read())
        return int(m.group(1)) if m else None
    except OSError:
        return None


def expected_fw_versions(ariadna_root: str = ARIADNA_ROOT) -> dict[str, int | None]:
    """Read expected ARIADNA_FW_VERSION for each MCU from its header (fallback: common/)."""
    common_hdr = os.path.join(ariadna_root, "common", "ariadna_link.h")
    common_ver = _read_define(common_hdr, _FW_RE)
    out: dict[str, int | None] = {}
    for key, (_, folder, _) in MCU_SKETCHES.items():
        hdr = os.path.join(ariadna_root, folder, "ariadna_link.h")
        out[key] = _read_define(hdr, _FW_RE) or common_ver
    return out


def expected_guidance_version(ariadna_root: str = ARIADNA_ROOT) -> int | None:
    """Read expected DG_VERSION from Master_MCU/guidance.h (fallback: common/guidance.h)."""
    for rel in (os.path.join("Master_MCU", "guidance.h"), os.path.join("common", "guidance.h")):
        ver = _read_define(os.path.join(ariadna_root, rel), _GV_RE)
        if ver is not None:
            return ver
    return None


def check_board_firmware(
    board_key: str,
    reported_fw: int | None,
    expected_fw: int | None,
    *,
    reported_gv: int | None = None,
    expected_gv: int | None = None,
    peer_max_fw: int | None = None,
) -> tuple[bool, str | None]:
    """Return (is_outdated, short_reason) for one MCU.

    An offline board (reported_fw is None or <= 0) is never marked outdated.
    """
    if reported_fw is None or reported_fw <= 0:
        return False, None
    target_fw = expected_fw if (expected_fw and expected_fw > 0) else peer_max_fw
    if target_fw and reported_fw < target_fw:
        return True, f"{fmt_fw(reported_fw)} → {fmt_fw(target_fw)}"
    if (
        board_key == "M"
        and reported_gv is not None
        and reported_gv > 0
        and expected_gv is not None
        and expected_gv > 0
        and reported_gv < expected_gv
    ):
        return True, f"navedení {fmt_fw(reported_gv)} → {fmt_fw(expected_gv)}"
    return False, None


# ---------------------------------------------------------------------------
#  Saved user override (survives git updates in <Documents>/Daidalos)
# ---------------------------------------------------------------------------
def load_saved_arduino_ide(settings_path: str) -> str | None:
    try:
        with open(settings_path, encoding="utf-8") as f:
            data = json.load(f)
        path = data.get("arduino_ide_path")
        if isinstance(path, str) and path.strip():
            return path.strip()
    except (OSError, ValueError, AttributeError):
        pass
    return None


def save_arduino_ide(settings_path: str, ide_path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(settings_path)), exist_ok=True)
    data: dict[str, object] = {}
    try:
        with open(settings_path, encoding="utf-8") as f:
            loaded = json.load(f)
        if isinstance(loaded, dict):
            data = loaded
    except (OSError, ValueError):
        pass
    data["arduino_ide_path"] = ide_path
    with open(settings_path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)


# ---------------------------------------------------------------------------
#  Arduino IDE 2 discovery and launch
# ---------------------------------------------------------------------------
def _extract_win_exe(raw: str) -> str | None:
    """Extract executable path from a Windows registry command or DisplayIcon value."""
    s = raw.strip()
    if not s:
        return None
    if s.startswith('"'):
        end = s.find('"', 1)
        if end > 1:
            return s[1:end]
    # DisplayIcon often looks like: C:\Path\Arduino IDE.exe,0
    if "," in s and s.lower().split(",", 1)[0].strip().endswith(".exe"):
        return s.split(",", 1)[0].strip()
    m = re.search(r"(.+?\.exe)(?:\s|$)", s, re.IGNORECASE)
    return m.group(1).strip() if m else None


def _is_arduino_ide2_win_exe(path: str | None) -> bool:
    return bool(path) and ntpath.basename(path).lower() == "arduino ide.exe"


def _find_arduino_ide2_windows_registry() -> str | None:
    """Search Windows Uninstall and .ino file-association registry keys for Arduino IDE 2."""
    try:
        import winreg
    except ImportError:
        return None

    uninstall_roots = [
        (winreg.HKEY_CURRENT_USER, r"Software\Microsoft\Windows\CurrentVersion\Uninstall"),
        (winreg.HKEY_LOCAL_MACHINE, r"Software\Microsoft\Windows\CurrentVersion\Uninstall"),
        (winreg.HKEY_LOCAL_MACHINE, r"Software\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall"),
    ]
    for hive, subkey_path in uninstall_roots:
        try:
            root = winreg.OpenKey(hive, subkey_path)
        except OSError:
            continue
        try:
            idx = 0
            while True:
                try:
                    name = winreg.EnumKey(root, idx)
                except OSError:
                    break
                idx += 1
                try:
                    sk = winreg.OpenKey(root, name)
                except OSError:
                    continue
                try:
                    disp, _ = winreg.QueryValueEx(sk, "DisplayName")
                except OSError:
                    disp = ""
                if not isinstance(disp, str) or "arduino ide" not in disp.lower():
                    winreg.CloseKey(sk)
                    continue
                candidates: list[str] = []
                for field in ("InstallLocation",):
                    try:
                        loc, _ = winreg.QueryValueEx(sk, field)
                        if isinstance(loc, str) and loc.strip():
                            candidates.append(os.path.join(loc.strip().strip('"'), "Arduino IDE.exe"))
                    except OSError:
                        pass
                for field in ("DisplayIcon", "UninstallString"):
                    try:
                        val, _ = winreg.QueryValueEx(sk, field)
                        if isinstance(val, str):
                            exe = _extract_win_exe(val)
                            if exe:
                                if _is_arduino_ide2_win_exe(exe):
                                    candidates.append(exe)
                                else:
                                    candidates.append(os.path.join(os.path.dirname(exe), "Arduino IDE.exe"))
                    except OSError:
                        pass
                winreg.CloseKey(sk)
                for cand in candidates:
                    if os.path.isfile(cand):
                        return cand
        finally:
            winreg.CloseKey(root)

    # Check .ino file association, accepting ONLY Arduino IDE 2 (Arduino IDE.exe)
    for hive, prefix in (
        (winreg.HKEY_CURRENT_USER, r"Software\Classes"),
        (winreg.HKEY_LOCAL_MACHINE, r"Software\Classes"),
    ):
        try:
            with winreg.OpenKey(hive, rf"{prefix}\.ino") as k:
                prog_id, _ = winreg.QueryValueEx(k, "")
            if not isinstance(prog_id, str) or not prog_id.strip():
                continue
            with winreg.OpenKey(hive, rf"{prefix}\{prog_id}\shell\open\command") as k:
                cmd, _ = winreg.QueryValueEx(k, "")
            if isinstance(cmd, str):
                exe = _extract_win_exe(cmd)
                if _is_arduino_ide2_win_exe(exe) and exe and os.path.isfile(exe):
                    return exe
        except OSError:
            continue
    return None


def _command_for_explicit_path(path: str, platform: str) -> list[str] | None:
    p = os.path.expanduser(path.strip())
    if not p:
        return None
    if platform == "darwin" and p.endswith(".app") and os.path.isdir(p):
        return ["open", "-a", p]
    if os.path.isfile(p):
        return [p]
    return None


def find_arduino_ide2(
    saved_path: str | None = None,
    *,
    platform: str | None = None,
    env: dict[str, str] | None = None,
) -> list[str] | None:
    """Locate an installed Arduino IDE 2 and return the command prefix to launch it."""
    plat = platform or sys.platform
    env_map = env if env is not None else os.environ

    # 1. Explicit override via environment variable or user's saved selection
    for explicit in (env_map.get("DAIDALOS_ARDUINO_IDE"), saved_path):
        if explicit:
            cmd = _command_for_explicit_path(explicit, plat)
            if cmd:
                return cmd

    # 2. Windows: standard Arduino IDE 2 paths -> Registry -> PATH
    if plat == "win32":
        local = env_map.get("LOCALAPPDATA", "")
        pf = env_map.get("ProgramFiles", "")
        pf86 = env_map.get("ProgramFiles(x86)", "")
        candidates = [
            os.path.join(local, "Programs", "Arduino IDE", "Arduino IDE.exe") if local else "",
            os.path.join(local, "Programs", "arduino-ide", "Arduino IDE.exe") if local else "",
            os.path.join(pf, "Arduino IDE", "Arduino IDE.exe") if pf else "",
            os.path.join(pf, "arduino-ide", "Arduino IDE.exe") if pf else "",
            os.path.join(pf86, "Arduino IDE", "Arduino IDE.exe") if pf86 else "",
            os.path.join(local, "Arduino IDE", "Arduino IDE.exe") if local else "",
        ]
        for cand in candidates:
            if cand and os.path.isfile(cand):
                return [cand]
        reg_exe = _find_arduino_ide2_windows_registry()
        if reg_exe:
            return [reg_exe]
        for bin_name in ("Arduino IDE", "arduino-ide"):
            found = shutil.which(bin_name)
            if found:
                return [found]
        return None

    # 3. macOS
    if plat == "darwin":
        home = env_map.get("HOME", os.path.expanduser("~"))
        for app in (
            "/Applications/Arduino IDE.app",
            os.path.join(home, "Applications", "Arduino IDE.app"),
        ):
            if os.path.isdir(app):
                return ["open", "-a", app]
        found = shutil.which("arduino-ide")
        return [found] if found else None

    # 4. Linux / other POSIX
    found = shutil.which("arduino-ide")
    if found:
        return [found]
    for cand in (
        "/usr/bin/arduino-ide",
        "/usr/local/bin/arduino-ide",
        "/opt/arduino-ide/arduino-ide",
        "/snap/bin/arduino-ide",
    ):
        if os.path.isfile(cand) and os.access(cand, os.X_OK):
            return [cand]
    home = env_map.get("HOME", os.path.expanduser("~"))
    appimages: list[str] = []
    for folder in (os.path.join(home, "Applications"), os.path.join(home, ".local", "bin")):
        appimages.extend(glob.glob(os.path.join(folder, "*arduino-ide*.AppImage")))
    appimages = [p for p in appimages if os.path.isfile(p) and os.access(p, os.X_OK)]
    if appimages:
        return [max(appimages, key=os.path.getmtime)]
    if shutil.which("flatpak"):
        for fp_dir in (
            os.path.join(home, ".local", "share", "flatpak", "app", "cc.arduino.IDE2"),
            "/var/lib/flatpak/app/cc.arduino.IDE2",
        ):
            if os.path.isdir(fp_dir):
                return ["flatpak", "run", "cc.arduino.IDE2"]
    return None


def open_sketch_in_arduino_ide2(
    ino_path: str,
    *,
    ide_cmd: list[str] | None = None,
    saved_path: str | None = None,
) -> tuple[bool, str]:
    """Open `ino_path` directly in Arduino IDE 2.

    Returns (True, command_description) on success, or (False, reason_code_or_error).
    When Arduino IDE 2 cannot be found, returns (False, 'NOT_FOUND').
    """
    abs_ino = os.path.realpath(ino_path)
    if not os.path.isfile(abs_ino):
        return False, f"Soubor firmware nebyl nalezen: {abs_ino}"
    cmd = ide_cmd if ide_cmd is not None else find_arduino_ide2(saved_path=saved_path)
    if not cmd:
        return False, "NOT_FOUND"
    full_cmd = [*cmd, abs_ino]
    # The IDE is an Electron app: started from a VS Code terminal it would
    # inherit ELECTRON_RUN_AS_NODE, run as plain Node and show no window.
    env = {k: v for k, v in os.environ.items() if k != "ELECTRON_RUN_AS_NODE"}
    kwargs: dict[str, object] = {"close_fds": True, "env": env, "stdin": subprocess.DEVNULL,
                                 "stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL}
    if sys.platform != "win32":
        kwargs["start_new_session"] = True
    try:
        subprocess.Popen(full_cmd, **kwargs)  # noqa: S603
    except OSError as exc:
        return False, f"Nepodařilo se spustit Arduino IDE 2 ({' '.join(cmd)}): {exc}"
    return True, " ".join(shlex.quote(c) for c in cmd)
