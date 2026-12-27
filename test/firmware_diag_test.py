#!/usr/bin/env python3
"""Verify outdated MCU firmware detection and Arduino IDE 2 .ino launching."""
import os
import py_compile
import stat
import sys
import tempfile
from unittest import mock

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DIAG_DIR = os.path.join(ROOT, "Ariadna_V2", "Diagnostics")
sys.path.insert(0, DIAG_DIR)

import diag_firmware as fw  # noqa: E402


def test_repo_versions_and_sketches() -> None:
    exp = fw.expected_fw_versions()
    assert set(exp.keys()) == {"M", "P", "G"}
    assert all(isinstance(v, int) and v >= 300 for v in exp.values()), exp
    assert len(set(exp.values())) == 1, f"MCU headers disagree on ARIADNA_FW_VERSION: {exp}"

    gv = fw.expected_guidance_version()
    assert isinstance(gv, int) and gv >= 200, gv

    for key, (_, folder, filename) in fw.MCU_SKETCHES.items():
        path = fw.sketch_path(key)
        assert os.path.isabs(path), path
        assert os.path.isfile(path), f"Missing sketch for {key}: {path}"
        assert os.path.basename(path) == filename
        assert os.path.basename(os.path.dirname(path)) == folder


def test_outdated_detection() -> None:
    # Up-to-date board
    assert fw.check_board_firmware("M", 344, 344, reported_gv=250, expected_gv=250) == (False, None)
    assert fw.check_board_firmware("P", 344, 344) == (False, None)
    assert fw.check_board_firmware("G", 344, 344) == (False, None)

    # Newer than diagnostics (never ask user to downgrade)
    assert fw.check_board_firmware("P", 345, 344) == (False, None)

    # Offline / zero fw (never mark offline board as outdated)
    assert fw.check_board_firmware("P", None, 344) == (False, None)
    assert fw.check_board_firmware("G", 0, 344) == (False, None)

    # Outdated firmware on each MCU
    old, reason = fw.check_board_firmware("M", 343, 344, reported_gv=250, expected_gv=250)
    assert old and reason == "3.43 → 3.44", (old, reason)
    old, reason = fw.check_board_firmware("P", 340, 344)
    assert old and reason == "3.40 → 3.44", (old, reason)
    old, reason = fw.check_board_firmware("G", 339, 344)
    assert old and reason == "3.39 → 3.44", (old, reason)

    # Outdated guidance version on Master even when fw matches
    old, reason = fw.check_board_firmware("M", 344, 344, reported_gv=240, expected_gv=250)
    assert old and reason == "navedení 2.40 → 2.50", (old, reason)

    # Fallback to peer_max_fw when expected_fw is unknown
    old, reason = fw.check_board_firmware("P", 342, None, peer_max_fw=344)
    assert old and reason == "3.42 → 3.44", (old, reason)


def test_windows_registry_helpers() -> None:
    assert fw._extract_win_exe(r'"C:\Users\me\AppData\Local\Programs\Arduino IDE\Arduino IDE.exe" "%1"') == (
        r"C:\Users\me\AppData\Local\Programs\Arduino IDE\Arduino IDE.exe"
    )
    assert fw._extract_win_exe(r"C:\Program Files\Arduino IDE\Arduino IDE.exe,0") == (
        r"C:\Program Files\Arduino IDE\Arduino IDE.exe"
    )
    assert fw._is_arduino_ide2_win_exe(r"C:\Program Files\Arduino IDE\Arduino IDE.exe")
    # Must NOT accept Arduino IDE 1.x or other editors
    assert not fw._is_arduino_ide2_win_exe(r"C:\Program Files (x86)\Arduino\arduino.exe")
    assert not fw._is_arduino_ide2_win_exe(r"C:\Windows\notepad.exe")


def test_discovery_and_launch() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        # Windows standard per-user install path
        win_ide = os.path.join(tmp, "Programs", "Arduino IDE", "Arduino IDE.exe")
        os.makedirs(os.path.dirname(win_ide))
        open(win_ide, "w", encoding="utf-8").close()
        found = fw.find_arduino_ide2(platform="win32", env={"LOCALAPPDATA": tmp})
        assert found == [win_ide], found

        # Explicit DAIDALOS_ARDUINO_IDE override beats auto-detection
        custom_ide = os.path.join(tmp, "custom_ide.exe")
        open(custom_ide, "w", encoding="utf-8").close()
        found2 = fw.find_arduino_ide2(
            platform="win32",
            env={"LOCALAPPDATA": tmp, "DAIDALOS_ARDUINO_IDE": custom_ide},
        )
        assert found2 == [custom_ide], found2

        # Saved settings round-trip
        cfg_file = os.path.join(tmp, "sub", "arduino_ide.json")
        fw.save_arduino_ide(cfg_file, custom_ide)
        assert fw.load_saved_arduino_ide(cfg_file) == custom_ide
        found3 = fw.find_arduino_ide2(saved_path=custom_ide, platform="win32", env={})
        assert found3 == [custom_ide], found3

        # macOS .app bundle
        mac_app = os.path.join(tmp, "Applications", "Arduino IDE.app")
        os.makedirs(mac_app)
        found_mac = fw.find_arduino_ide2(platform="darwin", env={"HOME": tmp})
        assert found_mac == ["open", "-a", mac_app], found_mac

        # Linux AppImage
        appimg = os.path.join(tmp, "Applications", "arduino-ide_2.3.4_Linux_64bit.AppImage")
        open(appimg, "w", encoding="utf-8").close()
        os.chmod(appimg, os.stat(appimg).st_mode | stat.S_IXUSR)
        with mock.patch("shutil.which", return_value=None):
            found_lin = fw.find_arduino_ide2(platform="linux", env={"HOME": tmp})
        assert found_lin == [appimg], found_lin

        # open_sketch_in_arduino_ide2 passes canonical .ino path to Popen
        ino = fw.sketch_path("P")
        with mock.patch("subprocess.Popen") as popen:
            ok, desc = fw.open_sketch_in_arduino_ide2(ino, ide_cmd=[win_ide])
        assert ok, desc
        popen.assert_called_once()
        launched_cmd = popen.call_args[0][0]
        assert launched_cmd == [win_ide, ino], launched_cmd

        # Missing IDE returns NOT_FOUND
        with mock.patch.object(fw, "find_arduino_ide2", return_value=None):
            ok, err = fw.open_sketch_in_arduino_ide2(ino)
        assert not ok and err == "NOT_FOUND", (ok, err)

        # Missing sketch returns readable Czech error
        ok, err = fw.open_sketch_in_arduino_ide2(os.path.join(tmp, "Missing.ino"), ide_cmd=[win_ide])
        assert not ok and "nebyl nalezen" in err, (ok, err)


def test_syntax_compiles() -> None:
    for fname in ("diag_firmware.py", "daidalos_diag.py"):
        py_compile.compile(os.path.join(DIAG_DIR, fname), doraise=True)


if __name__ == "__main__":
    test_repo_versions_and_sketches()
    test_outdated_detection()
    test_windows_registry_helpers()
    test_discovery_and_launch()
    test_syntax_compiles()
    print("firmware_diag: outdated firmware checks and Arduino IDE 2 launcher verified")
