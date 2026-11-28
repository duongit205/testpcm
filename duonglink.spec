# -*- mode: python ; coding: utf-8 -*-
"""Cấu hình PyInstaller đóng gói bản thử DuongLink 0.4 (.exe) trên Windows."""

from PyInstaller.utils.hooks import collect_submodules

hiddenimports = (
    collect_submodules("pymobiledevice3")
    + collect_submodules("av")
    + ["PySide6.QtCore", "PySide6.QtGui", "PySide6.QtWidgets"]
)

a = Analysis(
    ["duonglink/__main__.py"],
    pathex=["."],
    binaries=[],
    datas=[("config/default_keymap.json", "config")],
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["tkinter", "matplotlib"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="DuongLink",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
)
coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    name="DuongLink-0.4-trial-win64",
)
