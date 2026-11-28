@echo off
setlocal
echo === DuongLink 0.4 — Cai dat moi truong & dong goi ban thu Windows ===
if not exist .venv (
    python -m venv .venv
)
call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
pip install -r requirements.txt
python -m unittest discover -s tests -v
pyinstaller --clean --noconfirm duonglink.spec
echo.
echo Hoan tat! Ban thu nam tai: dist\DuongLink-0.4-trial-win64\DuongLink.exe
endlocal
