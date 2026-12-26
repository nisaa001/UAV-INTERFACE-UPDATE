@echo off
cd /d %~dp0
echo PyInstaller ile exe paketleniyor...
python -m pip install pyinstaller
python -m PyInstaller --noconfirm --onedir --windowed --name UAV_Controller main.py
echo.
echo Cikti: dist\UAV_Controller\UAV_Controller.exe
pause
