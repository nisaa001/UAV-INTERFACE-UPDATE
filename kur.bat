@echo off
cd /d %~dp0
echo Paketler kuruluyor (ilk kurulumda bir kez calistirin)...
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
echo.
echo Kurulum bitti. Simdi calistir.bat ile programi acabilirsiniz.
pause
