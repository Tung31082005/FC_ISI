@echo off
rem ========================================================
rem  Khoi dong Web GCS Local Server (Port 8080)
rem ========================================================

echo ========================================================
echo  FC_ISI Ground Control Station - Web Local Server
echo ========================================================
echo.
echo Dang khoi dong Web Server tai http://localhost:8080...
echo Trinh duyet Chrome/Edge se tu dong mo len trong giay lat.
echo Nhan Ctrl + C de dung server.
echo.

cd /d "%~dp0web_gcs"

start "" "http://localhost:8080"
python -m http.server 8080
