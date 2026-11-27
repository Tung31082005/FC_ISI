@echo off
title Pixhawk 2.4.8 Debug & Freeze Monitor
echo =========================================================
echo   Pixhawk 2.4.8 Real-Time Debug ^& Freeze Watchdog Monitor
echo   (Dong GCS truoc khi chay de tranh tranh chap cong COM)
echo =========================================================
python tools\pixhawk_debug_monitor.py %*
pause
