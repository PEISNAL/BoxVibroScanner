@echo off
chcp 65001 >nul
cd /d "%~dp0"
python serve_https.py
pause
