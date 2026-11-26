@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo [2P] Car1 = WASD, Car2 = Arrow keys. Press F8 to start.
start "Car1 - WASD" cmd /k python keyboard_car.py wasd
timeout /t 3 /nobreak >nul
start "Car2 - Arrows" cmd /k python keyboard_car.py arrows
