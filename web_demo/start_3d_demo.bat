@echo off
title V1 FPGA MPU-6500 3D Demo Server
cd /d "%~dp0"
echo ============================================================
echo  Arty A7-35T + MPU-6500 3D Attitude Visualizer (Port 8080)
echo  1. Dong Vitis Serial Terminal neu dang mo COM12
echo  2. Trong trinh duyet bam "Ket noi COM (115200)" roi chon COM12
echo  3. Nhan Ctrl+C trong cua so nay de tat server khi xong
echo ============================================================
start "" http://localhost:8080/imu_3d_viewer.html
python -m http.server 8080
pause
