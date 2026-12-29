# Đề 10: Thiết kế khối SPI Master đọc cảm biến IMU MPU-6500 và tính góc nghiêng trên FPGA Arty A7-35T

- **Sinh viên thực hiện:** Nguyễn Trung Đức (MSSV: `DT070111`)
- **Giảng viên hướng dẫn:** Ths. Nguyễn Thanh Ngọc
- **Nền tảng phần cứng:** Digilent Arty A7-35T (`xc7a35ticsg324-1L`, xung nhịp `100 MHz`) + IMU MPU-6500 (Pmod JA)
- **Công cụ:** Xilinx Vivado 2022.2, Vitis Serial Terminal, MATLAB R2025a, Python 3

## 1. Cấu trúc thư mục
- `rtl/`: Mã nguồn Verilog-2001 (`spi_master.v`, `mpu6500_ctrl.v`, `cordic_atan2.v`, `tilt_estimator.v` có hiệu chuẩn gyro bias 256 mẫu, `uart_tx.v`, `uart_telemetry.v`, `top_v1_mpu6500.v` kèm PWM RGB `LD0–LD3`). Module `spi_master` được thiết kế dưới dạng lõi RTL tham số hóa có thể tái sử dụng (chưa đóng gói thành Custom IP qua Vivado IP Packager).
- `sim/`: Mô hình hành vi `mpu6500_spi_slave_model.v` và 4 testbench (`tb_spi_master.v`, `tb_cordic_atan2.v`, `tb_tilt_cal.v`, `tb_top_v1_mpu6500.v`).
- `xdc/`: Ràng buộc chân và xung nhịp `arty_a7_35t.xdc`.
- `scripts/`: Script Tcl dựng project Vivado (`build_vivado.tcl`, `rebuild_vivado.tcl`, `program_board.tcl`), đối chiếu Float64 (`verify_angles.py`), vẽ đồ thị UART thực nghiệm bằng MATLAB (`plot_uart_matlab.m`) và kiểm tra số liệu UART (`plot_uart_verified.py`).
- `minh_chung_uart/`: Ảnh log Vitis Serial Terminal gốc của phép đo tĩnh và phép đo nghiêng cảm biến (`vitis_10_static.png`, `vitis_12_tilt.png`).
- `web_demo/`: Trình diễn 3D góc nghiêng trực tuyến qua Web Serial (`imu_3d_viewer.html`, `start_3d_demo.bat`), hoạt động offline.
- `reports/`: Báo cáo timing, tài nguyên phân cấp và công suất sau Implementation.
- `latex/` & `build/`: Mã nguồn LaTeX bản nộp cuối (33 trang tính cả bìa), ảnh thực nghiệm/sơ đồ mới, báo cáo `build/Bao_cao_V1_MPU6500.pdf`, gói Overleaf `build/bao_cao_v1_mpu6500_overleaf.zip` và bitstream `build/top_v1_mpu6500.bit`/`.ltx`.

## 2. Kết nối phần cứng (Pmod JA & UART)
| Chân MPU-6500 | Tín hiệu RTL | Pmod JA (Arty A7-35T) | Chân FPGA |
| :--- | :--- | :--- | :--- |
| `VCC` / `GND` | `3,3 V` / Mass | JA Pin 6 / Pin 5 | — |
| `NCS / CS` | `spi_cs_n` | JA1 (Pin 1) | `G13` |
| `SDI / SDA` | `spi_mosi` | JA2 (Pin 2) | `B11` |
| `SDO / AD0` | `spi_miso` | JA3 (Pin 3) | `A11` |
| `SCL / SCLK` | `spi_sclk` | JA4 (Pin 4) | `D12` |
| USB-UART TX | `uart_tx` | Cầu FTDI USB-UART | `D10` |
| RGB LED (`LD0–LD1`) | `rgb_led[5:0]` | Trạng thái `Roll` | `E1, F6, G6, G4, J4, G3` |
| RGB LED (`LD2–LD3`) | `rgb_led[11:6]` | Trạng thái `Pitch` | `H4, J2, J3, K2, H6, K1` |

## 3. Tóm tắt kết quả kiểm chứng
- **Mô phỏng XSim (`tb_top_v1_mpu6500` & `tb_tilt_cal`):** 80 chu kỳ lấy mẫu toàn hệ thống (`CAL_EN = 0`, thu 26 khung UART do tham số tăng tốc mô phỏng), sai lệch số học tối đa so với mô hình tham chiếu Float64 là `0,0041°` (Roll) và `0,0030°` (Pitch) — đây là sai lệch tính toán mô phỏng, không phải sai số đo thực tế; `tb_tilt_cal` kiểm tra hiệu chuẩn 16 mẫu (`CAL_SHIFT = 4`) và `cal_restart`.
- **Implementation ở `100 MHz` (`reports/`):** `WNS = +0,988 ns`, `WHS = +0,026 ns`, `WPWS = +3,750 ns`, `0` điểm lỗi; lõi RTL chức năng chiếm `1582 LUT` (`7,61%`), `1164 FF` (`2,80%`), `3 DSP48E1`; toàn thiết kế kèm lõi debug (`u_ila_0`, `u_vio_0`, `dbg_hub`) chiếm `4452 LUT`, `5798 FF`, `14,5 BRAM`, `3 DSP`; công suất ước tính theo `reports/power.rpt` là `0,111 W` (`Confidence Level: Low`, chưa đo trực tiếp trên kit).
- **Thực nghiệm VIO / ILA / UART:** Đọc đúng mã định danh `WHO_AM_I = 0x70` (chú ý cờ `LED1` chấp nhận `0x70`, `0x71`, `0x73`); khoảng trễ từ `data_valid` đến `angle_valid` đo trên ILA là `43` chu kỳ xung nhịp (`430 ns`), khớp mô phỏng; bản tin UART `115200 baud` dài 51 byte (`ID=70,RR=...,RF=...,PR=...,PF=...` + `CR`/`LF`).
- **Đo trên kit (chưa đối chiếu thước đo góc chuẩn):** Khi gõ rung mặt bàn, tại mẫu 20 góc thô `RR = +171,52°` trong khi `RF = +4,74°` (vẫn dao động ngắn hạn, đỉnh `-11,01°` ở mẫu 24); ở hai lần đặt cảm biến đứng yên khác vị trí và số mẫu (41 mẫu trước hiệu chuẩn so với 15 mẫu `COM12` sau hiệu chuẩn), chênh lệch trung bình `RF - RR` tương ứng là `+0,69°` so với `+0,04°` (`PF - PR` là `+0,19°` so với `-0,05°`); đối chiếu Web 3D và đèn RGB trên kit ở cùng một tư thế nghiêng cho kết quả khớp `RF = +20,01°` (`LD0–LD1` Đỏ, `LED2` sáng) và `PF = +4,75°` (`LD2–LD3` Xanh lá, `LED3` tắt).

## 4. Tái tạo project Vivado & chạy Demo 3D
```bash
vivado -mode batch -source scripts/build_vivado.tcl
```
Để mở giao diện Web 3D đọc trực tiếp cổng COM (`115200 baud`, nhớ đóng Vitis Serial Terminal trước khi mở):
```bash
web_demo\start_3d_demo.bat
```
