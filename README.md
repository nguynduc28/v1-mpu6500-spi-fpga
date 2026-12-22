# Đề tài V1: IP SPI Master đọc cảm biến IMU MPU-6500 và tính góc nghiêng trên FPGA Arty A7-35T

- **Sinh viên thực hiện:** Nguyễn Trung Đức (MSSV: `DT070111`)
- **Giảng viên hướng dẫn:** Ths. Nguyễn Thanh Ngọc
- **Nền tảng phần cứng:** Digilent Arty A7-35T (`xc7a35ticsg324-1L`, clock 100 MHz) + IMU MPU-6500 (Pmod JA)
- **Công cụ:** Xilinx Vivado 2022.2, Vitis Serial Terminal, Python 3

## 1. Cấu trúc thư mục
- `rtl/`: Mã nguồn Verilog-2001 (`spi_master.v`, `mpu6500_ctrl.v`, `cordic_atan2.v`, `tilt_estimator.v` có hiệu chuẩn gyro bias 256 mẫu, `uart_tx.v`, `uart_telemetry.v`, `top_v1_mpu6500.v` kèm PWM RGB `LD0–LD3`).
- `sim/`: Mô hình hành vi `mpu6500_spi_slave_model.v` và 4 testbench (`tb_spi_master.v`, `tb_cordic_atan2.v`, `tb_tilt_cal.v`, `tb_top_v1_mpu6500.v`).
- `xdc/`: Ràng buộc chân và xung nhịp `arty_a7_35t.xdc`.
- `scripts/`: Script Tcl dựng project Vivado (`build_vivado.tcl`, `rebuild_vivado.tcl`, `program_board.tcl`) và đối chiếu Float64 (`verify_angles.py`).
- `web_demo/`: Trình diễn 3D góc nghiêng trực tuyến qua Web Serial (`imu_3d_viewer.html`, `start_3d_demo.bat`), hoạt động hoàn toàn offline.
- `reports/`: Báo cáo timing, tài nguyên phân cấp và công suất sau tổng hợp.
- `latex/` & `build/`: Mã nguồn LaTeX, ảnh chụp kết quả và file báo cáo `Bao_cao_V1_MPU6500.pdf`.

## 2. Kết nối phần cứng (Pmod JA & UART)
| Chân MPU-6500 | Tín hiệu RTL | Pmod JA (Arty A7-35T) | Chân FPGA |
| :--- | :--- | :--- | :--- |
| `VCC` / `GND` | 3.3V / Mass | JA Pin 6 / Pin 5 | — |
| `NCS` | `spi_cs_n` | JA1 (Pin 1) | `G13` |
| `SDI` | `spi_mosi` | JA2 (Pin 2) | `B11` |
| `SDO` | `spi_miso` | JA3 (Pin 3) | `A11` |
| `SCL` | `spi_sclk` | JA4 (Pin 4) | `D12` |
| USB-UART TX | `uart_tx` | Cầu FTDI | `D10` |
| RGB LED (`LD0–LD1`) | `rgb_led[5:0]` | Trạng thái `Roll` | `E1,F6,G6,G4,J4,G3` |
| RGB LED (`LD2–LD3`) | `rgb_led[11:6]` | Trạng thái `Pitch` | `H4,J2,J3,K2,H6,K1` |

## 3. Tóm tắt kết quả kiểm chứng
- **Mô phỏng XSim (`tb_top_v1_mpu6500` & `tb_tilt_cal`):** 80 mẫu kiểm thử toàn hệ thống, sai số cực đại so với Float64 là `0.0041°` (Roll) và `0.0030°` (Pitch); kiểm thử hiệu chuẩn `CAL_SHIFT=4` và `cal_restart` hội tụ về `0.000°`.
- **Tổng hợp 100 MHz:** `WNS = +0.988 ns`, `WHS = +0.026 ns`, `0` failing endpoints; logic chức năng sử dụng `1582 LUT` (`7.61%`), `1164 FF` (`2.80%`), `3 DSP48E1`; công suất toàn chip `0.111 W`.
- **Thực nghiệm ILA/Vitis:** Nhận chuẩn `WHO_AM_I = 0x70`, độ trễ lõi cố định `430 ns` (43 chu kỳ), hiệu chuẩn gyro bias 256 mẫu giúp giảm lệch tĩnh xuống `0.04°–0.05°`, UART 115200 baud định dạng `ID=70,RR=±DDD.DD,RF=±DDD.DD,PR=±DDD.DD,PF=±DDD.DD`.

## 4. Tái tạo project Vivado & chạy Demo 3D
```bash
vivado -mode batch -source scripts/build_vivado.tcl
```
Để mở giao diện 3D đọc trực tiếp `COM12` (đóng Vitis Serial Terminal trước khi mở):
```bash
web_demo\start_3d_demo.bat
```
