## Digilent Arty A7-35T Constraints for Topic V1 (MPU-6500 SPI Tilt Estimator)
## Pin locations verified against Vivado 2022.2 board file arty-a7-35 E.0/1.1 part0_pins.xml

## 100 MHz System Clock
set_property -dict { PACKAGE_PIN E3 IOSTANDARD LVCMOS33 } [get_ports { clk }];
create_clock -add -name sys_clk_pin -period 10.000 -waveform {0 5} [get_ports { clk }];

## Active-low Reset Button (CK_RST)
set_property -dict { PACKAGE_PIN C2 IOSTANDARD LVCMOS33 } [get_ports { rst_n }];

## User Switches
set_property -dict { PACKAGE_PIN A8  IOSTANDARD LVCMOS33 } [get_ports { sw[0] }];
set_property -dict { PACKAGE_PIN C11 IOSTANDARD LVCMOS33 } [get_ports { sw[1] }];
set_property -dict { PACKAGE_PIN C10 IOSTANDARD LVCMOS33 } [get_ports { sw[2] }];
set_property -dict { PACKAGE_PIN A10 IOSTANDARD LVCMOS33 } [get_ports { sw[3] }];

## Push Button BTN0 (Manual Re-initialize IMU)
set_property -dict { PACKAGE_PIN D9 IOSTANDARD LVCMOS33 } [get_ports { btn[0] }];

## User LEDs
set_property -dict { PACKAGE_PIN H5  IOSTANDARD LVCMOS33 } [get_ports { led[0] }];
set_property -dict { PACKAGE_PIN J5  IOSTANDARD LVCMOS33 } [get_ports { led[1] }];
set_property -dict { PACKAGE_PIN T9  IOSTANDARD LVCMOS33 } [get_ports { led[2] }];
set_property -dict { PACKAGE_PIN T10 IOSTANDARD LVCMOS33 } [get_ports { led[3] }];

## RGB LEDs LD0..LD3 (Active-high [B, G, R] per LED)
set_property -dict { PACKAGE_PIN E1  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[0] }];  # LD0_B
set_property -dict { PACKAGE_PIN F6  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[1] }];  # LD0_G
set_property -dict { PACKAGE_PIN G6  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[2] }];  # LD0_R
set_property -dict { PACKAGE_PIN G4  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[3] }];  # LD1_B
set_property -dict { PACKAGE_PIN J4  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[4] }];  # LD1_G
set_property -dict { PACKAGE_PIN G3  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[5] }];  # LD1_R
set_property -dict { PACKAGE_PIN H4  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[6] }];  # LD2_B
set_property -dict { PACKAGE_PIN J2  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[7] }];  # LD2_G
set_property -dict { PACKAGE_PIN J3  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[8] }];  # LD2_R
set_property -dict { PACKAGE_PIN K2  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[9] }];  # LD3_B
set_property -dict { PACKAGE_PIN H6  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[10] }]; # LD3_G
set_property -dict { PACKAGE_PIN K1  IOSTANDARD LVCMOS33 } [get_ports { rgb_led[11] }]; # LD3_R

## USB-UART Bridge (FPGA TX -> FTDI RXD)
set_property -dict { PACKAGE_PIN D10 IOSTANDARD LVCMOS33 } [get_ports { uart_tx }];

## Pmod Header JA (MPU-6500 SPI Bus, 3.3V)
set_property -dict { PACKAGE_PIN G13 IOSTANDARD LVCMOS33 } [get_ports { spi_cs_n }]; # JA1 -> NCS
set_property -dict { PACKAGE_PIN B11 IOSTANDARD LVCMOS33 } [get_ports { spi_mosi }]; # JA2 -> SDI/SDA
set_property -dict { PACKAGE_PIN A11 IOSTANDARD LVCMOS33 } [get_ports { spi_miso }]; # JA3 -> SDO/AD0
set_property -dict { PACKAGE_PIN D12 IOSTANDARD LVCMOS33 } [get_ports { spi_sclk }]; # JA4 -> SCL/SCLK

## Asynchronous / Slow I/O False Paths (1 MHz SPI, 115200 baud UART, switches, LEDs)
set_false_path -from [get_ports { rst_n sw[*] btn[*] spi_miso }]
set_false_path -to   [get_ports { led[*] rgb_led[*] uart_tx spi_cs_n spi_mosi spi_sclk }]

## Configuration Voltage
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
