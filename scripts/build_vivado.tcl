# Vivado 2022.2 Batch Build Script for Topic V1 (Arty A7-35T + MPU-6500)
set proj_dir  [file normalize "./vivado_proj"]
set proj_name "v1_mpu6500_spi"
set part_name "xc7a35ticsg324-1L"
set board_str "digilentinc.com:arty-a7-35:part0:1.1"

file mkdir $proj_dir
file mkdir [file normalize "./reports"]
file mkdir [file normalize "./build"]

create_project -force $proj_name $proj_dir -part $part_name
set_property board_part $board_str [current_project]

# Add RTL sources and constraints
add_files -fileset sources_1 [glob -nocomplain "./rtl/*.v"]
add_files -fileset constrs_1 "./xdc/arty_a7_35t.xdc"
set_property top top_v1_mpu6500 [current_fileset]

# Create VIO IP (vio_0)
create_ip -name vio -vendor xilinx.com -library ip -version 3.0 -module_name vio_0
set_property -dict [list \
    CONFIG.C_NUM_PROBE_IN  {9} \
    CONFIG.C_NUM_PROBE_OUT {4} \
    CONFIG.C_PROBE_IN0_WIDTH  {8} \
    CONFIG.C_PROBE_IN1_WIDTH  {1} \
    CONFIG.C_PROBE_IN2_WIDTH  {1} \
    CONFIG.C_PROBE_IN3_WIDTH  {1} \
    CONFIG.C_PROBE_IN4_WIDTH  {16} \
    CONFIG.C_PROBE_IN5_WIDTH  {16} \
    CONFIG.C_PROBE_IN6_WIDTH  {16} \
    CONFIG.C_PROBE_IN7_WIDTH  {16} \
    CONFIG.C_PROBE_IN8_WIDTH  {16} \
    CONFIG.C_PROBE_OUT0_WIDTH {1} \
    CONFIG.C_PROBE_OUT0_INIT_VAL {0x1} \
    CONFIG.C_PROBE_OUT1_WIDTH {1} \
    CONFIG.C_PROBE_OUT1_INIT_VAL {0x0} \
    CONFIG.C_PROBE_OUT2_WIDTH {1} \
    CONFIG.C_PROBE_OUT2_INIT_VAL {0x1} \
    CONFIG.C_PROBE_OUT3_WIDTH {2} \
    CONFIG.C_PROBE_OUT3_INIT_VAL {0x1} \
] [get_ips vio_0]

# Create ILA IP (ila_0)
create_ip -name ila -vendor xilinx.com -library ip -version 6.2 -module_name ila_0
set_property -dict [list \
    CONFIG.C_NUM_OF_PROBES {14} \
    CONFIG.C_DATA_DEPTH    {4096} \
    CONFIG.C_TRIGIN_EN     {false} \
    CONFIG.C_EN_STRG_QUAL  {1} \
    CONFIG.C_PROBE0_WIDTH  {1} \
    CONFIG.C_PROBE1_WIDTH  {1} \
    CONFIG.C_PROBE2_WIDTH  {1} \
    CONFIG.C_PROBE3_WIDTH  {1} \
    CONFIG.C_PROBE4_WIDTH  {1} \
    CONFIG.C_PROBE5_WIDTH  {1} \
    CONFIG.C_PROBE6_WIDTH  {8} \
    CONFIG.C_PROBE7_WIDTH  {16} \
    CONFIG.C_PROBE8_WIDTH  {16} \
    CONFIG.C_PROBE9_WIDTH  {16} \
    CONFIG.C_PROBE10_WIDTH {16} \
    CONFIG.C_PROBE11_WIDTH {16} \
    CONFIG.C_PROBE12_WIDTH {16} \
    CONFIG.C_PROBE13_WIDTH {16} \
] [get_ips ila_0]

generate_target all [get_ips {vio_0 ila_0}]
update_compile_order -fileset sources_1

# Run Synthesis
launch_runs synth_1 -jobs 8
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] != "100%"} {
    error "Synthesis failed!"
}

# Run Implementation through Bitstream
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    error "Implementation / write_bitstream failed!"
}

# Export Reports
open_run impl_1
report_utilization -file "./reports/utilization.rpt"
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose -max_paths 10 -file "./reports/timing_summary.rpt"
report_power -file "./reports/power.rpt"
report_drc -file "./reports/drc.rpt"

# Copy Bitstream and Debug Probes (.ltx)
set impl_dir "$proj_dir/${proj_name}.runs/impl_1"
file copy -force "$impl_dir/top_v1_mpu6500.bit" "./build/top_v1_mpu6500.bit"
if {[file exists "$impl_dir/top_v1_mpu6500.ltx"]} {
    file copy -force "$impl_dir/top_v1_mpu6500.ltx" "./build/top_v1_mpu6500.ltx"
} else {
    write_debug_probes -force "./build/top_v1_mpu6500.ltx"
}

puts "BUILD COMPLETE: build/top_v1_mpu6500.bit & build/top_v1_mpu6500.ltx"
close_project
