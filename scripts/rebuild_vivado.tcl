# Vivado 2022.2 Incremental Rebuild Script (reuses existing project & IPs)
set proj_dir  [file normalize "./vivado_proj"]
set proj_name "v1_mpu6500_spi"

open_project "$proj_dir/${proj_name}.xpr"
update_compile_order -fileset sources_1

foreach sim_f {"./sim/mpu6500_spi_slave_model.v" "./sim/tb_spi_master.v" "./sim/tb_cordic_atan2.v" "./sim/tb_tilt_cal.v" "./sim/tb_top_v1_mpu6500.v"} {
    set abs_sim [file normalize $sim_f]
    if {[llength [get_files -quiet -of_objects [get_filesets sim_1] $abs_sim]] == 0} {
        add_files -fileset sim_1 -norecurse $abs_sim
    }
}
set_property top tb_top_v1_mpu6500 [get_filesets sim_1]
set_property verilog_define {SIMULATION=1} [get_filesets sim_1]
update_compile_order -fileset sim_1

reset_run synth_1
launch_runs synth_1 -jobs 8
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] != "100%"} {
    error "Synthesis failed!"
}

reset_run impl_1
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    error "Implementation / write_bitstream failed!"
}

open_run impl_1
report_utilization -file "./reports/utilization.rpt"
report_utilization -hierarchical -file "./reports/utilization_hier.rpt"
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose -max_paths 10 -file "./reports/timing_summary.rpt"
report_power -file "./reports/power.rpt"
report_drc -file "./reports/drc.rpt"

set impl_dir "$proj_dir/${proj_name}.runs/impl_1"
file copy -force "$impl_dir/top_v1_mpu6500.bit" "./build/top_v1_mpu6500.bit"
if {[file exists "$impl_dir/top_v1_mpu6500.ltx"]} {
    file copy -force "$impl_dir/top_v1_mpu6500.ltx" "./build/top_v1_mpu6500.ltx"
} else {
    write_debug_probes -force "./build/top_v1_mpu6500.ltx"
}

puts "REBUILD COMPLETE: build/top_v1_mpu6500.bit & build/top_v1_mpu6500.ltx"
close_project
