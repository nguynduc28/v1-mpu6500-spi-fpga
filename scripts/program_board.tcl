# Vivado Hardware Manager Script: Program Arty A7-35T + Read VIO + Capture ILA
set bit_file [file normalize "./build/top_v1_mpu6500.bit"]
set ltx_file [file normalize "./build/top_v1_mpu6500.ltx"]
set ila_csv  [file normalize "./reports/ila_capture.csv"]

set_param labtools.enable_cs_server false
open_hw_manager
connect_hw_server -allow_non_jtag
open_hw_target

set dev [lindex [get_hw_devices xc7a35t*] 0]
if {$dev eq ""} {
    error "Khong tim thay FPGA xc7a35t! Hay kiem tra cap Micro-USB va nguon board."
}
current_hw_device $dev
set_property PROGRAM.FILE $bit_file $dev
set_property PROBES.FILE $ltx_file $dev
set_property FULL_PROBES.FILE $ltx_file $dev

program_hw_devices $dev
refresh_hw_device $dev

after 500
# Read VIO status
set vio [lindex [get_hw_vios] 0]
if {$vio ne ""} {
    refresh_hw_vio $vio
    puts "=== VIO LIVE STATUS ==="
    foreach p [get_hw_probes -of_objects $vio -filter {DIRECTION == IN}] {
        puts "[get_property NAME $p] = [get_property INPUT_VALUE $p]"
    }
}

# Trigger ILA capture on data_valid == 1 (or immediate if timeout)
set ila [lindex [get_hw_ilas] 0]
if {$ila ne ""} {
    set p_dv [get_hw_probes -of_objects $ila *data_valid*]
    if {$p_dv ne ""} {
        set_property TRIGGER_COMPARE_VALUE eq1'b1 $p_dv
        run_hw_ila $ila
        wait_on_hw_ila -timeout 5 $ila
        upload_hw_ila_data $ila
        write_hw_ila_data -csv_file -force $ila_csv [current_hw_ila_data]
        puts "ILA captured to $ila_csv"
    } else {
        run_hw_ila -trigger_now $ila
        wait_on_hw_ila -timeout 5 $ila
        upload_hw_ila_data $ila
        write_hw_ila_data -csv_file -force $ila_csv [current_hw_ila_data]
        puts "ILA immediate captured to $ila_csv"
    }
}

close_hw_target
disconnect_hw_server
close_hw_manager
