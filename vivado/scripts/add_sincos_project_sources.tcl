################################################################################
# File        : add_sincos_project_sources.tcl
# Description : Adds all RTL sources (RTL8211F UDP Core + Sin/Cos DDS UDP App),
#               Vivado IP cores, constraints, and the self-checking simulation
#               testbench to the currently open Vivado project.
#
# Target FPGA : Xilinx Zynq-7020 (xc7z020clg400-1)
#
# Usage (from Vivado Tcl Console):
#   source <path-to-repo>/vivado/scripts/add_sincos_project_sources.tcl
################################################################################

set script_dir [file dirname [file normalize [info script]]]
set vivado_dir [file normalize [file join $script_dir ".."]]
set src_dir    [file join $vivado_dir "src"]
set sim_dir    [file join $vivado_dir "sim"]
set constr_dir [file join $vivado_dir "constrs"]
set ip_dir     [file join $vivado_dir "ip"]

# 1. RTL8211F Gigabit Ethernet + ARP / ICMP Ping / UDP-IPv4 Core (19 files)
#    Origin: https://github.com/amirh13842006m-tech/Ethernet_RTL8211F
set eth_core_files [list \
    "rst_sync.vhd" \
    "phy_reset_ctrl.vhd" \
    "rgmii_tx_clk_gen.vhd" \
    "phy_clk_rst_top.vhd" \
    "mdio_master.vhd" \
    "phy_mdio_ctrl.vhd" \
    "rgmii_tx.vhd" \
    "rgmii_rx.vhd" \
    "rgmii_if_top.vhd" \
    "eth_crc32.vhd" \
    "eth_mac_tx.vhd" \
    "eth_mac_rx.vhd" \
    "eth_mac_top.vhd" \
    "eth_axis_async_fifo.vhd" \
    "eth_arp_ping_responder.vhd" \
    "eth_udp_rx.vhd" \
    "eth_udp_tx.vhd" \
    "eth_axis_tx_arbiter.vhd" \
    "rtl8211f_udp_core.vhd" \
]

# 2. Q1.15 Sin/Cos DDS & Framed UDP Streaming Application (5 files)
set app_files [list \
    "dds_sincos_q15.vhd" \
    "udp_cmd_parser.vhd" \
    "udp_sincos_tx_engine.vhd" \
    "eth_sincos_udp_app.vhd" \
    "eth_sincos_udp_top.vhd" \
]

set rtl_paths [list]
foreach f [concat $eth_core_files $app_files] {
    lappend rtl_paths [file join $src_dir $f]
}
add_files -norecurse -fileset sources_1 $rtl_paths

# 3. Vivado IP Cores (Clocking Wizard + optional MDIO ILA)
set ip_files [list \
    [file join $ip_dir "clk_wiz_0.xci"] \
    [file join $ip_dir "ila_mdio_ctrl.xci"] \
]
foreach ip $ip_files {
    if {[file exists $ip]} {
        add_files -norecurse -fileset sources_1 $ip
    }
}

# 4. Board Pinout & RGMII/CDC Timing Constraints
add_files -norecurse -fileset constrs_1 [file join $constr_dir "xc7z020_rtl8211f_sincos.xdc"]

# 5. End-to-End Self-Checking Simulation Testbench
add_files -norecurse -fileset sim_1 [file join $sim_dir "tb_eth_sincos_udp.vhd"]

# Set top modules and refresh compile order
set_property top eth_sincos_udp_top [current_fileset]
set_property top tb_eth_sincos_udp  [get_filesets sim_1]
update_compile_order -fileset sources_1
update_compile_order -fileset sim_1

puts "INFO: Added [llength $rtl_paths] VHDL RTL sources, IP cores, XDC constraints, and testbench."
puts "INFO: Synthesis top = eth_sincos_udp_top | Simulation top = tb_eth_sincos_udp"
