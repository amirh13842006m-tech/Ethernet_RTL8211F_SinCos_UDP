################################################################################
# File        : xc7z020_rtl8211f_sincos.xdc
# Target FPGA : Xilinx Zynq-7020 (xc7z020clg400-1)
# Target PHY  : Realtek RTL8211F(I) Gigabit RGMII Ethernet PHY
# Top Module  : eth_sincos_udp_top.vhd
#
# Notes:
#   - Hardware-verified on xc7z020clg400-1 with Realtek RTL8211F(I) PHY.
#   - Pinout & RGMII/CDC constraints inherited from:
#     https://github.com/amirh13842006m-tech/Ethernet_RTL8211F
#   - To port to another 7-Series / Zynq board, update PACKAGE_PIN and
#     IOSTANDARD (LVCMOS33 / LVCMOS25 / LVCMOS18) to match your board schematic.
################################################################################

# ==============================================================================
# 1. System Clock Input (50 MHz On-Board Oscillator -> Clocking Wizard clk_wiz_0)
# ==============================================================================
set_property -dict { PACKAGE_PIN U18 IOSTANDARD LVCMOS33 } [get_ports { i_sys_clk }]

# ==============================================================================
# 2. RTL8211F Management Interface (MDIO / MDC)
# ==============================================================================
# Pin 13 (MDC) & Pin 14 (MDIO)
set_property -dict { PACKAGE_PIN U14 IOSTANDARD LVCMOS33 } [get_ports { o_phy_mdc }]
set_property -dict { PACKAGE_PIN U15 IOSTANDARD LVCMOS33 } [get_ports { io_phy_mdio }]

# ==============================================================================
# 3. RTL8211F RGMII Transmit Interface (FPGA -> PHY)
# ==============================================================================
set_property -dict { PACKAGE_PIN V20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports { o_rgmii_txc }]
set_property -dict { PACKAGE_PIN W20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports { o_rgmii_txctl }]
set_property -dict { PACKAGE_PIN N20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports { o_rgmii_txd[0] }]
set_property -dict { PACKAGE_PIN P20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports { o_rgmii_txd[1] }]
set_property -dict { PACKAGE_PIN T20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports { o_rgmii_txd[2] }]
set_property -dict { PACKAGE_PIN U20 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports { o_rgmii_txd[3] }]

# ==============================================================================
# 4. RTL8211F RGMII Receive Interface (PHY -> FPGA)
# ==============================================================================
set_property -dict { PACKAGE_PIN N18 IOSTANDARD LVCMOS33 } [get_ports { i_rgmii_rxc }]
set_property -dict { PACKAGE_PIN P19 IOSTANDARD LVCMOS33 } [get_ports { i_rgmii_rxctl }]
set_property -dict { PACKAGE_PIN Y18 IOSTANDARD LVCMOS33 } [get_ports { i_rgmii_rxd[0] }]
set_property -dict { PACKAGE_PIN Y19 IOSTANDARD LVCMOS33 } [get_ports { i_rgmii_rxd[1] }]
set_property -dict { PACKAGE_PIN V16 IOSTANDARD LVCMOS33 } [get_ports { i_rgmii_rxd[2] }]
set_property -dict { PACKAGE_PIN W16 IOSTANDARD LVCMOS33 } [get_ports { i_rgmii_rxd[3] }]

# RGMII RX Clock from RTL8211F (125 MHz @ 1000 Mbps -> 8.000 ns period)
create_clock -period 8.000 -name clk_phy_rxc [get_ports { i_rgmii_rxc }]

# ==============================================================================
# 5. Diagnostic Board LEDs (eth_sincos_udp_top)
# ==============================================================================
# o_led_udp_rx : toggles on every valid 5-byte GUI command received
# o_led_udp_tx : toggles on every framed Q1.15 Sin/Cos UDP packet sent
set_property -dict { PACKAGE_PIN R19 IOSTANDARD LVCMOS33 } [get_ports -quiet { o_led_udp_rx }]
set_property -dict { PACKAGE_PIN V13 IOSTANDARD LVCMOS33 } [get_ports -quiet { o_led_udp_tx }]

# ==============================================================================
# 6. Asynchronous Clock Domain Crossing (CDC) & False Path Constraints
# ==============================================================================
# Safe CDC between PHY RXC and local MMCM clocks is handled internally by
# eth_axis_async_fifo (BRAM + toggle/Gray handshake) and rst_sync synchronizers.
set_clock_groups -asynchronous \
    -group [get_clocks clk_phy_rxc] \
    -group [get_clocks -quiet sys_clk_clk_wiz_0] \
    -group [get_clocks -quiet {tx_clk_125m_clk_wiz_0 tx_clk_125m_90_clk_wiz_0}]

# Low-speed / asynchronous management and diagnostic LED paths
set_false_path -to   [get_ports -quiet { o_phy_mdc io_phy_mdio }]
set_false_path -from [get_ports -quiet { io_phy_mdio }]
set_false_path -to   [get_ports -quiet { o_led_udp_rx o_led_udp_tx }]

# ==============================================================================
# 7. Vivado ILA Debug Hub (used when ila_mdio_ctrl is enabled in phy_mdio_ctrl)
# ==============================================================================
set_property C_CLK_INPUT_FREQ_HZ 50000000 [get_debug_cores -quiet dbg_hub]
set_property C_ENABLE_CLK_DIVIDER false   [get_debug_cores -quiet dbg_hub]
set_property C_USER_SCAN_CHAIN 1          [get_debug_cores -quiet dbg_hub]
if {[llength [get_debug_cores -quiet dbg_hub]] > 0} {
    connect_debug_port dbg_hub/clk [get_nets -hier -filter {NAME =~ *u_mdio_ctrl/i_clk}]
}
