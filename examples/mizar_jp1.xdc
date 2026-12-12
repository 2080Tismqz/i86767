# SPDX-License-Identifier: AGPL-3.0-only
# Mizar Z7 7020 JP1, factory 3.3 V VCCIO34. Standalone i86767_spi only.
# Requires a supplied clk on H16. Check timing before loading hardware.
set_property PACKAGE_PIN H16 [get_ports clk]
create_clock -name core -period 20 [get_ports clk]
set_property PACKAGE_PIN N18 [get_ports cs_n]
set_property PACKAGE_PIN P19 [get_ports sclk]
set_property PACKAGE_PIN N17 [get_ports mosi]
set_property PACKAGE_PIN P18 [get_ports miso]
set_property PACKAGE_PIN N20 [get_ports busy]
set_property PACKAGE_PIN P20 [get_ports irq]
set_property PACKAGE_PIN T17 [get_ports rst_n]
set_property IOSTANDARD LVCMOS33 [get_ports {clk cs_n sclk mosi miso busy irq rst_n}]
