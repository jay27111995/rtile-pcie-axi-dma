# DDR4 bring-up test (rtl/ddr_test.sv): crossings between the core clock
# (R-Tile coreclkout, 500 MHz) and the EMIF afi_clk (333 MHz). The EMIF IP
# constrains its own clocks; this file only cuts the crossings, by register
# name (see the ddr_test.sv header):
#   *_meta  first synchronizer stage
#   p_* -> j_*           core parameters, stable while the job is accepted
#   q_* -> s_axi_rdata   afi results, stable while the core reads them
#                        (q_ready, q_wlat, q_refcnt come from u_ctrl)
#   xmem                 storage of the ddr_axi dual-clock FIFOs (request
#                        core -> afi, response afi -> core): read only after
#                        the write pointer has crossed, so every path out of
#                        it is cut

set_false_path -to [get_registers {*u_ddr_test|*_meta*}]
# ddr_axi combined resets: async assert from the other clock domain
set_false_path -to [get_registers {*u_ddr_test|u_axi|crs_n *u_ddr_test|u_axi|ars_n}]
set_false_path -from [get_registers {*u_ddr_test|p_*}] -to [get_registers {*u_ddr_test|j_*}]
set_false_path -from [get_registers {*u_ddr_test|q_*}] -to [get_registers {*u_ddr_test|s_axi_rdata*}]
# q_wlat / q_refcnt are registers of the controller (ddr4_ctrl)
set_false_path -from [get_registers {*u_ddr_test|u_ctrl|wlat_r* *u_ddr_test|u_ctrl|refcnt*}] -to [get_registers {*u_ddr_test|s_axi_rdata*}]
set_false_path -from [get_registers {*u_ddr_test|*xmem*}]
