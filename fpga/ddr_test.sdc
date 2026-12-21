# DDR4 bring-up test (rtl/ddr_test.sv): crossings between the core clock
# (R-Tile coreclkout, 500 MHz) and the EMIF afi_clk (333 MHz). The EMIF IP
# constrains its own clocks; this file only cuts the crossings, by register
# name (see the ddr_test.sv header):
#   *_meta  first synchronizer stage
#   p_* -> j_*           core parameters, stable while the job is accepted
#   q_* -> s_axi_rdata   afi results, stable while the core reads them

set_false_path -to [get_registers {*u_ddr_test|*_meta*}]
set_false_path -from [get_registers {*u_ddr_test|p_*}] -to [get_registers {*u_ddr_test|j_*}]
set_false_path -from [get_registers {*u_ddr_test|q_*}] -to [get_registers {*u_ddr_test|s_axi_rdata*}]
