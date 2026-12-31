derive_pll_clocks
derive_clock_uncertainty

# core specific constraints
set pll {emu|pll|pll_inst|altera_pll_i|general}
set clk_sys   "$pll\[0\].gpll~PLL_OUTPUT_COUNTER|divclk"
set clk_2x    "$pll\[1\].gpll~PLL_OUTPUT_COUNTER|divclk"
set clk_sys_e "$pll\[2\].gpll~PLL_OUTPUT_COUNTER|divclk"
source rtl/nds.sdc

# Tighter targets than the real ones, only while fitting, so that the placement leaves some room.
# SDRAM data on its way from the pins into the core crosses much of the chip; it really has 7.46 ns.
if {$::quartus(nameofexecutable) eq "quartus_fit"} {
	set_max_delay -from [get_registers {emu|sd_dq_i[*]}] -to [get_registers {emu|nds|u_sdram|dq_q[*]}] 5.6
	# Data from the early clock must hold until the main clock's edge 1.55 ns later; a little more is asked for.
	set_clock_uncertainty -add -hold -from [get_clocks $clk_sys_e] -to [get_clocks $clk_sys] 0.10
	# From clk_2x to clk_sys at their common edge the data may come a few ps too early: the two clock trees differ.
	set_clock_uncertainty -add -hold -from [get_clocks $clk_2x] -to [get_clocks $clk_sys] 0.10
}
