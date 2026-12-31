# Timing of the DS (nds_top). Set these to the clocks' names before reading this file:
#   clk_sys    67.03 MHz
#   clk_2x     134.06 MHz, edges aligned with clk_sys
#   clk_sys_e  clk_sys, 1,554 ps early

# These constraints name registers. A name that no longer matches must not go unnoticed.
# (Names with ~ are copies the fitter makes, so they may be missing.)
proc nds_regs {names} {
	foreach n $names {
		if {[string first "~" $n] < 0 && [get_collection_size [get_registers -nowarn $n]] == 0} {
			post_message -type critical_warning "nds.sdc: no register $n"
		}
	}
	return [get_registers -nowarn $names]
}

# ---- double-pumped RAMs
# clk_2x takes what clk_sys launches a whole clk_sys cycle later, not at the edge between.
set_multicycle_path -setup -end 2 -from [get_clocks $clk_sys] -to [get_clocks $clk_2x]
set_multicycle_path -hold  -end 1 -from [get_clocks $clk_sys] -to [get_clocks $clk_2x]

# These are taken at the edge between.
set half [nds_regs {
	*|nds_lcache:*u_dtag|lw_*
	*|nds_lcache:*u_dtag|tg*
	*|nds_arm7_port:u_p7|ckd_a[*]*
	*|gpu3d_gxrf:u_rf|sys_phase*
	*|gpu3d_gxrf:u_rf|wa_q*
	*|gpu3d_gxrf:u_rf|wd_q*
	*|gpu3d_gxrf:u_rf|we_q*
	*|gpu3d_gxrf:u_rf|wa2_q*
	*|gpu3d_gxrf:u_rf|wd2_q*
	*|gpu3d_gxrf:u_rf|we2_q*
	*|gpu3d_gxlight3:u_light|start_*
}]
set_multicycle_path -setup -end 1 -from $half -to [get_clocks $clk_2x]
set_multicycle_path -hold  -end 0 -from $half -to [get_clocks $clk_2x]
# The register file's RAMs write only at that edge. At the common one they read, so data may change right after it.
set_multicycle_path -hold  -end 1 -from [nds_regs {*|gpu3d_gxrf:u_rf|wd_q* *|gpu3d_gxrf:u_rf|wd2_q*}] -to [get_clocks $clk_2x]

# The phase of a RAM is taken at the first falling edge, a quarter of a clock later.
set quarter [nds_regs {
	*|gpu3d_gxrf:u_rf|phase_n*
	*|nds_lcache:*u_dtag|tn*
}]
set_multicycle_path -setup -end 1 -from [get_clocks $clk_sys] -to $quarter
set_multicycle_path -hold  -end 0 -from [get_clocks $clk_sys] -to $quarter

# The geometry engine's register file holds its outputs through the write between two reads.
set held [nds_regs {
	*|gpu3d_gxrf:u_rf|*~porta_*
	*|gpu3d_gxrf:u_rf|*~portb_*
}]
set_multicycle_path -setup -start 2 -from $held -to [get_clocks $clk_sys]
set_multicycle_path -hold  -start 1 -from $held -to [get_clocks $clk_sys]

# ---- the ARM9's instruction tags
# Read with the early clock, used at the clk_sys edge after next. Hold stays on the next one.
set_multicycle_path -setup 2 -from [get_clocks $clk_sys_e] -to [get_clocks $clk_sys]

# ---- the ARM7
# One of its cycles is two clocks. What changes and what is taken only at the end of a cycle has both.
set a7_from {}
foreach r {ins[*] k[*] tpcal es.* e_mem e_blk e_mul e_mull e_swp e_sr e_rs0 b_usr ldl first mc
           rl[*] br[*] wcnt[*] cpsr[12] cpsr[10] cpsr[9] cpsr[8] cpsr[7] cpsr[6] cpsr[5] cpsr[4] cpsr[3]
           cpsr[2] cpsr[1] cpsr[0]} {
	lappend a7_from "*|arm7_ds:u_a7|$r" "*|arm7_ds:u_a7|$r~*"
}
set a7_to {*|arm7_ds:u_a7|altdpram:rf_rtl_0|*}
foreach r {rf_wd[*] pc_f[*] addr[*] cpsr[*] es.* rl[*] br[*] wcnt[*] first mc z_en z_lo x e_v d_v} {
	lappend a7_to "*|arm7_ds:u_a7|$r" "*|arm7_ds:u_a7|$r~*"
}
set a7_from [nds_regs $a7_from]
set a7_to   [nds_regs $a7_to]
set_multicycle_path -setup 2 -from $a7_from -to $a7_to
set_multicycle_path -hold  1 -from $a7_from -to $a7_to

# ---- the I/O bus
# A request stands for two clocks and the I/O registers take it at the end of the second.
set io_from {}
foreach r {addr[*] be[*] wdata[*] we cpu} {
	lappend io_from "*|nds_fabric:u_fab|$r" "*|nds_fabric:u_fab|$r~*"
}
set io_from [nds_regs $io_from]
set io_to [nds_regs {
	*|gpu2d:u_gpu2d|q_v*
	*|gpu2d:u_gpu2d|out_v*
	*|nds_cart:u_cart|io_rdata*
	*|nds_io:u_io|*
	*|sys_*:*|*
	*|nds_sys:u_sys|*
	*|nds_rtc:u_rtc|*
	*|nds_spi:u_spi|*
	*|nds_ss:u_ss|*
	*|nds_l3d_xscroll:u_xscroll|xpos*
	*|nds_gpu3d:u_gpu3d|fog_color*
	*|nds_gpu3d:u_gpu3d|fog_offset*
	*|nds_gpu3d:u_gpu3d|clear_attr1*
	*|nds_gpu3d:u_gpu3d|clear_attr2*
	*|nds_gpu3d:u_gpu3d|alpharef_val*
}]
# Except these, which take the address at the end of the first. (Other memories in these units take it only
# in the second: their read enable follows io_pre.)
set io_first [nds_regs {
	*|nds_io:u_io|disp_hit*
	*|sys_ram64be:u_regs|*porta_address_reg*
}]
set io_to [remove_from_collection $io_to $io_first]
set_multicycle_path -setup 2 -from $io_from -to $io_to
set_multicycle_path -hold  1 -from $io_from -to $io_to

# ---- the 3D engine
# The coverage divider takes its operands two clocks or more after they change.
set div_from [nds_regs {
	*|gpu3d_front:u_front|ep_sx[*]*
	*|gpu3d_front:u_front|ps_neg*
	*|gpu3d_front:u_front|ps_ylen[*]*
	*|gpu3d_front:u_front|ps_xlen[*]*
}]
set div_to [nds_regs {
	*|gpu3d_front:u_front|gpu3d_div4:u_epdiv|r[*]*
	*|gpu3d_front:u_front|gpu3d_div4:u_epdiv|n_lo[*]*
}]
set_multicycle_path -setup 2 -from $div_from -to $div_to
set_multicycle_path -hold  1 -from $div_from -to $div_to
