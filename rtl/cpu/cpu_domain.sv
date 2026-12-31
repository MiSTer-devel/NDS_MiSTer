// The two CPUs (arm_cpu) and the ARM7's memory port (nds_arm7_port), all on
// clk (clk_sys). The ARM9's side is its bus (b9). The ARM7's is its SRAM
// (x7), the fabric (f7), the boot ROM, and write snoops (fr_inv, mon) that
// invalidate its caches.
module cpu_domain (
	input  logic        clk,        // clk_sys
	input  logic        clk_2x,     // 2 x clk_sys, phase 0 (the ARM7 port's tag stores)
	input  logic        clk_sys_e,  // clk_sys 1 ns early (ARM9 I-tag RAM fetch port)
	input  logic        rst,        // the ARM7 port's reset
	input  logic [ 1:0] fiq,
	input  logic        cpu_rst,    // the CPUs' reset
	input  logic        cpu_rst9,   // copies of cpu_rst for arm9_core and arm7_ds alone
	input  logic        cpu_rst7,
	input  logic        dsi,        // main RAM has 16 MB
	input  logic [ 1:0] run,
	input  logic [ 1:0] irq,
	input  logic        wake7,
	input  logic [ 1:0] wramcnt,
	input  logic        vram_chg,
	input  logic        bios_lock,  // BIOSPROT is set
	// ARM9 bus. b9_n8 asks for the whole 32-byte line of b9_addr: its words come
	// as 8 b9_rvalid beats with b9_rdata, b9_ack with the last.
	output logic        b9_n8,
	input  logic        b9_rvalid,
	input  logic        b9_pre,  // b9_ack (or a line's first b9_rvalid) comes with the next clock
	output logic        b9_req,
	output logic        b9_we,
	output logic [31:0] b9_addr,
	output logic [31:0] b9_wdata,
	output logic [ 3:0] b9_be,
	output logic        b9_gx,   // the write is to 0x04000400-0x040005FF (geometry ports)
	output logic [ 5:0] b9_cost,  // a DS's time for the request, see arm9_mem
	output logic        b9_lock,  // a SWP's read or write
	input  logic        b9_ack,
	input  logic [31:0] b9_rdata,
	// ARM7 port: boot ROM, SRAM, fabric, snoops
	input  logic [31:0] boot_qa,
	input  logic [31:0] boot_qb,
	output logic        x7_req,
	output logic        x7_we,
	output logic [17:2] x7_addr,
	output logic [ 3:0] x7_be,
	output logic [31:0] x7_wdata,
	output logic        x7_stores,
	output logic        x7_burst,  // cache line fill burst
	input  logic        x7_done,
	input  logic [31:0] x7_rdata,
	input  logic        fr_inv,
	input  logic [17:2] fr_inv_a,
	output logic        f7_req,
	output logic        f7_we,
	output logic [31:0] f7_addr,
	output logic [ 3:0] f7_be,
	output logic [31:0] f7_wdata,
	output logic        f7_lock,
	output logic        f7_more,
	output logic        f7_n8,
	input  logic        f7_rvalid,
	input  logic        f7_ack,
	input  logic [31:0] f7_rdata,
	input  logic        mon_we,
	input  logic [31:0] mon_addr
);

	wire cclk = clk;

	// ---- the CPU side's signals
	logic c_rst, c_cpu_rst, c_wake7;
	logic [1:0] c_run, c_irq, c_wramcnt;
	logic c_b9_ack, c_x7_done, c_f7_ack, c_inv, c_mon;
	logic [31:0] c_b9_rdata, c_x7_rdata, c_f7_rdata, c_mon_a;
	logic [17:2] c_inv_a;
	// CPU-side requests
	logic a7_i_req, a7_i_ok, a7_d_req, a7_d_we, a7_d_ok;
	logic [31:0] a7_i_addr, a7_i_rdata, a7_d_addr, a7_d_wdata, a7_d_rdata;
	logic        a7_i_hs;  // halfword select; the port picks a7_i_rhw by it
	logic [15:0] a7_i_rhw;
	logic [ 1:0] a7_i_kind;
	logic        a7_i_half, a7_i_wait, a7_lost;
	logic [ 3:0] a7_d_be;
	logic        a7_d_lock, a7_d_next, a7_d_more;
	logic [ 4:0] a7_d_cnt;
	logic c_b9_req, c_b9_we, c_x7_req, c_x7_we, c_x7_stores, c_x7_burst, c_f7_req, c_f7_we;
	logic [31:0] c_b9_addr, c_b9_wdata, c_x7_wdata, c_f7_addr, c_f7_wdata;
	logic [3:0] c_b9_be, c_x7_be, c_f7_be;
	logic        c_b9_gx;
	logic [17:2] c_x7_addr;

	logic        c_b9_n8;

	arm_cpu u_cpu (
		.clk     (cclk),
		.clk_it  (clk_sys_e),
		.rst     (c_cpu_rst),
		.rst9    (cpu_rst9),
		.rst7    (cpu_rst7),
		.dsi,
		.run     (c_run),
		.wake7   (c_wake7),
		.irq     (c_irq),
		.fiq     (fiq),
		.b9_n8   (c_b9_n8),
		.b9_req  (c_b9_req),
		.b9_we   (c_b9_we),
		.b9_addr (c_b9_addr),
		.b9_wdata(c_b9_wdata),
		.b9_be   (c_b9_be),
		.b9_gx   (c_b9_gx),
		.b9_cost,
		.b9_lock,
		.b9_ack  (c_b9_ack),
		.b9_pre  (b9_pre),
		.b9_rdata(c_b9_rdata),
		.a7_i_req,
		.a7_i_addr,
		.a7_i_rdata,
		.a7_i_ok,
		.a7_i_hs,
		.a7_i_rhw,
		.a7_i_kind,
		.a7_i_half,
		.a7_i_wait,
		.a7_lost,
		.a7_d_req,
		.a7_d_we,
		.a7_d_be,
		.a7_d_addr,
		.a7_d_wdata,
		.a7_d_lock,
		.a7_d_next,
		.a7_d_more,
		.a7_d_cnt,
		.a7_d_rdata,
		.a7_d_ok
	);

	nds_arm7_port u_p7 (
		.clk     (cclk),
		.clk2    (clk_2x),
		.rst     (c_rst),
		.rst7    (cpu_rst7),
		.wramcnt (c_wramcnt),
		.bios_lock,
		.i_req   (a7_i_req),
		.i_addr  (a7_i_addr),
		.i_rdata (a7_i_rdata),
		.i_ok    (a7_i_ok),
		.i_hs    (a7_i_hs),
		.i_rhw   (a7_i_rhw),
		.i_kind  (a7_i_kind),
		.i_half  (a7_i_half),
		.i_wait  (a7_i_wait),
		.i_lost  (a7_lost),
		.d_req   (a7_d_req),
		.d_we    (a7_d_we),
		.d_be    (a7_d_be),
		.d_addr  (a7_d_addr),
		.d_wdata (a7_d_wdata),
		.d_lock  (a7_d_lock),
		.d_next  (a7_d_next),
		.d_more  (a7_d_more),
		.d_cnt   (a7_d_cnt),
		.d_rdata (a7_d_rdata),
		.d_ok    (a7_d_ok),
		.i_boot_q(boot_qa),
		.d_boot_q(boot_qb),
		.x_req   (c_x7_req),
		.x_we    (c_x7_we),
		.x_addr  (c_x7_addr),
		.x_be    (c_x7_be),
		.x_wdata (c_x7_wdata),
		.x_stores(c_x7_stores),
		.x_burst (c_x7_burst),
		.x_done  (c_x7_done),
		.x_rdata (c_x7_rdata),
		.inv     (c_inv),
		.inv_addr(c_inv_a),
		.f_req   (c_f7_req),
		.f_we    (c_f7_we),
		.f_addr  (c_f7_addr),
		.f_be    (c_f7_be),
		.f_wdata (c_f7_wdata),
		.f_lock  (f7_lock),
		.f_more  (f7_more),
		.f_n8    (f7_n8),
		.f_rvalid(f7_rvalid),
		.f_ack   (c_f7_ack),
		.f_rdata (c_f7_rdata),
		.wr_mon  (c_mon),
		.wr_addr (c_mon_a),
		.vram_chg
	);

	// ---- wires to the ports
	assign c_rst      = rst;
	assign c_cpu_rst  = cpu_rst;
	assign c_run      = run;
	assign c_irq      = irq;
	assign c_wake7    = wake7;
	assign c_wramcnt  = wramcnt;
	assign b9_req     = c_b9_req;
	assign b9_we      = c_b9_we;
	assign b9_addr    = c_b9_addr;
	assign b9_wdata   = c_b9_wdata;
	assign b9_be      = c_b9_be;
	assign b9_gx      = c_b9_gx;
	assign b9_n8      = c_b9_n8;
	assign c_b9_ack   = (b9_n8 && !c_b9_we) ? b9_rvalid : b9_ack;
	assign c_b9_rdata = b9_rdata;
	assign x7_req     = c_x7_req;
	assign x7_we      = c_x7_we;
	assign x7_addr    = c_x7_addr;
	assign x7_be      = c_x7_be;
	assign x7_wdata   = c_x7_wdata;
	assign x7_stores  = c_x7_stores;
	assign x7_burst   = c_x7_burst;
	assign c_x7_done  = x7_done;
	assign c_x7_rdata = x7_rdata;
	assign f7_req     = c_f7_req;
	assign f7_we      = c_f7_we;
	assign f7_addr    = c_f7_addr;
	assign f7_be      = c_f7_be;
	assign f7_wdata   = c_f7_wdata;
	assign c_f7_ack   = f7_ack;
	assign c_f7_rdata = f7_rdata;
	assign c_inv      = fr_inv;
	assign c_inv_a    = fr_inv_a;
	assign c_mon      = mon_we;
	assign c_mon_a    = mon_addr;

endmodule
