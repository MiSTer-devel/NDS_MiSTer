// The two DS CPUs. Context 0 is the ARM9: the pipeline in arm9_core behind
// arm9_mem (CP15, MPU, TCMs, caches), with one external bus (b9). Context 1 is
// the ARM7 (arm7_ds), whose fetch and data ports go out to nds_arm7_port:
// request in F / E3, answer (data, ok) in F2 / WB.
module arm_cpu
	import arm_pkg::*;
(
	input  logic        clk,
	input  logic        clk_it,   // I-tag RAM clock (arm9_mem clk_it)
	input  logic        rst,
	input  logic        rst9,
	input  logic        rst7,
	input  logic        dsi,      // main RAM has 16 MB
	input  logic [ 1:0] run,
	input  logic [ 1:0] irq,
	input  logic [ 1:0] fiq,
	// ARM7 halt: its store of 0x80 to HALTCNT (0x04000301) stops it until IE & IF
	// is nonzero (wake7), whatever IME says. The halt is taken from the ARM7's own
	// data port in the store's answer cycle: taken later from the I/O register, an
	// IRQ handler could already have cleared IF and the ARM7 would oversleep.
	// The ARM9's CP15 wait-for-interrupt ends on its IRQ line (IME-gated).
	input  logic  wake7,
	// ARM9 bus (from arm9_mem): b9_req holds until b9_ack
	output logic        b9_n8,
	output logic        b9_req,
	output logic        b9_we,
	output logic [31:0] b9_addr,
	output logic [31:0] b9_wdata,
	output logic [ 3:0] b9_be,
	output logic        b9_gx,   // the write is to 0x04000400-0x040005FF (geometry ports)
	output logic [ 5:0] b9_cost,  // a DS's time for the request, see arm9_mem
	output logic        b9_lock,  // a SWP's read or write
	input  logic        b9_ack,
	input  logic        b9_pre,  // b9_ack comes with the next clock
	input  logic [31:0] b9_rdata,
	// ARM7 ports
	output logic        a7_i_req,
	output logic [31:0] a7_i_addr,
	input  logic [31:0] a7_i_rdata,
	input  logic        a7_i_ok,
	output logic        a7_i_hs,   // halfword select of the fetch (PC bit 1)
	input  logic [15:0] a7_i_rhw,  // the fetched halfword picked by a7_i_hs
	output logic [ 1:0] a7_i_kind,  // FK_*
	output logic        a7_i_half,
	input  logic        a7_i_wait,
	output logic        a7_lost,
	output logic        a7_d_req,
	output logic        a7_d_we,
	output logic [ 3:0] a7_d_be,
	output logic [31:0] a7_d_addr,
	output logic [31:0] a7_d_wdata,
	output logic        a7_d_lock,
	output logic        a7_d_next,
	output logic        a7_d_more,
	output logic [ 4:0] a7_d_cnt,
	input  logic [31:0] a7_d_rdata,
	input  logic        a7_d_ok
);

	localparam logic hivecs7 = 1'd0;
	logic i_req, i_tid, i_ok, i_abort;
	logic [31:0] i_addr, i_rdata;
	logic i_hsel;  // halfword of the answer and, in i_rhw, that halfword
	logic [15:0] i_rhw, m_i_rhw;
	logic [4:0] i_rcls, m_i_rcls;
	logic [6:0] i_rtop, m_i_rtop;  // early Thumb decode of i_rhw (thumb_class, thumb_top)
	logic d_req, d_tid, d_we, d_ok, d_abort, m9_kill;

	logic [3:0] d_be;
	logic [31:0] d_addr, d_wdata;
	logic cp_req, cp_we;
	logic [15:0] cp_op;

	logic m_i_ok, m_i_abort, m_d_ok, m_d_ok_e, m_d_ok_t, m_d_abort, m_hivecs;
	logic [31:0] m_i_rdata;
	logic [31:0] m_lw_it, m_lw_dt, m_lw_rs, d_lw_rs;  // load-word sources for arm9_core's load formatter
	logic m_ls_it, m_ls_dt, d_ls_it, d_ls_dt;
	logic f2_tid, wb_tid;  // which CPU the answer is for

	logic [31:2] i_fa;  // PC of the fetch in F2
	logic [31:0] i_addr_s, i_addr_r;  // i_addr's two candidates, chosen by i_rdr
	logic i_rdr;
	logic m9_hold, m9_seq;  // arm9_mem hold and sequential flags
	logic [3:0] m9_cnt;
	logic m9_more, m9_lock;
	logic m9_ld, m9_ldw;  // arm9_mem has registered the waiting access
	logic [31:0] m9_wa, m9_wd;

	arm9_core u_core9 (
		.clk     (clk),
		.rst     (rst9),
		.run     ({1'b0, run[0]}),
		.hivecs  ({hivecs7, m_hivecs}),
		.irq     (irq),
		.fiq     (fiq),
		.wake    ({wake7, irq[0]}),
		.i_req   (i_req),
		.i_tid   (i_tid),
		.i_addr  (i_addr),
		.i_addr_s(i_addr_s),
		.i_addr_r(i_addr_r),
		.i_rdr   (i_rdr),
		.i_rdata (i_rdata),
		.i_fa    (i_fa),
		.i_hsel  (i_hsel),
		.i_rhw   (i_rhw),
		.i_rcls  (i_rcls),
		.i_rtop  (i_rtop),
		.i_ok    (i_ok),
		.i_abort (i_abort),
		.d_req   (d_req),
		.d_tid   (d_tid),
		.d_we    (d_we),
		.d_be    (d_be),
		.d_addr  (d_addr),
		.d_wdata (d_wdata),
		.d_lw_it (m_lw_it),
		.d_lw_dt (m_lw_dt),
		.d_lw_rs (d_lw_rs),
		.d_ls_it (d_ls_it),
		.d_ls_dt (d_ls_dt),
		.d_ok    (d_ok),
		.d_ok_e  (wb_tid ? a7_d_ok : m_d_ok_e),
		.d_ok_t  (!wb_tid && m_d_ok_t),
		.d_abort (d_abort),
		.d_kill  (m9_kill),
		.d_ld    (m9_ld),
		.d_ldw   (m9_ldw),
		.d_wa    (m9_wa),
		.d_wd    (m9_wd),
		.d_hold  (m9_hold),
		.d_seq   (m9_seq),
		.d_cnt   (m9_cnt),
		.d_more  (m9_more),
		.d_lock  (m9_lock),
		.cp_req  (cp_req),
		.cp_we   (cp_we),
		.cp_op   (cp_op)
	);

	logic m9_ireq, m9_dreq, m9_cpreq;
	assign m9_ireq  = i_req && !i_tid;
	assign m9_dreq  = d_req && !d_tid;
	assign m9_cpreq = cp_req && !d_tid;

	arm9_mem u_mem9 (
		.clk     (clk),
		.clk_it  (clk_it),
		.rst     (rst),
		.dsi     (dsi),
		.i_req   (m9_ireq),
		.i_addr  (i_addr),
		.i_addr_s(i_addr_s),
		.i_addr_r(i_addr_r),
		.i_rdr   (i_rdr),
		.i_rdata (m_i_rdata),
		.i_fa    (i_fa),
		.i_hsel  (i_hsel),
		.i_rhw   (m_i_rhw),
		.i_rcls  (m_i_rcls),
		.i_rtop  (m_i_rtop),
		.i_ok    (m_i_ok),
		.i_abort (m_i_abort),
		.d_req   (m9_dreq),
		.d_kill  (m9_kill),
		.d_ld    (m9_ld),
		.d_ldw   (m9_ldw),
		.d_wa    (m9_wa),
		.d_wd    (m9_wd),
		.d_hold  (m9_hold),
		.d_seq   (m9_seq),
		.d_cnt   (m9_cnt),
		.d_more  (m9_more),
		.d_lock  (m9_lock),
		.d_we    (d_we),
		.d_be    (d_be),
		.d_addr  (d_addr),
		.d_wdata (d_wdata),
		.cp_req  (m9_cpreq),
		.cp_we   (cp_we),
		.cp_op   (cp_op),
		.d_lw_it (m_lw_it),
		.d_lw_dt (m_lw_dt),
		.d_lw_rs (m_lw_rs),
		.d_ls_it (m_ls_it),
		.d_ls_dt (m_ls_dt),
		.d_ok    (m_d_ok),
		.d_ok_e  (m_d_ok_e),
		.d_ok_t  (m_d_ok_t),
		.d_abort (m_d_abort),
		.hivecs  (m_hivecs),
		.b_n8    (b9_n8),
		.b_req   (b9_req),
		.b_we    (b9_we),
		.b_addr  (b9_addr),
		.b_wdata (b9_wdata),
		.b_be    (b9_be),
		.b_gx    (b9_gx),
		.b_cost  (b9_cost),
		.b_lock  (b9_lock),
		.b_ack   (b9_ack),
		.b_pre   (b9_pre),
		.b_rdata (b9_rdata)
	);

	arm7_ds u_a7 (
		.clk    (clk),
		.rst    (rst7),
		.run    (run[1]),
		.irq    (irq[1]),
		.fiq    (fiq[1]),
		.wake   (wake7),
		.i_req  (a7_i_req),
		.i_addr (a7_i_addr),
		.i_rdata(a7_i_rdata),
		.i_ok   (a7_i_ok),
		.i_hs   (a7_i_hs),
		.i_rhw  (a7_i_rhw),
		.i_kind (a7_i_kind),
		.i_half (a7_i_half),
		.i_wait (a7_i_wait),
		.lost   (a7_lost),
		.d_req  (a7_d_req),
		.d_we   (a7_d_we),
		.d_be   (a7_d_be),
		.d_addr (a7_d_addr),
		.d_wdata(a7_d_wdata),
		.d_lock (a7_d_lock),
		.d_next (a7_d_next),
		.d_more (a7_d_more),
		.d_cnt  (a7_d_cnt),
		.d_rdata(a7_d_rdata),
		.d_ok   (a7_d_ok)
	);

	always_ff @(posedge clk) begin
		f2_tid <= i_tid;
		wb_tid <= d_tid;
	end

	assign i_rdata = f2_tid ? a7_i_rdata : m_i_rdata;
	assign i_rhw   = f2_tid ? (i_hsel ? a7_i_rdata[31:16] : a7_i_rdata[15:0]) : m_i_rhw;
	assign i_rcls  = f2_tid ? thumb_class(i_hsel ? a7_i_rdata[31:16] : a7_i_rdata[15:0]) : m_i_rcls;
	assign i_rtop  = f2_tid ? thumb_top(i_hsel ? a7_i_rdata[31:16] : a7_i_rdata[15:0]) : m_i_rtop;
	assign i_ok    = f2_tid ? a7_i_ok : m_i_ok;
	assign i_abort = f2_tid ? 1'b0 : m_i_abort;

	assign d_lw_rs = wb_tid ? a7_d_rdata : m_lw_rs;
	assign d_ls_it = !wb_tid && m_ls_it;
	assign d_ls_dt = !wb_tid && m_ls_dt;
	assign d_ok    = wb_tid ? a7_d_ok : m_d_ok;
	assign d_abort = wb_tid ? 1'b0 : m_d_abort;
endmodule
