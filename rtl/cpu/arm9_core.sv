// The ARM9 (ARM946E-S, ARMv5TE): a single-issue pipeline that stalls on a
// refused memory access, with arm9_mem behind its fetch, data and CP15 ports.
//
//   F   fetch request (a redirect's target goes out in the redirecting cycle)
//   F2  the answer, into a three-entry queue (refused: fetched again)
//   D   Thumb expansion, decode into uops, register read addresses, interlocks,
//       interrupt injection
//   E   operands (register file or forwarded), shifter and ALU, condition, CPSR
//       writes, the data request, redirects to known targets
//   M   the data answer. Refused: M and everything behind it holds (stall) while
//       M sends the access again; a request E sent meanwhile is killed (d_kill).
//       Load alignment, redirects to ALU results
//   W   register write, loads into the PC, data aborts
//
// Uop timing follows measurements on a DS: one uop a clock, a load's result two
// clocks after it (three for bytes and halfwords), MUL/MLA two clocks,
// SMULL/UMULL three, a shift by register two. Only thread 0 of the two-bit
// run / irq / fiq / wake ports is used.
module arm9_core
	import arm_pkg::*;
#(
	parameter int BLK1 = 3,
	parameter bit REQ1 = 1'b1
) (
	input  logic        clk,
	input  logic        rst,
	input  logic  [1:0] run,  // only run[0] is used
	input  logic  [1:0] hivecs,
	input  logic  [1:0] irq,
	input  logic  [1:0] fiq,
	input  logic  [1:0] wake,
	output logic        i_req,
	output logic        i_tid,
	output logic [31:0] i_addr,
	output              logic[31:0]
		i_addr_s,  // i_addr's two candidates, the next fetch and the redirect: arm9_mem's ITCM
	output logic [31:0] i_addr_r,  // match takes both ahead of the late select (i_rdr)
	output logic        i_rdr,
	input  logic [31:0] i_rdata,
	input  logic [31:2] i_fa,      // i_addr as registered: the PC of the fetch answered this cycle
	output logic        i_hsel,    // which halfword of the answer i_rhw carries
	input  logic [15:0] i_rhw,     // that halfword of i_rdata
	input  logic  [4:0] i_rcls,
	input  logic  [6:0] i_rtop,    // thumb_top(i_rhw)
	input  logic        i_ok,      // 0 also when a store took the ITCM's port: fetch again
	input  logic        i_abort,
	output logic        d_req,
	output logic        d_tid,
	output logic        d_we,
	output logic  [3:0] d_be,
	output logic [31:0] d_addr,
	output logic [31:0] d_wdata,
	input  logic [31:0] d_lw_it,
	input  logic [31:0] d_lw_dt,
	input  logic [31:0] d_lw_rs,   // the load word: d_ls_it ? d_lw_it : d_ls_dt ? d_lw_dt : d_lw_rs
	input  logic        d_ls_it,
	input  logic        d_ls_dt,
	input  logic        d_ok,
	input  logic        d_ok_e,
	input  logic        d_ok_t,    // d_ok = d_ok_e || d_ok_t
	input  logic        d_abort,
	input  logic        d_hold,    // don't send the refused access again yet
	output logic        d_seq,     // an LDM transfer with the next one right behind it
	output logic  [3:0] d_cnt,     // an LDM's first transfer: its words (8 = 8 or more), else 0
	output logic        d_more,    // a transfer of an instruction that has another one after it
	output logic        d_lock,    // a SWP's load or store
	output logic        d_kill,
	output logic        d_ld,      // arm9_mem's W registers take E's request (they hold while M waits)
	output logic        d_ldw,     // and its data (memory uops; SWP's store takes its operand from there)
	input  logic [31:0] d_wa,      // those registers' address and data
	input  logic [31:0] d_wd,
	output logic        cp_req,
	output logic        cp_we,
	output logic [15:0] cp_op
);
	localparam logic [31:0] reset_pc0 = 32'd4294934528;
	localparam logic [2:0] TK_ARM = 3'd0,
		TK_B = 3'd1, TK_BL1 = 3'd2, TK_BL2 = 3'd3, TK_BLX2 = 3'd4, TK_UND = 3'd5;
	// (the uop classes C_* and thumb_class are in arm_pkg, shared with arm9_mem)
	localparam logic [2:0] CS_OLD = 3'd0, CS_R0 = 3'd1, CS_R31 = 3'd2, CS_X31 = 3'd3, CS_ZERO = 3'd4;

	// One decoded uop
	typedef struct packed {
		logic valid;
		logic [3:0] cond;
		logic last;
		logic thumb;
		logic [31:0] pc;
		logic [31:0] pcv;  // r15 on ports A/B
		logic [31:0] pcv_c;  // r15 on port C (stored PC)
		logic [4:0] ra, rb, rc;
		logic a_pc, b_pc, c_pc;
		logic a_zero;
		logic b_imm;
		logic [31:0] imm;
		logic [2:0] sh_type;
		logic sh_reg;
		logic amt_save;
		logic [7:0] sh_amt;
		logic [4:0] alu;
		logic qdbl;
		logic [1:0] flags;
		logic wen;
		logic [4:0] wa;
		logic bwen;  // a load that also writes its base
		logic [4:0] bwa;
		logic [1:0] wsrc;
		logic wpc;
		logic [1:0] rdr;
		logic rdx;  // RD_ALU taken in E from operand B (BX, BLX, MOV pc, Rm)
		logic [1:0] pct;
		logic [31:0] link;
		logic [1:0] mem;
		logic [1:0] msize;
		logic msigned;
		logic norot;
		logic [1:0] maddr;
		logic [1:0] taddr;
		logic blk_pu, blk_u;
		logic mseq;  // an LDM transfer with another one right behind it
		logic [3:0] mcnt;  // d_cnt
		logic mmore;  // d_more
		logic st_save, st_temp;
		logic mul_start;
		logic [1:0] mul_kind;
		logic mul_signed, mul_xh, mul_yh;
		logic mulw, mulhi, macc;
		logic mlong;  // 64-bit accumulate (the hi uop reads RdHi)
		logic mflag;  // MULS etc.: N, Z from the product in W
		logic mq;  // SMLAxy/SMLAWy: Q from the accumulate in W
		logic mbub;  // E is busy one more clock (the DS's MUL/MLA 2, long 3)
		logic psr_spsr, msr;
		logic [3:0] msr_mask;
		logic restore;
		logic exc;
		logic [4:0] exc_mode;
		logic exc_f;
		logic set_thumb, clr_thumb;
		logic [15:0] cp_op;
		logic wfi;
		logic ldbh;  // byte/halfword load (its result is a clock later)
		logic ua, ub;  // operand A / B is read (the interlocks)
		logic [3:0] la, lb, lc, lw, lbw;  // ra/rb/rc/wa/bwa as logical numbers, for the interlocks
	} uop9_t;

	// ---------------------------------------------------------------- state
	logic [12:0] cpsr_s;  // NZCVQ, control byte
	logic [31:0] cpsr;
	assign cpsr = {cpsr_s[12:8], 19'h0, cpsr_s[7:0]};
	function automatic logic [12:0] psr13(input logic [31:0] p);
		return {p[31:27], p[7:0]};
	endfunction
	function automatic logic [31:0] psr32(input logic [12:0] p);
		return {p[12:8], 19'h0, p[7:0]};
	endfunction
	// The mode's register bank, kept beside cpsr_s so that decode's register mapping
	// does not decode the mode bits first (timing). 0 none, 1 FIQ, 2 IRQ, 3 SVC,
	// 4 ABT, 5 UND; phys_regk(r, mclass(m)) == phys_reg(r, m).
	function automatic logic [2:0] mclass(input logic [4:0] m);
		case (m)
			M_FIQ:   return 3'd1;
			M_IRQ:   return 3'd2;
			M_SVC:   return 3'd3;
			M_ABT:   return 3'd4;
			M_UND:   return 3'd5;
			default: return 3'd0;
		endcase
	endfunction
	function automatic logic [4:0] phys_regk(input logic [3:0] r, input logic [2:0] c);
		logic [4:0] p;
		p = {1'b0, r};
		if (r >= 4'd8 && r <= 4'd14 && c == 3'd1) p = 5'd16 + {1'b0, r} - 5'd8;
		else if (r == 4'd13 || r == 4'd14)
			case (c)
				3'd2:    p = (r == 4'd13) ? 5'd23 : 5'd24;
				3'd3:    p = (r == 4'd13) ? 5'd25 : 5'd26;
				3'd4:    p = (r == 4'd13) ? 5'd27 : 5'd28;
				3'd5:    p = (r == 4'd13) ? 5'd29 : 5'd30;
				default: ;
			endcase
		return p;
	endfunction
	logic [2:0] mcl;
	logic halted, irq_r, fiq_r;
	logic  [4:0] w_wa;
	logic        m_prod_s31;
	uop9_t       eu;  // the uop in E
	logic e_exec, e_live;  // E's uop executes / commits this clock
	logic e_pass, d_skip;  // its condition holds; it failed and D drops the instruction's other uops
	logic m_mq;

	logic stall;  // M waits for its access: D, E, M, W hold
	logic w_rdr, m_rdr, e_rdr;  // redirects (W oldest)
	logic [31:0] w_tgt, m_tgt, e_tgt;
	logic w_newt, m_newt, e_newt;
	logic flush;  // any redirect: the queue, D's state
	// the _a forms ignore older redirects (timing): they don't change whether there
	// is a redirect, nor which target wins
	logic m_rdr_a, e_rdr_a, m_rdr_t;
	assign flush   = w_rdr || m_rdr_a || e_rdr_a;
	assign m_rdr_t = m_rdr_a;

	// ---------------------------------------------------------------- F / F2
	logic [31:0] fpc;
	logic        fth;
	logic f1_v, f1_th, f1_ep;  // request sent last cycle
	// f1_pc: the PC of the fetch sent last cycle. Bits 31:2 are arm9_mem's registered
	// address (i_fa); bits 1:0 are kept here for the Thumb halfword.
	logic [ 1:0] f1_pcl;
	logic [31:0] f1_pc;

	assign f1_pc = {i_fa, f1_pcl};

	logic ep;  // redirect epoch: answers of older requests are dropped
	logic i_one;  // after a refused fetch: one at a time until one is taken
	logic [1:0] q_n;  // queue entries
	// Entry 0 (the head, read by D) is slot 0. Entries 1 and 2 are slots 1 and 2 as a
	// ring, q_rp picking entry 1's. An answer goes into its slot from q_n and q_rp
	// alone, so the pop does not reach those enables (timing).
	logic q_rp;
	logic [31:0] q_w[0:2];
	logic [31:0] q_hpc;  // the head's PC: entries are consecutive from the last redirect
	logic q_th[0:2];
	logic q_ab[0:2];
	logic [15:0] q_hw[0:2];  // the Thumb halfword (offsets, the BL suffix)
	logic [4:0] q_cls[0:2];
	logic [2:0] q_kind[0:2];
	logic q_pa[0:2];  // Thumb: r15 reads as (PC + 4) & ~3
	logic f_ans, f_take, f_rew;
	assign f_ans  = f1_v && f1_ep == ep;
	assign f_take = f_ans && i_ok;
	assign f_rew  = f_ans && !i_ok;

	logic [31:0] r_tgt;  // the redirect taken this cycle (the oldest wins)
	logic        r_th;
	always_comb begin
		r_tgt = e_tgt;
		r_th  = e_newt;
		if (m_rdr_t) begin
			r_tgt = m_tgt;
			r_th  = m_newt;
		end
		if (w_rdr) begin
			r_tgt = w_tgt;
			r_th  = w_newt;
		end
		r_tgt = r_th ? {r_tgt[31:1], 1'b0} : {r_tgt[31:2], 2'b00};
	end
	logic        fetch_en;
	logic [31:0] f_pc;
	logic        f_th;
	assign f_pc = flush ? r_tgt : fpc;
	assign f_th = flush ? r_th : fth;
	// queue room: entries plus the answer in flight; no fetch behind a WFI
	assign fetch_en = run[0] && !halted && !rst && !(e_exec && eu.wfi) &&
		(flush || (!(i_one && f1_v) && ({1'b0, q_n} + {2'b00, f1_v}) <= 3'd2));
	assign i_req = fetch_en;
	assign i_tid = 1'b0;

	assign i_addr = {f_pc[31:2], 2'b00};
	assign i_addr_s = {fpc[31:2], 2'b00};
	assign i_addr_r = {r_tgt[31:2], 2'b00};
	assign i_rdr = flush;

	// ---------------------------------------------------------------- D
	logic [31:0] h_w, h_pc;
	logic h_th, h_ab, h_v;
	assign h_v  = q_n != 2'd0;
	assign h_pc = q_hpc;
	assign h_th = q_th[0];
	assign h_ab = q_ab[0];

	// the answer's halfword, Thumb expansion and class go into the queue, not in front
	// of D's decode (timing)
	logic [15:0] a_hw, f_hw;
	logic [31:0] tx_arm, a_ins;

	logic       tx_pcalign;
	logic [4:0] a_cls;
	assign i_hsel = f1_pcl[1];
	assign a_hw   = i_rhw;
	arm_thumb u_thumb (
		.hw     (a_hw),
		.v5     (1'b1),
		.arm    (tx_arm),
		.kind   (),
		.boff   (),
		.pcalign(tx_pcalign)
	);
	// the condition field from arm9_mem's per-way decode, the rest from u_thumb (timing)
	assign a_ins = f1_th ? {i_rtop[3:0], tx_arm[27:0]} : i_rdata;
	// Two bits of Rd (13:12) are expanded from the saved halfword at the head, so that
	// the I-cache's way select does not run through Thumb expansion into the queue.
	logic [31:0] head_thumb;
	arm_thumb u_thumb_rd (
		.hw     (f_hw),
		.v5     (1'b1),
		.arm    (head_thumb),
		.kind   (),
		.boff   (),
		.pcalign()
	);
	assign h_w = {q_w[0][31:14], h_th ? head_thumb[13:12] : q_w[0][13:12], q_w[0][11:0]};
	wire  [31:0] fill_word = {a_ins[31:14], i_rdata[13:12], a_ins[11:0]};
	// Likewise bits 6 and 1 of a tail slot, as it becomes the head.
	wire  [31:0] tail_word = q_w[q_rp ? 2 : 1];
	wire  [15:0] tail_hw = q_hw[q_rp ? 2 : 1];
	logic [31:0] tail_thumb;

	arm_thumb u_thumb_tail (
		.hw     (tail_hw),
		.v5     (1'b1),
		.arm    (tail_thumb),
		.kind   (),
		.boff   (),
		.pcalign()
	);

	wire [ 1:0] tail_bits;
	wire [31:0] tail_next = {tail_word[31:7], tail_bits[1], tail_word[5:2], tail_bits[0], tail_word[0]};
	assign tail_bits = q_th[q_rp ? 2 : 1] ? {tail_thumb[6], tail_thumb[1]} : {tail_word[6], tail_word[1]};
	assign f_hw      = q_hw[0];

	function automatic logic [4:0] arm_class(input logic [31:0] ins);
		logic [4:0] cls;
		cls = C_UND;
		if (ins[31:28] == 4'hF) begin
			if (ins[27:25] == 3'b101) cls = C_BLXI;
			else if (ins[27:26] == 2'b01 && ins[24] && ins[22] && ins[21:20] == 2'b01) cls = C_NOP;  // PLD
			else cls = C_UND;
		end else begin
			case (ins[27:25])
				3'b000: begin
					if (ins[7] && ins[4]) begin
						if (ins[6:5] == 2'b00) begin
							if (ins[24:22] == 3'b000) cls = C_MUL;
							else if (ins[24:23] == 2'b01) cls = C_MULL;
							else if (ins[24:23] == 2'b10 && ins[21:20] == 2'b00) cls = C_SWP;
							else cls = C_UND;
						end else if (!ins[20] && ins[6] && ins[12]) cls = C_UND;
						else cls = C_HW;
					end else if (ins[24:23] == 2'b10 && !ins[20]) begin
						if (ins[7:4] == 4'b0000) cls = ins[21] ? C_MSR : C_MRS;
						else if (ins[7:4] == 4'b0001 && ins[22:21] == 2'b01) cls = C_BX;
						else if (ins[7:4] == 4'b0001 && ins[22:21] == 2'b11) cls = C_CLZ;
						else if (ins[7:4] == 4'b0011 && ins[22:21] == 2'b01) cls = C_BLXR;
						else if (ins[7:4] == 4'b0101) cls = C_QOP;
						else if (ins[7:4] == 4'b0111 && ins[22:21] == 2'b01) cls = C_BKPT;
						else if (ins[7] && !ins[4]) cls = C_SMUL;
						else cls = C_UND;
					end else cls = C_DP;
				end
				3'b001: begin
					if (ins[24:23] == 2'b10 && !ins[20]) cls = ins[21] ? C_MSR : C_UND;
					else cls = C_DP;
				end
				3'b010: cls = C_SDT;
				3'b011: cls = ins[4] ? C_UND : C_SDT;
				3'b100: cls = C_BLK;
				3'b101: cls = C_B;
				3'b110: cls = C_UND;
				default: begin
					if (ins[24]) cls = C_SWI;
					else if (ins[4] && ins[11:8] == 4'hF) cls = C_CP;
					else cls = C_UND;
				end
			endcase
		end
		return cls;
	endfunction

	function automatic logic [4:0] popcnt16(input logic [15:0] x);
		logic [4:0] n;
		n = 5'd0;
		for (int i = 0; i < 16; i++) n = n + {4'd0, x[i]};
		return n;
	endfunction
	function automatic logic [3:0] lowest16(input logic [15:0] x);
		logic [3:0] r;
		r = 4'd0;
		for (int i = 15; i >= 0; i--) if (x[i]) r = i[3:0];
		return r;
	endfunction

	// a Thumb halfword's class comes from arm9_mem, decoded beside the tag compare
	assign a_cls = f1_th ? i_rcls : arm_class(i_rdata);

	// The branch target: PC + 4/8 + offset in one carry-save row and one adder (timing).
	// Read only for a B, Thumb B<cond>, B or BL prefix.
	wire [31:0] btg_off = h_th ?
		(f_hw[13] ? (f_hw[12] ? {{9{f_hw[10]}}, f_hw[10:0], 12'h000} : {{20{f_hw[10]}}, f_hw[10:0], 1'b0}) :
		 {{23{f_hw[7]}}, f_hw[7:0], 1'b0}) : {{6{h_w[23]}}, h_w[23:0], (h_w[31:25] == 7'b1111101) & h_w[24],
											  1'b0};
	wire [31:0] btg_k = {28'h0, !h_th, h_th, 2'b00};
	wire [31:0] btg_s = h_pc ^ btg_off ^ btg_k;

	wire [31:0] btg_c = {(h_pc[30:0] & btg_off[30:0]) | (btg_k[30:0] & (h_pc[30:0] | btg_off[30:0])), 1'b0};

	wire [31:0] btg_tgt = btg_s + btg_c;

	// D's sequencer, the Thumb BL prefix, the instruction's class and target
	logic [1:0] ustep;
	logic [3:0] rl_r;
	logic bl_v;
	logic [31:0] bl_t;
	logic [31:0] c_ins, c_tgt;
	logic [ 4:0] c_cls;
	logic [ 2:0] c_kind;
	logic        c_bl2;  // Thumb BL/BLX suffix right after its prefix: target known here
	logic [31:0] c_bl2t;
	always_comb begin

		c_ins  = h_w;
		c_kind = q_kind[0];
		c_cls  = q_cls[0];

		c_tgt  = btg_tgt;
		c_bl2  = h_th && bl_v && (f_hw[15:11] == 5'b11111 || (f_hw[15:11] == 5'b11101 && !f_hw[0]));
		c_bl2t = (bl_t + {20'h0, f_hw[10:0], 1'b0}) & {30'h3FFFFFFF, f_hw[12], 1'b1};
	end

	// the uops in E, M, W (for the interlocks)
	logic m_v, m_exec, m_ld, m_mulw, m_mflag, m_wen, m_wpc, m_ldbh, m_mem;
	logic [4:0] m_wa;
	logic [3:0] m_lw;
	logic w_v, w_exec;

	logic fresh, take_irq, take_fiq, inject, have, hold, d_go;
	assign fresh    = (ustep == 2'd0);
	assign take_fiq = fresh && !h_ab && fiq_r && !cpsr[6];
	assign take_irq = fresh && !h_ab && irq_r && !cpsr[7];
	assign inject   = h_v && (take_fiq || take_irq || h_ab);

	uop9_t        u;
	logic         more;
	logic  [ 1:0] nstep;
	// D keeps a block transfer at the queue head until its last uop. The cursor is
	// the lowest remaining register, so the head still has every bit above it.
	// (No Thumb block transfer lists r12 or r13, so those bits need no expansion.)
	wire   [15:0] rl_list = {c_ins[15:14], q_w[0][13:12] & {2{!h_th}}, c_ins[11:0]};
	wire          rl_first = ustep == 2'd0;
	logic  [15:0] rl_after;
	always_comb for (int k = 0; k < 16; k++) rl_after[k] = rl_list[k] && (rl_first || rl_r < 4'(k));
	wire        rl_last = rl_after == 16'h0;
	// BLK1: the list without its lowest register, and the forms whose first word goes
	// with the address step (blk_mc, the same at every step)
	wire [15:0] rl_rest = rl_list & (rl_list - 16'd1);
	// two registers or more: in one of three groups, or in two of them
	function automatic logic two6(input logic [5:0] x);
		return (x[0] && |x[5:1]) || (x[1] && |x[5:2]) || (x[2] && |x[5:3]) || (x[3] && |x[5:4]) ||
			(x[4] && x[5]);  // (gates, no carry chain)
	endfunction
	wire [2:0] rl_any = {|rl_list[15:12], |rl_list[11:6], |rl_list[5:0]};

	wire rl_two = two6(
		{2'b0, rl_list[15:12]}
	) || two6(
		rl_list[11:6]
	) || two6(
		rl_list[5:0]
	) || two6(
		{3'b0, rl_any}
	);

	wire rl_more = rl_two;
	wire blk_mc = c_cls == C_BLK && !c_ins[22] && c_ins[24] != c_ins[23] && rl_more &&
		(c_ins[20] ? (!c_ins[21] || (!rl_list[c_ins[19:16]])) : (BLK1 & 1) != 0);
	wire blk_mg = blk_mc && rl_first;
	wire rl_pc_only = rl_r == 4'd15;
	// fwb_q: the ARMv5 LDM base writeback test (W set, the base in the list, alone or
	// with a register above it), registered from the head's word (timing). It is read
	// only at ustep 1..3, when D has held that head since the clock before.
	wire [3:0] fwb_rn = c_ins[19:16];
	// with the base in the list: "alone" is no register below and none above
	wire fwb_above = |(rl_list & (16'hFFFE << fwb_rn));
	wire fwb_below = |(rl_list & ~(16'hFFFF << fwb_rn));

	// Thumb never writes the base back when it is in the list
	wire fwb_now = c_ins[21] && !h_th && rl_list[fwb_rn] && (fwb_above || !fwb_below);

	logic fwb_q;
	always_ff @(posedge clk) fwb_q <= fwb_now;

	logic [3:0] nrl_r;
	assign nrl_r = ((rl_first && rl_list == 16'h0) || (!rl_first && rl_pc_only)) ? 4'd15 : lowest16(rl_after);

	// the register of the first word, for an LDM whose address step also transfers it
	// (blk_mg)
	logic       brl_sel;
	logic [3:0] brl_lw;
	logic [4:0] brl_wa;

	(* keep = 1 *)wire        k_sel = blk_mg && c_ins[20] && !(h_ab || take_fiq || take_irq);
	(* keep = 1 *)wire  [3:0] k_lw = lowest16(rl_list);
	assign brl_sel = k_sel;
	assign brl_lw  = k_lw;
	assign brl_wa  = phys_regk(k_lw, mcl);

	// the head's PC + 4/8 and + 2/4
	wire [31:0] pc8_h = h_pc + (h_th ? 32'd4 : 32'd8);
	wire [31:0] link4_h = h_pc + (h_th ? 32'd2 : 32'd4);
	always_comb begin
		logic [31:0] ins;
		logic [3:0] rn, rd, rs, rm;
		logic [31:0] pc8, link4;
		logic is_load, is_store;

		logic [15:0] list, rl0;
		logic [4:0] cnt;
		logic [2:0] bcl, c_bank, w_bank;
		logic ubank, base_in, fwb, lastx;
		logic [ 3:0] r;
		logic [ 4:0] emode;
		logic [31:0] evec;
		logic exc_any, pre, wb, acc;
		logic [4:0] cls;

		pre = 1'b0;
		wb = 1'b0;
		acc = 1'b0;
		list = 16'h0;
		rl0 = 16'h0;
		cnt = 5'd0;
		bcl = 3'd0;
		c_bank = mcl;
		w_bank = mcl;
		ubank = 1'b0;
		base_in = 1'b0;
		fwb = 1'b0;
		lastx = 1'b0;
		r = 4'd0;
		is_load = 1'b0;
		is_store = 1'b0;

		ins = c_ins;
		cls = c_cls;

		rn = ins[19:16];
		rd = ins[15:12];
		rs = ins[11:8];
		rm = ins[3:0];
		pc8 = pc8_h;
		link4 = link4_h;

		u = '0;
		more = 1'b0;
		nstep = 2'd0;

		u.valid = h_v;
		u.cond = ins[31:28];
		u.thumb = h_th;
		u.pc = h_pc;
		u.pcv = q_pa[0] ? {pc8[31:2], 2'b00} : pc8;
		u.pcv_c = h_pc + 32'd12;
		u.ra = phys_regk(rn, mcl);
		u.la = rn;
		u.rb = phys_regk(rm, mcl);
		u.lb = rm;
		u.lc = rs;
		u.a_pc = (rn == 4'hF);
		u.b_pc = (rm == 4'hF);
		u.c_pc = (rs == 4'hF);
		u.sh_type = SH_LSL;
		u.link = link4;
		u.ua = 1'b1;
		u.ub = 1'b1;

		exc_any = 1'b0;
		emode = M_UND;
		evec = 32'h4;

		// fields read only under their own class are set from the word for every class
		// (timing: no class decode in front of them)
		u.mul_signed = ins[22];

		u.mul_xh = ins[5];
		u.mul_yh = ins[6];
		u.msr_mask = ins[19:16];
		u.cp_op = {2'b00, ins[23:21], ins[19:16], ins[3:0], ins[7:5]};
		// the memory and multiply sub-decode likewise
		u.mul_kind = ins[4] ? MK_32 : (ins[22:21] == 2'b01) ? MK_WY : MK_XY;
		u.macc = ins[4] ? ins[21] : !(ins[22:21] == 2'b11 || (ins[22:21] == 2'b01 && ins[5]));
		u.msigned = ins[27] ? !ins[20] : (!ins[26] && ins[6]);
		u.norot = ins[27] || (!ins[26] && ins[6:5] != 2'b00 && !ins[20]);

		u.ldbh = !ins[27] && ((ins[26] || ins[6:5] == 2'b00) ? ins[22] : ins[20]);

		u.msize = ins[27] ? MS_W : (ins[26] || ins[6:5] == 2'b00) ? (ins[22] ? MS_B : MS_W) :
			ins[20] ? ((ins[6:5] == 2'b10) ? MS_B : MS_H) : ((ins[6:5] == 2'b01) ? MS_H : MS_W);

		case (cls)
			C_DP: begin
				u.alu = {1'b0, ins[24:21]};
				u.ua  = ins[24:21] != 4'hD && ins[24:21] != 4'hF;  // MOV/MVN read no Rn
				if (ins[25]) begin
					u.b_imm   = 1'b1;
					u.imm     = {24'h0, ins[7:0]};
					u.sh_type = SH_ROR;
					u.sh_amt  = {3'b000, ins[11:8], 1'b0};
				end else if (ins[4]) begin
					// register-specified shift: Rs into temp_amt first (two cycles, as the DS)
					u.sh_type = {1'b0, ins[6:5]};
					u.pcv     = u.pcv_c;  // h_pc + 12
					if (ustep == 2'd0) begin
						u.amt_save = 1'b1;
						u.alu      = AL_MOV;
						more       = 1'b1;
						nstep      = 2'd1;
					end else begin
						u.sh_reg = 1'b1;
					end
				end else begin
					u.sh_type = {1'b0, ins[6:5]};
					u.sh_amt  = {3'b000, ins[11:7]};
					if (ins[6:5] != 2'b00 && ins[11:7] == 5'd0) begin
						if (ins[6:5] == 2'b11) u.sh_type = SH_RRX;
						else u.sh_amt = 8'd32;
					end
				end
				if (!u.amt_save) begin
					u.flags = ins[20] ? FL_DP : FL_NONE;
					if (!(ins[24:23] == 2'b10))
						if (rd == 4'hF) begin
							u.rdr = RD_ALU;
							u.pct = PT_KEEP;
							if (ins[20]) begin
								u.restore = 1'b1;
								u.flags   = FL_NONE;
							end else if (ins[24:21] == 4'hD && !ins[25] && !ins[4] && ins[11:4] == 8'h00)
								u.rdx = 1'b1;  // MOV pc, Rm: the target is operand B
						end else begin
							u.wen = 1'b1;
							u.lw  = rd;
						end
				end
			end

			C_MRS: begin
				u.ua       = 1'b0;
				u.ub       = 1'b0;
				u.alu      = AL_PSR;
				u.psr_spsr = ins[22];
				u.wen      = (rd != 4'hF);
				u.lw       = rd;
			end

			C_MSR: begin
				u.ua       = 1'b0;
				u.alu      = AL_MOV;
				u.msr      = 1'b1;
				u.psr_spsr = ins[22];
				u.rdr      = RD_LINK;  // flush: the mode may change
				if (ins[25]) begin
					u.b_imm   = 1'b1;
					u.imm     = {24'h0, ins[7:0]};
					u.sh_type = SH_ROR;
					u.sh_amt  = {3'b000, ins[11:8], 1'b0};
				end
			end

			C_MUL: begin  // MUL/MLA: one uop, E busy two clocks
				u.mul_start = 1'b1;
				u.mulw      = 1'b1;
				u.mflag     = ins[20];
				u.mbub      = 1'b1;
				u.ra        = phys_regk(rm, mcl);
				u.la        = rm;
				u.a_pc      = 1'b0;
				u.rb        = phys_regk(rs, mcl);
				u.lb        = rs;
				u.b_pc      = 1'b0;
				u.lc        = rd;
				u.c_pc      = 1'b0;  // the accumulator (Rn, bits 15:12)
				u.wen       = (rn != 4'hF);
				u.lw        = rn;  // Rd is bits 19:16
			end

			C_MULL: begin  // UMULL/SMULL/UMLAL/SMLAL: RdLo, then RdHi; three clocks
				u.mulw = 1'b1;
				if (ustep == 2'd0) begin
					u.mul_start = 1'b1;
					u.mlong     = 1'b1;
					u.ra        = phys_regk(rm, mcl);
					u.la        = rm;
					u.a_pc      = 1'b0;
					u.rb        = phys_regk(rs, mcl);
					u.lb        = rs;
					u.b_pc      = 1'b0;
					u.lc        = rd;
					u.c_pc      = 1'b0;  // RdLo (accumulate)
					u.wen       = (rd != 4'hF);
					u.lw        = rd;
					more        = 1'b1;
					nstep       = 2'd1;
				end else begin
					u.ua    = 1'b0;
					u.ub    = 1'b0;
					u.mulhi = 1'b1;
					u.mlong = 1'b1;
					u.mflag = ins[20];
					u.mbub  = 1'b1;
					u.lc    = rn;
					u.c_pc  = 1'b0;  // RdHi (accumulate)
					u.wen   = (rn != 4'hF);
					u.lw    = rn;
				end
			end

			C_SMUL: begin
				u.mulw = 1'b1;
				if (ins[22:21] == 2'b10) begin  // SMLALxy: RdLo, then RdHi
					u.mlong = 1'b1;
					if (ustep == 2'd0) begin
						u.mul_start = 1'b1;
						u.ra        = phys_regk(rm, mcl);
						u.la        = rm;
						u.a_pc      = 1'b0;
						u.rb        = phys_regk(rs, mcl);
						u.lb        = rs;
						u.b_pc      = 1'b0;
						u.lc        = rd;
						u.c_pc      = 1'b0;
						u.wen       = (rd != 4'hF);
						u.lw        = rd;
						more        = 1'b1;
						nstep       = 2'd1;
					end else begin
						u.ua    = 1'b0;
						u.ub    = 1'b0;
						u.mulhi = 1'b1;
						u.lc    = rn;
						u.c_pc  = 1'b0;
						u.wen   = (rn != 4'hF);
						u.lw    = rn;
					end
				end else begin
					// SMLAxy (00), SMLAWy (01, bit 5 = 0), SMULWy (01, bit 5 = 1), SMULxy (11)
					acc         = (ins[22:21] == 2'b00) || (ins[22:21] == 2'b01 && !ins[5]);
					u.mul_start = 1'b1;
					u.mq        = acc;
					u.ra        = phys_regk(rm, mcl);
					u.la        = rm;
					u.a_pc      = 1'b0;
					u.rb        = phys_regk(rs, mcl);
					u.lb        = rs;
					u.b_pc      = 1'b0;
					u.lc        = rd;
					u.c_pc      = 1'b0;
					u.wen       = (rn != 4'hF);
					u.lw        = rn;
				end
			end

			C_SWP: begin
				u.ub    = 1'b0;
				u.ua    = (ustep == 2'd0);
				u.maddr = MA_A;
				if (ustep == 2'd0) begin
					u.mem     = MO_LOAD;
					u.lc      = rm;
					u.c_pc    = (rm == 4'hF);
					u.st_save = 1'b1;
					u.wsrc    = WS_MEM;
					u.wen     = (rd != 4'hF);
					u.lw      = rd;
					more      = 1'b1;
					nstep     = 2'd1;
				end else begin
					u.mem     = MO_STORE;
					u.st_temp = 1'b1;
				end
			end

			C_HW, C_SDT: begin
				pre   = ins[24];
				wb    = !pre || ins[21];
				u.alu = ins[23] ? AL_ADD : AL_SUB;
				if (cls == C_HW) begin
					if (ins[22]) begin
						u.b_imm = 1'b1;
						u.imm   = {24'h0, ins[11:8], ins[3:0]};
					end
					if (ins[20]) begin
						is_load = 1'b1;

					end else if (ins[6:5] == 2'b01) begin
						is_store = 1'b1;

					end
				end else begin
					if (!ins[25]) begin
						u.b_imm = 1'b1;
						u.imm   = {20'h0, ins[11:0]};
					end else begin
						u.sh_type = {1'b0, ins[6:5]};
						u.sh_amt  = {3'b000, ins[11:7]};
						if (ins[6:5] != 2'b00 && ins[11:7] == 5'd0) begin
							if (ins[6:5] == 2'b11) u.sh_type = SH_RRX;
							else u.sh_amt = 8'd32;
						end
					end

					is_load  = ins[20];
					is_store = !ins[20];
				end

				if (is_load) begin
					if (!wb || ustep != 2'd0 || (rd != 4'hF)) begin
						u.mem = MO_LOAD;
						u.maddr = (wb && ustep != 2'd0) ? MA_TADDR : pre ? MA_SUM : MA_A;
						u.bwen = wb && ustep == 2'd0 && rn != 4'hF &&
							rn != rd;  // (a load into the base register wins)
						u.wsrc = WS_MEM;
						if (rd == 4'hF) begin
							u.wpc = 1'b1;
							u.pct = PT_DATA0;
						end else begin
							u.wen = 1'b1;
							u.lw  = rd;
						end
					end else begin
						// base writeback first, so a load into the base register wins
						u.maddr = pre ? MA_SUM : MA_A;
						u.taddr = TA_ADDR;
						u.wen   = (rn != 4'hF);
						u.lw    = rn;
						more    = 1'b1;
						nstep   = 2'd1;
					end
				end else if (is_store) begin
					u.mem   = MO_STORE;
					u.maddr = pre ? MA_SUM : MA_A;
					u.lc    = rd;
					u.c_pc  = (rd == 4'hF);
					u.wen   = wb && (rn != 4'hF);
					u.lw    = rn;
				end else if (!ins[5]) begin
					// LDRD: address (+ writeback), Rd, Rd+1
					if (ustep == 2'd0) begin
						u.maddr = pre ? MA_SUM : MA_A;
						u.taddr = TA_ADDR;
						u.wen   = wb && (rn != 4'hF);
						u.lw    = rn;
						more    = 1'b1;
						nstep   = 2'd1;
					end else begin
						u.mem   = MO_LOAD;
						u.maddr = MA_TADDR;
						u.taddr = TA_NEXT;
						u.wsrc  = WS_MEM;
						u.wen   = 1'b1;
						u.lw    = (ustep == 2'd1) ? rd : {rd[3:1], 1'b1};
						more    = (ustep == 2'd1);
						u.mmore = more;
						nstep   = 2'd2;
					end
				end else begin
					// STRD: Rd (+ writeback), Rd+1
					u.mem = MO_STORE;
					if (ustep == 2'd0) begin
						u.maddr = pre ? MA_SUM : MA_A;
						u.taddr = TA_NEXT;
						u.lc    = rd;
						u.c_pc  = 1'b0;
						u.wen   = wb && (rn != 4'hF);
						u.lw    = rn;
						more    = 1'b1;
						u.mmore = 1'b1;
						nstep   = 2'd1;
					end else begin
						u.maddr = MA_TADDR;
						u.lc    = {rd[3:1], 1'b1};
						u.c_pc  = (rd[3:1] == 3'b111);
					end
				end
			end

			C_BLK: begin
				u.ub    = 1'b0;
				u.ua    = (ustep == 2'd0);
				// steps: 0 address, 1 transfers, 2 final base writeback (ARMv5 LDM
				// with the base in the list), 3 the PC load after that writeback
				rl0     = rl_list;  // (ins[15:0])
				list    = rl0;
				cnt     = (rl0 == 16'h0) ? 5'd16 : popcnt16(rl0);
				ubank   = ins[22] && !(ins[20] && list[15]);

				bcl     = ubank ? 3'd0 : mcl;
				base_in = rl0[rn];
				fwb     = fwb_q;  // (read at ustep 1..3 only)
				if (ustep == 2'd0) begin
					u.b_imm  = 1'b1;
					u.imm    = {25'h0, cnt, 2'b00};
					u.alu    = ins[23] ? AL_ADD : AL_SUB;
					u.taddr  = TA_BLOCK;
					u.blk_u  = ins[23];
					u.blk_pu = (ins[24] == ins[23]);
					u.lw     = rn;
					if (ins[20]) u.wen = ins[21] && !base_in;
					else u.wen = ins[21] && (list == 16'h0);
					if (list != 16'h0) begin
						more  = 1'b1;
						nstep = 2'd1;
					end
					if (blk_mg) begin
						u.blk_pu = 1'b1;  // the next word is 4 after this one
						u.maddr  = ins[23] ? MA_A : MA_SUM;
						u.wen    = ins[20];
						u.mmore  = 1'b1;
						if (ins[20]) begin
							u.mem  = MO_LOAD;
							u.mseq = 1'b1;
							u.mcnt = |cnt[4:3] ? 4'd8 : cnt[3:0];
							u.wsrc = WS_MEM;
							u.bwen = ins[21];  // (the base isn't in the list: blk_mc)
						end else begin
							u.mem  = MO_STORE;
							u.lc   = nrl_r;

							u.c_pc = 1'b0;  // the list has another word, so this is never the PC

						end
					end
				end else if (ustep == 2'd2 || (ustep == 2'd1 && ins[20] && fwb && rl_pc_only)) begin
					u.wen  = 1'b1;
					u.wsrc = WS_TWB;
					u.lw   = rn;
					more   = ustep == 2'd1;
					nstep  = 2'd3;
				end else begin
					r       = rl_r;
					lastx   = rl_last;
					u.mmore = !lastx;
					u.maddr = MA_TADDR;
					u.taddr = TA_NEXT;
					if (ins[20]) begin
						u.mem  = MO_LOAD;
						u.mseq = !lastx;
						u.wsrc = WS_MEM;
						if (r == 4'hF) begin
							u.wpc     = 1'b1;
							u.restore = ins[22];
							u.pct     = !ins[22] ? PT_DATA0 : PT_KEEP;
						end else begin
							u.wen  = 1'b1;
							u.lw   = r;
							w_bank = bcl;
						end
						more  = !lastx || (fwb && ustep == 2'd1);
						nstep = lastx ? 2'd2 : 2'd1;
					end else begin
						u.mem  = MO_STORE;
						u.lc   = r;
						c_bank = bcl;
						u.c_pc = (r == 4'hF);
						u.wen  = ins[21] && lastx;
						u.wsrc = WS_TWB;
						u.lw   = rn;
						more   = !lastx;
						nstep  = 2'd1;
					end
				end
			end

			C_B, C_BLXI: begin
				u.ua  = 1'b0;
				u.ub  = 1'b0;
				u.imm = c_tgt;
				u.rdr = RD_IMM;
				if (cls == C_BLXI) begin
					u.cond      = 4'hE;
					u.set_thumb = 1'b1;
				end
				if (ins[24] || cls == C_BLXI) begin
					u.wen  = 1'b1;
					u.wsrc = WS_LINK;
					u.lw   = 4'hE;
				end
			end

			C_TBR: begin
				u.ua = 1'b0;
				u.ub = 1'b0;
				begin  // only a BL suffix reads A
					u.ra   = phys_regk(4'hE, mcl);
					u.la   = 4'hE;
					u.a_pc = 1'b0;
				end
				case (c_kind)
					TK_B: begin
						u.imm = c_tgt;
						u.rdr = RD_IMM;
					end
					TK_BL1: begin
						u.wen  = 1'b1;
						u.wsrc = WS_LINK;
						u.lw   = 4'hE;
						u.link = c_tgt;
					end
					default: begin  // BL / BLX suffix
						u.ra    = phys_regk(4'hE, mcl);
						u.la    = 4'hE;
						u.a_pc  = 1'b0;
						u.ua    = !c_bl2;
						u.b_imm = 1'b1;
						u.imm   = {20'h0, ins[10:0], 1'b0};
						u.alu   = AL_ADD;
						if (c_bl2) begin  // right after its prefix: the target is known
							u.imm       = c_bl2t;
							u.rdr       = RD_IMM;
							u.clr_thumb = (c_kind == TK_BLX2);
						end else begin  // on its own (an interrupt came between the halves): lr + offset
							u.rdr       = RD_ALU;
							u.pct       = (c_kind == TK_BLX2) ? PT_ARM : PT_KEEP;
							u.clr_thumb = (c_kind == TK_BLX2);  // the CPSR's T too, not only the fetch
						end
						u.wen  = 1'b1;
						u.wsrc = WS_LINK;
						u.lw   = 4'hE;
						u.link = link4 | 32'h1;
					end
				endcase
			end

			C_BX, C_BLXR: begin
				u.ua  = 1'b0;
				u.alu = AL_MOV;
				u.rdr = RD_ALU;
				u.rdx = 1'b1;
				u.pct = PT_DATA0;
				if (cls == C_BLXR) begin
					u.wen  = 1'b1;
					u.wsrc = WS_LINK;
					u.lw   = 4'hE;
					u.link = h_th ? (link4 | 32'h1) : link4;
				end
			end

			C_CLZ: begin
				u.ua  = 1'b0;
				u.alu = AL_CLZ;
				u.wen = (rd != 4'hF);
				u.lw  = rd;
			end

			C_QOP: begin
				u.alu  = ins[21] ? AL_QSUB : AL_QADD;
				u.qdbl = ins[22];
				u.wen  = (rd != 4'hF);
				u.lw   = rd;
			end

			C_CP: begin
				u.ua   = 1'b0;
				u.ub   = 1'b0;
				u.mem  = MO_CP;
				u.lc   = rd;
				u.c_pc = (rd == 4'hF);
				u.wsrc = WS_MEM;
				u.wen  = ins[20] && (rd != 4'hF);
				u.lw   = rd;
				if (!ins[20] && ins[19:16] == 4'd7 &&
					((ins[3:0] == 4'd0 && ins[7:5] == 3'd4) || (ins[3:0] == 4'd8 && ins[7:5] == 3'd2))) begin
					u.wfi = 1'b1;
					u.rdr = RD_LINK;
				end
			end

			C_SWI: begin
				exc_any = 1'b1;
				emode   = M_SVC;
				evec    = 32'h08;
			end
			C_BKPT: begin
				exc_any = 1'b1;
				emode   = M_ABT;
				evec    = 32'h0C;
				u.link  = h_th ? pc8 : link4;
				u.cond  = 4'hE;  // h_pc + 4
			end
			C_UND: begin
				exc_any = 1'b1;
				emode   = M_UND;
				evec    = 32'h04;
				if (c_kind == TK_UND || ins[31:28] == 4'hF) u.cond = 4'hE;
			end
			default: u.cond = 4'hF;  // C_NOP: never
		endcase

		if (exc_any) begin
			u.exc      = 1'b1;
			u.exc_mode = emode;
			u.wen      = 1'b1;
			u.wsrc     = WS_LINK;
			u.lw       = 4'hE;
			w_bank     = mclass(emode);
			u.mem      = MO_NONE;
			u.wpc      = 1'b0;
			u.restore  = 1'b0;
			u.flags    = FL_NONE;
			u.rdr      = RD_IMM;
			u.rdx      = 1'b0;
			u.imm      = (hivecs[0] ? 32'hFFFF0000 : 32'h0) + evec;
			more       = 1'b0;
		end
		if (u.maddr == MA_TADDR || u.wsrc == WS_TWB) begin
			u.ua = 1'b0;
			u.ub = 1'b0;
		end
		if (exc_any) begin
			u.ua = 1'b0;
			u.ub = 1'b0;
		end
		u.last = !more;
		// Select the port-C index and bank before mapping to the physical RF.
		u.rc   = phys_regk(u.lc, c_bank);
		// the write register, mapped once from the logical one
		u.wa   = phys_regk(u.lw, w_bank);

		u.lbw  = rn;
		u.bwa  = phys_regk(rn, mcl);

		if (h_ab || take_fiq || take_irq) begin
			// The decode's uop with the exception's fields written over it. Fields not
			// written here only reach results that are not used.
			u.ua        = 1'b0;
			u.ub        = 1'b0;
			u.st_save   = 1'b0;

			u.mem       = MO_NONE;

			u.taddr     = TA_NONE;
			u.wpc       = 1'b0;
			u.rdx       = 1'b0;
			u.bwen      = 1'b0;
			u.mul_start = 1'b0;
			u.mulw      = 1'b0;
			u.mflag     = 1'b0;
			u.mq        = 1'b0;
			u.mbub      = 1'b0;
			u.msr       = 1'b0;
			u.restore   = 1'b0;
			u.set_thumb = 1'b0;
			u.clr_thumb = 1'b0;
			u.wfi       = 1'b0;
			emode       = h_ab ? M_ABT : take_fiq ? M_FIQ : M_IRQ;
			// Only the save states raise a FIQ. It goes straight to their program at 0xFFFF4000, wherever the
			// vectors are: the DS's BIOS sends other exceptions through the FIQ's vector.
			evec        = h_ab ? 32'h0C : take_fiq ? 32'h4000 : 32'h18;
			u.valid     = h_v;
			u.thumb     = h_th;
			u.pc        = h_pc;
			u.exc_f     = !h_ab && take_fiq;

			u.link      = h_th ? pc8 : link4;  // h_pc + 4

			u.cond      = 4'hE;
			u.exc       = 1'b1;
			u.exc_mode  = emode;
			u.wen       = 1'b1;
			u.wsrc      = WS_LINK;
			u.wa        = phys_reg(4'hE, emode);
			u.lw        = 4'hE;
			u.rdr       = RD_IMM;
			u.imm       = (hivecs[0] || take_fiq ? 32'hFFFF0000 : 32'h0) + evec;
			u.last      = 1'b1;
		end
		if (brl_sel) begin
			u.lw = brl_lw;
			u.wa = brl_wa;
		end
	end

	// The instruction has more uops after this one: from the head's bits and D's
	// registers only, not through the decode (timing)
	logic mf;
	always_comb begin
		logic [31:0] i;
		logic [15:0] rl0;

		logic wb, fwb, lastx;
		i     = c_ins;
		rl0   = rl_list;
		wb    = !i[24] || i[21];
		lastx = rl_last;
		fwb   = fwb_q;
		mf    = 1'b0;
		case (c_cls)
			C_DP:    mf = i[4] && !i[25] && ustep == 2'd0;
			C_MULL:  mf = ustep == 2'd0;
			C_SMUL:  mf = i[22:21] == 2'b10 && ustep == 2'd0;
			C_SWP:   mf = ustep == 2'd0;
			C_SDT:   mf = i[20] && wb && ustep == 2'd0 && !(i[15:12] != 4'hF);
			C_HW: begin
				if (i[20]) mf = wb && ustep == 2'd0 && !(i[15:12] != 4'hF);  // LDRH/LDRSB/LDRSH
				else if (i[6:5] == 2'b01) mf = 1'b0;  // STRH
				else if (!i[5]) mf = ustep != 2'd2;  // LDRD: address, Rd, Rd+1
				else mf = ustep == 2'd0;  // STRD
			end
			C_BLK: begin
				if (ustep == 2'd0) mf = rl0 != 16'h0;
				else if (ustep == 2'd2 || (ustep == 2'd1 && i[20] && fwb && rl_pc_only)) mf = ustep == 2'd1;
				else if (i[20]) mf = !lastx || (fwb && ustep == 2'd1);
				else mf = !lastx;
			end
			default: mf = 1'b0;
		endcase
	end

	// The registers this uop reads, from the instruction's fields by class and step,
	// not through the decode's port mapping (timing). A superset of the decode's
	// reads, so no hazard is missed.
	logic rF;  // an STM's first list register, with the base
	logic rN, rD, rS, rM, rL, rLR, rD1;  // Rn, Rd, Rs, Rm, the LDM/STM list register, LR, {Rd[3:1], 1}
	always_comb begin
		logic [31:0] i;
		logic        st;
		i   = c_ins;
		rF  = 1'b0;
		rN  = 1'b0;
		rD  = 1'b0;
		rS  = 1'b0;
		rM  = 1'b0;
		rL  = 1'b0;
		rLR = 1'b0;
		rD1 = 1'b0;
		case (c_cls)
			C_DP: begin
				rN = i[24:21] != 4'hD && i[24:21] != 4'hF;
				rM = !i[25];
				rS = !i[25] && i[4] && ustep == 2'd0;
			end
			C_MSR:               rM = !i[25];
			C_MUL: begin
				rM = 1'b1;
				rS = 1'b1;
				rD = i[21];
			end
			C_MULL:
			if (ustep == 2'd0) begin
				rM = 1'b1;
				rS = 1'b1;
				rD = i[21];
			end else rN = i[21];
			C_SMUL:
			if (ustep == 2'd0) begin
				rM = 1'b1;
				rS = 1'b1;
				rD = 1'b1;
			end else rN = 1'b1;
			C_SWP:
			if (ustep == 2'd0) begin
				rN = 1'b1;
				rM = 1'b1;
			end
			C_SDT:
			if (ustep == 2'd0) begin
				rN = 1'b1;
				rM = i[25];
				rD = !i[20];
			end
			C_HW: begin
				st = !i[20] && i[6:5] == 2'b01;
				if (ustep == 2'd0) begin
					rN = 1'b1;
					rM = !i[22];
					rD = st || (!i[20] && i[6:5] == 2'b11);
				end else if (!i[20] && i[6:5] == 2'b11) rD1 = 1'b1;  // STRD's second word
			end
			C_BLK:
			if (ustep == 2'd0) begin
				rN = 1'b1;
				rF = blk_mg && !i[20];
			end else rL = !i[20];
			C_TBR:               rLR = (c_kind == TK_BL2 || c_kind == TK_BLX2) && !c_bl2;
			C_BX, C_BLXR, C_CLZ: rM = 1'b1;
			C_QOP: begin
				rN = 1'b1;
				rM = 1'b1;
			end
			C_CP:                rD = !i[20];
			default:             ;
		endcase
	end
	function automatic logic rd_f(input logic [3:0] r);
		return (rN && c_ins[19:16] == r) || (rD && c_ins[15:12] == r) || (rS && c_ins[11:8] == r) ||
			(rM && c_ins[3:0] == r) || (rL && rl_r == r) || (rF && nrl_r == r) || (rLR && r == 4'hE) ||
			(rD1 && {c_ins[15:13], 1'b1} == r);
	endfunction

	// Interlocks (D waits; E gets a bubble).
	function automatic logic psr_user(input uop9_t x);
		return x.cond != 4'hE || x.flags != FL_NONE || x.alu == AL_ADC || x.alu == AL_SBC || x.alu ==
			AL_RSC || x.alu == AL_PSR || x.sh_type == SH_RRX || x.exc || x.restore || x.msr || x.psr_spsr ||
			x.mflag || x.mq || x.alu == AL_QADD || x.alu == AL_QSUB || x.set_thumb || x.clr_thumb || x.rdx;
	endfunction
	logic rf_we_ns;
	// A load with writeback is one uop. Its base is in m_wd while the load is in M,
	// then waits (b_*) until W writes nothing (the register file has one write port)
	// or a younger write of the same register makes it void.
	logic m_bwen, b_v;
	logic [4:0] m_bwa, b_a;
	logic [3:0] m_lbw, b_l;
	logic [31:0] b_d;
	logic        e_ldx;  // E's uop loads (its value is in W two clocks later)
	assign e_ldx = eu.valid && eu.wen && eu.wsrc == WS_MEM;
	always_comb begin
		logic h_ld, h_bh, h_mul, h_amt, h_mf, h_wpc, h_exc, h_bub, h_muls, h_sl, h_b, psrw;
		// load-use: the value comes from W, so a reader waits while the load is in E
		// (bytes/halfwords: also in M)
		h_ld = e_ldx && rd_f(eu.lw);
		h_bh = m_v && m_ld && m_wen && m_ldbh && rd_f(m_lw);
		// a product is written in W, read from the last-write bypass after it
		h_mul = (eu.valid && eu.mulw && eu.wen && rd_f(eu.lw)) || (m_v && m_mulw && m_wen && rd_f(m_lw));
		// a register-specified shift whose amount was just written waits one clock
		h_amt = c_cls == C_DP && !c_ins[25] && c_ins[4] && ustep == 2'd0 && eu.valid && eu.wen &&
			eu.lw == c_ins[11:8];
		// product flags are written in W
		h_mf = ((eu.valid && eu.mq) || (m_v && m_mq)) && psr_user(u);
		// nothing issues behind a load into the PC (it redirects from W)
		h_wpc = (eu.valid && eu.wpc && e_pass) || (m_v && m_wpc && m_exec);
		// CPSR/SPSR writers wait until no memory access ahead of them can still abort
		psrw = u.exc || u.msr || u.restore || u.set_thumb || u.clr_thumb || u.wfi;
		h_exc = psrw && ((eu.valid && eu.mem != MO_NONE) || (m_v && m_mem));
		// E busy a second clock (MUL/MLA, the long multiplies' last uop)
		h_bub = eu.valid && eu.mbub && e_pass;
		// and two more when it sets the flags, which are written in W
		h_muls = (m_v && m_mflag && m_exec) || (w_v && w_mflag && w_exec);
		// as on the DS, a load right behind a store waits one clock (arm9_mem relies on it)
		h_sl = u.mem == MO_LOAD && eu.valid && eu.mem == MO_STORE;
		// one base waits at a time: until this uop's base gets there, the one ahead (of
		// another register) needs a clock in which W writes nothing
		h_b = u.bwen && ((eu.valid && eu.bwen && eu.lbw != u.lbw) ||
						 (eu.valid && eu.wen && ((m_v && m_bwen && m_lbw != u.lbw) ||
												 (m_v && m_wen && rf_we_ns && b_v && b_l != u.lbw))));

		hold = h_ld || h_bh || h_mul || h_amt || h_mf || h_wpc || h_exc || h_bub || h_muls || h_sl || h_b || d_skip;
	end
	// The condition failed for this instruction's uop in E: drop the rest of it
	assign d_skip = eu.valid && !e_pass && ustep != 2'd0;
	assign have = h_v && !hold;
	assign d_go = have && !stall && !flush;

	// Register file: three read ports, one write port; the read address is
	// taken when D's uop moves into E (read-enable), the data is E's
	logic [31:0] rf_a, rf_b, rf_c;
	logic        rf_we;
	logic [ 4:0] rf_wa;
	logic [31:0] rf_wd;
	logic        rf_re;
	assign rf_re = !stall;
	// The RAMs' outputs are not the write of the same edge: the last-write bypass
	// (wq_d, held through a stall) gives it.

	// Ports A and C are M10K with a registered read; port B, which feeds the shifter
	// and address adder, is an MLAB read in D into flip-flops (timing).
	(* ramstyle = "M10K" *)logic [31:0] rfm0 [0:31];
	(* ramstyle = "MLAB, no_rw_check" *)logic [31:0] rfm1 [0:31];
	(* ramstyle = "M10K" *)logic [31:0] rfm2 [0:31];

	(* keep = 1 *)logic [31:0] rd_b;
	assign rd_b = rfm1[u.rb];

	always_ff @(posedge clk) begin
		if (rf_we) begin
			rfm0[rf_wa] <= rf_wd;
			rfm1[rf_wa] <= rf_wd;
			rfm2[rf_wa] <= rf_wd;
		end
		if (rf_re) begin
			rf_a <= rfm0[u.ra];
			rf_b <= rd_b;
			rf_c <= rfm2[u.rc];
		end
	end

	logic [31:0] wq_d;

	// ---------------------------------------------------------------- E
	logic [31:0] temp_addr, temp_wb;
	logic        m_twb;  // M's uop is a block transfer's first: its base writeback value is m_wd
	// temp_addr's +4 is added where it is used, from registers (timing)
	logic [31:0] temp_base;
	logic        temp_inc;
	assign temp_addr = temp_base + {29'd0, temp_inc, 2'b00};
	logic [ 7:0] temp_amt;
	logic [ 2:0] temp_sh_type;
	logic [31:0] spsr_r;  // the SPSR of the current mode
	logic [31:0] m_wd, m_res;  // M's write value / ALU result
	logic [31:0] w_wd;

	// The condition is decoded with D's uop; the flags are still those in E.
	logic [14:0] e_condition;
	wire e_n = cpsr[31], e_cc = cpsr[29], e_vflag = cpsr[28];

	wire e_eq_z = cpsr[30];

	wire e_hi = e_cc && !cpsr[30];
	wire e_ge = e_n == e_vflag;
	wire e_gt = e_ge && !cpsr[30];
	wire [14:0] e_predicates = {
		1'b1,
		!e_gt,
		e_gt,
		!e_ge,
		e_ge,
		!e_hi,
		e_hi,
		!e_vflag,
		e_vflag,
		!e_n,
		e_n,
		!e_cc,
		e_cc,
		!e_eq_z,
		e_eq_z
	};
	assign e_pass = |(e_condition & e_predicates);
	assign e_exec = eu.valid && e_pass && !m_rdr && !w_rdr;

	assign e_live = e_exec && !stall;

	logic [31:0] e_a, e_b, e_c;
	// The bypass selects are decided in D for the uop entering E (timing): as it
	// enters, E's uop moves to M, M's to W, and W's register write is the last write.
	// 0 register file, 1 M, 2 W, 3 the last write, 4 the waiting base (b_d).
	function automatic logic [2:0] fsel(input logic [4:0] r);
		if (e_exec && eu.wen && eu.wsrc != WS_MEM && !eu.mulw && eu.wa == r) return 3'd1;
		if (e_exec && eu.bwen && eu.bwa == r) return 3'd1;
		if (m_v && m_exec && m_wen && !m_mulw && m_wa == r) return 3'd2;
		if (m_v && m_exec && m_bwen && m_bwa == r) return 3'd4;
		if ((rf_we_ns || b_v) && rf_wa == r) return 3'd3;  // (only sampled under !stall)
		if (b_v && b_a == r) return 3'd4;
		return 3'd0;
	endfunction

	// E's operands are an AND-OR of registered one-hot selects over registered
	// sources (timing): {rf, M, W, last write, constant, waiting base}
	logic [5:0] oh_a, oh_b, oh_c;
	function automatic logic [5:0] onehot(input logic [2:0] sel, input logic konst);
		if (konst) return 6'b010000;
		case (sel)
			3'd1:    return 6'b000010;
			3'd2:    return 6'b000100;
			3'd3:    return 6'b001000;
			3'd4:    return 6'b100000;
			default: return 6'b000001;
		endcase
	endfunction
	// Port C uses the same priority, its register number straight to the comparators.
	function automatic logic [5:0] forward_c(input logic [4:0] r, input logic use_pc);
		logic from_e, from_m, from_w, from_mb, from_b;
		from_e = (e_exec && eu.wen && eu.wsrc != WS_MEM && !eu.mulw && eu.wa == r) ||
			(e_exec && eu.bwen && eu.bwa == r);
		from_mb = m_v && m_exec && m_bwen && m_bwa == r;
		from_m = m_v && m_exec && m_wen && !m_mulw && m_wa == r;
		from_w = (rf_we_ns || b_v) && rf_wa == r;
		from_b = b_v && b_a == r;
		return {
			!use_pc && !from_e && !from_m && (from_mb || (!from_w && from_b)),
			use_pc,
			!use_pc && !from_e && !from_m && !from_mb && from_w,
			!use_pc && !from_e && from_m,
			!use_pc && from_e,
			!use_pc && !from_e && !from_m && !from_mb && !from_w && !from_b
		};
	endfunction
	wire [5:0] oh_c_next = forward_c(u.rc, u.c_pc);

	// The same for ports A from logical numbers (timing): phys_regk(r, c) == x exactly
	// when r is x's logical number and x is a register class c sees.
	function automatic logic seen(input logic [4:0] x, input logic [2:0] c);
		if (!x[4]) begin
			if (c == 3'd1) return !(x[3] && x[2:0] != 3'd7);
			return c == 3'd0 || c > 3'd5 || !(x[3:0] == 4'd13 || x[3:0] == 4'd14);
		end
		if (x < 5'd23) return c == 3'd1;

		return x != 5'd31 && c == 3'd2 + {1'b0, 2'((x[3:0] - 4'd7) >> 1)};

	endfunction
	function automatic logic [3:0] lreg(input logic [4:0] x);
		return !x[4] ? x[3:0] : x < 5'd23 ? {1'b1, x[2:0]} : x[0] ? 4'd13 : 4'd14;
	endfunction
	function automatic logic [5:0] forward_l(input logic [3:0] l, input logic use_pc);
		logic from_e, from_m, from_w, from_mb, from_b;
		from_e = e_exec && ((eu.wen && eu.wsrc != WS_MEM && !eu.mulw && eu.lw == l && seen(eu.wa, mcl)) ||
							(eu.bwen && eu.lbw == l && seen(eu.bwa, mcl)));
		from_mb = m_v && m_exec && m_bwen && m_lbw == l && seen(m_bwa, mcl);
		from_m = m_v && m_exec && m_wen && !m_mulw && m_lw == l && seen(m_wa, mcl);
		from_w = (rf_we_ns || b_v) && lreg(rf_wa) == l && seen(rf_wa, mcl);
		from_b = b_v && b_l == l && seen(b_a, mcl);
		return {
			!use_pc && !from_e && !from_m && (from_mb || (!from_w && from_b)),
			use_pc,
			!use_pc && !from_e && !from_m && !from_mb && from_w,
			!use_pc && !from_e && from_m,
			!use_pc && from_e,
			!use_pc && !from_e && !from_m && !from_mb && !from_w && !from_b
		};
	endfunction
	wire [5:0] oh_a_vis = forward_l(u.la, u.a_pc);
	function automatic logic [31:0] ohpick(input logic [5:0] oh, input logic [31:0] rf, input logic [31:0] k);
		return ({32{oh[0]}} & rf) | ({32{oh[1]}} & m_wd) | ({32{oh[2]}} & w_wd) | ({32{oh[3]}} & wq_d) |
			({32{oh[4]}} & k) | ({32{oh[5]}} & b_d);
	endfunction
	// port B's constant (the immediate, else the PC value), chosen in D
	logic [31:0] kconst;
	// the register file's word, the latest source, enters at the last mux (timing)
	logic [31:0] e_a_o, e_c_o;
	assign e_a_o = ohpick({oh_a[5:1], 1'b0}, 32'h0, eu.pcv);
	// port B's W term from a register of its own, loaded from w_wd's input (timing)
	logic [31:0] e_bw;
	// loaded unmasked and masked here by oh_b[2]
	assign e_c_o = ohpick({oh_c[5:1], 1'b0}, 32'h0, eu.pcv_c);
	assign e_a   = oh_a[0] ? rf_a : e_a_o;
	// e_b's sources in two kept nets, so that the last LUT takes them, rf_b and b_d
	(* keep = 1 *)wire [31:0] e_b_x = {32{oh_b[1]}} & m_wd | {32{oh_b[2]}} & e_bw;
	(* keep = 1 *)wire [31:0] e_b_y = {32{oh_b[3]}} & wq_d | {32{oh_b[4]}} & kconst;

	assign e_b = oh_b[0] ? rf_b : e_b_x | e_b_y | ({32{oh_b[5]}} & b_d);

	assign e_c = oh_c[0] ? rf_c : e_c_o;

	logic [31:0] opa;
	logic [31:0] sh_out;

	logic [31:0] e_ad;

	// Shifter controls, decoded ahead of E (timing): for an immediate shift in D, for
	// a register-specified one as the amount uop leaves E.
	// {rot, keep, fasr, frrx, csel}: E rotates x right by rot, keeps the bits in keep
	// and fills the rest (ASR: x[31]; RRX: C into bit 31); csel picks the carry out.
	typedef struct packed {
		logic [4:0]  rot;
		logic [31:0] keep;
		logic        fasr, frrx;
		logic [2:0]  csel;
	} shc_t;
	function automatic logic [4:0] left_rotate_amount(input logic [4:0] n);
		// In two's complement, bit k flips once any less significant bit is set.
		return n ^ {|n[3:0], |n[2:0], |n[1:0], n[0], 1'b0};
	endfunction
	function automatic shc_t shctl(input logic [2:0] ty, input logic [7:0] n);
		shc_t       c;
		logic [4:0] n5;
		n5     = n[4:0];
		c.rot  = 5'd0;
		c.keep = 32'hFFFFFFFF;
		c.fasr = 1'b0;
		c.frrx = 1'b0;
		c.csel = CS_OLD;
		case (ty)
			SH_LSL: begin
				if (n == 8'd0) begin
				end else if (n < 8'd32) begin
					c.rot  = left_rotate_amount(n5);
					c.keep = 32'hFFFFFFFF << n5;
					c.csel = CS_R0;
				end else if (n == 8'd32) begin
					c.keep = 32'h0;
					c.csel = CS_R0;
				end else begin
					c.keep = 32'h0;
					c.csel = CS_ZERO;
				end
			end
			SH_LSR, SH_ASR: begin
				if (n == 8'd0) begin
				end else if (n < 8'd32) begin
					c.rot  = n5;
					c.keep = 32'hFFFFFFFF >> n5;
					c.csel = CS_R31;
					c.fasr = (ty == SH_ASR);
				end else if (n == 8'd32 || ty == SH_ASR) begin
					c.keep = 32'h0;
					c.csel = CS_X31;
					c.fasr = (ty == SH_ASR);
				end else begin
					c.keep = 32'h0;
					c.csel = CS_ZERO;
				end
			end
			SH_ROR:
			if (n != 8'd0) begin
				c.rot  = n5;
				c.csel = CS_R31;
			end
			default: begin
				c.rot  = 5'd1;
				c.keep = 32'h7FFFFFFF;
				c.frrx = 1'b1;
				c.csel = CS_R0;
			end  // RRX
		endcase
		return c;
	endfunction
	shc_t e_shc;
	// The amount is forwarded when its producer and consumer advance together. The
	// shifter controls hold on stall, so this need not wait for the memory.
	// The second uop of a shift by register takes E's Rs straight from e_c. No e_exec
	// term is needed: if the first uop fails its condition, so does the second.
	wire forward_amt = eu.valid && eu.amt_save;

	wire [7:0] d_amt = u.sh_reg ? (forward_amt ? e_c[7:0] : temp_amt) : u.sh_amt;
	wire [2:0] d_sh_type = u.sh_reg ? (forward_amt ? eu.sh_type : temp_sh_type) : u.sh_type;
	// e_shc's ASR fill bit straight from the head's word and class (timing)
	wire immediate_operand = ((c_cls == C_DP && !c_ins[25] && !c_ins[4]) || (c_cls == C_SDT && c_ins[25]));
	logic e_fasr_n;

	assign e_fasr_n = !inject && immediate_operand && c_ins[6:5] == 2'b10;

	// Likewise the mask of an immediate shift.
	wire       shift_immediate = immediate_operand && !(h_ab || take_fiq || take_irq);

	wire [4:0] immediate_amount = c_ins[11:7];
	wire [1:0] immediate_type = c_ins[6:5];
	wire       shift_by_register = u.sh_reg;

	genvar bit_index;
	generate
		for (bit_index = 0; bit_index < 32; bit_index++) begin : g_keep_decode

		end
	endgenerate
	// E's Rs goes straight into a keep mask of its own, the saved amount and the
	// immediate beside it, and the choice is last (timing)
	wire rs_e = shift_by_register && forward_amt;
	shc_t shc_e, shc_r;  // (rot and keep not used)
	assign shc_e = shctl(eu.sh_type, e_c[7:0]);
	assign shc_r = shctl(u.sh_reg ? temp_sh_type : u.sh_type, u.sh_reg ? temp_amt : u.sh_amt);
	wire [4:0] kr_amt = shift_by_register ? temp_amt[4:0] : immediate_amount;
	wire kr_left = (shift_immediate && immediate_type == 2'd0) ||
		(shift_by_register && temp_sh_type == SH_LSL);
	wire kr_right = (shift_immediate && ^immediate_type) ||
		(shift_by_register && (temp_sh_type == SH_LSR || temp_sh_type == SH_ASR));
	wire kr_none = (shift_immediate && ^immediate_type && immediate_amount == 5'd0) ||
		(shift_by_register && temp_sh_type < SH_ROR && |temp_amt[7:5]);
	wire kr_rrx = (shift_immediate && &immediate_type && immediate_amount == 5'd0) ||
		(shift_by_register && temp_sh_type > SH_ROR);

	wire ke_none = eu.sh_type < SH_ROR && |e_c[7:5];

	wire ke_on = eu.sh_type < SH_ROR;  // LSL, LSR, ASR: a mask
	wire ke_rrx = eu.sh_type > SH_ROR;
	wire [31:0] d_keep_rsc;
	generate
		for (bit_index = 0; bit_index < 32; bit_index++) begin : g_keep_rsc
			wire ke = eu.sh_type == SH_LSL ? e_c[4:0] > 5'(bit_index) : e_c[4:0] > 5'(31 - bit_index);
			wire kr = !(kr_none || (kr_left && kr_amt > 5'(bit_index)) ||
						(kr_right && kr_amt > 5'(31 - bit_index)) || (bit_index == 31 && kr_rrx));
			assign d_keep_rsc[bit_index] = rs_e ? !(ke_none || (ke_on && ke) || (bit_index == 31 && ke_rrx)) :
				kr;
		end
	endgenerate
	shc_t d_shc;
	always_comb begin
		d_shc = shctl(d_sh_type, d_amt);
		begin
			d_shc.fasr = rs_e ? shc_e.fasr : shc_r.fasr;
			d_shc.frrx = rs_e ? shc_e.frrx : shc_r.frrx;
			d_shc.csel = rs_e ? shc_e.csel : shc_r.csel;
		end
	end

	// e_shc's rotate amount from the head's word and class as well (timing). The
	// decode only sets a shift as a register shift, a rotated immediate (ROR by
	// 2 x ins[11:8]) or an immediate shift; anything else is LSL #0.
	wire rotated_imm = ((c_cls == C_DP || c_cls == C_MSR) && c_ins[25]) && !(h_ab || take_fiq || take_irq);

	wire [4:0] imm_rot = immediate_type == 2'd0 ? left_rotate_amount(
		immediate_amount
	) : immediate_amount != 5'd0 ? immediate_amount : {4'd0, &immediate_type};
	// E's Rs and the saved amount are rotated apart, on 5 bits, and picked last
	// (timing). By 32 or more the mask is empty, so the rotate only has to be right
	// below 32; a shift by register is never RRX.
	wire [4:0] rot_e = eu.sh_type == SH_LSL ? left_rotate_amount(e_c[4:0]) : e_c[4:0];

	wire [4:0] rot_t = temp_sh_type == SH_LSL ? left_rotate_amount(temp_amt[4:0]) : temp_amt[4:0];
	wire [4:0] rot_r = (forward_amt ? rot_e : rot_t);
	logic [4:0] d_rot;

	assign d_rot = shift_by_register ? rot_r :
		rotated_imm ? {c_ins[11:8], 1'b0} : shift_immediate ? imm_rot : 5'd0;

	logic       e_shn;  // the uop's shift is the identity (LSL #0, not by register)
	shc_t       sc;
	logic [4:0] sh_rot;
	logic [31:0] keep_before_rotate, keep_after_rotate;
	logic sh_fasr, sh_frrx;
	logic [2:0] sh_csel;
	assign sc     = e_shc;
	assign sh_rot = sc.rot;
	// The mask has a single boundary. Its parity is the rotate's low
	// bit for either direction, including RRX. An odd position thus
	// uses the preceding even mask before rotation and the next one
	// after rotation. Keep the top bit for the end of the mask.
	genvar mask_bit;
	generate
		for (mask_bit = 0; mask_bit < 32; mask_bit++) begin : g_keep_pair
			if ((mask_bit % 2) == 0 || mask_bit == 31) begin : g_sample
				assign keep_before_rotate[mask_bit] = sc.keep[mask_bit];
				assign keep_after_rotate[mask_bit]  = sc.keep[mask_bit];
			end else begin : g_between
				assign keep_before_rotate[mask_bit] = sc.keep[mask_bit-1];
				assign keep_after_rotate[mask_bit]  = sc.keep[mask_bit+1];
			end
		end
	endgenerate
	assign sh_fasr = sc.fasr;
	assign sh_frrx = sc.frrx;
	assign sh_csel = sc.csel;

	logic [31:0] x_rot;
	logic sh_c, sh_cold, qsat_d;
	logic [31:0] x_rot4;  // x_rot before its last stage (sh_rot[0]), for the address offset
	always_comb begin
		x_rot4 = e_b;
		if (sh_rot[4]) x_rot4 = {x_rot4[15:0], x_rot4[31:16]};
		if (sh_rot[3]) x_rot4 = {x_rot4[7:0], x_rot4[31:8]};
		if (sh_rot[2]) x_rot4 = {x_rot4[3:0], x_rot4[31:4]};
		if (sh_rot[1]) x_rot4 = {x_rot4[1:0], x_rot4[31:2]};
		x_rot = sh_rot[0] ? {x_rot4[0], x_rot4[31:1]} : x_rot4;
		for (int i = 0; i < 32; i++) begin
			logic fill;
			fill = (sh_fasr & e_b[31]) | (sh_frrx & cpsr[29] & (i == 31));
			sh_out[i] = sh_rot[0] ?
				(keep_after_rotate[i] ? x_rot4[(i+1)%32] : fill) : (keep_before_rotate[i] ? x_rot4[i] : fill);
		end
		sh_cold = 1'b0;
		case (sh_csel)
			CS_R0:   sh_c = sh_frrx ? e_b[0] : x_rot[0];
			CS_R31:  sh_c = x_rot[31];
			CS_X31:  sh_c = e_b[31];
			CS_ZERO: sh_c = 1'b0;
			default: begin
				sh_c    = 1'b0;
				sh_cold = 1'b1;
			end
		endcase
		qsat_d = 1'b0;
		e_ad   = e_a;
		if (eu.qdbl) begin
			if (e_a[31] != e_a[30]) begin
				qsat_d = 1'b1;
				e_ad   = e_a[31] ? 32'h80000000 : 32'h7FFFFFFF;
			end else begin
				e_ad = {e_a[30:0], 1'b0};
			end
		end
	end

	logic [31:0] opp, lres, maddr, psr_val;
	logic [3:0] logic_table;  // result bit selected by {A, shifted B}
	always_comb
		case (eu.alu)
			AL_AND, AL_TST: logic_table = 4'b1000;
			AL_EOR, AL_TEQ: logic_table = 4'b0110;
			AL_ORR:         logic_table = 4'b1110;
			AL_BIC:         logic_table = 4'b0100;
			AL_MVN:         logic_table = 4'b0101;
			default:        logic_table = 4'b1010;  // MOV / unchanged shifted B
		endcase
	logic e_swap, e_inv;  // the adder's operands (registered with the uop): swap S and P, invert y
	logic [31:0] res_o;  // res when it is not the adder's sum (logic, CLZ, PSR, saturation)
	// res_ms: m_res takes the raw sum. It is read only for an ALU redirect target and
	// an MSR value, never a saturated result, so saturation stays on m_wd (timing)
	logic        res_ms;
	logic [31:0] res_m;
	logic [32:0] sum33;
	logic add_c, add_v, alu_arith, shc_res;
	logic [2:0] sidx;
	logic       spsr_ok;
	assign sidx    = spsr_idx(cpsr[4:0]);
	assign spsr_ok = (sidx != 3'd7);
	assign shc_res = sh_cold ? cpsr[29] : sh_c;
	always_comb begin
		logic [31:0] x, y;
		logic        ci;
		logic [ 5:0] lz;
		logic [33:0] s34;
		opa       = eu.a_zero ? 32'h0 : e_a;
		alu_arith = 1'b1;
		// x = swap ? S : P, y = inv ^ (swap ? P : S), with S the shifter's output and P
		// port A's: each bit fits the adder's own LUTs (timing)
		opp       = eu.a_zero ? 32'h0 : e_ad;
		x         = e_swap ? sh_out : opp;
		y         = {32{e_inv}} ^ (e_swap ? opp : sh_out);
		case (eu.alu)
			AL_SUB, AL_CMP, AL_RSB, AL_QSUB: ci = 1'b1;
			AL_ADC, AL_SBC, AL_RSC:          ci = cpsr[29];
			AL_ADD, AL_CMN, AL_QADD:         ci = 1'b0;
			default: begin
				ci        = 1'b0;
				alu_arith = 1'b0;
			end
		endcase
		s34     = {1'b0, x, 1'b1} + {1'b0, y, ci};

		sum33   = s34[33:1];
		add_c   = sum33[32];
		add_v   = (x[31] == y[31]) && (sum33[31] != x[31]);
		psr_val = cpsr;
		if (eu.psr_spsr && spsr_ok) psr_val = spsr_r;
		lz = 6'd32;
		// CLZ counts e_b, its Rm unshifted, not past the shifter (timing)
		for (int i = 0; i < 32; i++) if (e_b[i]) lz = 6'd31 - i[5:0];
		for (int bit_idx = 0; bit_idx < 32; bit_idx++)
		lres[bit_idx] = logic_table[{opa[bit_idx], sh_out[bit_idx]}];
		// the adder's sum enters at the last mux (timing). A saturated value is the sign
		// opposite to x's
		res_ms = 1'b0;
		case (eu.alu)
			AL_AND, AL_TST, AL_EOR, AL_TEQ, AL_ORR, AL_MOV, AL_BIC, AL_MVN:
			res_o = lres;  // (one logic unit, shared with N/Z)
			AL_CLZ: res_o = {26'h0, lz};
			AL_PSR: res_o = psr_val;
			AL_QADD, AL_QSUB: begin
				res_o  = x[31] ? 32'h80000000 : 32'h7FFFFFFF;

				res_ms = 1'b1;
			end
			default: begin
				res_o  = psr_val;
				res_ms = 1'b1;
			end
		endcase

		res_m = res_ms ? sum33[31:0] : res_o;
	end
	// the data address has its own adder: base +/- offset, the offset going past the
	// shifter only when the instruction shifts it (timing)
	logic sh_none;
	logic [31:0] a_off, a_sum;
	assign sh_none = e_shn;
	// B is the unshifted immediate: the offset is eu.imm itself (timing)
	logic        a_imm;
	// the offset: a_imm ? imm : sh_none ? e_b : sh_out, with the rotator's last stage
	// and the select merged (timing)
	logic [31:0] a_ot;
	wire         a_rotated = !a_imm && !sh_none;
	always_comb
		for (int i = 0; i < 32; i++) begin

			a_ot[i] = a_imm ? eu.imm[i] :
				sh_none ? e_b[i] : ((sh_fasr & e_b[31]) | (sh_frrx & cpsr[29] & (i == 31)));

			a_off[i] = sh_rot[0] ? (a_rotated && keep_after_rotate[i] ? x_rot4[(i+1)%32] : a_ot[i]) :
				(a_rotated && keep_before_rotate[i] ? x_rot4[i] : a_ot[i]);
		end

	// One carry chain for both signs; the extra low bit supplies subtraction's +1.
	wire        a_sub = (eu.alu == AL_SUB);
	wire [32:0] a_addsub = {e_a, 1'b1} + {a_off ^ {32{a_sub}}, a_sub};
	assign a_sum = a_addsub[32:1];
	logic [31:0] maddr_o;  // maddr when it is not the address adder's sum
	assign maddr_o = (eu.maddr == MA_A) ? e_a : temp_addr;
	assign maddr   = (eu.maddr == MA_SUM) ? a_sum : maddr_o;
	// A block transfer's setup uses the address sum for its saved writeback and (when
	// decrementing) the first transfer's address.
	logic tb_s;
	logic [31:0] tb_o, tb_n;
	always_comb begin
		tb_s = ((eu.taddr == TA_NEXT || eu.taddr == TA_ADDR) && eu.maddr == MA_SUM) ||
			(eu.taddr == TA_BLOCK && !eu.blk_u);
		tb_o = (eu.taddr == TA_BLOCK) ? e_a : maddr_o;
		tb_n = tb_s ? a_sum : tb_o;
	end

	// E's data request (and M's request sent again: m_rq)
	logic e_dreq, e_creq, m_rq;
	logic [31:0] e_wdata;
	logic [ 3:0] e_be;
	logic [31:0] st_data;
	logic m_pend, m_ans;  // M's access was refused / has an answer this cycle
	// SWP's load already saved Rm in the replay register.
	assign st_data = eu.st_temp ? d_wd : e_c;

	always_comb begin
		case (eu.msize)
			MS_B: begin
				e_wdata = {4{st_data[7:0]}};
				e_be    = 4'b0001 << maddr[1:0];
			end
			MS_H: begin
				e_wdata = {2{st_data[15:0]}};
				e_be    = maddr[1] ? 4'b1100 : 4'b0011;
			end
			default: begin
				e_wdata = st_data;
				e_be    = 4'b1111;
			end
		endcase
	end
	// (no request from E while M waits without an answer: it would only be killed)
	assign e_dreq = e_exec && (eu.mem == MO_LOAD || eu.mem == MO_STORE) && !(m_pend && !m_ans);
	assign e_creq = e_exec && eu.mem == MO_CP && !(m_pend && !m_ans);

	logic [31:0] m_da, m_dwd;
	logic m_dwe, m_cp, m_cwe;
	logic [ 3:0] m_dbe;

	logic [15:0] m_cop;
	logic        m_seq;
	logic [ 3:0] m_cnt;
	// With REQ1, arm9_mem's W registers load E's values as M's copies would and hold
	// them while M waits. SWP's operand waits there for the second half, always the
	// next uop in E. Only d_req, cp_req and address bits 14:2 (TCMs, D-cache) still
	// choose between E and M.
	assign d_ld  = !stall;

	assign d_ldw = !stall && eu.valid && eu.mem != MO_NONE;

	wire rq_m = m_rq && !REQ1;  // M's own copies
	assign d_seq                        = rq_m ? m_seq : eu.mseq;
	assign d_cnt                        = rq_m ? m_cnt : eu.mcnt;
	assign d_more                       = eu.mmore;
	assign d_lock                       = eu.st_save || eu.st_temp;
	assign d_req                        = m_rq ? (m_mem && !m_cp) : e_dreq;
	assign d_tid                        = 1'b0;

	assign d_we                         = rq_m ? m_dwe : (eu.mem == MO_STORE);

	assign d_be                         = rq_m ? m_dbe : e_be;
	assign d_addr[14:2]                 = m_rq ? d_wa[14:2] : maddr[14:2];
	assign {d_addr[31:15], d_addr[1:0]} = rq_m ? {m_da[31:15], m_da[1:0]} : {maddr[31:15], maddr[1:0]};
	assign d_wdata                      = rq_m ? m_dwd : e_wdata;
	assign cp_req                       = m_rq ? m_cp : e_creq;
	assign cp_we                        = rq_m ? m_cwe : eu.msigned;
	assign cp_op                        = rq_m ? m_cop : eu.cp_op;

	// the request E sent while M waited is not performed
	logic kill_q;
	assign d_kill = kill_q || w_rdr;

	// E's CPSR write
	logic [3:0] e_nzcv;
	logic       e_afl_ns;  // e_aflags without stall
	(* keep *)logic [3:0] cf_oth;  // the flags' next value without the ALU's
	logic       cf_alu;  // the ALU's NZCV goes in (FL_DP in E, no W / M CPSR write)
	assign e_afl_ns = e_exec && eu.flags == FL_DP && !eu.exc && !(eu.restore && !eu.wpc && spsr_ok);

	// Z without the carry chain (timing): x + y + ci is zero exactly when every bit's
	// x^y equals the carry into it, which is (x|y) one bit down (ci at bit 0). For a
	// subtract, the same XOR against the complement of the relation for x + ~y.
	wire z_reverse = eu.alu == AL_RSB || eu.alu == AL_RSC;
	wire z_sub = z_reverse || eu.alu == AL_SUB || eu.alu == AL_CMP || eu.alu == AL_SBC;
	wire [31:0] z_bits = opa ^ sh_out;
	wire [30:0]
		z_carry = z_sub ? z_bits[30:0] & (z_reverse ? opa[30:0] : sh_out[30:0]) : opa[30:0] | sh_out[30:0];
	logic z_ci, z_add;
	always_comb begin
		case (eu.alu)
			AL_SUB, AL_CMP, AL_RSB: z_ci = 1'b1;
			AL_ADC, AL_SBC, AL_RSC: z_ci = cpsr[29];
			default:                z_ci = 1'b0;
		endcase
		z_add = z_bits == {z_carry, z_ci ^ z_sub};
	end
	// m_wd when it is not the adder's sum: link, base writeback or res_o
	logic [31:0] wd_o, m_wd_next;
	logic e_wd_sum, e_wd_sat;
	function automatic logic result_is_sum(input logic [4:0] op);
		case (op)
			AL_AND, AL_TST, AL_EOR, AL_TEQ, AL_ORR, AL_MOV, AL_BIC, AL_MVN, AL_CLZ, AL_PSR: return 1'b0;
			default:                                                                        return 1'b1;
		endcase
	endfunction
	// the base writeback value as a WS_TWB uop reads it: a block transfer's first uop
	// has it as its result, in m_wd while in M, and temp_wb has it from then on
	wire [31:0] twb = m_twb ? m_wd : temp_wb;

	assign wd_o = (eu.wsrc == WS_LINK) ? eu.link : (eu.wsrc == WS_TWB) ? twb : res_o;
	// only a saturating write's overflow reaches the select late in E
	assign m_wd_next = (e_wd_sum && !(e_wd_sat && add_v)) ? sum33[31:0] : wd_o;

	// N and Z of a logical op from the logic result, not through res (timing)
	assign e_nzcv = {
		alu_arith ? sum33[31] : lres[31],
		alu_arith ? z_add : (lres == 32'h0),
		alu_arith ? add_c : shc_res,
		alu_arith ? add_v : cpsr[28]
	};

	logic [31:0] psr_mask;
	assign psr_mask = 32'hF80000FF;
	logic [31:0] e_cpsr_n;  // CPSR after E's uop
	always_comb begin
		logic [31:0] c;
		c = cpsr;
		if (e_exec) begin
			// (FL_DP's NZCV go in through e_nzcv at the CPSR's last mux, not here: timing)
			if ((eu.alu == AL_QADD || eu.alu == AL_QSUB) && (add_v || qsat_d)) c[27] = 1'b1;
			if (eu.exc) c = {cpsr[31:8], 1'b1, cpsr[6] | eu.exc_f, 1'b0, eu.exc_mode};
			else if (eu.restore && !eu.wpc && spsr_ok) c = spsr_r & psr_mask;
			if (e_rdr || eu.clr_thumb)
				c[5] = e_newt;  // (a lone BLX suffix redirects from M: its T is cleared here)
		end
		e_cpsr_n = c;
	end

	// E redirects: known targets (branches, exception vectors, flushes) and BX-like
	always_comb begin
		logic t;
		e_rdr = 1'b0;
		e_tgt = eu.link;
		t     = cpsr[5];
		// the target is chosen without the condition (it is only used under flush), so
		// the flags enter at e_rdr alone (timing)
		case (eu.rdr)
			RD_IMM:  e_tgt = eu.imm;
			RD_ALU:  if (eu.rdx) e_tgt = e_b;
			default: ;
		endcase
		if (e_exec)  // (repeats harmlessly while M stalls: D cannot issue)
			case (eu.rdr)
				RD_IMM, RD_LINK: e_rdr = 1'b1;
				RD_ALU:          e_rdr = eu.rdx;
				default:         ;
			endcase
		if (eu.exc) t = 1'b0;
		if (eu.set_thumb) t = 1'b1;
		if (eu.clr_thumb) t = 1'b0;
		if (eu.rdx && eu.pct == PT_DATA0) t = e_b[0];
		if (eu.restore && !eu.wpc && spsr_ok) t = spsr_r[5];
		e_newt = t;
	end

	// SPSRs (per mode, MLAB): read for the current mode; written by E (exception entry, MSR) and W (abort)
	(* ramstyle = "MLAB, no_rw_check" *)logic [12:0] spsr_m [0:7];
	logic [ 7:0] sp_vld;
	assign spsr_r = sp_vld[sidx] ? psr32(spsr_m[sidx]) : 32'h0;
	logic        sp_we;
	logic [ 2:0] sp_wa;
	logic [12:0] sp_wd;

	// ---------------------------------------------------------------- multiplier
	// E (start): operands; M: four 17x17 partial products; W: their sum plus the
	// accumulator (32 or 64 bits), written by the lo uop; the hi uop takes the high
	// word a clock later
	// No synchronous load or clear on mq_a: a DSP block's input registers have
	// neither, and it must be packed into them (timing)
	(* altera_attribute = "-name ALLOW_SYNCH_CTRL_USAGE OFF" *)logic [32:0] mq_a;
	logic [32:0] mq_b;
	logic        mq_wy;
	logic [31:0] mq_acc, mp_acc;
	logic               mp_wy;
	logic signed [33:0] r_hh;
	logic signed [34:0] r_mid;
	logic        [31:0] r_ll;

	logic               mzl_q;  // the product's low word was zero (the hi uop's Z)
	logic [32:0] mul_a, mul_b;
	always_comb begin
		logic [15:0] ha, hb;
		ha = eu.mul_xh ? e_a[31:16] : e_a[15:0];
		hb = eu.mul_yh ? e_b[31:16] : e_b[15:0];
		case (eu.mul_kind)
			MK_XY: begin
				mul_a = {{17{ha[15]}}, ha};
				mul_b = {{17{hb[15]}}, hb};
			end
			// the halfword in the top half: product bits 47:16 are the high words' sum
			MK_WY: begin
				mul_a = {e_a[31], e_a};
				mul_b = {hb[15], hb, 16'h0};
			end

			default: begin
				mul_a = {eu.mul_signed & e_a[31], e_a};
				mul_b = {eu.mul_signed & e_b[31], e_b};
			end
		endcase
	end
	always_ff @(posedge clk) begin
		logic signed [16:0] ah, bh;
		logic [15:0] al, bl;
		logic signed [33:0] p_hl, p_lh;
		if (e_live && eu.mul_start) begin
			mq_a   <= mul_a;
			mq_b   <= mul_b;
			mq_wy  <= eu.mul_kind == MK_WY;

			mq_acc <= eu.macc ? e_c : 32'h0;
		end

		if (e_live && eu.mulhi) mq_acc <= eu.macc ? e_c : 32'h0;  // (the hi uop is at least a clock behind)
		if (!stall) begin
			ah   = mq_a[32:16];
			al   = mq_a[15:0];
			bh   = mq_b[32:16];
			bl   = mq_b[15:0];
			p_hl = ah * $signed({1'b0, bl});
			p_lh = $signed({1'b0, al}) * bh;
			r_hh   <= ah * bh;
			r_ll   <= al * bl;
			r_mid  <= {p_hl[33], p_hl} + {p_lh[33], p_lh};
			mp_acc <= mq_acc;
			mp_wy  <= mq_wy;
		end
	end

	// mq_a and mq_b hold until the next multiply starts, so the partial products are
	// still there in the hi uop's W. The lo uop adds the low halves, the hi uop (and
	// SMULWy / SMLAWy, whose result is there) the high ones, with the two carries kept
	// between them.
	logic mc_p, mc_s;
	logic w_mulhi;
	wire mh_sel = w_mulhi || mp_wy;

	wire mh_cp = w_mulhi && mc_p;

	wire [32:0] mh_p = {1'b0, mh_sel ? r_hh[31:0] : r_ll} +
		{1'b0, mh_sel ? {{13{r_mid[34]}}, r_mid[34:16]} : {r_mid[15:0], 16'h0}} + 33'(mh_cp);

	wire [32:0] mh_s = {1'b0, mh_p[31:0]} + {1'b0, mp_acc} + 33'(w_mulhi && mc_s);

	wire [31:0] mw_v = mh_s[31:0];  // the multiply's word W writes
	wire mw_z = mh_s[31:0] == 32'h0 && (!w_mulhi || mzl_q);
	logic w_go;
	logic w_mulw;
	always_ff @(posedge clk)
		if (w_go && w_mulw && !w_mulhi) begin
			mc_p <= mh_p[32];
			mc_s <= mh_s[32];
		end

	// ---------------------------------------------------------------- M
	logic m_rdalu, m_restore, m_mulhi, m_msigned;
	logic [1:0] m_pct, m_msize, m_alo;
	logic [31:0] m_pc;

	logic m_ok, m_abort;
	assign m_ok    = m_ans && d_ok;
	assign m_abort = m_v && m_exec && m_mem && m_ok && d_abort;

	(* keep = 1 *) wire sl_m = m_v && m_exec && m_mem && !w_rdr;
	assign stall = sl_m && !(m_ans && (d_ok_e || d_ok_t));

	// (not gated by d_wait: timing)
	assign m_rq = m_v && m_exec && m_pend && !m_ans && !w_rdr && !d_hold;
	assign m_rdr = m_v && m_exec && m_rdalu && !w_rdr;
	assign m_rdr_a = m_v && m_exec && m_rdalu;

	assign e_rdr_a = eu.valid && (|(e_condition & e_predicates)) &&
		(eu.rdr == RD_IMM || eu.rdr == RD_LINK || (eu.rdr == RD_ALU && eu.rdx));

	assign m_tgt = m_res;
	assign m_newt = (m_pct == PT_ARM) ? 1'b0 : cpsr[5];

	// MSR writes the CPSR (or SPSR) from M: it flushes everything behind it, so no
	// younger uop is in E
	logic m_msr, m_psr_spsr;
	logic [ 3:0] m_msr_mask;
	logic [31:0] m_msr_v;
	logic        m_msr_ns;  // m_msr_go without stall
	assign m_msr_ns = m_v && m_exec && m_msr && !w_rdr;

	always_comb begin
		m_msr_v = cpsr;
		if (m_msr_mask[3]) m_msr_v[31:24] = m_res[31:24] & psr_mask[31:24];
		if (m_msr_mask[0] && cpsr[4:0] != M_USR && valid_mode(m_res[4:0]))
			m_msr_v[7:0] = {m_res[7:6], cpsr[5], m_res[4:0]};
	end

	// load alignment: per output byte a data byte, a sign fill or zero, one mux level
	// after arm9_mem's answer
	logic [ 1:0] m_lsrc [0:3];
	logic [ 1:0] m_lmode[0:3];
	logic [ 1:0] m_lsgn;
	logic [31:0] m_ldv;
	// the per-byte selects, decoded in M from registers (timing). m_alo is the address's
	// low bits (0 if norot), {a[1], 0} for a halfword
	always_comb begin
		logic [1:0] a;
		a = m_alo;
		for (int k = 0; k < 4; k++) begin
			m_lsrc[k]  = 2'(a + k);
			m_lmode[k] = 2'd0;
		end
		m_lsgn = a;
		if (m_msize == MS_B) begin
			for (int k = 1; k < 4; k++) m_lmode[k] = m_msigned ? 2'd1 : 2'd2;
		end else if (m_msize == MS_H) begin
			m_lsrc[0] = {a[1], 1'b0};
			m_lsrc[1] = {a[1], 1'b1};

			m_lsgn    = {a[1], 1'b1};

			for (int k = 2; k < 4; k++) m_lmode[k] = m_msigned ? 2'd1 : 2'd2;
		end
	end
	// format the selected source word
	function automatic logic [31:0] lfmt(input logic [31:0] w, input logic [3:0][1:0] src,
										 input logic [3:0][1:0] md, input logic [1:0] sgn);
		logic        sg;
		logic [31:0] v;
		sg = w[{sgn, 3'd7}];
		for (int k = 0; k < 4; k++)
		v[k*8+:8] = md[k] == 2'd0 ? w[{src[k], 3'd0}+:8] : md[k] == 2'd1 ? {8{sg}} : 8'h00;
		return v;
	endfunction
	logic [3:0][1:0] lsrc_p, lmode_p;
	always_comb
		for (int k = 0; k < 4; k++) begin
			lsrc_p[k]  = m_lsrc[k];
			lmode_p[k] = m_lmode[k];
		end
	// the source priority, decoded once: ITCM wins over an overlapping DTCM
	(* keep *)wire         lw_it = d_ls_it;
	(* keep *)wire         lw_dt = d_ls_dt && !d_ls_it;
	(* keep *)wire         lw_rs = !d_ls_it && !d_ls_dt;
	logic [31:0] load_word;

	assign load_word = (d_lw_it & {32{lw_it}}) | (d_lw_dt & {32{lw_dt}}) | (d_lw_rs & {32{lw_rs}});

	assign m_ldv     = lfmt(load_word, lsrc_p, lmode_p, m_lsgn);

	// ---------------------------------------------------------------- W
	logic w_wen, w_mflag, w_mq, w_wpc, w_restore, w_abort;
	logic [ 1:0] w_pct;
	logic [31:0] w_pc;

	logic [12:0] cpsr_q;  // the CPSR before E's last write (a data abort's SPSR)

	assign w_go = w_v && !stall;
	logic [31:0] w_val;  // the value W writes
	assign w_val = w_mulw ? mw_v : w_wd;

	logic [2:0] w_sidx;
	assign w_sidx = spsr_idx(cpsr[4:0]);
	assign w_rdr = w_v && w_exec && (w_wpc || w_abort);
	assign w_tgt = w_abort ? ((hivecs[0] ? 32'hFFFF0000 : 32'h0) + 32'h10) : w_wd;
	assign w_newt = w_abort ?
		1'b0 : (w_pct == PT_DATA0) ? w_wd[0] : (w_restore && w_sidx != 3'd7) ? spsr_r[5] : cpsr[5];

	// the CPSR W leaves: abort entry, LDM^ restore, T of a load into the PC, product flags
	logic w_cw;
	function automatic logic [31:0] wpsr(input logic [31:0] base);
		logic [31:0] c;
		c = base;
		if (w_abort) c = {cpsr_q[12:8], 19'h0, 1'b1, cpsr_q[6], 1'b0, M_ABT};
		else if (w_wpc) begin
			if (w_restore && w_sidx != 3'd7) c = spsr_r & psr_mask;
			c[5] = w_newt;
		end
		if (w_mflag) begin
			c[31] = mw_v[31];
			c[30] = mw_z;
		end
		if (w_mq && (mw_v[31] != mp_acc[31]) && (m_prod_s31 == mp_acc[31])) c[27] = 1'b1;
		return c;
	endfunction
	logic [31:0] w_cpsr_n;
	always_comb begin
		cf_oth = cpsr_s[12:9];
		if (w_cw && w_v) cf_oth = w_cpsr_n[31:28];
		else if (m_msr_ns && !m_psr_spsr) cf_oth = m_msr_v[31:28];

		else if (e_exec) cf_oth = e_cpsr_n[31:28];

	end
	assign cf_alu = !(w_cw && w_v) && !m_msr_ns && e_afl_ns;
	assign w_cw = w_v && w_exec && (w_abort || w_wpc || w_mflag || w_mq);
	assign w_cpsr_n = wpsr(cpsr);

	assign m_prod_s31 = mh_p[31];

	assign rf_we = (w_go && w_exec && (w_wen || w_abort)) ||
		(b_v && !rf_we_ns);  // (the base also while W is stalled)
	// fsel's W term: fsel is registered under !stall, where this is rf_we; leaving
	// stall out keeps d_ok out of D's operand selects (timing)
	assign rf_we_ns = w_v && w_exec && (w_wen || w_abort);
	assign rf_wa = !rf_we_ns ? b_a : w_abort ? 5'd28 : w_wa;
	// (a load into the PC that writes a register is an LDM's last word, the register its base)
	assign rf_wd = !rf_we_ns ? b_d : w_abort ? (w_pc + 32'd8) : w_val;

	// SPSR writes: W's abort entry, else E's exception entry or MSR. No writer meets a
	// stall: E's and M's uops are not let in behind a memory access (h_exc), and W's
	// abort ends the stall
	wire sp_w = w_v, sp_e = e_exec, sp_m = m_msr_ns;

	always_comb begin
		sp_we = 1'b0;
		sp_wa = sidx;
		sp_wd = psr13(cpsr);
		if (sp_w && w_exec && w_abort) begin
			sp_we = 1'b1;
			sp_wa = spsr_idx(M_ABT);
			sp_wd = cpsr_q;
		end else if (sp_e && eu.exc) begin
			sp_we = 1'b1;
			sp_wa = spsr_idx(eu.exc_mode);
			sp_wd = psr13(cpsr);
		end else if (sp_m && m_psr_spsr && spsr_ok) begin
			sp_we = 1'b1;
			sp_wa = sidx;
			sp_wd = psr13(spsr_r);
			if (m_msr_mask[3]) sp_wd[12:8] = m_res[31:27];
			if (m_msr_mask[0]) sp_wd[7:0] = m_res[7:0];
		end
	end

	// ---------------------------------------------------------------- sequential
	always_ff @(posedge clk) begin
		if (sp_we) begin
			spsr_m[sp_wa] <= sp_wd;
			sp_vld[sp_wa] <= 1'b1;
		end
		if (rst) begin
			fpc         <= {reset_pc0[31:1], 1'b0};
			fth         <= 1'b0;  // PC bit 0 is always 0, written as a constant so synthesis drops the loop
			f1_v        <= 1'b0;
			ep          <= 1'b0;
			i_one       <= 1'b0;
			q_n         <= 2'd0;
			q_rp        <= 1'b0;
			cpsr_s      <= psr13({24'h0, 8'hD3});
			mcl         <= mclass(5'h13);
			cpsr_q      <= psr13({24'h0, 8'hD3});
			halted      <= 1'b0;
			irq_r       <= 1'b0;
			fiq_r       <= 1'b0;
			ustep       <= 2'd0;
			bl_v        <= 1'b0;
			eu          <= '0;
			e_condition <= '0;
			m_v         <= 1'b0;
			m_pend      <= 1'b0;
			m_ans       <= 1'b0;
			w_v         <= 1'b0;

			b_v         <= 1'b0;
			kill_q      <= 1'b0;
			sp_vld      <= 8'h0;
		end else begin
			irq_r <= irq[0];
			fiq_r <= fiq[0];
			if (wake[0] || fiq[0]) halted <= 1'b0;
			if (e_live && eu.wfi) halted <= 1'b1;

			// ---- F / F2
			f1_v   <= fetch_en;
			f1_pcl <= {f_pc[1], 1'b0};
			f1_th  <= f_th;
			f1_ep  <= flush ? !ep : ep;
			if (flush || f_rew) ep <= !ep;
			if (!flush && f_rew) begin
				fpc <= {f1_pc[31:1], 1'b0};
				fth <= f1_th;
			end else begin
				fpc[31:1] <= fetch_en ? f_pc[31:1] + (f_th ? 31'd1 : 31'd2) : f_pc[31:1];
				fpc[0]    <= 1'b0;
				fth       <= f_th;
			end
			if (flush) i_one <= 1'b0;

			else if (f_rew) i_one <= !(1'b0);

			else if (f_take) i_one <= 1'b0;
			// the queue: D takes the head when it issues an instruction's last uop
			begin
				logic       pop;
				logic [1:0] rs;  // the ring slot the answer goes into (1 or 2)
				pop = ((have && !inject && !mf) || d_skip) && !stall;  // (not d_go: a flush clears the queue anyway)
				// the answer goes into the first free slot every clock, taken or not (one not
				// taken lies beyond the count and is overwritten), so that i_ok reaches only
				// q_n and no data register (timing)
				rs  = (q_n == 2'd1) ? (q_rp ? 2'd2 : 2'd1) : (q_rp ? 2'd1 : 2'd2);
				if (q_n == 2'd1 || q_n == 2'd2) begin  // behind the head: entry q_n's ring slot
					q_w[rs]    <= {fill_word[31:7], i_rdata[6], fill_word[5:2], i_rdata[1], fill_word[0]};
					q_th[rs]   <= f1_th;
					q_ab[rs]   <= i_abort;
					q_hw[rs]   <= a_hw;
					q_cls[rs]  <= a_cls;
					q_kind[rs] <= f1_th ? i_rtop[6:4] : TK_ARM;
					q_pa[rs]   <= f1_th && tx_pcalign;
				end
				if (pop && q_n >= 2'd2) begin  // the head takes entry 1 from the ring
					q_w[0]    <= tail_next;
					q_th[0]   <= q_th[q_rp ? 2 : 1];
					q_ab[0]   <= q_ab[q_rp ? 2 : 1];
					q_hw[0]   <= q_hw[q_rp ? 2 : 1];
					q_cls[0]  <= q_cls[q_rp ? 2 : 1];
					q_kind[0] <= q_kind[q_rp ? 2 : 1];
					q_pa[0]   <= q_pa[q_rp ? 2 : 1];
					q_rp      <= !q_rp;
				end else if (q_n == 2'd0 ||
							 pop) begin  // an empty queue, or its last entry leaves: the answer is the head
					q_w[0]    <= fill_word;
					q_th[0]   <= f1_th;
					q_ab[0]   <= i_abort;
					q_hw[0]   <= a_hw;
					q_cls[0]  <= a_cls;
					q_kind[0] <= f1_th ? i_rtop[6:4] : TK_ARM;
					q_pa[0]   <= f1_th && tx_pcalign;
				end
				// the count chooses the next PC ahead of decode's late pop
				if (q_n == 2'd0 || pop) q_hpc <= {q_n[1] ? link4_h[31:1] : f1_pc[31:1], 1'b0};

				q_n <= flush ? 2'd0 : q_n - {1'b0, pop} + {1'b0, f_take};
			end

			// ---- D
			// (bl_t is read only by a BL suffix, behind its prefix)
			if (h_v && c_kind == TK_BL1) bl_t <= c_tgt;

			if (flush) begin
				ustep <= 2'd0;
				bl_v  <= 1'b0;
			end else if (d_skip) begin
				if (!stall) ustep <= 2'd0;
			end else if (d_go) begin
				if (!inject) begin
					ustep <= more ? nstep : 2'd0;
					if (c_cls == C_BLK) rl_r <= blk_mg ? lowest16(rl_rest) : nrl_r;
					bl_v <= (c_kind == TK_BL1) && c_cls == C_TBR;

				end else bl_v <= 1'b0;
			end
			if (!stall) begin
				eu <= u;
				for (int c = 0; c < 15; c++) e_condition[c] <= u.cond == 4'(c);

				oh_a <= oh_a_vis;
				oh_b <= onehot(fsel(u.rb), u.b_imm || u.b_pc);
				oh_c <= oh_c_next;

				e_bw <= m_ld ? m_ldv : m_wd;  // (masked in E by oh_b[2])

				kconst <= u.b_imm ? u.imm : u.pcv;

				e_wd_sum <= result_is_sum(u.alu) && u.wsrc != WS_LINK && u.wsrc != WS_TWB;
				e_wd_sat <= u.alu == AL_QADD || u.alu == AL_QSUB;
				e_swap <= u.alu == AL_RSB || u.alu == AL_RSC || u.alu == AL_QADD || u.alu == AL_QSUB;
				e_inv <= u.alu == AL_SUB || u.alu == AL_CMP || u.alu == AL_SBC || u.alu == AL_RSB ||
					u.alu == AL_RSC || u.alu == AL_QSUB;
				a_imm <= u.b_imm && u.sh_type == SH_LSL && !u.sh_reg && u.sh_amt == 8'd0;
				e_shc <= d_shc;
				e_shc.keep <= d_keep_rsc;
				e_shc.rot <= d_rot;
				if (!u.sh_reg) e_shc.fasr <= e_fasr_n;
				e_shn <= u.sh_type == SH_LSL && !u.sh_reg && u.sh_amt == 8'd0;
				if (!d_go) eu.valid <= 1'b0;
			end
			if (m_rdr || w_rdr) eu.valid <= 1'b0;

			// ---- E
			if (e_live) begin
				case (eu.taddr)
					TA_NEXT: begin
						temp_base <= tb_n;
						temp_inc  <= 1'b1;
					end
					TA_BLOCK: begin
						temp_base <= tb_n;
						temp_inc  <= eu.blk_pu;
					end
					TA_ADDR: begin
						temp_base <= tb_n;
						temp_inc  <= 1'b0;
					end
					default: ;
				endcase

			end
			// read only by the instruction's second uop, always the next one in E
			if (eu.valid && eu.amt_save) begin
				temp_amt     <= e_c[7:0];
				temp_sh_type <= eu.sh_type;
			end
			// temp_wb is written without the stall (timing): a block transfer's first uop
			// writes it in each clock it holds E, and only its later uops read it
			begin
				if (m_twb) temp_wb <= m_wd;
			end

			if (!stall) cpsr_q <= cpsr_s;
			kill_q <= stall && (e_dreq || e_creq) && !m_rq;

			// ---- E -> M
			if (!stall) begin
				m_v        <= eu.valid && !m_rdr && !w_rdr;
				m_exec     <= e_exec;
				m_twb      <= e_exec && eu.taddr == TA_BLOCK;

				m_pc       <= eu.pc;

				m_wen      <= eu.wen;
				m_wa       <= eu.wa;
				m_lw       <= eu.lw;
				m_bwen     <= eu.bwen;
				m_bwa      <= eu.bwa;
				m_lbw      <= eu.lbw;

				m_ld       <= eu.mem == MO_LOAD || (eu.mem == MO_CP && !eu.msigned);
				m_ldbh     <= eu.ldbh;
				m_mem      <= eu.mem != MO_NONE;
				m_cp       <= eu.mem == MO_CP;
				m_mulw     <= eu.mulw;
				m_mulhi    <= eu.mulhi;
				m_mflag    <= eu.mflag;
				m_mq       <= eu.mq;
				m_wpc      <= eu.wpc;
				m_pct      <= eu.pct;
				m_restore  <= eu.restore;
				m_msr      <= eu.msr;
				m_psr_spsr <= eu.psr_spsr;
				m_msr_mask <= eu.msr_mask;
				m_rdalu    <= eu.rdr == RD_ALU && !eu.rdx;
				m_msize    <= eu.msize;
				m_msigned  <= eu.msigned;
				m_alo      <= eu.norot ? 2'b00 : (eu.msize == MS_H) ? {maddr[1], 1'b0} : maddr[1:0];
				m_res      <= res_m;
				m_wd       <= m_wd_next;

				m_da       <= maddr;
				m_seq      <= eu.mseq;
				m_cnt      <= eu.mcnt;
				// a decode bubble cannot replace a pending SWP operand
				if (eu.valid && eu.mem != MO_NONE) m_dwd <= e_wdata;
				m_dwe  <= eu.mem == MO_STORE;
				m_dbe  <= e_be;

				m_cwe  <= eu.msigned;
				m_cop  <= eu.cp_op;
				m_ans  <= e_dreq || e_creq;
				m_pend <= 1'b0;
			end else begin
				// M waits: a refused answer leaves it pending; it is sent again (m_rq)
				if (m_ans && !d_ok) m_pend <= 1'b1;
				m_ans <= m_rq;
			end
			if (w_rdr) m_v <= 1'b0;
			// the CPSR's writer is chosen without stall, which gates it last (timing)
			if (!stall) begin

				if (w_cw && w_v) cpsr_s <= psr13(w_cpsr_n);
				else if (m_msr_ns && !m_psr_spsr) cpsr_s <= psr13(m_msr_v);
				else if (e_exec) cpsr_s <= psr13(e_cpsr_n);
				if (w_cw && w_v) mcl <= mclass(w_cpsr_n[4:0]);

				else if (m_msr_ns && !m_psr_spsr) mcl <= mclass(m_msr_v[4:0]);

				else if (e_exec) mcl <= mclass(e_cpsr_n[4:0]);
				// the ALU's flags take the last select, the other writers' (or the held flags)
				// a kept node beside it (timing)
				cpsr_s[12:9] <= cf_alu ? e_nzcv : cf_oth;
			end

			// ---- M -> W
			if (!stall) begin
				w_v       <= m_v && !w_rdr;
				w_exec    <= m_exec;

				w_pc      <= m_pc;

				w_wen     <= m_wen;
				w_wa      <= m_wa;

				w_mulw    <= m_mulw;
				w_mulhi   <= m_mulhi;
				w_mflag   <= m_mflag;
				w_mq      <= m_mq;
				w_wpc     <= m_wpc;
				w_pct     <= m_pct;
				w_restore <= m_restore;
				w_abort   <= m_abort;
				w_wd      <= m_ld ? m_ldv : m_wd;

			end
			if (w_rdr) w_v <= 1'b0;
			// the product's high word for the hi uop, a clock behind
			if (w_go && w_mulw && !w_mulhi) begin

				mzl_q <= mh_s[31:0] == 32'h0;
			end

			// ---- W
			begin
				if (!rf_we_ns || (w_go && rf_wa == b_a)) b_v <= 1'b0;

				if (!stall && m_v && m_exec && m_bwen && !w_rdr) begin

					b_v <= 1'b1;
					b_d <= m_wd;

				end
				// the number may load early (timing): it is not read unless a base waits.
				// b_d keeps the stall: E's operand may still be reading it
				if (m_v && m_exec && m_bwen && !w_rdr) begin
					b_a <= m_bwa;
					b_l <= m_lbw;
				end

			end
			if (!stall) begin

				wq_d <= rf_wd;
			end
		end
	end

endmodule
