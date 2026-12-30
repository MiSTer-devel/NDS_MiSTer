// The DS's ARM7TDMI (ARMv4T), laid out as the real core: F, D and E shift
// together, every instruction executes in E, and E reads its operands itself.
// One ARM7 cycle is two clocks (ph 0, 1):
//   ph 0: the register file (one MLAB, asynchronous read) gives Rm or a
//         store's data, rotated into sho
//   ph 1: it gives Rn; the adder writes the registers, flags, pc_f or addr
// So there are no operand registers and no bypass. r15 is pc_f, E's PC + 8 (+ 4
// in Thumb). Nothing leaves E until the word behind it has been fetched. Register
// file index 15 is spare: it holds PC + 12 (the real r15 after E's first cycle)
// or a SWP's loaded word.
//
// Ports: a request is answered (data, ok) at the next clock edge, and ok = 0
// asks for it again. i_kind says how a fetch follows the one before. While the
// port holds i_wait, a longer instruction's other cycles wait for the fetch: code
// and data share the DS's one bus. An accepted store of 0x80 to HALTCNT
// (0x04000301) halts the core until wake or fiq.
module arm7_ds import arm_pkg::*;  (
	input  logic        clk,
	input  logic        rst,
	input  logic        run,
	input  logic        irq,
	input  logic        fiq,
	input  logic        wake,
	output logic        i_req,
	output logic [31:0] i_addr,
	input  logic [31:0] i_rdata,
	input  logic        i_ok,
	output logic        i_hs,  // halfword select (pc_f[1]) for i_rhw
  input  logic [15:0] i_rhw,  // i_hs ? i_rdata[31:16] : i_rdata[15:0], selected in the port
	output logic  [1:0] i_kind,  // FK_*
	output logic        i_half,  // Thumb: the fetch is a halfword
	input  logic        i_wait,  // this fetch is not answered yet, and nothing else may start before
	output logic        lost,  // the cycle before only waited for an answer
  output logic d_req,
	output logic        d_we,
	output logic  [3:0] d_be,
	output logic [31:0] d_addr,
	output logic [31:0] d_wdata,
	output logic        d_lock,  // a SWP's load or store
	output logic        d_next,  // a later word of an LDM or STM
	output logic        d_more,  // a word of one that has another behind it
	output logic  [4:0] d_cnt,   // the words of the whole one
	input  logic [31:0] d_rdata,
	input  logic        d_ok
);
	localparam logic [31:0] reset_pc = 32'd32772;

  // Thumb branch kinds and E's instruction kinds
  localparam logic [2:0] TK_ARM = 3'd0, TK_B = 3'd1, TK_BL1 = 3'd2, TK_BL2 = 3'd3;
  localparam logic [3:0] K_DP = 4'd0, K_MRS = 4'd1, K_MSR = 4'd2, K_MUL = 4'd3, K_MULL = 4'd4, K_SWP = 4'd5, K_HW = 4'd6, K_BX = 4'd7, K_SDT = 4'd8, K_BLK = 4'd9, K_B = 4'd10, K_SWI = 4'd11, K_UND = 4'd12, K_TB = 4'd14, K_TBL = 4'd15;
  // E's steps: 0 is every instruction's first cycle, LAST the last of a longer
  // one, REFILL follows a load into r15
  localparam logic [2:0] ES_0 = 3'd0, ES_MEM = 3'd1, ES_LAST = 3'd2, ES_REFILL = 3'd3, ES_BLK0 = 3'd4,
						 ES_WAIT = 3'd5, ES_LO = 3'd6, ES_SWPW = 3'd7;

  // ---------------------------------------------------------------- state
  (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] rf [0:31];   // physical registers (arm_pkg::phys_reg)
  localparam string SP_STYLE = "MLAB, no_rw_check";
  (* ramstyle = SP_STYLE *) logic [12:0] spsr [0:4];  // {N Z C V Q, I F T, mode}; not reset
  logic [31:1] pc_f;
  logic [12:0] cpsr;  // {N Z C V Q, I F T, mode}
  logic        ph;
  logic        halted;
  logic        d_v, e_v;
  logic [31:0] d_ins, ins;  // ARM encoding (Thumb expanded; a Thumb branch has its offset in [21:0])
  logic [2:0]  d_tk;
  logic        tk0;  // E's kind is K_TBL: 0 = BL prefix, 1 = suffix
  logic        d_pcal, tpcal;
  logic [3:0]  k;
  logic        e_mem, e_blk, e_mul, e_mull, e_swp, e_sr, e_rs0, b_usr;
  logic        e_irot;  // rotated immediate; registered with k for timing
  logic [2:0]  es;
  logic [31:0] sho;
  logic        shc;
  logic [31:0] opc;
  logic [31:0] addr;
  logic [15:0] rl;  // block: registers left
  logic        first;
  logic [1:0]  wcnt;  // multiply wait cycles left
  logic        mc;
  logic [63:0] prod_q;
  logic [31:0] rf_wd;
  logic        z_en, z_lo, zq;  // Z is set a clock after the result (from both words of a long multiply)
  logic        x, x_f;

  wire  [4:0]  mode = cpsr[4:0];
  wire         tbit = cpsr[5];
  wire  [3:0]  nzcv = cpsr[12:9];
  wire  [2:0]  sidx = spsr_idx(mode);
  wire         has_spsr = (sidx != 3'd7);
  wire  [12:0] spsr_m = spsr[has_spsr ? sidx : 3'd0];
  wire  [31:0] r15 = {pc_f, 1'b0};
  wire         z_d = rf_wd == 32'h0 && zq;
  wire         z_now = z_en ? z_d : cpsr[11];  // (an MRS may read it in the very clock Z lands)

  function automatic logic [31:0] psr32(input logic [12:0] p);
	return {p[12:8], 19'h0, p[7:0]};
  endfunction

  // ---------------------------------------------------------------- Thumb
  logic [31:0] f_arm, f_boff;
  logic [2:0]  f_kind;
  logic        f_pcal;
  assign i_hs = pc_f[1];

  // The fetched halfword is also an ARM instruction's low half: in ARM state
  // pc_f[1] is always 0.
  wire [31:0] a_ins = {i_rdata[31:16], i_rhw};

  arm_thumb u_thumb (.hw(i_rhw), .v5(1'b0), .arm(f_arm),
					 .kind(f_kind), .boff(f_boff), .pcalign(f_pcal));

  // ---------------------------------------------------------------- decode
  function automatic logic [3:0] kdec(input logic [31:0] ins, input logic [2:0] tk);
	logic [3:0] k;
	k = K_UND;
	if (tk != TK_ARM) k = (tk == TK_B) ? K_TB : (tk == TK_BL1 || tk == TK_BL2) ? K_TBL : K_UND;
	// (cond 4'hF has no class of its own: cond_pass fails it, so E does nothing)
	else case (ins[27:25])
	  3'b000: begin
		if (ins[7] && ins[4]) begin
		  if (ins[6:5] == 2'b00) begin
			if (ins[24:22] == 3'b000)                            k = K_MUL;
			else if (ins[24:23] == 2'b01)                        k = K_MULL;
			else if (ins[24:23] == 2'b10 && ins[21:20] == 2'b00) k = K_SWP;
			else                                                 k = K_UND;
		  end else if (!ins[20] && ins[6]) k = K_UND;           // LDRD/STRD: ARMv5
		  else                             k = K_HW;
		end else if (ins[24:23] == 2'b10 && !ins[20]) begin
		  if (ins[7:4] == 4'b0000)                             k = ins[21] ? K_MSR : K_MRS;
		  else if (ins[7:4] == 4'b0001 && ins[22:21] == 2'b01) k = K_BX;
		  else                                                 k = K_UND;
		end else k = K_DP;
	  end
	  3'b001: k = (ins[24:23] == 2'b10 && !ins[20]) ? (ins[21] ? K_MSR : K_UND) : K_DP;
	  3'b010: k = K_SDT;
	  3'b011: k = ins[4] ? K_UND : K_SDT;
	  3'b100: k = K_BLK;
	  3'b101: k = K_B;
	  3'b110: k = K_UND;
	  default: k = ins[24] ? K_SWI : K_UND;
	endcase
	return k;
  endfunction
  wire [3:0] dk = kdec(d_ins, d_tk);

  wire [3:0] rn = ins[19:16], rd = ins[15:12], rm = ins[3:0];
  wire       is_load = ins[20];
  wire       e_ok    = cond_pass(ins[31:28], nzcv);  // condition, tested in E's first cycle only
  wire       e_bimm  = k == K_B || k == K_TB || (k == K_TBL && !tk0);
  wire       alu_wr  = (ins[24:23] != 2'b10);                   // not TST TEQ CMP CMN

  // block transfer
  wire        bempty = ins[15:0] == 16'h0;  // ARMv4: an empty list transfers r15 and moves the base by 0x40
  wire [15:0] blist = {ins[15] || bempty, ins[14:0]};
  logic [4:0] bcnt;
  always_comb begin
	bcnt = 5'd0;
	for (int i = 0; i < 16; i++) bcnt = bcnt + {4'h0, blist[i]};
	if (bempty) bcnt = 5'd16;
  end
  function automatic logic [3:0] lowest(input logic [15:0] x);
	for (int i = 0; i < 16; i++) if (x[i]) return 4'(i);
	return 4'd0;
  endfunction
  logic [3:0]  br;
  wire  [15:0] rl_n = rl & ~(16'h1 << br);
  wire  [15:0] rl_d = es == ES_0 ? blist : rl_n;
  wire  [4:0]  bmode = (b_usr && es == ES_MEM) ? M_USR : mode;  // S bit: user bank (not LDM with r15)

  // ---------------------------------------------------------------- the register file's one read
  // ph 0: Rm or a store's data; Rs before a shift or multiply (Rm is then ph 1's)
  // ph 1: Rn or an accumulator, chosen in ph 0
  logic [3:0]  r1_d;
  logic [4:0]  ra1_q;

  always_comb begin
	r1_d = rn;
	if (k == K_TBL) r1_d = 4'd14;
	if ((e_mul || e_mull) && es == ES_0) r1_d = rm;
	else if (e_mul) r1_d = rd;  // MUL: Rd is [19:16], the accumulator [15:12]
	else if (e_mull && es != ES_LAST) r1_d = rd;
  end
  always_ff @(posedge clk) ra1_q <= phys_reg(r1_d, mode);
  // ph 0's register number: registered when the instruction enters E (a mode
  // change flushes D, so the mode is already E's). ra_x is Rs or a store's data
  // register, never both; ra_br the block's next register. rs_q, br_q and rd_q
  // are a registered one-hot choice (none: Rm), so es is not decoded in front of
  // the register file.
  logic [4:0]  ra_rm, ra_x, ra_br;
  logic        rs_q, br_q, rd_q;
  wire  [4:0]  ra0 = ({5{rs_q || rd_q}} & ra_x) | ({5{br_q}} & ra_br) | ({5{!rs_q && !br_q && !rd_q}} & ra_rm);

  wire [31:0] rq = rf[ph ? ra1_q : ra0];

  // ---------------------------------------------------------------- rotator (ph 0)
  logic [31:0] immv;
  logic        s_imm, s_pass;
  // The rotator's controls, registered with the instruction for timing. iv_q is
  // the immediate's source, one-hot: 0 rotated imm8, 1 imm12, 2 halfword imm8,
  // 3 block count, 4 B offset, 5 Thumb branch offset, 6 PSR.
  logic        s_imm_q, s_pass_q;
  logic [6:0]  iv_q;
  function automatic logic [8:0] kctl(input logic [3:0] kk, input logic [31:0] ii);  // {s_imm, s_pass, iv}
	logic si, sp; logic [6:0] iv;
	si = 1'b0; sp = 1'b0; iv = 7'd0;
	case (kk)
	  K_DP, K_MSR: if (ii[25]) begin si = 1'b1; iv[0] = 1'b1; end else if (kk == K_MSR) sp = 1'b1;
	  K_SDT: if (!ii[25]) begin si = 1'b1; sp = 1'b1; iv[1] = 1'b1; end
	  K_HW: begin sp = 1'b1; if (ii[22]) begin si = 1'b1; iv[2] = 1'b1; end end
	  K_BLK: begin si = 1'b1; sp = 1'b1; iv[3] = 1'b1; end
	  K_B: begin si = 1'b1; sp = 1'b1; iv[4] = 1'b1; end
	  K_TB, K_TBL: begin si = 1'b1; sp = 1'b1; iv[5] = 1'b1; end
	  K_MRS: begin si = 1'b1; sp = 1'b1; iv[6] = 1'b1; end
	  K_SWP: begin si = 1'b1; sp = 1'b1; end
	  K_BX, K_MUL, K_MULL: sp = 1'b1;
	  default: ;
	endcase
	return {si, sp, iv};
  endfunction
  always_comb begin
	s_imm = s_imm_q; s_pass = s_pass_q;
	immv = ({32{iv_q[0]}} & {24'h0, ins[7:0]}) | ({32{iv_q[1]}} & {20'h0, ins[11:0]}) |
		   ({32{iv_q[2]}} & {24'h0, ins[11:8], ins[3:0]}) | ({32{iv_q[3]}} & {25'h0, bcnt, 2'b00}) |
		   ({32{iv_q[4]}} & {{6{ins[23]}}, ins[23:0], 2'b00}) | ({32{iv_q[5]}} & {{9{ins[21]}}, ins[21:0], 1'b0}) |
		   ({32{iv_q[6]}} & (ins[22] ? (has_spsr ? psr32(spsr_m) : 32'h0) : psr32({cpsr[12], z_now, cpsr[10:0]})));
  end

  wire        i_rot = e_irot;  // (K_DP or K_MSR) && ins[25]
  wire [31:0] shv = s_imm ? immv : (es == ES_0 && rm == 4'hF) ? r15 : rq;
  wire [1:0]  sht = s_pass ? 2'b00 : i_rot ? 2'b11 : ins[6:5];
  wire [7:0]  shn = s_pass ? 8'd0 : i_rot ? {3'b000, ins[11:8], 1'b0} : e_sr ? opc[7:0] : {3'b000, ins[11:7]};
  wire        shr = s_pass || i_rot || e_sr;  // not the immediate-shift encodings, where #0 means #32 or RRX
  // A load's last cycle, set up while its word arrives: rotation in bytes, the
  // bytes above the lowest that are kept, and the sign that fills the others
  logic        ldl;  // the last cycle of a single-register load or of a SWP
  logic [1:0]  rla;
  logic [3:1]  kb;
  logic        lsn;
  wire  [3:0]  kb0 = {kb, 1'b1};  // the lowest byte always stays
  logic [31:0] sho_u;
  logic        shc_u;
  always_comb begin
	// One right rotator: LSL n is ROR (32 - n) keeping the high bits; LSR and ASR
	// n are ROR n keeping the low bits (ASR fills with the sign).
	logic [4:0]  rot;
	logic [31:0] rv, rv_before_last, keep;
	logic        big, zero, fill, rrx;
	zero = (shn == 8'd0);
	big  = (shn >= 8'd32) || (!shr && zero && (sht == 2'b01 || sht == 2'b10));  // #0 = #32
	rrx  = sht == 2'b11 && !shr && zero;  // RRX: ROR 1 with the carry in at the top
	rot  = rrx ? 5'd1 : (sht == 2'b00) ? 5'd0 - shn[4:0] : shn[4:0];
	rot[4:3] = rot[4:3] | rla;  // 0 except in a load's last cycle, which shifts by 0
	rv   = shv;
	if (rot[4]) rv = {rv[15:0], rv[31:16]};
	if (rot[3]) rv = {rv[7:0],  rv[31:8]};
	if (rot[2]) rv = {rv[3:0],  rv[31:4]};
	if (rot[1]) rv = {rv[1:0],  rv[31:2]};
	rv_before_last = rv;
	if (rot[0]) rv = {rv[0], rv[31:1]};
	fill = (sht == 2'b10) && shv[31];
	fill = fill || lsn;
	// every case but RRX is the rotation, its kept bits and the fill: ROR keeps
	// all, a shift of 32 or more none
	for (int i = 0; i < 32; i++)
	  keep[i] = ((sht == 2'b11) || (!big && ((sht == 2'b00) ? 5'(i) >= shn[4:0] : 5'(31 - i) >= shn[4:0]))) && kb0[i / 8];
	// In either direction the mask boundary within an eight-bit group
	// is -rot[2:0]. Between the sampled bits, select the next sample
	// when that boundary has been crossed. Combine this with the last
	// one-bit rotation and keep the top sample for the end of the mask.
	for (int i = 0; i < 32; i++) begin
	  int low_bit, high_bit;
	  logic keep_before, keep_after;
	  low_bit = i - i % 8;
	  high_bit = low_bit == 24 ? 31 : low_bit + 8;
	  if (i == low_bit || i == 31) begin
		keep_before = keep[i];
		keep_after = keep[i];
	  end else begin
		keep_before = {rot[2:1], 1'b0} >= 3'(8 - i % 8) ? keep[high_bit] : keep[low_bit];
		keep_after = {rot[2:1], 1'b1} >= 3'(8 - i % 8) ? keep[high_bit] : keep[low_bit];
	  end
	  sho_u[i] = rot[0] ? (keep_after ? rv_before_last[(i + 1) % 32] : fill)
						: (keep_before ? rv_before_last[i] : fill);
	end
	if (rrx) sho_u[31] = nzcv[1];
	shc_u = nzcv[1];
	// a rotated immediate's carry is bit 31 of the result, unless the rotation is 0
	if (i_rot) shc_u = (ins[11:8] == 4'h0) ? nzcv[1] : rv[31];

	else if (sht == 2'b11) begin  // ROR, RRX
	  if (rrx) shc_u = shv[0];
	  else if (!zero) shc_u = rv[31];
	end else if (!(zero && !big)) if (big) begin
	  shc_u = (shn == 8'd32 || (!shr && zero)) ? ((sht == 2'b00) ? shv[0] : shv[31])
											   : ((sht == 2'b10) && shv[31]);
	end else shc_u = (sht == 2'b00) ? rv[0] : rv[31];
  end
  // sho also holds a multiply's or block's operand, and a store's offset for the
  // base write, through E's later cycles
  wire sho_en = es == ES_0 ? !ph || e_mul || e_mull : !ph && es == ES_LAST && (e_sr || e_swp || e_mem);
  always_ff @(posedge clk) if (sho_en) begin sho <= sho_u; shc <= shc_u; end

  // ---------------------------------------------------------------- the adder (ph 1)
  logic [31:0] a, b, alu;
  logic [32:0] s33;
  logic        inva, invb, cin, arith, a_pc, a_zero, alu_c, alu_v;
  logic [2:0]  lop;
  logic [1:0]  fsel;  // what an adder cell forms: 0 a + b, 1 a & b, 2 a | b, 3 a ^ b
  logic [31:0] adp, adq;  // its two inputs
  wire         ld1 = ldl;  // b alone: a load's rotated word
  wire  [31:0] sum = s33[31:0];
  always_comb begin
	a_pc   = e_bimm || (es == ES_0 && rn == 4'hF && k != K_TBL);
	a_zero = k == K_MRS || k == K_BX || ((e_mul || e_mull) && !ins[21]);
	a_zero = a_zero || (k == K_DP && ins[24:23] == 2'b11 && ins[21]) || ld1;  // MOV, MVN: 0 + b
	a = a_zero ? 32'h0 : a_pc ? r15 : rq;
	if (tpcal) a[1] = 1'b0;
	b = (e_mul || e_mull) ? prod_q[31:0] : sho;
	inva = 1'b0; invb = 1'b0; cin = 1'b0; arith = 1'b0;
	case (k)
	  K_DP: case (ins[24:21])
		4'h2, 4'hA: begin invb = 1'b1; cin = 1'b1; arith = 1'b1; end      // SUB CMP
		4'h3:       begin inva = 1'b1; cin = 1'b1; arith = 1'b1; end      // RSB
		4'h4, 4'hB: arith = 1'b1;                                         // ADD CMN
		4'h5:       begin cin = nzcv[1]; arith = 1'b1; end                // ADC
		4'h6:       begin invb = 1'b1; cin = nzcv[1]; arith = 1'b1; end   // SBC
		4'h7:       begin inva = 1'b1; cin = nzcv[1]; arith = 1'b1; end   // RSC
		default: ;
	  endcase
	  K_SDT, K_HW, K_BLK: begin invb = !ins[23] && !ld1; cin = !ins[23] && !ld1; end
	  K_MULL: cin = es == ES_LAST && mc;
	  default: ;
	endcase
	// the logic operations are done in the adder cells, with the other input 0
	fsel = 2'd0;
	if (k == K_DP) begin
	  case (ins[24:21])
		4'h0, 4'h8, 4'hE: fsel = 2'd1;                                   // AND TST BIC
		4'hC: fsel = 2'd2;                                               // ORR
		4'h1, 4'h9: fsel = 2'd3;                                         // EOR TEQ
		default: ;
	  endcase
	  if (ins[24:22] == 3'b111) invb = 1'b1;                             // BIC MVN
	end
	adp = b ^ {32{invb}};
	adq = a ^ {32{inva}};
	begin
	  adp = fsel == 2'd0 ? adp : fsel == 2'd1 ? a & adp : fsel == 2'd2 ? a | adp : a ^ adp;
	  adq = fsel == 2'd0 ? adq : 32'h0;
	end
	s33 = {1'b0, adq} + {1'b0, adp} + {32'h0, cin};
	alu_c = arith ? s33[32] : shc;
	alu_v = ((a[31] ^ inva) == (b[31] ^ invb)) && (sum[31] != (a[31] ^ inva));
	lop = 3'd0;
	if (k == K_DP) case (ins[24:21])
	  4'h0, 4'h8: lop = 3'd1;
	  4'h1, 4'h9: lop = 3'd2;
	  4'hC: lop = 3'd3;
	  4'hD: lop = 3'd4;

	  4'hE: lop = 3'd5;

	  4'hF: lop = 3'd6;
	  default: ;
	endcase
	alu = lop[2] ? (lop[1] ? (lop[0] ? sum : ~sho) : (lop[0] ? a & ~sho : sho))
				 : (lop[1] ? (lop[0] ? a | sho : a ^ sho) : (lop[0] ? a & sho : sum));
	alu = sum;
  end

  // ---------------------------------------------------------------- multiplier (DSP)
  // one signed 33-bit multiplier: an operand's top bit is its sign only for
  // SMULL/SMLAL
  wire         mul_s = e_mull && ins[22];
  wire signed [32:0] mul_a = {mul_s && sho[31], sho}, mul_b = {mul_s && opc[31], opc};

	// The operands hold for all of E, so each result word is added up in the step
	// that uses it, in its ph 0: product = {hh, ll} + mid * 2^16
	logic signed [16:0] ah, bh;
	logic        [31:0] ll;
	logic signed [33:0] hh, hl, lh;
	logic signed [34:0] mid;
	logic        [31:0] pa, pb;
	logic        [32:0] ps;
	logic               hi, pc;  // the high word's step; the low word's carry
	assign ah  = mul_a[32:16];
	assign bh  = mul_b[32:16];
	assign ll  = mul_a[15:0] * mul_b[15:0];
	assign hh  = ah * bh;
	assign hl  = ah * $signed({1'b0, mul_b[15:0]});
	assign lh  = $signed({1'b0, mul_a[15:0]}) * bh;
	assign mid = {hl[33], hl} + {lh[33], lh};
	assign hi  = e_mull && es == ES_LAST;
	assign pa  = hi ? hh[31:0] : ll;

	assign pb  = hi ? {{13{mid[34]}}, mid[34:16]} : {mid[15:0], 16'd0};

	assign ps  = {1'b0, pa} + {1'b0, pb} + 33'(hi && pc);
	always_ff @(posedge clk) begin
	  prod_q <= {32'd0, ps[31:0]};

	  if (!hi) pc <= ps[32];  // (the last step may wait for its fetch)

	end

  always_ff @(posedge clk) if (!ph && es == ES_0) opc <= rq;
  // Rs is in opc from E's first ph 0. UMULL/UMLAL end early on zeros only.
  wire         m_ones = !(e_mull && !ins[22]);
  wire [2:0]   mterm = (opc[31:8] == 24'h0 || (m_ones && opc[31:8] == 24'hFFFFFF)) ? 3'd1 :
					   (opc[31:16] == 16'h0 || (m_ones && opc[31:16] == 16'hFFFF)) ? 3'd2 :
					   (opc[31:24] == 8'h0 || (m_ones && opc[31:24] == 8'hFF)) ? 3'd3 : 3'd4;
  // wait cycles: m - 1, one more to accumulate
  wire [2:0]   mwait = mterm - 3'd1 + {2'b00, ins[21]};

  // ---------------------------------------------------------------- loads and stores
  logic [1:0]  msz;
  logic        msg;
  always_comb begin
	// From the instruction's bits, not k: only SDT, HW, SWP and BLK reach a
	// data cycle
	if (ins[27])                           msz = MS_W;  // BLK
	else if (ins[26] || ins[6:5] == 2'b00) msz = ins[22] ? MS_B : MS_W;  // SDT, SWP

	else                                   msz = (ins[6:5] == 2'b10) ? MS_B : MS_H;  // halfword transfers

	msg = !ins[27] && !ins[26] && ins[6];
  end

  wire e_ldst = es == ES_MEM || es == ES_SWPW;  // a data cycle: asked in ph 0, answered in ph 1
  // rst: the port may leave reset before its boot ROM is loaded
  assign i_req  = ph == 1'b0 && run && !halted && !x && !rst;
  assign i_addr = {pc_f[31:2], 2'b00};
  assign i_half = tbit;
  // A fetch asked for the first time follows the last one directly (S cycle), or a branch, data or an internal
  // cycle came between (N cycle). MSR's two repeated fetches (FK_AGAIN) are ours, not the chip's.
  logic        f_new, f_brk, f_again;
  logic        f_gap;  // E has gone on without a new fetch
  assign i_kind = !f_new ? FK_REPEAT : f_again ? FK_AGAIN : f_brk ? FK_FIRST : FK_NEXT;
  // run low (a DMA holds the ARM7) stops the core between cycles: a cycle begun
  // in ph 0 finishes in ph 1, and no data access starts while run is low.
  // Otherwise an access asked in ph 0 as run fell would be asked again every
  // clock without committing, and a repeated store would keep the SRAM from the
  // DMA for ever.
  wire        go_c    = run || ph;
  assign d_req  = ph == 1'b0 && run && e_v && e_ldst;

  assign d_we   = es == ES_SWPW || (es == ES_MEM && !is_load && !e_swp);
  assign d_addr = e_blk ? {addr[31:2], 2'b00} : addr;
  assign d_lock = e_swp;
  assign d_next = e_blk && !first;
  assign d_more = e_blk && rl_n != 16'h0;
  assign d_cnt  = bcnt;
  always_comb begin
	d_be = 4'hF;
	d_wdata = rq;
	if (!e_blk) case (msz)
	  MS_B: begin d_be = 4'b0001 << addr[1:0]; d_wdata = {4{rq[7:0]}}; end
	  MS_H: begin d_be = addr[1] ? 4'b1100 : 4'b0011; d_wdata = {2{rq[15:0]}}; end
	  default: ;
	endcase
  end

  // ---------------------------------------------------------------- E's control (the end of ph 1)
  wire        pe      = ph && go_c && !halted;  // the phase everything commits in
  wire        e_pass  = e_v && es == ES_0 && e_ok;
  wire        e_end   = e_v && (es != ES_0 || e_ok);  // E's last cycle did not fail its condition
  wire        e_long  = e_mem || e_blk || e_mul || e_mull || e_swp || e_sr;
  wire        e_ldpc  = e_mem && is_load && rd == 4'hF;  // LDR into r15: one more cycle before the refill
  wire        e_busy  = e_v && (es == ES_0 ? e_ok && e_long : es == ES_LAST ? e_ldpc : es != ES_REFILL);
  wire        adv     = pe && !x && !e_busy && i_ok;  // E's last cycle ends and the pipeline moves
  wire        e_hold  = es == ES_0 && i_wait;
  wire        step    = pe && !x && e_busy && !e_hold;  // or one of E's earlier cycles does
  always_ff @(posedge clk) lost <= !rst && pe && !x && (e_hold && e_busy || !e_busy && !i_ok || e_v && e_ldst && !d_ok);

  wire        dp_pc   = e_end && k == K_DP && rd == 4'hF && alu_wr;  // MOV pc, ADD pc, ...: a branch
  // MOVS pc, ... and "TSTP": CPSR <= SPSR
  wire        psr_rt  = e_end && k == K_DP && rd == 4'hF && ins[20] && has_spsr;
  // MSR and "TSTP" refetch what follows
  wire        msr     = (e_pass && k == K_MSR) || (e_end && k == K_DP && rd == 4'hF && ins[20] && !alu_wr);
  wire        brt     = dp_pc || (e_pass && (k == K_B || k == K_TB || k == K_BX || (k == K_TBL && tk0)));
  wire        exc     = e_pass && (k == K_SWI || k == K_UND);
  wire        irq_f   = fiq && !cpsr[6];
  wire        irq_take = irq_f || (irq && !cpsr[7]);
  wire        link    = e_pass && ((k == K_B && ins[24]) || (k == K_TBL && tk0));
  // the loaded word is the target
  wire        ld_pc_a = es == ES_MEM && d_ok && (e_ldpc || (e_blk && is_load && br == 4'hF));
  wire        ld_pc_w = e_blk || (msz == MS_W && addr[1:0] == 2'd0);  // an aligned word
  wire        w_t15   = es == ES_0 && (e_sr || ((e_mem || e_blk) && !is_load));  // PC + 12 to index 15

  // ra0's select for the next clock. A step keeps the instruction and leaves
  // ES_0; an advance returns es to ES_0, with the new instruction if D moves to E.
  wire         dte      = adv && !exc && !irq_take && !brt && !msr;  // D moves to E at this edge
  wire         e_rs0_d  = dk == K_MUL || dk == K_MULL || (dk == K_DP && !d_ins[25] && d_ins[4]);
  wire         es_mem_n = (es == ES_0 && !e_sr && !e_mul && !e_mull && !(e_blk && ins[24] == ins[23])) ||
						  es == ES_BLK0 || (es == ES_MEM && (!d_ok || (e_blk && rl_n != 16'h0)));
  always_ff @(posedge clk)
	if (rst) begin rs_q <= e_rs0; br_q <= 1'b0; rd_q <= 1'b0; end  // es goes to ES_0
	else if (step) begin
	  rs_q <= 1'b0; br_q <= es_mem_n && !is_load && e_blk;
	  rd_q <= e_mem || (e_swp && es == ES_SWPW && d_ok);
	end else if (adv) begin
	  rs_q <= dte ? e_rs0_d : e_rs0; br_q <= 1'b0; rd_q <= 1'b0;
	end

  // The fetch adder: the next fetch, the instruction after E (a link, or where
  // an interrupt or MSR continues) and an interrupt's LR. A plain interrupt
  // leaves pc_f where it found it (x_nb) and the entry adds the difference.
  logic       x_nb;
  wire        pa_back = link || exc || msr;
  // It also steps a block's address: there, past E's first cycle with E busy and
  // no entry, nothing else needs the sum (pa_ad)
  wire        pa_ad   = !x && e_v && es != ES_0 && (es == ES_LAST ? e_ldpc : es != ES_REFILL);

  wire [31:1] pas     = (pa_ad ? addr[31:1] : pc_f) +

						((pa_ad || (x && !x_nb)) ? 31'd2 : x ? {30'd0, tbit} :

						  pa_back ? (tbit ? 31'h7FFF_FFFF : 31'h7FFF_FFFE) : (tbit ? 31'd1 : 31'd2));
  wire        w_pa    = link || exc || x || w_t15;

  // what the register file gets and what a branch loads
  wire         ld_w   = es == ES_MEM && (is_load || e_swp);

  wire [31:0] w3      = ld_w ? d_rdata : sum;
  wire [31:0] wd_x    = (w_pa ? {pas, (k == K_TBL) && !x} : w3);
  wire [31:0] wd_d    = wd_x;

  wire        new_t   = (ld_pc_a ? (e_blk && ins[22] && has_spsr) : psr_rt) ? spsr_m[5] : (k == K_BX) ? sho[0] : tbit;
  wire [31:0] w_t     = w3;
  wire [31:0] tgt     = new_t ? {w_t[31:1], 1'b0} : {w_t[31:2], 2'b00};
  wire [4:0]  w_exc   = x ? (x_f ? M_FIQ : M_IRQ) : (k == K_SWI) ? M_SVC : M_UND;

  // the register file's one write, at the end of ph 1
  logic       rf_we;
  logic [3:0] wn;
  always_comb begin
	rf_we = 1'b0;
	if (x) rf_we = pe;
	else if (e_v && pe) case (es)
	  ES_0: if (e_ok) case (k)
		K_DP:  rf_we = e_sr || (alu_wr && rd != 4'hF && i_ok);
		K_MRS, K_TBL, K_SWI, K_UND: rf_we = i_ok;
		K_B:   rf_we = ins[24] && i_ok;
		// a load's base first; a store's r15
		K_SDT, K_HW, K_BLK: rf_we = !e_hold && (!is_load || (ins[21] && (!e_blk || !blist[rn])) || (!e_blk && !ins[24]));
		default: ;
	  endcase
	  ES_MEM: if (d_ok) begin
		// ARMv4 STM: the base after the first store
		if (e_blk) rf_we = is_load ? br != 4'hF : first && ins[21];
		else if (e_swp) rf_we = 1'b1;
		// a store's base after its data (r15's word waits in index 15)
		else rf_we = is_load ? 1'b1 : ins[21] || !ins[24];
	  end
	  ES_LO: rf_we = 1'b1;
	  ES_LAST: if (e_mul || e_mull || e_swp || (e_mem && is_load && rd != 4'hF)) rf_we = i_ok;
			   else if (e_sr) rf_we = alu_wr && rd != 4'hF && i_ok;
	  default: ;
	endcase
	wn = rd;
	// (an exception's LR number is set in rf_wa below, not through wn)
	case (es)
	  ES_0: case (k)
		K_DP:  if (e_sr) wn = 4'hF;
		K_B, K_TBL: wn = 4'd14;
		K_SDT, K_HW, K_BLK: wn = is_load ? rn : 4'hF;  // a store's r15 goes to index 15
		default: ;
	  endcase
	  ES_MEM: wn = e_blk ? (is_load ? br : rn) : e_swp ? 4'hF : is_load ? rd : rn;
	  ES_LAST: if (e_mul || e_mull) wn = rn;
	  default: ;
	endcase
  end
  // the number is known in ph 0; only the enable waits for ph 1's condition and ok
  logic [4:0] rf_wa;
  always_ff @(posedge clk) begin
	// an exception's LR: r14 of FIQ / IRQ / SVC / UND
	if (x || (es == ES_0 && (k == K_SWI || k == K_UND)))

	  rf_wa <= x ? (x_f ? 5'd22 : 5'd24) : (k == K_SWI) ? 5'd26 : 5'd30;

	else rf_wa <= phys_reg(wn, bmode);
	if (rf_we) rf[rf_wa] <= wd_d;
	rf_wd <= wd_d;
  end

  // the SPSRs: one write, an exception's CPSR or an MSR's fields
  wire x_go   = x && pe;
  wire exc_go = exc && adv;
  wire sp_msr = msr && k == K_MSR && adv && ins[22] && has_spsr;
  always_ff @(posedge clk)
	if (x_go || exc_go || sp_msr)
	  spsr[(x_go || exc_go) ? spsr_idx(w_exc) : sidx] <= (x_go || exc_go) ? cpsr :
		{ins[19] ? sho[31:28] : spsr_m[12:9], spsr_m[8], ins[16] ? sho[7:0] : spsr_m[7:0]};

  always_ff @(posedge clk) begin

	z_en <= 1'b0; z_lo <= 1'b0;
	if (z_en) zq <= 1'b1;
	if (z_lo) zq <= rf_wd == 32'h0;
	if (rst) begin
	  ph <= 1'b0; d_v <= 1'b0; e_v <= 1'b0; es <= ES_0; x <= 1'b0; zq <= 1'b1;
	end else if (go_c && !halted) begin
	  ph <= ~ph;
	  if (step) begin
		// after E's first cycle the rotator passes a register unshifted
		s_imm_q <= 1'b0; if (!e_sr) s_pass_q <= 1'b1;
		if (es == ES_MEM && (e_mem || e_swp)) begin
		  ldl <= is_load || e_swp; rla <= addr[1:0]; lsn <= msg && d_rdata[{addr[1], addr[0] || msz == MS_H, 3'b111}];
		  // ARMv4 odd halfword: LDRSH gives the signed byte, LDRH the halfword at a - 1
		  // rotated by 8 (bytes 0 and 3 kept)
		  kb <= {msz == MS_W || (msz == MS_H && addr[0] && !msg), msz == MS_W, msz == MS_W || (msz == MS_H && !addr[0])};
		end
	  end
	  if (adv) begin ldl <= 1'b0; rla <= 2'd0; lsn <= 1'b0; kb <= 3'b111; end
	  if (x && ph) begin
		// the entry: LR = the next instruction + 4
		x <= 1'b0;

	  end else if (step) begin
		// ---- a longer instruction's cycles (the fetched word waits)
		case (es)
		  ES_0: begin
			if (e_blk) first <= 1'b1;
			if (e_sr) es <= ES_LAST;
			else if (e_mul || e_mull) begin
			  wcnt <= 2'(mwait - 3'd1);
			  es <= mwait != 3'd0 ? ES_WAIT : e_mull ? ES_LO : ES_LAST;
			end else es <= (e_blk && ins[24] == ins[23]) ? ES_BLK0 : ES_MEM;
		  end
		  ES_BLK0: es <= ES_MEM;
		  ES_WAIT: if (wcnt == 2'd0) es <= e_mull ? ES_LO : ES_LAST; else wcnt <= wcnt - 2'd1;
		  ES_LO: begin mc <= s33[32]; z_lo <= ins[20]; es <= ES_LAST; end
		  ES_MEM: if (d_ok) begin
			if (e_blk) begin
			  first <= 1'b0;
			  if (rl_n == 16'h0) es <= ES_LAST;
			end else es <= e_swp ? ES_SWPW : ES_LAST;
			if (ld_pc_a) begin
			  d_v <= 1'b0;
			end
		  end
		  ES_SWPW: if (d_ok) es <= ES_LAST;
		  ES_LAST: es <= ES_REFILL;  // a load into r15: its internal cycle
		  default: ;
		endcase
	  end else if (adv) begin
		// ---- E's last cycle

		es <= ES_0;
		if (e_end) begin
		  if (k == K_DP && ins[20] && rd != 4'hF) z_en <= 1'b1;
		  if ((e_mul || e_mull) && ins[20]) z_en <= 1'b1;
		end
		if (exc) begin
		  d_v <= 1'b0; e_v <= 1'b0;
		end else if (irq_take) begin
		  // E is done; the entry next cycle, from where the program continues (pc_f: below)
		  x_f <= irq_f;
		  x_nb <= d_v && !brt && !msr;  // nothing to step back over after a branch or MSR, or with D empty
		  x <= 1'b1; d_v <= 1'b0; e_v <= 1'b0;
		end else if (brt) begin
		  d_v <= 1'b0; e_v <= 1'b0;
		end else if (msr) begin
		  d_v <= 1'b0; e_v <= 1'b0;
		end else begin
		  // D -> E, F -> D
		  e_v <= d_v;
		  ins <= d_ins; k <= dk; tk0 <= d_tk[0]; tpcal <= d_pcal; {s_imm_q, s_pass_q, iv_q} <= kctl(dk, d_ins);
		  e_mem <= dk == K_SDT || dk == K_HW; e_blk <= dk == K_BLK; e_mul <= dk == K_MUL; e_mull <= dk == K_MULL;
		  // a shift by register reads Rs first
		  e_swp <= dk == K_SWP; e_sr <= dk == K_DP && !d_ins[25] && d_ins[4];
		  e_irot <= (dk == K_DP || dk == K_MSR) && d_ins[25];
		  e_rs0 <= dk == K_MUL || dk == K_MULL || (dk == K_DP && !d_ins[25] && d_ins[4]);
		  b_usr <= dk == K_BLK && d_ins[22] && !(d_ins[20] && d_ins[15]);
		  ra_rm <= phys_reg(d_ins[3:0], mode);

		  ra_x <= phys_reg(((d_ins[26] || (d_ins[7] && (d_ins[6] || d_ins[5]))) ? d_ins[15:12] : d_ins[11:8]) |
						   // a SWP's word is in index 15
						   {4{!d_ins[26] && d_ins[24] && d_ins[7] && d_ins[6:5] == 2'b00}}, mode);

		  d_v <= 1'b1;
		  d_ins <= !tbit ? a_ins : f_kind != TK_ARM ? {f_arm[31:28], 6'h0, f_boff[22:1]} : f_arm;
		  d_tk <= tbit ? f_kind : TK_ARM;
		  d_pcal <= tbit && f_pcal;
		end
	  end
	end else ph <= 1'b0;
  end

  // pc_f: reset, an exception vector, a branch or loaded target, or the fetch
  // adder. The two select bits do not depend on i_ok or d_ok, which only enable.
  wire       pc_vec = x || (!e_busy && exc);

  wire       pc_tgt = e_busy || brt;

  // (a load into r15 sets pc_f in its last cycle to the rotated word; before
  // that only if the word is aligned)
  wire       pc_en  = rst || (go_c && !halted && ((x && ph) || (step && ((ld_pc_a && ld_pc_w) || (es == ES_LAST))) || (adv && (exc || !irq_take || brt || (d_v && msr)))));
  wire [3:0] pc_vlo = x ? (x_f ? 4'hE : 4'hC) : (k == K_SWI) ? 4'h4 : 4'h2;
  always_ff @(posedge clk)
	if (pc_en) pc_f <= rst ? reset_pc[31:1] : pc_vec ? {16'h0, 11'h0, pc_vlo} : pc_tgt ? tgt[31:1] : pas;

  wire       f_seq = adv && !exc && !brt;
  logic      f_msr;  // the first of MSR's two repeated fetches is under way
  always_ff @(posedge clk)
	if (rst) begin
	  f_new <= 1'b1; f_brk <= 1'b1; f_again <= 1'b0; f_gap <= 1'b0; f_msr <= 1'b0;
	end else if (pc_en && !(step && es == ES_LAST && ld_pc_w)) begin  // (a load into r15 sets the same target twice)
	  f_new   <= 1'b1;
	  f_brk   <= !f_seq || f_gap;
	  f_again <= f_seq && (msr || f_msr);
	  f_msr   <= f_seq && msr;
	  f_gap   <= 1'b0;
	end else begin
	  if (i_req) f_new <= 1'b0;
	  if (step) f_gap <= 1'b1;
	end

  // addr: in E's first cycle a (post-indexed, SWP, increasing block) or sum;
  // in ES_BLK0 and at each answered block step, the next word from the fetch adder
  wire ad_inc = es != ES_0;

  wire ad_a   = e_blk ? ins[23] : (e_swp || !ins[24]);

  wire ad_en  = !rst && step && (es == ES_0 ? (e_mem || e_swp || e_blk) : (es == ES_BLK0 || (es == ES_MEM && d_ok && e_blk)));

  // ad_inc: the fetch adder's next word
  always_ff @(posedge clk) if (ad_en) addr <= ad_inc ? {pas, addr[0]} : ad_a ? a : sum;

  // cpsr: each field takes reset, the SPSR (a restore), an exception's values or
  // its computed source (the ALU's flags, z_d, an MSR's or BX's sho)
  wire       cs_go  = !rst && go_c && !halted;
  wire       cs_e   = cs_go && adv && e_end;  // E's last cycle
  wire       cs_x   = cs_go && x && ph;  // an interrupt's entry
  wire       cs_xe  = cs_x || (cs_e && exc);  // or SWI/UND's
  wire       cs_sp  = cs_go && ((step && ld_pc_a && e_blk && ins[22] && has_spsr) ||
								(cs_e && k == K_DP && ins[20] && rd == 4'hF && has_spsr));
  wire       cs_dps = cs_e && k == K_DP && ins[20] && rd != 4'hF;  // DP with S: N, C (and V)
  wire       cs_mf  = cs_e && k == K_MSR && !ins[22] && ins[19];  // MSR CPSR_f
  wire       cs_mul = cs_e && (e_mul || e_mull) && ins[20];  // a multiply with S: N
  wire       cs_mc  = cs_e && k == K_MSR && !ins[22] && ins[16] && mode != M_USR && valid_mode(sho[4:0]);
  wire       cs_sel = rst || cs_sp;  // reset first
  always_ff @(posedge clk) begin
	if (rst || cs_sp || cs_mf || cs_dps || cs_mul)
	  cpsr[12] <= rst ? 1'b0 : cs_mf ? sho[31] : (cs_sp && !cs_mul) ? spsr_m[12] : alu[31];
	if (rst || cs_sp || cs_mf || z_en)
	  cpsr[11] <= cs_sel ? !rst && spsr_m[11] : cs_mf ? sho[30] : z_d;
	if (rst || cs_sp || cs_mf || cs_dps)
	  cpsr[10] <= cs_sel ? !rst && spsr_m[10] : cs_mf ? sho[29] : alu_c;
	if (rst || cs_sp || cs_mf || (cs_dps && arith))
	  cpsr[9] <= cs_sel ? !rst && spsr_m[9] : cs_mf ? sho[28] : alu_v;
	if (rst || cs_sp)
	  cpsr[8] <= !rst && spsr_m[8];
	if (rst || cs_sp || cs_xe || cs_mc)
	  cpsr[7] <= cs_sel ? rst || spsr_m[7] : cs_xe || sho[7];

	if (rst || cs_sp || (cs_x && x_f) || cs_mc)

	  cpsr[6] <= cs_sel ? rst || spsr_m[6] : cs_x || sho[6];
	if (rst || cs_sp || cs_xe || (cs_e && k == K_BX))
	  cpsr[5] <= cs_sel ? !rst && spsr_m[5] : !cs_xe && sho[0];
	if (rst || cs_sp || cs_xe || cs_mc)
	  cpsr[4:0] <= rst ? M_SVC : cs_sp ? spsr_m[4:0] : cs_xe ? w_exc : sho[4:0];
  end

  // the block's registers: loaded in E's first cycle, stepped at each answer
  always_ff @(posedge clk)
	if (step && (es == ES_0 || (es == ES_MEM && d_ok))) begin
	  rl <= rl_d; br <= lowest(rl_d); ra_br <= phys_reg(lowest(rl_d), b_usr ? M_USR : mode);
	end

  // halt: a store to HALTCNT, taken when it is accepted (d_ok) the next clock
  logic haltst;
  always_ff @(posedge clk) begin
	// 0x80 halt, 0xC0 sleep (lid closed): the same wait here
	haltst <= d_req && d_we && d_addr[31:2] == 30'h010000C0 && d_be[1] && d_wdata[15] && d_wdata[13:8] == 6'd0;
	if (rst) halted <= 1'b0;
	else if (haltst && d_ok) halted <= 1'b1;
	else if (wake || fiq) halted <= 1'b0;
  end

endmodule
