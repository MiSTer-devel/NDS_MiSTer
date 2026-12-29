// ARM9 divider and square root (0x280..0x2BF), module sys_math1.
// A write to DIVCNT/SQRTCNT (16 or 32 bits) or to an operand (32 bits only) starts or restarts
// the unit, also in its last busy clock. Results and the busy bit change together; until then
// reads return the old results.
// A write at clk n is done for reads from n + 35 (32/32 DIV), n + 67 (64-bit DIV) or n + 25
// (SQRT), 1 clk earlier than the DS (18, 34 and 13 system clocks).
// `tick` is unused.
// The divider takes one bit per clk on one adder; the square root two bit steps per clk. Divide
// by zero falls out of the datapath; 32-bit INT_MIN / -1 has a flag that leaves the remainder
// unchanged. Operands, quotient and results live in block RAMs.

// A write at clk n starts the divider: D_SETUP (n + 1), D_ITER (31 or 63 clks), D_FIX, D_WAIT
// (the commit, at n + 34 or n + 66), D_ONE.
//  - The dividend is read from its RAM, and the quotient written to one, a bit a clock; the
//    partial remainder r is the only wide register.
//  - The dividend's magnitude has its top bit 0, so the top quotient bit is 1 only for a divisor
//    of 0. D_SETUP writes it.
//  - Non-restoring: r <- 2r + bit -+ |D|, subtracting where r >= 0, so -|D| <= r < |D| and each
//    quotient bit is the new r's sign, inverted.
//  - A negative N divides |N| - 1 = ~N, whose bits need no carry. Then |N| = Q|D| + (R + 1),
//    the remainder is -(R + 1) = ~R, and that is what a read returns. Where R + 1 = |D| the
//    quotient is one more and the remainder 0 ("one"): D_FIX makes r negative, D_WAIT stores
//    R = r + |D|, and D_ONE tests r + 1 >= 0 (the divisor RAMs give 1). A read in D_ONE takes
//    the test's result directly.
//  - A quotient read is (Q ^ sign) + carry: -Q = ~Q + 1, -(Q + 1) = ~Q, Q + 1. The low word's
//    carry out comes from its bits (eq).
//  - The divisor's sign extension, zero and 1 are words of the divisor RAMs.
//  - A result RAM that a read does not want reads a row of zeros, so the read path is an OR in
//    front of one 32-bit adder. Without re it gives 0.
// The square root reads SQRT_PARAM from a RAM a nibble a clock, starting one clock after the
// write (S_PRE), and keeps its result back until the DS has it (S_WAIT). The parameter keeps its
// value through rst.
module sys_math1 (
	input  logic        clk,
	input  logic        rst,
	input  logic        we,
	input  logic [ 3:0] be,
	input  logic [ 3:0] wa,     // word index from 0x280
	input  logic [31:0] wdata,
	input  logic [ 3:0] ra,
	input  logic        re,     // ra is read, and it is a result word (8 to 11, 13)
	output logic [31:0] rdata,  // control bits; the results come on res_q
	output logic [31:0] res_q   // the result word read the cycle before, or 0
);
	wire cnt16 = be[1:0] == 2'b11;
	wire w32 = be == 4'hF;
	wire div_start = we && ((wa == 4'd0 && cnt16) || (wa[3:2] == 2'b01 && w32));
	wire sqrt_start = we && ((wa == 4'd12 && cnt16) || (wa[3:1] == 3'b111 && w32));
	wire w32e = we && w32 && !rst;

	// ---- the operands' flags, from their writes
	logic [15:0] divcnt, sqrtcnt;
	logic n_vl, n_vh, n_sl, n_sh;  // NUM's words: written since reset (else 0), sign
	logic d_zl, d_zh, d_sl, d_sh;  // DEN's words: zero, sign
	logic n_min, d_m1;  // NUM low word 0x80000000, DEN low word 0xFFFFFFFF
	wire w_z31 = wdata[30:0] == 31'd0;
	wire w_o31 = &wdata[30:0];
	always_ff @(posedge clk)
		if (rst) begin
			n_vl  <= 1'b0;
			n_vh  <= 1'b0;
			n_sl  <= 1'b0;
			n_sh  <= 1'b0;
			d_zl  <= 1'b1;
			d_zh  <= 1'b1;
			d_sl  <= 1'b0;
			d_sh  <= 1'b0;
			n_min <= 1'b0;
			d_m1  <= 1'b0;
		end else if (we && w32)
			case (wa)
				4'd4: begin
					n_vl  <= 1'b1;
					n_sl  <= wdata[31];
					n_min <= wdata[31] && w_z31;
				end
				4'd5: begin
					n_vh <= 1'b1;
					n_sh <= wdata[31];
				end
				4'd6: begin
					d_sl <= wdata[31];
					d_zl <= !wdata[31] && w_z31;
					d_m1 <= wdata[31] && w_o31;
				end
				4'd7: begin
					d_sh <= wdata[31];
					d_zh <= !wdata[31] && w_z31;
				end
				default: ;
			endcase
	wire m0 = divcnt[1:0] == 2'd0;
	wire m2 = divcnt[1:0] == 2'd2;
	wire neg = m0 ? n_sl : n_sh;  // N < 0
	wire dneg = m2 ? d_sh : d_sl;  // D < 0
	wire sgq = neg ^ dneg;
	// 32-bit INT_MIN / -1 leaves the remainder unchanged
	wire keep_rem = m0 && n_min && d_m1;

	// ---- divider
	typedef enum logic [2:0] {
		D_IDLE,
		D_SETUP,
		D_ITER,
		D_FIX,
		D_WAIT,
		D_ONE
	} dstate_t;
	dstate_t       dst;
	wire           it = dst == D_ITER;
	wire           d_fin = dst == D_WAIT && !div_start;
	// bit in the adder, {word, bit}; NUM's RAM is read for the next one
	logic          ih;
	logic    [4:0] il;
	wire     [5:0] ic = {dst == D_SETUP ? !m0 : ih, il};
	wire     [5:0] ix = ic - 6'd1;
	logic          nbit;
	sys_ram_mix #(
		.WW(32),
		.WR(1),
		.AB(6)
	) u_num (
		.clk,
		.we   (w32e && wa[3:1] == 3'b010),
		.waddr(wa[0]),
		.wdata,
		.raddr(ix),
		.rdata(nbit)
	);
	wire nb = ((ih ? n_vh : n_vl) && nbit) ^ neg;
	// The divisor's halves. Low: 0 the 1, 1 DEN, 2 zero, 3 ones; high: 1 DEN, 2 zero, 3 ones.
	// The ones are written out in full in sys_ram4i: Quartus Standard reads a '1 parameter as one
	// bit 1, simulators as all ones.
	logic [31:0] den_l, den_h;
	wire [1:0] dl_a = dst == D_WAIT ? {2{dneg}} : {d_zl, !d_zl};
	wire [1:0] dh_a = dst == D_WAIT ? {1'b1, dneg} : m2 ? {d_zh, !d_zh} : {1'b1, d_sl};
	sys_ram4i #(
		.I0(32'd1)
	) u_den_l (
		.clk,
		.we   (w32e && wa == 4'd6),
		.wdata,
		.raddr(dl_a),
		.rdata(den_l)
	);
	sys_ram4i u_den_h (
		.clk,
		.we   (w32e && wa == 4'd7),
		.wdata,
		.raddr(dh_a),
		.rdata(den_h)
	);
	logic [63:0] r;  // the partial remainder, signed
	logic        flip;  // the divisor's word is subtracted: r >= 0 and D >= 0, or r < 0 and D < 0
	wire  [63:0] ra_op = it ? {r[62:0], nb} : r;
	wire  [63:0] rb_op = {den_h, den_l} ^ {64{flip}};
	wire  [63:0] sum = ra_op + rb_op + 64'(flip);
	wire         r_en = it || dst == D_FIX && !r[63];
	always_ff @(posedge clk) begin
		if (div_start) r <= '0;
		else if (r_en) r <= sum;
		flip <= (r_en ? sum[63] : r[63]) == dneg;
	end
	// the quotient's bits; the top one is 1 for a divisor of 0
	wire  q = !sum[63];

	wire  q_d = dst == D_SETUP ? d_zl && (d_zh || !m2) : q;

	logic eq;  // low word's bits so far (not a 32-bit quotient's top one) all differ from the sign
	always_ff @(posedge clk) eq <= it ? ih || eq && q != sgq : dst == D_SETUP || eq;
	// D_ONE: the remainder is |D|

	wire one = dst == D_ONE && neg && r[63] && !sum[63];

	always_ff @(posedge clk) begin
		if (div_start) il <= 5'd31;
		else if (it || dst == D_SETUP) {ih, il} <= ix;
		if (rst) dst <= D_IDLE;
		else if (div_start) dst <= D_SETUP;
		else
			case (dst)
				D_SETUP: dst <= D_ITER;
				D_ITER:  if (ic == 6'd0) dst <= D_FIX;
				D_FIX:   dst <= D_WAIT;
				D_WAIT:  dst <= D_ONE;
				default: dst <= D_IDLE;
			endcase
	end

	// ---- square root
	typedef enum logic [1:0] {
		S_IDLE,
		S_ITER,
		S_WAIT,
		S_PRE
	} sstate_t;
	sstate_t        sst;
	logic    [ 3:0] sit;  // index of the next parameter nibble; counts on from 15 in S_WAIT
	logic    [33:0] srem;  // partial remainder, signed
	logic    [31:0] sacc;
	// 24 clks after the write in both modes. The root is in its RAM by then, also if the divider took a clk of it.
	wire            s_fin = sst == S_WAIT && sit == {sqrtcnt[0], 3'd1} && !sqrt_start;
	logic    [ 3:0] nib;
	wire     [ 3:0] sit_n = sst == S_PRE ? sit : sit - 4'd1;
	sys_ram_w32r4 u_par (
		.clk,
		.we   (w32e && wa[3:1] == 3'b111),
		.waddr(wa[0]),
		.wdata,
		.raddr(sit_n),
		.rdata(nib)
	);
	function automatic logic [33:0] sq_step(input logic [33:0] rr, input logic [31:0] qq,
											input logic [1:0] pair);
		logic [33:0] op;
		op = rr[33] ? {qq, 2'b11} : ~{qq, 2'b01};
		return {rr[31:0], pair} + op + 34'(!rr[33]);
	endfunction
	wire [33:0] r1 = sq_step(srem, sacc, nib[3:2]);
	wire [31:0] q1 = {sacc[30:0], !r1[33]};
	wire [33:0] r2 = sq_step(r1, q1, nib[1:0]);
	always_ff @(posedge clk)
		if (sqrt_start) begin
			srem <= '0;
			sacc <= '0;
		end else if (sst == S_ITER) begin
			srem <= r2;
			sacc <= {q1[30:0], !r2[33]};
		end

	// ---- the committed results: which bank, whether 0, and what the read adds
	logic bq, br, bs, cq, cr, cs;  // bank and "reads 0" of the quotient, the remainder, the root
	logic q_neg, q_m0, q_eq, q_one, r_neg;
	always_ff @(posedge clk) begin
		if (rst) begin
			divcnt  <= '0;
			sqrtcnt <= '0;
			sst     <= S_IDLE;
			cq      <= 1'b1;
			cr      <= 1'b1;
			cs      <= 1'b1;
		end else begin
			if (d_fin) begin
				bq    <= !bq;
				cq    <= 1'b0;
				q_neg <= sgq;
				q_m0  <= m0;
				q_eq  <= eq && (sgq || !m0);
				if (!keep_rem) begin
					br    <= !br;
					cr    <= 1'b0;
					r_neg <= neg;
				end
				divcnt[15:14] <= {1'b0, d_zl && d_zh};
			end
			if (dst == D_ONE) begin
				q_one <= one;

				if (one && !keep_rem) cr <= 1'b1;

			end
			case (sst)
				S_PRE:   sst <= S_ITER;
				S_ITER: begin
					sit <= sit_n;
					if (sit == 4'd0) sst <= S_WAIT;
				end
				S_WAIT:  sit <= sit_n;
				default: ;
			endcase
			if (s_fin) begin
				bs          <= !bs;
				cs          <= 1'b0;
				sqrtcnt[15] <= 1'b0;
				sst         <= S_IDLE;
			end
			if (we) begin
				if (wa == 4'd0 && cnt16) divcnt <= wdata[15:0] | 16'h8000;
				if (wa[3:2] == 2'b01 && w32) divcnt[15] <= 1'b1;
				if (wa == 4'd12 && cnt16) sqrtcnt <= wdata[15:0] | 16'h8000;
				if (wa[3:1] == 3'b111 && w32) sqrtcnt[15] <= 1'b1;
			end
			if (sqrt_start) begin
				sst <= S_PRE;
				sit <= (wa == 4'd12 ? wdata[0] : sqrtcnt[0]) ? 4'd15 : 4'd7;
			end
		end
	end

	// ---- the result RAMs: quotient bits; {root, bank} words and the remainder's low half; its high half
	wire rq = re && ra[3:2] == 2'b10 && !ra[1];
	wire rr = re && ra[3:2] == 2'b10 && ra[1];
	wire rs = re && ra[3:2] != 2'b10;
	logic [31:0] qw, lw, hw;
	sys_ram_mix #(
		.WW(1),
		.WR(32),
		.AB(8)
	) u_quo (
		.clk,
		.we   (it || dst == D_SETUP),
		.waddr({1'b0, !bq, ic}),
		.wdata(q_d),
		.raddr({!(rq && !(ra[0] && q_m0)), bq, rq && ra[0]}),
		.rdata(qw)
	);  // (without a read, no RAM address follows ra)
	sys_ram #(
		.W (32),
		.AW(3)
	) u_res_l (
		.clk,
		.we   (dst == D_WAIT || sst == S_WAIT),
		.waddr(dst == D_WAIT ? {2'b00, !br} : {2'b01, !bs}),
		.wdata(dst == D_WAIT ? sum[31:0] : sacc),
		.raddr({!(rs || rr && !ra[0]), rs, rs ? bs : br}),
		.rdata(lw)
	);
	sys_ram #(
		.W (32),
		.AW(2)
	) u_res_h (
		.clk,
		.we   (dst == D_WAIT),
		.waddr({1'b0, !br}),
		.wdata(sum[63:32]),
		.raddr({!(rr && ra[0]), br}),
		.rdata(hw)
	);

	// the read's adder. P: the words; U: first operand inverted; H: high half inverted; Z: nothing
	typedef enum logic [1:0] {
		R_Z,
		R_P,
		R_U,
		R_H
	} rsel_t;
	rsel_t sel;
	logic  cin;

	wire   q1n = dst == D_ONE ? one : q_one;
	wire   r0n = cr || one && !keep_rem;

	wire   c_lo = q_neg ^ q1n;
	always_ff @(posedge clk) begin
		sel <= !(rq && !cq || rr && !r0n || rs && !cs) ? R_Z :
			rr && ra[0] && r_neg ? R_H : rq && q_neg || rr && r_neg ? R_U : R_P;
		cin <= rq && !cq && c_lo && (!ra[0] || q_eq);
	end
	wire [31:0] o1 = sel == R_P ? qw | lw : sel == R_U ? ~(qw | lw) : 32'd0;
	wire [31:0] o2 = sel == R_P ? hw : sel == R_H ? ~hw : 32'd0;
	assign res_q = o1 + o2 + 32'(cin);

	// control bits; the operands read back from nds_sys's register copy
	always_comb begin
		unique case (ra)
			4'd0:
			rdata = {16'd0, divcnt[15:14], 12'd0, divcnt[1:0]};  // the other bits read from the register copy
			4'd12: rdata = {16'd0, sqrtcnt[15], 14'd0, sqrtcnt[0]};
			default: rdata = '0;
		endcase
	end
endmodule
