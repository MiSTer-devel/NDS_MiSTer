// Restoring divider, SPC quotient bits per clock: floor(num / den) and the remainder for a QB-bit quotient.
// The caller guarantees num < den << QB. Pulse start; q and r are valid once busy drops.
// MQ: the quotient is shifted into the numerator register instead of a second one.
// DH: den is used live, so the caller holds it while busy.
// NH: num is not latched either (held while busy), and QL is the width of the quotient register.
module gpu3d_div4 #(
	parameter int NW  = 32,
	parameter int DW  = 25,
	parameter int QB  = 10,
	parameter int SPC = 2,
	parameter bit MQ  = 0,
	parameter bit DH  = 0,
	parameter bit NH  = 0,
	parameter int QL  = 10
) (
	input  logic          clk,
	input  logic          rst,
	input  logic          start,
	input  logic [NW-1:0] num,
	input  logic [DW-1:0] den,
	output logic          busy,
	output logic [QB-1:0] q,
	output logic [DW-1:0] r
);
	logic [DW-1:0] d_r;
	wire  [DW-1:0] d = DH ? den : d_r;
	localparam int NL = NH ? QL : QB;
	// numerator bits still to bring down (MQ: and the quotient's so far; NH: the quotient's)
	logic [NL-1:0] n_lo;
	logic [QB-1:0] q_r;

	localparam int CW = $clog2(QB / SPC + 1);

	logic [CW-1:0] cnt;
	assign q = MQ ? QB'(n_lo) : q_r;
	// NH: the numerator bit of step i while the counter reads c: num[SPC * c - 1 - i]
	function automatic nbit(input [NW-1:0] nn, input [CW-1:0] c, input int i);

		nbit = nn[SPC*int'(c)-1-i];

	endfunction

	function automatic [DW:0] step(input [DW-1:0] rem, input b, input [DW-1:0] dd);
		// returns {quotient bit, new remainder}
		logic [  DW:0] sh;
		logic [DW+1:0] t;
		sh   = {rem, b};
		t    = {1'b0, sh} - {2'b0, dd};
		step = t[DW+1] ? {1'b0, sh[DW-1:0]} : {1'b1, t[DW-1:0]};
	endfunction

	always_ff @(posedge clk) begin

		if (rst) busy <= 1'b0;
		else if (start) begin
			busy <= 1'b1;
			d_r  <= den;
			r    <= DW'(num >> QB);
			n_lo <= NH ? '0 : NL'(num[QB-1:0]);
			q_r  <= '0;
			cnt  <= CW'(QB / SPC);

		end else if (busy) begin
			logic [  DW:0] s;
			logic [DW-1:0] rr;
			logic [QB-1:0] qq;
			logic [NL-1:0] nn;
			rr = r;
			qq = q_r;
			nn = n_lo;
			for (int i = 0; i < SPC; i++) begin
				s  = step(rr, NH ? nbit(num, cnt, i) : nn[NL-1], d);
				rr = s[DW-1:0];
				qq = {qq[QB-2:0], s[DW]};
				nn = NL'({nn, MQ ? s[DW] : 1'b0});
			end
			r    <= rr;
			q_r  <= qq;
			n_lo <= nn;
			cnt  <= cnt - CW'(1);
			if (cnt == CW'(1)) begin
				busy <= 1'b0;
			end
		end
	end

endmodule

// Reciprocal ROM with two read ports, registered: ceil(2^37 / n), 0 for n = 0. With it,
// floor(d * f / n) = (d * f * q) >> 37 exactly for d * f < 2^27 and n < 2^10. Entry 0 of the ROM holds the
// word for n = 512, and a registered zero flag clears its one set bit when the address is 0. The same word
// shifted right 11 serves the smaller-scale reciprocals.
module gpu3d_rpack (
	input  logic        clk,
	input  logic [ 9:0] addr_a,
	addr_b,
	output logic [37:0] q_a,
	q_b
);
	(* ramstyle = "M10K" *) logic [37:0] rom[0:511];
	logic [37:0] raw_a, raw_b;
	logic zero_a, zero_b;
	initial begin
		rom[0] = 38'd1 << 28;
		for (int i = 1; i < 512; i++) rom[i] = 38'(((64'd1 << 37) + 64'(i - 1)) / 64'(i));
	end
	always_ff @(posedge clk) begin
		raw_a  <= rom[addr_a[8:0]];
		raw_b  <= rom[addr_b[8:0]];
		zero_a <= addr_a == 0;
		zero_b <= addr_b == 0;
	end

	assign q_a = {raw_a[37:29], raw_a[28] && !zero_a, raw_a[27:0]};
	assign q_b = {raw_b[37:29], raw_b[28] && !zero_b, raw_b[27:0]};

endmodule

// floor(2^20 / (1024 + i + 1)), i = 0..1023, registered read: the perspective factor's reciprocal, for a
// denominator normalised to [2^24, 2^25) and indexed by its 10 bits below the leading one. It
// underestimates, so (mn * R) >> 26 is floor(256 * mn / dn) or one less.
module gpu3d_frecip (
	input  logic        clk,
	input  logic        en,  // 0: q holds
	input  logic [ 9:0] addr,
	output logic [10:0] q
);
	// The quotient is 512..1023 for every i (bits 10:9 are 01), so only bits 8:0 are stored: 1 M10K, not 2.
	logic [8:0] rom[0:1023];
	logic [8:0] q9;
	initial for (int i = 0; i < 1024; i++) rom[i] = 9'((64'd1 << 20) / 64'(1024 + i + 1));
	always_ff @(posedge clk) if (en) q9 <= rom[addr];
	assign q = {2'b01, q9};
endmodule

// An unsigned product in a DSP block
(* multstyle = "dsp" *)
module gpu3d_muld #(
	parameter int AW = 13,
	parameter int BW = 8
) (
	input  logic [   AW-1:0] a,
	input  logic [   BW-1:0] b,
	output logic [AW+BW-1:0] p
);
	assign p = (AW + BW)'(a) * (AW + BW)'(b);
endmodule

// Two alpha-blend channels in one "sum of two 18x18" DSP block. A channel's blend is src * sf + dst * df with
// sf = alpha + 1 and df = 31 - alpha (sum 32), at most 11 bits. With the two sources 12 bits apart in one
// operand, and the two destinations likewise, the one sum holds channel 0 in bits 11:0 and channel 1 in
// bits 23:12 with no carry between them. The blended value is bits 10:5 of each.
(* multstyle = "dsp" *)
module gpu3d_blend2 (
	input  logic [5:0] s0,  // channel 0: source, destination
	d0,
	input  logic [5:0] s1,  // channel 1
	d1,
	input  logic [5:0] sf,  // source weight, alpha + 1
	input  logic [4:0] df,  // destination weight, 31 - alpha
	output logic [5:0] o0,
	o1
);
	logic [17:0] sp, dp;
	logic [23:0] sum;
	assign sp  = {s1, 6'd0, s0};
	assign dp  = {d1, 6'd0, d0};
	assign sum = 24'(sp) * 24'(sf) + 24'(dp) * 24'(df);
	assign o0  = sum[10:5];

	assign o1  = sum[22:17];

endmodule
