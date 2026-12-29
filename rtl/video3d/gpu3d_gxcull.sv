
// The cull unit: decides a polygon's facing beside the microcode, from its own copy of the positions of
// vertex groups 0-7, as the DS computes it:
//   d0 = v0 - v1, d2 = v2 - v1 (32 bits, wrapping), normal from (x, y, w):
//   X = d0y d2w - d0w d2y,  Y = d0w d2x - d0x d2w,  Z = d0x d2y - d0y d2x   (64 bits)
//   the three shifted right by 4 until each fits 32 bits; dot = v1x X + v1y Y + v1w Z (64 bits, wrapping)
// dot 0: kept, facing. Negative: facing, kept with POLYGON_ATTR bit 7. Positive: not facing, kept with bit 6.
//
// gpu3d_gxc_ram: one write port, one read port with an enable; never read a row in the clock it is written.
// With ONE, the rows xx11111 hold 1 at power-up.
module gpu3d_gxc_ram #(
	parameter int W   = 27,
	parameter int AW  = 5,
	parameter bit ONE = 1'b0
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic          re,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	(* ramstyle = "M10K, no_rw_check" *) logic [W-1:0] mem[0:(1<<AW)-1];
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = W'(ONE && i[4:0] == 5'd31);
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		if (re) rdata <= mem[raddr];

	end
endmodule

// The cull unit's program: 128 x 39, one M10K. q follows the address of the last clock with re.
module gpu3d_gxc_rom (
	input  logic  clk,
	re,
	input  logic [ 6:0] adr,
	output logic [38:0] q
);
	(* romstyle = "M10K" *) logic [38:0] r[0:127];
	initial begin
		r[0]   = 39'h0120cce7ad;
		r[1]   = 39'h020004d07b;
		r[2]   = 39'h0300c2c09f;
		r[3]   = 39'h04000e60df;
		r[4]   = 39'h0500c45103;
		r[5]   = 39'h0602824143;
		r[6]   = 39'h07100e2185;
		r[7]   = 39'h08004411c6;
		r[8]   = 39'h0901820202;
		r[9]   = 39'h0a004e8242;
		r[10]  = 39'h0b02cc8789;
		r[11]  = 39'h0c00248788;
		r[12]  = 39'h0d01d48303;
		r[13]  = 39'h0e000c8343;
		r[14]  = 39'h0f028c8786;
		r[15]  = 39'h1000248785;
		r[16]  = 39'h1101d48409;
		r[17]  = 39'h12000c8449;
		r[18]  = 39'h13028c8787;
		r[19]  = 39'h140064878c;
		r[20]  = 39'h1504148504;
		r[21]  = 39'h1601cce550;
		r[22]  = 39'h1704058581;
		r[23]  = 39'h2040c6d794;
		r[24]  = 39'h19000c879f;
		r[25]  = 39'h1a000c879f;
		r[26]  = 39'h1b000c879f;
		r[27]  = 39'h1c000c879f;
		r[28]  = 39'h1d000c879f;
		r[29]  = 39'h1e000c879f;
		r[30]  = 39'h1f000c879f;
		r[31]  = 39'h20000c879f;
		r[32]  = 39'h210401c614;
		r[33]  = 39'h22008d8655;
		r[34]  = 39'h2300148784;
		r[35]  = 39'h2401e486d1;
		r[36]  = 39'h00880e8787;
		r[37]  = 39'h26000c879f;
		r[38]  = 39'h27000c879f;
		r[39]  = 39'h28000c879f;
		r[40]  = 39'h290001c605;
		r[41]  = 39'h2a008d8645;
		r[42]  = 39'h2b00148799;
		r[43]  = 39'h2c006486d8;
		r[44]  = 39'h2d098e6786;
		r[45]  = 39'h2e0045888d;
		r[46]  = 39'h2f0286579f;
		r[47]  = 39'h30004148c3;
		r[48]  = 39'h3100cd2923;
		r[49]  = 39'h3200058942;
		r[50]  = 39'h33008617a4;
		r[51]  = 39'h3400410998;
		r[52]  = 39'h35028d89c9;
		r[53]  = 39'h3600648788;
		r[54]  = 39'h3701948a19;
		r[55]  = 39'h38004c8a66;
		r[56]  = 39'h39028c8783;
		r[57]  = 39'h3a004c8782;
		r[58]  = 39'h3b028c87a7;
		r[59]  = 39'h3c004c8791;
		r[60]  = 39'h3d008c879f;
		r[61]  = 39'h3e004c8788;
		r[62]  = 39'h3f008c87a4;
		r[63]  = 39'h4000648785;
		r[64]  = 39'h4101948aa7;
		r[65]  = 39'h42004c8ae3;
		r[66]  = 39'h43028c8789;
		r[67]  = 39'h44004c87a6;
		r[68]  = 39'h45028c8786;
		r[69]  = 39'h46004c8795;
		r[70]  = 39'h47008c879f;
		r[71]  = 39'h48004c87a3;
		r[72]  = 39'h49008c8799;
		r[73]  = 39'h4a00648798;
		r[74]  = 39'h4b01948b24;
		r[75]  = 39'h4c004c8b69;
		r[76]  = 39'h4d028c879f;
		r[77]  = 39'h4e004c87ab;
		r[78]  = 39'h4f008c8798;
		r[79]  = 39'h5001b487a7;
		r[80]  = 39'h51004c8366;
		r[81]  = 39'h52008c8799;
		r[82]  = 39'h53004c87a4;
		r[83]  = 39'h5402cc87a3;
		r[84]  = 39'h5501b487a7;
		r[85]  = 39'h56004c8bed;
		r[86]  = 39'h57028c879f;
		r[87]  = 39'h58004c879b;
		r[88]  = 39'h59008c8796;
		r[89]  = 39'h5a01b48794;
		r[90]  = 39'h5b004c8b81;
		r[91]  = 39'h5c008c87ac;
		r[92]  = 39'h5d004c87a2;
		r[93]  = 39'h5e008c8790;
		r[94]  = 39'h5f004c8784;
		r[95]  = 39'h60008c87aa;
		r[96]  = 39'h61004c87a5;
		r[97]  = 39'h62008c878c;
		r[98]  = 39'h63004c8787;
		r[99]  = 39'h64008c87a8;
		r[100] = 39'h65004c8781;
		r[101] = 39'h66008c87ae;
		r[102] = 39'h67005487a2;
		r[103] = 39'h6801a48c2a;
		r[104] = 39'h69084e87b0;
		r[105] = 39'h6a008c879f;
		r[106] = 39'h6b004c8784;
		r[107] = 39'h6c008c87af;
		r[108] = 39'h6d004c87a5;
		r[109] = 39'h6e008c87a8;
		r[110] = 39'h6f004c8787;
		r[111] = 39'h70008c878d;
		r[112] = 39'h71004c87ac;
		r[113] = 39'h72008c8796;
		r[114] = 39'h73004c8796;
		r[115] = 39'h7400cc87ae;
		r[116] = 39'h75001487a2;
		r[117] = 39'h7601e486ef;
		r[118] = 39'h00880e87a5;
		r[119] = 39'h78000c879f;
		r[120] = 39'h79000c879f;
		r[121] = 39'h7a000c879f;
		r[122] = 39'h7b000c879f;
		r[123] = 39'h7c000c879f;
		r[124] = 39'h7d000c879f;
		r[125] = 39'h7e000c879f;
		r[126] = 39'h7f000c879f;
		r[127] = 39'h00000c879f;
	end
	always_ff @(posedge clk) if (re) q <= r[adr];
endmodule

// One 27 x 27 DSP block with its accumulator, one 27-bit adder, and a program. Polygons are taken in the
// order of their tokens. With x, y and w within 25 signed bits (|v| < 4096.0) a polygon takes 29 clocks from
// its last word; the last seven overlap the next one's start, and the verdict is there 36 clocks after the
// start. A polygon with a larger word takes 103 clocks and gets the sign of the exact determinant (the 64-bit
// steps above would wrap).
//
// clk 0-8    positions read: w, y, x of v1, v0, v2
//     1-9    v1, d0 and d2 into the operand RAM
//     8-18   the six products; X done at 11, Y at 15, Z at 19, each going back to the operand RAM in two
//            parts; nf counts the shifts needed to fit 32 bits
//     21-25  low half of the dot: v1 times the normals' low parts, the shifted-out bits cleared
//     27-33  high half, plus the low half's carry: its sign
//     34-35  minus 1 to find zero; the verdict
// A large word is split as lo + 2^25 hi (lo signed): the program first runs on the low parts, then goes on
// with the high ones.
module gpu3d_gxcull1 (
	input  logic  clk,
	rst,
	input  logic        we,    // a position word of groups 0-7 is written
	input  logic [ 4:0] wa,    // {group, x y z w}
	input  logic [31:0] wd,
	input  logic        push,  // a token: vertex groups (pg, 3 bits each), POLYGON_ATTR 7:6 (pa)
	input  logic [ 8:0] pg,
	input  logic [ 1:0] pa,
	input  logic        land,  // its last word is written (this clock)
	input  logic        dead,  // the oldest polygon's job is over: drop its verdict
	take,  // the verdict is taken
	output logic  vv,  // a verdict is there: rejected (rej), facing (fac)
	rej,
	fac
);

	// nv: the program works on a polygon; tv: on the previous one's end
	logic nv, tv;
	logic       bk;  // this polygon's half of the operand RAM
	logic       bg;  // it has a word past 25 bits

	logic [6:0] nx;
	logic last, br, f0, gv, zt, cl, ng, ld, ep, ea, vc, ve, inv, hi;
	logic [1:0] vs, pc, pv;
	logic [5:0] wr, rr;

	wire ce = !(tv && gv && vv);

	// The polygons waiting; ln: their words are in and they are not begun.
	logic [3:0] jw, jr, ln;
	wire go = f0 && (ln != 4'd0 || land);
	wire kill = nv && !tv && !f0 && dead && !vv;
	wire z = rst || kill || gv && !nv || f0 && !go && !tv;

	wire b8 = br && bg;

	gpu3d_gxc_rom u_rom (
		.clk,
		.re (ce || rst),
		.adr((nx | {3'd0, b8, 3'd0}) & {7{!z}}),
		.q  ({nx, last, br, f0, gv, zt, cl, ng, ld, ep, ea, vs, vc, ve, inv, hi, pc, pv, wr, rr})
	);

	// Positions, each word flagged if it needs more than 25 bits. Row {group, z} is never written and reads
	// 0.
	wire         f = wd[31:24] != {8{wd[31]}};

	logic [32:0] pq;
	logic [10:0] jq;
	wire  [ 2:0] pk = pv[1] ? jq[5:3] : pv[0] ? jq[2:0] : jq[8:6];
	gpu3d_gxc_ram #(
		.W (33),
		.AW(5)
	) u_pm (
		.clk,
		.we   (we && wa[1:0] != 2'd2),
		.waddr(wa),
		.wdata({f, wd}),
		.re   (ce),
		.raddr({pk, pc}),
		.rdata(pq)
	);
	gpu3d_lram #(
		.W (11),
		.AW(4)
	) u_jq (
		.clk,
		.we   (push),
		.waddr(jw),
		.wdata({pa, pg}),
		.raddr(jr),
		.rdata(jq)
	);
	logic [ 1:0] at;

	wire         pop = ce && nv && (last || kill);

	// The adder: a part of P's word plus or minus V.
	logic [26:0] v;
	logic [63:0] acc;
	wire  [26:0] x = hi ? {{20{pq[31]}}, pq[31:25]} : {{3{pq[24]}}, pq[23:0]};

	wire         ci = inv || hi && pq[24];

	wire  [27:0] s = {1'b0, x} + {1'b0, v ^ {27{inv}}} + 28'(ci);
	always_ff @(posedge clk)
		if (ce && ve)
			if (vc) v <= '0;
			else
				case (vs)
					2'd0: v <= s[26:0];
					2'd1: v <= acc[51:25];
					2'd2: v <= {2'b00, acc[24:0]};

					2'd3: v <= {{2{acc[24]}}, acc[24:0]};

				endcase

	// Operand RAM: row = the clock that wrote it, one half per polygon.
	logic [26:0] oq;

	wire         rh = bk ^ rr[5];

	gpu3d_gxc_ram #(
		.W  (27),
		.AW (6),
		.ONE(1)
	) u_om (
		.clk,
		.we   (ce),
		.waddr({bk ^ wr[5], wr[4:0]}),
		.wdata(s[26:0]),
		.re   (ce),
		.raddr({rh, rr[4:0]}),
		.rdata(oq)
	);

	// The product and its sum. nf: steps of 4 bits the normals must be shifted by; m: the low nibbles
	// dropped.
	logic [4:0] nf;
	logic [4:0] m;

	always_comb for (int j = 0; j < 5; j++) m[j] = cl && (nf >> j) != 5'd0;

	always_ff @(posedge clk)
		if (ce && (f0 || vs[1] && !bg))
			if (f0) nf <= '0;

			else for (int j = 0; j < 5; j++) nf[j] <= nf[j] || acc[31+4*j+:4] != {4{acc[51]}};

	gpu3d_lmacn u_p (
		.clk,
		.a  (oq),
		.ea (ce && ea),
		.b  ({oq[26:20], oq[19:0] & ~{{4{m[4]}}, {4{m[3]}}, {4{m[2]}}, {4{m[1]}}, {4{m[0]}}}}),
		.eb (ce && !ea),
		.en (ce && ep),
		.ld,
		.neg(ng),
		.q  (acc)
	);

	// The verdict: the sign of the high half, then of it minus 1 (the low bits are known to be 0 or not).
	logic z0, h0;
	wire zero = !h0 && z0 && acc[63], pos = !h0 && !zero;
	wire give = tv && gv && !vv;
	always_ff @(posedge clk) begin
		if (push) jw <= jw + 4'd1;
		ln <= ln + 4'(land) - 4'(go);
		if (pop) begin
			jr <= jr + 4'd1;
			at <= jq[10:9];
		end
		if (ce) begin
			h0 <= acc[63];
			bg <= !f0 && (bg || pq[32]);

			if (gv) z0 <= 1'b1;
			else if (zt) z0 <= z0 && s[27];

			if (f0) nv <= go;

			if (last) begin
				bk <= !bk;
				tv <= nv && !kill;
			end else if (gv) tv <= 1'b0;
			if (kill) nv <= 1'b0;
		end
		if (give || kill) begin
			vv  <= 1'b1;
			rej <= pos ? !at[0] : !zero && !at[1];
			fac <= !pos;
		end else if (take) vv <= 1'b0;
		if (rst) begin
			nv <= 1'b0;
			tv <= 1'b0;
			bk <= 1'b0;
			vv <= 1'b0;
			jw <= '0;
			jr <= '0;
			ln <= '0;
		end
	end

endmodule

// Two cull units take the polygons in turns. A triangle strip can bring one every 12 clocks; a unit needs 29.
module gpu3d_gxcull (
	input  logic  clk,
	rst,
	input  logic        we,
	input  logic [ 4:0] wa,
	input  logic [31:0] wd,
	input  logic        push,
	input  logic [ 8:0] pg,
	input  logic [ 1:0] pa,
	input  logic        land,
	input  logic  dead,
	take,
	output logic  vv,
	rej,
	fac
);
	logic np, nl, nv;  // the unit of the next token, the next last word and the next verdict
	wire [1:0] u_vv, u_rej, u_fac;
	assign vv  = u_vv[nv];
	assign rej = u_rej[nv];
	assign fac = u_fac[nv];

	always_ff @(posedge clk)
		if (rst) {np, nl, nv} <= 3'd0;
		else {np, nl, nv} <= {np, nl, nv} ^ {push, land, take};

	genvar g;
	generate
		for (g = 0; g < 2; g++) begin : unit
			gpu3d_gxcull1 u_cu (
				.clk,
				.rst,
				.we,
				.wa,
				.wd,
				.push(push && np == 1'(g)),
				.pg,
				.pa,
				.land(land && nl == 1'(g)),
				.dead(dead && nv == 1'(g)),
				.take(take && nv == 1'(g)),
				.vv  (u_vv[g]),
				.rej (u_rej[g]),
				.fac (u_fac[g])
			);
		end
	endgenerate
endmodule
