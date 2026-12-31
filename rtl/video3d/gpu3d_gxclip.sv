// The geometry engine's clip unit: clips the polygon in the finish unit's list (its first four groups, l_ln
// entries, the first l_cs reused from the strip) against Z, then Y, then X. The microcode waits at jc CLW while
// it runs, so it has the register file's ports, the multiplier and the divider to itself. At the end it writes
// the new list, its length and the next free group.
// box: a face of a BOX_TEST (new groups from 16, not 8). none: nothing is left. ovf: out of groups.
//
// It works on sums. A group keeps, beside its other words,
//   C, D, E  S0 = X + W, S1 = W - Y, S2 = Z + W     A  w = 2W, so W in half units     B  w - S of the axis at work
// S and w - S are the distances to an axis' two planes, negative outside. A polygon goes through
//   LOAD   the sums of each vertex
//   WALK   for an axis with something outside: w - S of each vertex, and which of the two are negative
//   BUILD  round the list, edge by edge: a vertex inside both planes stays; an edge gives a new one for each plane
//          it crosses, from its own ends: where it comes in, then where it leaves, the upper plane before the lower
//   FINAL  for the finish unit, which takes S0 and S2 as they come: a new vertex' Y + W in word 1 and W, its half
//          in bit 29, in word 3; and the list
// A polygon that crosses the far plane leaves nothing unless POLYGON_ATTR bit 12 is set.
//
// A new vertex on the edge from a to b, with distances ea and eb: G = |eb| / |ea - eb|, cut to 24 bits, and each word
// is b + (a - b) * G, rounded up. Its S of the axis is w or 0. So G errs by less than one unit while |a - b| < 2^24.
// If a sum of the polygon lies outside +-2^23, G has 31 bits: else two polygons with corners far off the screen,
// that go along the same edge in opposite directions, could cut it a pixel apart. For the same reason a is then always
// the corner outside: both polygons compute the same.
// A colour is a 9-bit number: green and blue end in four ones; red has a fraction, that of the light for toon and
// highlight (POLYGON_ATTR mode 2), else 0 in a vertex as it was sent.
//
// All goes through one pipeline, base + (+-A +-B) * G, an operation every two clocks (ph):
//   step 0  addresses        1  D = +-A +-B, multiplier      2  product, address of the base     3  sum -> cwd
// In LOAD, WALK and FINAL G is 1 (1/2 for W in FINAL) and the base 0. t0-t3 name the word written, v1-v3 are the
// valid bits of steps 1 to 3.
module gpu3d_gxclip1 #(
	parameter logic [10:0] A_LA    = 11'd369,
	parameter logic [10:0] A_LN    = 11'd230,
	parameter logic [10:0] A_POOL  = 11'd233,
	parameter logic [10:0] A_OCM   = 11'd231,
	parameter logic [10:0] A_CATTR = 11'd211
) (
	input  logic  clk,
	rst,
	input  logic        we,
	input  logic [10:0] wa,
	input  logic [31:0] wd,
	input  logic [19:0] l_la,
	input  logic [ 3:0] l_ln,
	input  logic [ 1:0] l_cs,
	input  logic        run,
	box,
	can,
	input  logic        tick,     // one clk: ends a DS cycle
	input  logic        bx_on,    // the timing model waits at a BOX_TEST
	input  logic [ 5:0] bx_and,   // planes that all corners of the face are beyond
	input  logic        bx_none,  // one clk: no face to cut, and nothing in view
	output logic        bx_end,   // the model's BOX_TEST is over
	output logic        bx_vis,   // a face so far left something
	output logic  fin,
	none,
	ovf,
	output logic        rd,
	output logic [10:0] ra,
	output logic [ 9:0] rb,
	input  logic [31:0] qa,
	qb,
	output logic  cw,
	cw_n,
	output logic [10:0] cwa,
	output logic [31:0] cwd,
	output logic        mo,    // the multiplier takes mao
	mg,  // ... and mbo
	output logic [31:0] mao,
	mbo,
	input  logic [62:0] acc,
	output logic        dr,    // the divider: reserve, take the quotient, load the divisor, then the dividend
	dt,
	dd,
	ds,
	output logic [31:0] dx,
	input  logic        dbusy,
	input  logic [31:0] dq
);
	// word codes
	localparam logic [3:0] WW = 4'hA, WT = 4'hB;
	function automatic logic [3:0] ws(input logic [1:0] k);  // the sum of coordinate k; 3: w
		ws = k == 2'd3 ? WW : {2'b11, k};
	endfunction

	typedef enum logic [3:0] {
		IDLE,
		LOAD,
		WALK,
		PREP,
		BUILD,
		CUT,
		AXIS,
		FINAL,
		TAIL,
		DONE,
		START
	} st_t;
	st_t st, nst;  // START reads the list's first entry, then comes nst

	logic [5:0] oc;  // planes with something outside: x > w, y > w, z > w, x < -w, y < -w, z < -w
	wire  [2:0] ocm = oc[5:3] | oc[2:0];  // the axes with something outside
	logic fara, toon;
	always_ff @(posedge clk)
		if (we) begin
			if (wa == A_OCM) oc <= wd[5:0];
			if (wa == A_CATTR) begin
				fara <= wd[12];
				toon <= wd[5:4] == 2'd2;
			end
		end

	logic [2:0] ax;  // the axes still to do
	wire  [1:0] comp = ax[2] ? 2'd2 : {1'b0, ax[1]};
	wire  [2:0] ax_n = ax[2] ? {1'b0, ax[1:0]} : ax[1] ? {2'b00, ax[0]} : 3'd0;
	logic ph, bx, cs2, fh;

	// The vertex list: two banks of {outside: upper, lower distance; group}. A strip's reused pair stays entries
	// 0 and 1 of bank 0.
	logic bank;
	logic [3:0] n, m, ix;  // the list's length; the new list's; the entry at work, in BUILD the edge's second
	logic [2:0] ld;  // entries of the first list still to copy in
	logic lw, lwb;
	logic [3:0] lwi;
	logic [6:0] lwd, lg;
	wire last = ix == n - 4'd1;
	wire [3:0] nx = last ? 4'd0 : ix + 4'd1;
	wire [3:0] lr = st == START ? 4'd0 : nx | {3'd0, st == WALK && last && cs2};
	wire       lrr = cs2 && lr[3:1] == 3'd0;
	gpu3d_lram #(
		.W (7),
		.AW(5)
	) u_l (
		.clk,
		.we   (lw),
		.waddr({lwb, lwi}),
		.wdata(lwd),
		.raddr({bank && !lrr, lr}),
		.rdata(lg)
	);

	// The two vertices whose words are read; in LOAD, WALK and FINAL the same one twice
	logic [6:0] ga, gb;
	logic       ru;  // it is one of the reused pair
	logic [1:0] ev;  // BUILD's four places for a cut on an edge: ev[1] it leaves, ev[0] the lower plane
	logic far;  // a sum lies outside +-2^23 (of a box: also in a face before)
	logic new_v, fin_v;  // the operation is one of CUT, of FINAL
	wire swap = (st == CUT || new_v) && far && ev[1];
	wire leave = ev[1] && !swap;
	wire [4:0] gra = swap ? gb[4:0] : ga[4:0], grb = swap ? ga[4:0] : gb[4:0];
	wire cuta = gra[4] || gra[3] && !bx, cutb = grb[4] || grb[3] && !bx;  // made by a cut

	logic [4:0] pool, g1, gd;  // next new group; the group written, two steps after g1's vertex was read
	logic pfull;  // no group left: 31 is used again
	wire [4:0] gn = pfull ? 5'd31 : pool;

	wire up = ev[0] ^ (comp != 2'd1);  // distance w - S
	wire oa = up ? ga[6] : ga[5], ob = up ? gb[6] : gb[5];
	logic cdn;  // the cut here is made
	wire cut_go = oa != ob && ob == ev[1] && !cdn;
	wire ev_e = ev == 2'd3 || ga[6:5] == gb[6:5];  // no more on this edge
	wire keep = ev == 2'd0 && ga[6:5] == 2'd0 && !(cs2 && ix == 4'd2);

	// The operation of this step. CUT, by cnt: 0 the divisor and the dividend, 7-15 the words; a box has no 11-15
	logic [1:0] k;
	logic [3:0] cnt;
	wire  [3:0] cut_l = bx ? 4'd10 : 4'd15;
	logic op, v1, v2, v3;
	logic [3:0] ca, cb, t0, t1, t2, t3;  // words read, word written; the same one, two and three steps later
	always_comb begin
		op  = 1'b0;
		ca = ws({k[0], 1'b1});
		cb = WW;
		t0  = {2'b00, k[0], 1'b1};
		case (st)
			LOAD: begin
				op  = 1'b1;
				ca = {2'b00, k};
				cb = 4'd3;
				t0  = ws(k);
			end
			WALK: begin
				op  = !k[0];
				ca = {2'b11, comp};
				t0  = WT;
			end
			FINAL: op = cuta;
			default: begin
				op = cnt >= 4'd7;
				case (cnt)
					4'd7:    t0 = WW;
					4'd8:    t0 = {2'b11, comp};
					4'd9:    t0 = {3'b110, comp == 2'd0};
					4'd10:   t0 = {2'b11, comp != 2'd2, comp == 2'd2};
					4'd11:   t0 = 4'd4;
					4'd12:   t0 = 4'd5;
					4'd13:   t0 = 4'd6;
					4'd14:   t0 = 4'd8;
					4'd15:   t0 = 4'd9;
					default: t0 = up ? WT : {2'b11, comp};
				endcase
				ca = t0;
				cb = t0;
			end
		endcase
	end

	// D = +-A +-B. Parts of a word can count as 0: qa_on, qb_on for bits 31:24, 23:12, 11:8, 7:0. So a reused W
	// loses its upper byte, red its fraction, and the ones at a colour's end, the same in A and B, don't matter.
	logic ia, ib;
	logic [3:0] qa_on, qb_on;
	function automatic logic [32:0] opr(input logic [31:0] q, input logic [3:0] g, input logic i);
		opr = {q[31] && g[3], q[31:24] & {8{g[3]}}, q[23:12] & {12{g[2]}}, q[11:8] & {4{g[1]}}, q[7:0] & {8{g[0]}}} ^
			{33{i}};
	endfunction
	wire  [32:0] u = opr(qa, qa_on, ia) + opr(qb, qb_on, ib) + 33'(ia || ib);
	logic [31:0] d;
	wire col = t0[3:2] == 2'b01, red = col && t0[1:0] == 2'd0;
	wire wm = st == CUT;

	// The sum. b0, b1: the base counts, and its bits 11:8; s1, s0: ones in bits 11:8 and 7:0
	logic b0, b1, s1, s0;
	wire [31:0] base = {qb[31:12] & {20{b0}}, qb[11:8] & {4{b1}} | {4{s1}}, qb[7:0] & {8{b0}} | {8{s0}}};
	wire        nz = acc[30:0] != 31'd0;
	wire own = new_v && t3 == {2'b11, comp};
	logic       half;
	logic [31:0] cwr;
	assign cwd = {cwr[31:30], cwr[29] || half, cwr[28:0]};

	assign rd  = st != IDLE;
	assign mo  = ph && v1;
	assign mg  = ph && (v1 && !new_v || cnt == 4'd8);
	assign mao = d;
	assign mbo = new_v ? {dq[31:7], dq[6:0] & {7{far}}} : {t1 != 4'd3 || !fin_v, t1 == 4'd3 && fin_v, 30'd0};
	assign dx  = d;
	assign dr  = st == CUT && cnt == 4'd0;
	assign dd  = ph && cnt == 4'd1;
	assign ds  = !ph && cnt == 4'd2;
	assign dt  = ph && cnt == 4'd8;

	assign none = n == 4'd0 || fh;
	wire quiet = !v1 && !v2;
	assign fin = st == DONE && quiet && !v3 && !cw;

	// The time of a BOX_TEST. A DS cuts all six faces, whatever comes out: 13 cycles, and for a face
	//   15  if nothing is cut and all is beyond a plane, or if the far plane cuts it and POLYGON_ATTR bit 12 is clear
	//   38  inside; 4 more for the second face, 12 more for the fourth
	//   22  else, and 3 for each corner that comes to an axis (z, y, x), 10 for each new one, 9 for each left
	// owed: the cycles found so far, less those gone by since the model came to the test.
	//
	// Of a box only the number of corners counts. So a face is not cut if its outcodes tell the outcome, an axis with
	// all beyond one plane ends it, and a new corner is computed only if a later axis looks at it.
	wire  [2:0] ax_all = bx_and[5:3] | bx_and[2:0];
	wire bx_in = oc == 6'd0;
	wire bx_out = !bx_in && oc == bx_and || oc[2] && !bx_and[2] && !fara;
	wire bx_gone = ocm[2] ? ax_all[2] : ocm[1] ? ax_all[1] : ax_all[0];  // the first axis leaves nothing
	wire bx_stop = ax_n == 3'd0 || (ax_n[1] ? ax_all[1] : ax_all[0]);  // the axis at work is the last that matters
	wire bx_look = ax[2] && ax[1] ? !ax_all[1] : ax[2:1] != 2'd0 && ax[0] && !ax_all[0];
	wire bx_go = st == IDLE && run && can && box;
	wire bx_put = st == BUILD && quiet && bx && (cut_go || keep);
	logic [2:0] bx_f;  // faces done
	logic bx_l1, bx_l2;  // the sums are there of the last even face, of all eight corners
	logic bx_nd;
	logic [6:0] bx_c;
	logic signed [7:0] bx_add;
	logic signed [10:0] owed;
	always_comb begin
		bx_c = 7'd0;
		if (bx_none) bx_c = 7'd90;
		else if (bx_go) begin
			if (bx_in) bx_c = bx_f == 3'd1 ? 7'd42 : bx_f == 3'd3 ? 7'd50 : 7'd38;
			else if (bx_out) bx_c = 7'd15;
			else bx_c = ocm[2] ? 7'd34 : ocm[1] ? 7'd46 : 7'd58;
		end else if (bx_put) begin
			if (ax[2]) bx_c = ax[1] ? 7'd3 : ax[0] ? 7'd6 : 7'd15;
			else if (ax[1]) bx_c = ax[0] ? 7'd3 : 7'd12;
			else bx_c = 7'd9;
			if (cut_go) bx_c = bx_c + 7'd10;
		end
	end
	assign bx_end = bx_f == 3'd6 && owed[10];
	always_ff @(posedge clk) begin
		bx_add <= $signed({1'b0, bx_c}) - 8'(tick);
		bx_nd  <= bx_none;
		if (!bx_on) begin
			bx_add <= 8'sd0;
			owed   <= 11'sd8;
			bx_f   <= 3'd0;
			bx_l1  <= 1'b0;
			bx_l2  <= 1'b0;
		end else begin
			if (!(owed[10:9] == 2'b10 && bx_add[7])) owed <= owed + 11'(bx_add);  // it stops at -513
			if (st == LOAD && bx) begin
				if (!bx_f[0]) bx_l1 <= 1'b1;
				else if (bx_l1) bx_l2 <= 1'b1;
			end
			if (bx_nd) begin
				bx_f   <= 3'd6;
				bx_vis <= 1'b0;
			end else if (st == DONE && fin && run && bx) begin
				bx_f   <= bx_f + 3'd1;
				bx_vis <= !none || ovf || bx_vis && bx_f != 3'd0;
				if (bx_f[0]) bx_l1 <= 1'b0;
			end
		end
	end

	wire step_e = ph && (st == LOAD ? k == 2'd3 : st == WALK ? k[0] : st == FINAL && (!cuta || k[0]));
	wire la_w = st == FINAL && !ph && k == 2'd0 && !ru;
	wire ta_w = st == TAIL && !ph;
	assign cw_n = ph && v3 || la_w || ta_w;
	always_ff @(posedge clk) begin
		ph <= !ph;
		lw <= 1'b0;
		cw <= cw_n;

		// step 0
		if (!ph) ra <= {2'b01, gra, ca};
		rb <= {1'b1, grb, ph && v2 ? t2 : cb};
		if (ph) begin
			v1  <= op;
			v2  <= v1;
			v3  <= v2;
			t1  <= t0;
			t2 <= t1;
			t3  <= t2;
			// +A +B: X + W, Z + W, 2W; -A +B: W - Y, w - S, the divisor (or reversed); a - b
			ia  <= wm ? cnt == 4'd0 && !leave : st == LOAD ? k == 2'd1 : !k[0];
			ib  <= wm && (cnt != 4'd0 || leave);
			qa_on <= {!(ru && st == LOAD && k == 2'd3), 1'b1, !col || red && (toon || cuta), !col};
			qb_on <= {!(ru && st == LOAD), 1'b1, !col || red && (toon || cutb), !col} & {4{st != FINAL || !k[0]}};
			new_v  <= wm || new_v && !quiet;
			fin_v  <= st == FINAL || fin_v && !quiet;
		end else if (cnt == 4'd1) begin
			// the dividend, +-B, right behind the divisor
			ia    <= 1'b0;
			ib    <= leave;
			qa_on <= 4'd0;
		end

		// step 1
		if (!ph || cnt == 4'd1) d <= u[31:0];
		if (!ph && v1 && !new_v && t1[3] && t1 != WT && u[32:23] != {10{u[32]}}) far <= 1'b1;

		// step 3
		if (!ph) begin
			b0 <= new_v;
			b1 <= new_v && (t3[3:2] != 2'b01 || toon || cutb);
			s1 <= t3[3:2] == 2'b01 && t3[1:0] != 2'd0;
			s0 <= t3[3:2] == 2'b01;
		end
		if (la_w) begin
			cwa  <= A_LA + {7'd0, ix};
			cwr  <= {21'd0, 2'b01, ga[4:0], 4'd0};
			half <= 1'b0;
		end else if (ta_w) begin
			cwa  <= k[0] ? A_POOL : A_LN;
			cwr  <= k[0] ? {21'd0, 2'b01, gn, 4'd0} : {28'd0, n};
			half <= 1'b0;
		end else if (ph && v3) begin
			cwa <= {2'b01, gd, t3};
			if (!own) cwr <= base + acc[62:31] + 32'(nz && !fin_v);
			else if (!up) cwr <= 32'd0;
			half <= fin_v && t3 == 4'd3 && acc[30];
		end

		if (ph) gd <= g1;
		if (ph && (st == LOAD || st == WALK || st == FINAL) && k == 2'd1) g1 <= ga[4:0];

		if (ph) k <= step_e ? 2'd0 : k + 2'd1;
		if (step_e || ph && st == START || st == PREP || st == BUILD && quiet && !cut_go && ev_e) begin
			ix <= lr;
			gb <= lg;
			ga <= st == PREP || st == BUILD ? gb : lg;
			ru <= lrr;
		end

		case (st)
			IDLE:
			if (run && can) begin
				st    <= START;
				nst   <= ocm == 3'd0 ? TAIL : box && bx_l2 ? WALK : LOAD;
				ph    <= 1'b0;
				ld    <= 3'd1;
				bx    <= box;
				cs2   <= l_cs[1] && !box;
				n     <= l_ln;
				bank  <= 1'b0;
				ax    <= ocm;
				pool  <= box ? 5'd16 : 5'd8;
				pfull <= 1'b0;
				ovf   <= 1'b0;
				if (!box || bx_f == 3'd0) far <= 1'b0;
				fh    <= box && (bx_out || bx_gone);
				lw    <= 1'b1;
				lwb   <= 1'b0;
				lwi   <= 4'd0;
				lwd   <= {2'd0, l_la[4:0]};
				if (box && (bx_in || bx_out || bx_gone)) st <= DONE;
			end
			START: begin
				k <= 2'd0;
				if (ph) st <= nst;
			end
			LOAD:    if (step_e && last) st <= WALK;
			WALK: begin
				if (!ph && k[0]) begin
					lw  <= 1'b1;
					lwb <= bank && !ru;
					lwi <= ix;
					lwd <= {u[32], qa[31], ga[4:0]};
					if (comp == 2'd2 && !fara && u[32]) fh <= 1'b1;
				end
				if (step_e && last) st <= fh ? TAIL : PREP;
				ev <= 2'd0;
				m  <= {2'd0, cs2, 1'b0};
			end
			PREP: st <= BUILD;
			BUILD:
			if (quiet) begin
				lwb <= !bank;
				lwi <= m;
				lwd <= {2'd0, cut_go ? gn : ga[4:0]};
				if (cut_go || keep) begin
					lw <= 1'b1;
					m  <= m + 4'd1;
				end
				cdn <= 1'b0;
				if (cut_go) begin
					if (bx && !bx_look) cdn <= 1'b1;
					else st <= CUT;
					if (pfull) ovf <= 1'b1;
				end else begin
					ev <= ev_e ? 2'd0 : ev + 2'd1;
					if (ev_e && ix == 4'd0) st <= AXIS;
				end
			end
			CUT:
			if (ph && (cnt != 4'd0 || !dbusy)) begin
				cnt <= cnt == cut_l ? 4'd0 : cnt + 4'd1;
				if (cnt == 4'd4) begin
					g1 <= gn;
					if (pool == 5'd31) pfull <= 1'b1;
					else pool <= pool + 5'd1;
				end
				if (cnt == cut_l) begin
					st  <= BUILD;
					cdn <= 1'b1;
				end
			end
			AXIS: begin
				st   <= START;
				nst  <= m == {2'd0, cs2, 1'b0} ? TAIL : ax_n != 3'd0 ? WALK : FINAL;
				n    <= m;
				ax   <= ax_n;
				bank <= !bank;
				if (bx && (m == 4'd0 || bx_stop)) begin
					st <= DONE;
					fh <= ax_n != 3'd0;
				end
			end
			FINAL:   if (step_e && last) st <= TAIL;
			TAIL:    if (ph && k[0]) st <= DONE;
			DONE:    if (fin && run) st <= IDLE;
			default: st <= IDLE;
		endcase
		if (ld != 3'd0) begin
			lw  <= 1'b1;
			lwb <= 1'b0;
			lwi <= {1'b0, ld};
			lwd <= {2'd0, ld == 3'd1 ? l_la[9:5] : ld == 3'd2 ? l_la[14:10] : l_la[19:15]};
			ld  <= ld == 3'd3 ? 3'd0 : ld + 3'd1;
		end
		if (rst) begin
			st  <= IDLE;
			v1  <= 1'b0;
			v2  <= 1'b0;
			v3  <= 1'b0;
			cw  <= 1'b0;
			lw  <= 1'b0;
			ld  <= 3'd0;
			cnt <= 4'd0;
			cdn <= 1'b0;
		end
	end
endmodule
