
// One write port and one read port with an enable (the word stays while re is low); one M10K up to 256 x 40.
module gpu3d_gxcl_ram #(
	parameter int W  = 36,
	parameter int AW = 6
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] wa,
	input  logic [ W-1:0] d,
	input  logic          re,
	input  logic [AW-1:0] ra,
	output logic [ W-1:0] q
);
	(* ramstyle = "M10K, no_rw_check" *) logic [W-1:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (we) mem[wa] <= d;
		if (re) q <= mem[ra];
	end
endmodule

// The geometry engine's clip unit: clips the polygon in the finish unit's list (its first four groups, l_ln
// entries, the first l_cs reused from the strip) against z, y and x, each as two halves: comp > w, then
// comp < -w. The microcode waits at jc CLW while it runs, so it has the register file's ports, the multiplier
// and the divider to itself. At the end it writes the new list, its length and the next free group.
// box: BOX_TEST's polygon (new groups from 16, not 8). none: nothing is left. ovf: out of groups.
//
// WALK reads Position[3] and Position[comp] of each entry: e = w - (+-comp), negative outside. BUILD keeps
// the inside entries; an outside one gives a new vertex on its edge to each inside neighbour. With the way
// from out to in as x = -e(out) / (e(in) - e(out)), each of its words is out + (in - out) * x, rounded:
//   X up, Y down (right and down on the screen)
//   Z and W to the nearest, a tie toward the later vertex in the polygon's order
//   texture coordinates and colours up. A colour is a 9-bit number: green and blue end in four ones, red in
//   the light's fraction for toon and highlight (POLYGON_ATTR mode 2), else in 0.
// Position[comp] is set to +-Position[3]. A polygon that crosses the far plane leaves nothing unless
// POLYGON_ATTR bit 12 is set. A reused vertex's Position[3] counts 24 bits, so the reused pair is not copied.
//
// x is cut to 31 fraction bits, gl, and gh = gl + 1. Each word takes the one that keeps an exact tie or whole
// number on the right side. Where the polygon leaves the screen a tie goes to out: there gl must lie below x,
// not on it, so 1 is taken off the dividend. A value closer than |in - out| / 2^31 to a tie can come out one
// off; that is about one word in 100,000.
//
// u is the one adder (e, a word's base, and -e(out) for the divider); u_m keeps e by vertex group and the
// bases, by word, three clocks behind the write.
module gpu3d_gxclip1 #(
	parameter logic [10:0] A_LA    = 11'd369,
	parameter logic [10:0] A_LN    = 11'd230,
	parameter logic [10:0] A_POOL  = 11'd233,
	parameter logic [10:0] A_OCM   = 11'd231,
	parameter logic [10:0] A_CATTR = 11'd211,
	parameter int          G_P     = 0,
	parameter int          G_C     = 4,
	parameter int          G_T     = 8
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
	output logic        mo,
	output logic [31:0] mao,
	mbo,
	input  logic [63:0] acc,
	output logic        dr,
	dt,
	ds,
	output logic        dl,    // with ds: the dividend's low 31 bits are ones, not zeros
	output logic [63:0] dnum,
	output logic [31:0] dden,
	input  logic        dbusy,
	input  logic [31:0] dq
);
	typedef enum logic [2:0] {
		IDLE,
		PLANE,
		WALK,
		PRIME,
		BUILD,
		DRAIN,
		TAIL,
		DONE
	} st_t;
	st_t        st;
	logic [5:0] ocm;
	logic fara, toon;
	always_ff @(posedge clk)
		if (we) begin
			if (wa == A_OCM) ocm <= wd[5:0];
			if (wa == A_CATTR) begin
				fara <= wd[12];
				toon <= wd[5:4] == 2'd2;
			end
		end

	// The half-planes still to do, in order z+, z-, y+, y-, x+, x-.
	logic [5:0] hl;
	wire  [5:0] hl_oh = hl & (~hl + 6'd1);
	wire        last = (hl & ~hl_oh) == 6'd0;
	wire        sg = |(hl_oh & 6'b010101);
	wire  [1:0] comp = |hl_oh[1:0] ? 2'd2 : |hl_oh[3:2] ? 2'd1 : 2'd0;
	wire        far = hl_oh[0] && !fara;
	logic [1:0] pcomp;  // component and side of the last WALK: its new vertices still use them
	logic       psg;

	// The vertex list: two banks of groups. A strip's reused pair stays entries 0 and 1, read from bank 0.
	logic bank, cs2;
	logic [3:0] n, m;  // the list's length; the new list's
	logic [2:0] ld;  // entries of the first list still to copy in
	logic [4:0] pool;  // next new group
	logic pfull;  // no group left: 31 is used again
	logic lw, lwb;
	logic [3:0] lwi;
	logic [4:0] lwd, lg;
	logic [1:0] pk;
	logic [3:0] ix, ic;
	wire [3:0] cs = {2'd0, cs2, 1'b0};
	wire [3:0] nm1 = n - 4'd1;
	wire       pk0 = st == PRIME && pk == 2'd0;
	wire [3:0] lr = pk0 ? (cs2 ? 4'd1 : ix) : ix == nm1 ? 4'd0 : ix + 4'd1;
	wire       lrr = cs2 && lr < 4'd2;
	gpu3d_lram #(
		.W (5),
		.AW(5)
	) u_l (
		.clk,
		.we   (lw),
		.waddr({lwb, lwi}),
		.wdata(lwd),
		.raddr({bank && !lrr, lr}),
		.rdata(lg)
	);

	// The window: previous, this and next entry as {reused, group}, and which are outside. Its first two
	// places are also WALK's pipeline.
	logic [5:0] gp, gc, gx;
	logic op_, oc_;
	logic [15:0] om;
	logic w1v, w2v;
	logic [32:0] u;
	wire ox_ = om[ix];
	logic sub;
	wire sp = oc_ && !op_ && !sub,
		sn = oc_ && !ox_;  // a new vertex towards the previous (first) or the next entry
	wire mk = sp || sn;
	wire keep = !oc_;
	wire two = sp && sn;
	wire [4:0] gn = pfull ? 5'd31 : pool;

	// The new vertex being set up: read e(in), read e(out), subtract, ready. BUILD waits until its division
	// starts.
	logic [1:0] ps;
	logic jd;
	logic [31:0] pe;
	logic rv, rs;
	logic [5:0] ri;
	logic [4:0] ro, rn;
	logic       ion;
	logic [3:0] ik;
	logic [5:0] ii;
	logic [4:0] io, in_, inw;
	logic rl, il;  // the polygon leaves the screen here
	logic [31:0] gl, gh;
	logic i1v, i2v, i3v, i4v, i5v, i6v;
	logic [ 3:0] i2k;

	// A fraction of 1 or more reads the inside vertex on both ports: the difference is 0.
	wire         wip = ion || i1v || i2v || i3v || i4v || i5v;

	wire         job = st == BUILD && !far && mk && !jd;
	wire         igo = rv && !rs && !dbusy && !ion;

	wire         p0 = job && ps == 2'd0 && !wip && !igo;

	wire         rgo = ps == 2'd3 && (rv ? igo : !dbusy);
	wire         act = st == BUILD && (!mk || jd || rgo) && !(last && i6v);
	wire         adv = act && !two;
	wire         bend = adv && ix == 4'd0;
	wire         sh = st == WALK || st == PRIME || adv;
	wire  [ 5:0] jin = sp ? gp : gx;
	logic [35:0] mq;
	logic [ 1:0] bw;
	wire  [31:0] eq = mq[31:0];
	gpu3d_gxcl_ram u_m (
		.clk,
		.we(w2v || i2v),
		.wa(w2v ? {1'b0, gc[4:0]} : {4'b1000, bw}),
		.d ({i2k, u[31:0]}),
		.re(p0 || ps == 2'd1 || i5v),
		.ra(i5v ? {4'b1000, bw + 2'd1} : {1'b0, ps == 2'd1 ? gc[4:0] : jin[4:0]}),
		.q (mq)
	);

	// The words of a new vertex, one a clock.
	wire red = i2k == 4'(G_C), gb = i2k == 4'(G_C + 1) || i2k == 4'(G_C + 2);

	wire [5:0] ib = gh[31] ? ii : {1'b0, io};

	wire wa24 = w2v ? gc[5] : ii[5] && i2k == 4'(G_P + 3), wb24 = !w2v && ib[5] && i2k == 4'(G_P + 3);

	// a colour's bits below its 9; the ones carry a sum with a remainder up
	wire [11:0] c1 = {{4{gb}}, {8{red || gb}}}, c0 = {{4{!red || toon}}, 8'hFF};

	wire [31:0] vi = {qa[31:24] & {8{!wa24}}, qa[23:12], qa[11:0] & c0 | c1};
	wire [31:0] vo = {qb[31:24] & {8{!wb24}}, qb[23:12], qb[11:0] & c0 | c1};

	// The adder: w -+ comp; 0 + a word's base; 0 - e(out), one less where the polygon leaves the screen.
	wire ub = w2v || i2v, us = w2v && psg;
	wire [32:0] ua = {vi[31], vi} & {33{w2v}};
	wire [32:0] uo = ub ? {vo[31], vo} ^ {33{us}} : ~{eq[31], eq};

	assign u    = ua + uo + 33'(ub ? us : !sp);

	assign dr   = job;
	assign dt   = igo;
	assign ds   = rgo;
	assign dl   = sp;
	assign dnum = {u, 31'd0};
	assign dden = pe;
	function automatic logic [3:0] kw(input logic [3:0] s, input logic [1:0] c);
		case (s)
			4'd0:    kw = 4'(G_P + 3);
			4'd1:    kw = 4'(G_P) + {2'd0, c};
			4'd2:    kw = 4'(G_P) + {3'd0, c == 2'd0};
			4'd3:    kw = 4'(G_P) + {2'd0, c == 2'd2 ? 2'd1 : 2'd2};
			4'd4:    kw = 4'(G_C);
			4'd5:    kw = 4'(G_C + 1);
			4'd6:    kw = 4'(G_C + 2);
			4'd7:    kw = 4'(G_T);
			default: kw = 4'(G_T + 1);
		endcase
	endfunction
	wire  [ 3:0] ka = kw(ik, pcomp);
	logic [31:0] d;
	assign mo  = i3v;
	assign mao = d;

	// gh or gl: what is rounded up must not come out too large, nor too small what is rounded down. For the
	// nearest, away from the vertex a tie goes to.
	logic k_nr, k_hi;
	assign mbo = k_hi ^ (d[31] && !k_nr) ? gh : gl;

	// out + product / 2^31, rounded
	wire         i6c = mq[35:32] == 4'(G_P) + {2'd0, pcomp};
	wire  [31:0] ra_ = i6c ? cwd ^ {32{!psg}} : mq[31:0];
	wire  [31:0] rb_ = i6c ? 32'd0 : acc[62:31];
	wire         rc_ = i6c ? !psg : mq[35:33] == 3'b001 ? acc[30] :
		mq[35:32] != 4'(G_P + 1) && acc[30:0] != 31'd0;
	wire         idle_j = !rv && !ion;
	logic        fh;
	logic        tk;
	assign none = n == 4'd0 || fh;
	assign fin  = st == DONE && idle_j && !(i1v || i2v || i3v || i4v || i5v || i6v || cw);

	wire rgo_e = ps == 2'd3 && !dbusy && (!rv || !rs && !ion);

	(* keep = 1 *)wire rgo_k = rgo_e;
	wire rgo_c = rgo_k;

	wire cwn_f = i6v || last && st == BUILD && (keep || jd || rgo_c) || st == TAIL;

	assign cw_n = cwn_f;
	always_ff @(posedge clk) begin
		lw  <= 1'b0;
		rd  <= ion && ik != 4'd1 || st == WALK;
		ra  <= {2'b01, ion ? ii[4:0] : lg, ka};
		rb  <= {1'b1, ion ? ib[4:0] : lg, 4'd0} | {6'd0, ion ? ka : 4'(G_P) + {2'd0, pcomp}};
		w1v <= st == WALK;
		w2v <= w1v;
		if (w2v) om[ic] <= u[32];
		i1v <= ion;
		i2v <= i1v;
		i3v <= i2v;
		i4v <= i3v;
		i5v <= i4v;
		i6v <= i5v;
		i2k <= ra[3:0];
		d   <= vi - vo;
		k_nr <= i2k[3:1] == 3'b001;  // Z and W
		k_hi <= i2k[3:1] == 3'b001 ? !il : i2k == 4'(G_P + 1);
		bw  <= bw + 2'd1;
		if (sh) begin
			gp  <= gc;
			gc  <= gx;
			gx  <= {lrr, lg};
			ic  <= ix;
			ix  <= lr;
			op_ <= oc_;
			oc_ <= ox_;
		end

		if (w2v && !cs2) oc_ <= u[32];

		cw <= cw_n;
		if (ik[2]) inw <= in_;
		if (i6v) begin

			cwa <= {2'b01, inw, mq[35:32]};

			cwd <= ra_ + rb_ + 32'(rc_);
		end else if (st == TAIL) begin
			cwa <= tk ? A_POOL : A_LN;
			cwd <= tk ? {21'd0, 2'b01, gn, 4'd0} : {28'd0, n};
		end else begin
			cwa <= A_LA + {7'd0, m};
			cwd <= {21'd0, 2'b01, keep ? gc[4:0] : gn, 4'd0};
		end
		ps <= rgo ? 2'd0 : p0 || ps == 2'd1 || ps == 2'd2 ? ps + 2'd1 : ps;
		if (ps == 2'd1) pe <= eq;
		else if (ps == 2'd2) pe <= pe - eq;
		jd <= (jd || rgo) && !act;
		rs <= rgo;
		if (rgo) begin
			rv <= 1'b1;
			ro <= gc[4:0];
			ri <= jin;
			rn <= gn;
			rl <= sp;
		end else if (igo) rv <= 1'b0;
		if (igo) begin

			gh  <= dq + 32'd1;
			gl  <= dq;
			il  <= rl;

			io  <= ro;
			ii  <= ri;
			in_ <= rn;
			ion <= 1'b1;
		end else if (ion) begin
			ik <= ik + 4'd1;
			if (ik == 4'd8) begin
				ion <= 1'b0;
				ik  <= 4'd0;
			end
		end
		case (st)
			IDLE:
			if (run && can) begin
				st    <= PLANE;
				ld    <= 3'd1;
				cs2   <= l_cs[1] && !box;
				n     <= l_ln;
				bank  <= 1'b0;
				hl    <= {ocm[3], ocm[0], ocm[4], ocm[1], ocm[5], ocm[2]};
				pool  <= box ? 5'd16 : 5'd8;
				pfull <= 1'b0;
				pcomp <= 2'd3;
				ovf   <= 1'b0;
				fh    <= 1'b0;
				lw    <= 1'b1;
				lwb   <= 1'b0;
				lwi   <= 4'd0;
				lwd   <= l_la[4:0];
			end
			PLANE:
			if (idle_j) begin
				st    <= WALK;
				ix    <= nm1;
				pcomp <= comp;
				psg   <= sg;
			end
			WALK:
			if (lr == nm1) begin
				st <= PRIME;
				pk <= 2'd0;
			end
			PRIME: begin
				pk <= pk + 2'd1;
				if (pk == 2'd2) begin
					st  <= BUILD;
					sub <= 1'b0;
					m   <= cs;
				end
			end
			BUILD:
			if (far) begin
				n  <= cs;
				fh <= 1'b1;
				hl <= 6'd0;
				st <= TAIL;
				tk <= 1'b0;
			end else if (act) begin
				if (keep || mk) begin
					lw  <= 1'b1;
					lwb <= !bank;
					lwi <= m;
					lwd <= keep ? gc[4:0] : gn;
					m   <= m + 4'd1;
				end
				if (mk) begin
					if (pfull) ovf <= 1'b1;
					if (pool == 5'd31) pfull <= 1'b1;
					else pool <= pool + 5'd1;
				end
				sub <= two;
				if (bend) begin
					st   <= DRAIN;
					n    <= m + 4'(keep || mk);
					hl   <= hl & ~hl_oh;
					bank <= !bank;
				end
			end
			DRAIN:
			if (hl == 6'd0 || n == cs) begin
				st <= TAIL;
				tk <= 1'b0;
			end else st <= PLANE;
			TAIL:
			if (!i6v) begin
				tk <= 1'b1;
				if (tk) st <= DONE;
			end
			DONE:    if (fin && run) st <= IDLE;
			default: st <= IDLE;
		endcase
		if (ld != 3'd0) begin
			lw  <= 1'b1;
			lwb <= 1'b0;
			lwi <= {1'b0, ld};
			lwd <= ld == 3'd1 ? l_la[9:5] : ld == 3'd2 ? l_la[14:10] : l_la[19:15];
			ld  <= ld == 3'd3 ? 3'd0 : ld + 3'd1;
		end
		if (rst) begin
			st  <= IDLE;
			jd  <= 1'b0;
			ps  <= 2'd0;
			rv  <= 1'b0;
			rs  <= 1'b0;
			ion <= 1'b0;
			ik  <= 4'd0;
			rd  <= 1'b0;
			cw  <= 1'b0;
			lw  <= 1'b0;
			ld  <= 3'd0;
			w1v <= 1'b0;
			w2v <= 1'b0;
			i1v <= 1'b0;
			i2v <= 1'b0;
			i3v <= 1'b0;
			i4v <= 1'b0;
			i5v <= 1'b0;
			i6v <= 1'b0;
			bw  <= 2'd0;
		end
	end

endmodule
