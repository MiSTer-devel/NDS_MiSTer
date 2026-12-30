
// The geometry engine's lighting unit: NORMAL's vertex colour as the DS computes it, and LIGHT_VECTOR's
// direction, beside the engine, on clk_2x. It writes the three CURCOL words through the engine's register
// file port.
//
// What it reads is snooped from the register-file writes (we, wa, wd): light directions, the shininess table
// and the vector matrix (low 23 bits are enough), in one block RAM. DIF_AMB, SPE_EMI, LIGHT_COLOR and
// LIGHT_VECTOR come straight from the FIFO (st_*, start_lv).
//
// Per NORMAL: NT = normal through the vector matrix, bits 22..12. Per enabled light:
//   dot   = sum(LDIR[k] * NT[k]) >> 9
//   VB[c] += ambient + (diffuse * dot, if dot > 0) + specular * shine, each product without its low 5 bits
//   shine = from ((dot + NT[2])^2 >> 10) * SpecRecip >> 8, minus 512, clamped, optionally through the table
// with VB starting at emission << 14, and CURCOL[c] = min(VB[c] >> 14, 31). Red also gets the four bits
// below, for toon and highlight: CURCOL bits 11:8, all ones over 31.
//
// The DSP block works as two multipliers. NORMALs overlap: one with n lights can start every 9 + 7 n ticks of
// clk_2x (n = 0 as 1); a colour takes 9 + 7 (n + 2) + 7.
// A NORMAL may start only with rdy, and nothing it reads may be written from the following clock (the light
// and shininess tables: from three clocks later).
module gpu3d_gxlight3 #(
	parameter logic [10:0] A_VEC    = 11'd32,
	parameter logic [10:0] A_CURCOL = 11'd331,
	parameter logic [10:0] A_LIGHT  = 11'd256,
	parameter logic [10:0] A_SHIN   = 11'd384,
	parameter int          LDIR     = 0,
	parameter bit          LST      = 1'b1
) (
	input  logic  clk,
	clk_2x,
	rst,
	input  logic        lm_we,     // light mask (lm_d), taken at each BEGIN
	input  logic  [3:0] lm_d,
	input  logic        we,
	input  logic [10:0] wa,
	input  logic [31:0] wd,
	input  logic        start,     // a NORMAL's pop, its parameter in nrm
	input  logic [29:0] nrm,
	input  logic        start_lv,  // a LIGHT_VECTOR's pop instead
	input  logic        st_we,     // st_k: 0 DIF_AMB, 1 SPE_EMI, 3 LIGHT_COLOR; only with no NORMAL at work
	input  logic  [1:0] st_k,
	input  logic [31:0] st_d,
	input  logic        hold,      // the last colour is still being read: the writes wait
	output logic        rdy,       // a NORMAL can pop
	output logic        busy,      // a NORMAL's colour is not written yet
	output logic        lvb,       // a LIGHT_VECTOR's words are not written yet
	input               logic
		dv_ok,  // dv_we, dv_a, dv_d hand a LIGHT_VECTOR's directions to the save states; dv_ok: can be taken
	output logic        dv_we,
	output logic  [3:0] dv_a,
	output logic [10:0] dv_d,
	output logic        fin,   // a CURCOL write is due next clock
	output logic        land,  // a colour's writes are done: it is in the latches next clock
	output logic [29:0] nr,
	output logic        cw,
	output logic [10:0] cwa,
	output logic [31:0] cwd
);

	// clk side: the snooped state. SpecRecip is stored beside direction component 2.
	wire lt_hit = wa[10:6] == A_LIGHT[10:6], sh_hit = wa[10:7] == A_SHIN[10:7],
		vec_hit = wa[10:4] == A_VEC[10:4];

	// The RAM holds the lights at 00llwwww, the vector matrix at 01xxxxxx and the shininess table at
	// 1xxxxxxx. The light's colour is word 5.
	localparam logic [3:0] LC = 4'd5;
	wire  [ 7:0] lwa = {wa[7], wa[6] || !wa[8], wa[5:0]};

	logic [ 7:0] lra;
	logic [39:0] q;

	// LIGHT_COLOR's word and LIGHT_VECTOR's results are written in clocks the snooped writes leave free.
	logic        lc_we;
	logic [16:0] lc_d;
	logic lvt, lvk, dvt;
	logic [1:0] dvk;
	logic [1:0] lvc, jl2, jl3;
	logic signed [10:0] ntv                                         [3];
	logic        [18:0] dq;
	wire                sn_we = we && (lt_hit || sh_hit || vec_hit);

	// The clk_2x results are first registered on clk, so that negating and writing have a whole clock.
	// lvt/dvt toggle when a direction or a quotient is ready, lvi/dvi when it has been taken.
	logic lvs, dvs, lvi, dvi, px_v, px_l;
	logic [1:0] px_j, px_c;
	logic [18:0] px_d;
	wire  [10:0] ndir = -px_d[10:0];
	wire         px_go = px_v && !sn_we && !lc_we && (!px_l || dv_ok);
	wire         lv_go = px_go && px_l, dv_go = px_go && !px_l;
	assign dv_we = lv_go;
	assign dv_a  = {px_j, px_c};
	assign dv_d  = ndir;
	wire lv_is = lvs != lvi && (!px_v || px_go);
	wire dv_is = lvs == lvi && dvs != dvi && (!px_v || px_go);
	always_ff @(posedge clk) begin
		lvs <= !rst && lvt;
		dvs <= !rst && dvt;
		if (rst) begin
			lvi  <= 1'b0;
			dvi  <= 1'b0;
			px_v <= 1'b0;
			lvc  <= 2'd0;
		end else begin
			if (lv_is) begin
				lvc <= lvc == 2'd2 ? 2'd0 : lvc + 2'd1;
				if (lvc == 2'd2) lvi <= !lvi;
			end
			if (dv_is) dvi <= !dvi;
			px_v <= lv_is || dv_is || px_v && !px_go;
		end
		if (rst) px_d <= '0;
		else if (lv_is || dv_is) begin

			px_l <= lv_is;
			px_c <= lv_is ? lvc : 2'd2;
			px_j <= lv_is ? jl2 : jl3;
			px_d <= {dq[18:11], lv_is ? ntv[lvc] : dq[10:0]};

		end
	end
	wire p_we = sn_we || (lc_we || lv_go || dv_go);
	wire [7:0] p_wa = sn_we ? lwa : lc_we ? {2'b00, lc_d[16:15], LC} : {2'b00, px_j, 4'(LDIR) + {2'd0, px_c}};

	// A direction write leaves the upper half (SpecRecip) wrong until the quotient follows; dv_bz keeps
	// lights from reading it meanwhile. Directions are stored negated.
	wire [3:0] p_be = {2'b11, {2{sn_we || lc_we || px_l}}};
	wire p_dir = !sn_we && !lc_we;

	wire [10:0]
		p_dw = (sn_we ? wd[10:0] : lc_we ? lc_d[10:0] : 11'd0) + (p_dir ? ~px_d[10:0] : 11'd0) + 11'(p_dir);

	wire [39:0] p_wd = {
		1'b0, px_d[18:3], sn_we ? wd[22:20] : px_d[2:0], wd[19:15], sn_we ? wd[14:11] : lc_d[14:11], p_dw
	};
	gpu3d_gxlram u_ltv (
		.clk,
		.clk_2x,
		.we(p_we),
		.wa(p_wa),
		.be(p_be),
		.wd(p_wd),
		.ra(lra),
		.q
	);

	// materials: diffuse, ambient, specular
	logic [14:0] md, mam, msp;
	logic [1:0] lvn, jl;
	logic [4:0] memi[3];
	logic [3:0] lmask, lms;
	logic ut;

	// These cross to clk_2x, which takes them on any tick (the names are matched by the timing constraints).
	// start_q differs from nt_a while a NORMAL waits; start_k equals vo_r while the colour output is free.
	(* preserve *) logic start_q, start_k, start_j, start_l;
	(* preserve *)logic [1:0] start_d;
	(* preserve *)logic       start_dq;

	// clk_2x toggles: transform has read nr; colour output reserved; filled
	logic nt_a, vo_r, vo_f;
	logic [2:0] nfl;
	logic [5:0] fs;
	logic [4:0] vo[3], cw5;
	logic [3:0] vof;  // red's fraction
	wire vo_n = vo_f != start_k;
	always_ff @(posedge clk) begin
		for (int c = 0; c < 3; c++) if (st_we && st_k == 2'd1) memi[c] <= st_d[16+5*c+:5];
		lc_we <= !rst && st_we && st_k == 2'd3;
		lc_d  <= {st_d[31:30], st_d[14:0]};
		if (st_we && st_k == 2'd0) begin
			md  <= st_d[14:0];
			mam <= st_d[30:16];
		end
		if (st_we && st_k == 2'd1) msp <= st_d[14:0];
		if (start) begin
			start_j <= start_lv;
			jl      <= st_d[31:30];
		end
		if (rst) begin
			start_j  <= 1'b0;
			start_l  <= 1'b0;
			start_dq <= 1'b0;
			start_d  <= 2'd0;
			lvn      <= 2'd0;
			lvb      <= 1'b0;
			begin
				memi[0] <= '0;
				memi[1] <= '0;
				memi[2] <= '0;
				md      <= '0;
				mam     <= '0;
				msp     <= '0;
			end
		end else begin
			if (lv_is && lvc == 2'd2) start_l <= !start_l;
			start_dq <= (start_dq ^ dv_is);
			if (dv_go) start_d <= start_d + 2'd1;
			lvn <= lvn + 2'(start && start_lv) - 2'(dv_go);
			lvb <= (start && start_lv || lvn != 2'(dv_go));
		end
		if (lm_we) lmask <= lm_d;
		if (rst) lmask <= 4'd0;
		if (rst || st_we && st_k == 2'd1) ut <= !rst && st_d[15];
		if (start) begin
			nr  <= nrm;
			lms <= lmask;
		end
		cw5 <= fs[0] ? vo[0] : fs[1] ? vo[1] : vo[2];
		if (rst) begin
			start_q <= 1'b0;
			start_k <= 1'b0;
			nfl     <= 3'd0;
			busy    <= 1'b0;
			rdy     <= 1'b0;
			fs      <= '0;
		end else begin
			if (start) start_q <= !start_q;
			rdy  <= !start && start_q == nt_a;
			nfl  <= nfl + 3'(start && !start_lv) - 3'(fs[3]);
			busy <= start && !start_lv || nfl != 3'(fs[3]);

			fs   <= {fs[4:0], vo_n && fs == '0 && !hold};

			if (fs[2]) start_k <= !start_k;
		end
	end
	assign lvk  = start_l;
	assign dvk  = start_d;
	assign fin  = |fs[2:0];
	assign cw   = |fs[3:1];
	assign land = fs[5];
	assign cwa  = A_CURCOL + {9'd0, fs[3], fs[2]};
	assign cwd  = {15'd0, cw5, vof, 8'hFF};

	// clk_2x: the issue. It runs in slots of 7 ticks with three lights at work (li0 the newest); a NORMAL's
	// transform (9 ticks) goes between two slots.
	//   tick  newest light     the one before     the one before that
	//    0    DOT 0            SQ
	//    1,2  DOT 1, 2
	//    3                     RECIP              SHIN table read
	//    4-6                                      AL, DIFF and SPEC of channels 0-2
	typedef enum logic [1:0] {
		S_IDLE,
		S_NT,
		S_SL,
		S_W
	} st_t;
	st_t        st;
	logic [2:0] sl;
	logic [1:0] nc, nk;
	logic [3:0] rm;
	logic rz, rf;
	logic [1:0] li0, li1;
	logic v0, v1, v2, z0, z1, z2, f0, f1, f2, e0, e1, e2;
	wire [3:0] lnext_oh = {rm[3] && rm[2:0] == 3'd0, rm[2] && rm[1:0] == 2'd0, rm[1] && !rm[0], rm[0]};
	wire [3:0] rm_n = rm & ~lnext_oh;
	wire more = rm != 4'd0 || rz;
	wire pend = start_q != nt_a;
	wire vfull = vo_r != start_k;
	wire
		dec = st == S_IDLE || st == S_W || st == S_SL && sl == 3'd6 || st == S_NT && nc == 2'd2 && nk == 2'd2;

	// A LIGHT_VECTOR is a transform of its parameter, then a division for SpecRecip. The next transform waits
	// for its direction words, the next LIGHT_VECTOR or light also for the quotient.
	logic jlv;
	logic [4:0] dn;
	logic [1:0] lvr;

	wire lv_bz = lvr[0] != lvk, dv_bz = lvr != dvk;

	wire dv_nt = dn > 5'd14;

	wire go_nt = dec && st != S_NT && !more && pend && !lv_bz && !(start_j && dv_nt);

	wire stall = v1 && e1 && vfull;

	wire work = more || v0 || v1;

	wire go_sl = dec && !go_nt && work && !stall && !(more && dv_bz);

	wire rm_go = dec && !stall && !dv_bz;

	// Operations issued; K_SR is RECIP with the shininess read.
	typedef enum logic [2:0] {
		K_NONE,
		K_NT,
		K_DOT,
		K_SR,
		K_COL
	} kind_t;
	kind_t k0, k1, k2, k3, k4, k5;
	logic [1:0] c0, c1, c2, c3, c4, c5, n1, n2, n3, n4;
	logic f1p, f2p, f3p, e1p, e2p, e3p, e4p, e5p;
	logic [3:0] sqp;
	logic [8:0] shine0, shine;
	always_comb begin
		k0  = K_NONE;
		c0  = 2'd0;
		lra = {2'b00, sl[2] ? li1 : li0, 1'b0, sl};
		if (st == S_NT) begin
			k0  = K_NT;
			c0  = nc;
			lra = {4'b0110, nk, nc};
		end else if (st == S_SL)
			case (sl)
				3'd0, 3'd1, 3'd2: begin
					k0 = K_DOT;
					c0 = sl[1:0];
				end
				3'd3: begin
					k0  = K_SR;
					lra = {LST, shine0[8:2]};
				end

				default: begin
					k0 = v2 ? K_COL : K_NONE;
					c0 = sl[1:0];
				end

			endcase
	end
	always_ff @(posedge clk_2x) begin
		if (rst) begin
			st   <= S_IDLE;
			v0   <= 1'b0;
			v1   <= 1'b0;
			v2   <= 1'b0;
			nt_a <= 1'b0;
			vo_r <= 1'b0;
			rm   <= 4'd0;
			rz   <= 1'b0;
			lvr  <= 2'd0;
			jlv  <= 1'b0;
		end else begin
			if (dec) st <= go_nt ? S_NT : go_sl ? S_SL : work ? S_W : S_IDLE;
			if (st == S_NT && nc == 2'd2 && nk == 2'd2) begin
				nt_a <= !nt_a;
				if (jlv) lvr <= lvr + 2'd1;
			end
			if (st == S_NT && nc == 2'd1 && nk == 2'd2) begin
				rm  <= start_j ? 4'd0 : lms;
				rz  <= !start_j && lms == 4'd0;
				rf  <= 1'b1;
				jlv <= start_j;
				jl2 <= jl;
			end
			if (go_sl) begin
				li0 <= {lnext_oh[3] || lnext_oh[2], lnext_oh[3] || lnext_oh[1]};
				v0  <= more;
				z0  <= rz;
				f0  <= rf;
				e0  <= rm_n == 4'd0;
				li1 <= li0;
				v1  <= v0;
				z1  <= z0;
				f1  <= f0;
				e1  <= e0;
				v2  <= v1;
				z2  <= z1;
				f2  <= f1;
				e2  <= e1;

				rf  <= 1'b0;
				if (v1 && e1) vo_r <= !vo_r;
			end else if (dec && !go_nt && !work) v2 <= 1'b0;
			if (rm_go) begin
				rm <= rm_n;
				rz <= 1'b0;
			end
		end
		if (go_nt) begin
			nc <= 2'd0;
			nk <= 2'd0;
		end else if (st == S_NT) begin
			nk <= nk == 2'd2 ? 2'd0 : nk + 2'd1;
			if (nk == 2'd2) nc <= nc + 2'd1;
		end
		sl <= st == S_SL && !dec ? sl + 3'd1 : 3'd0;
	end

	logic               ntl;
	logic        [24:0] nd;
	logic        [ 4:0] nh;
	wire signed  [10:0] nt = {nd[22:18] + nh, nd[17:12]};
	wire signed  [15:0] dot = nd[24:9];
	wire signed  [15:0] d2s = dot + 16'(ntv[2]);
	logic signed [10:0] d2;
	logic dl5, dl6;
	logic signed [10:0] dd, dd2;
	logic        pos;
	logic [ 9:0] sq;
	logic [18:0] rc;
	logic rc18, rc18b;
	logic signed [10:0] ma0_n, ma1_n;
	logic signed [18:0] mb1, mb0_n, mb1_n;
	logic signed [29:0] p0, p1;
	gpu3d_gxl_mul2 u_mul2 (
		.clk(clk_2x),
		.a0 (ma0_n),
		.b0 (mb0_n),
		.a1 (ma1_n),
		.b1 (mb1_n),
		.p0,
		.p1
	);
	wire dot2 = k2 == K_DOT && c2 == 2'd2;
	function automatic logic [4:0] ch(input logic [14:0] v);
		ch = sl[1] ? v[14:10] : sl[0] ? v[9:5] : v[4:0];
	endfunction
	logic [ 1:0] lcr;

	// material times light colour, a channel a tick
	logic [14:0] lc;
	logic [9:0] dlp, slp, alp;
	logic [4:0] lcc, mdc, msc, mac;
	wire  [ 9:0] dl = dlp, sp = slp;
	logic [9:0] am;

	// The two products. Half 0 takes the RAM's word or DIFF; half 1 takes SQ, RECIP, SPEC and the matrix's
	// high bits (only 5 bits of that product are used).
	wire  [ 9:0] nrc = nr[10*n2+:10];
	wire  [18:0] dsq = c2[1] ? {1'b0, rc[17:0]} : 19'(d2);
	always_comb begin
		case (2'(k2))
			2'(K_NT): begin
				ma0_n = 11'(signed'(nrc));
				mb0_n = {1'b0, q[17:0]};
				ma1_n = {1'b0, sp[9:5], nrc[4:0]};
				mb1_n = {10'd0, shine[8:5], q[22:18]};
			end
			2'(K_DOT): begin

				ma0_n = ntl && c2[1] ? nt : ntv[c2];

				mb0_n = 19'(signed'(q[10:0]));
				ma1_n = d2;
				mb1_n = dsq;
			end
			2'(K_SR): begin
				ma0_n = dd2;
				mb0_n = {9'd0, dl};
				ma1_n = {1'b0, sq};
				mb1_n = mb1;
			end
			default: begin
				ma0_n = dd2;
				mb0_n = {9'd0, dl};
				ma1_n = {1'b0, sp};
				mb1_n = {10'd0, shine};
			end
		endcase
	end

	// The transform's and dot's sums: nd takes half 0's products, those of dot without their low 9 bits, and nh
	// the matrix's high bits, which nt adds. n_f: the sum's first product.
	logic n_en, n_f, n_dot;
	wire [24:0] nsum = (nd & {25{!n_f}}) + {p0[24:9], p0[8:0] & {9{!n_dot}}};

	// RECIP's clamp
	wire [9:0] psq = rc18b ? sq : p1[27:18];
	wire sh8n = psq == 10'd0 && !p1[17];
	wire [4:0] t17 = {psq[3:0], p1[17]};
	wire s14n = t17 == 5'd0 || (t17[4] && t17[3:0] != 4'd0);
	logic [11:0] den;
	logic [10:0] dr;
	wire [11:0] drn = {dr, dn == 5'd19};
	wire [12:0] dsb = {1'b0, drn} - {1'b0, den};

	wire dge = !dsb[12] && !den[11] && den != 12'd0;

	wire dn_h = dn == 5'd19 && start_dq != dvt;

	// The colour sums, bits 23:5: one adder pair serves the three channels, which rotate through vs.
	logic [18:0] vs[3], va;
	wire [9:0] vt = vs[2][18:9];
	always_ff @(posedge clk_2x) begin
		k1  <= k0;
		k2  <= k1;
		k3  <= k2;
		k4  <= k3;
		k5  <= k4;
		c1  <= c0;
		c2  <= c1;
		c3  <= c2;
		c4  <= c3;
		c5  <= c4;
		n1  <= nk;
		n2  <= n1;
		n3  <= n2;
		n4  <= n3;

		f1p <= f2;
		f2p <= f1p;
		f3p <= f2p;
		e1p <= e2;
		e2p <= e1p;
		e3p <= e2p;
		e4p <= e3p;
		e5p <= e4p;
		mb1 <= mb1_n;
		dl5 <= k4 == K_DOT && c4 == 2'd2;
		dl6 <= dl5;
		if (dl5) d2 <= d2s[10:0];

		if (dl6) begin

			pos <= dot > 16'sd0;
			dd  <= dot > 16'sd0 ? dot[10:0] : 11'sd0;
			dd2 <= dd;
		end
		if (dot2) begin
			rc   <= q[38:20];
			rc18 <= rc[18];
		end
		if (k3 == K_SR) rc18b <= rc18;
		if (k2 == K_SR) shine <= ut ? {q[7:0], 1'b0} : shine0;
		n_en  <= k3 == K_NT || k3 == K_DOT;
		n_dot <= k3 == K_DOT;
		n_f   <= k3 == K_DOT ? c3 == 2'd0 : n3 == 2'd0;
		if (n_en) begin
			nd <= nsum;
			nh <= (nh & {5{!n_f}}) + p1[4:0];
		end
		ntl <= k4 == K_NT && n4 == 2'd2;
		if (ntl) ntv[c5] <= nt;
		lcr <= {lcr[0], st == S_SL && sl == 3'd5};
		if (lcr[1]) lc <= q[14:0];
		{alp, slp, dlp} <= 30'({mac, 5'd0, msc, 5'd0, mdc} * lcc);

		lcc             <= z2 ? 5'd0 : ch(lc);

		mdc             <= ch(md);
		msc             <= ch(msp);
		mac             <= ch(mam);

		am              <= alp;
		sqp             <= {sqp[2:0], k0 == K_DOT && c0 == 2'd0};
		if (sqp[3]) sq <= p1[19:10];
		if (k4 == K_SR) shine0 <= !pos || sh8n || s14n ? 9'd0 : t17 != 5'd1 ? 9'd511 : p1[16:8];

		va <= (f3p ? {5'd0, memi[c3], 9'd0} : vs[0]) + {5'd0, am, 4'd0};

		if (k3 == K_COL || k4 == K_COL) begin
			vs[0] <= vs[1];
			vs[1] <= vs[2];
			vs[2] <= va + {4'd0, p0[19:5]} + {4'd0, p1[19:5]};
		end

		// SpecRecip = 2^18 / (512 - transformed z), 0 where that is not positive.
		if (rst) begin
			lvt <= 1'b0;
			dvt <= 1'b0;
			dn  <= 5'd0;
		end else begin
			if (ntl && c5 == 2'd2 && jlv) lvt <= !lvt;
			if (dn == 5'd1) dvt <= !dvt;
			if (!dn_h) dn <= ntl && c5 == 2'd2 && jlv ? 5'd19 : dn != 5'd0 ? dn - 5'd1 : 5'd0;
		end
		if (dn == 5'd19 && !dn_h) jl3 <= jl2;
		if (ntl && c5 == 2'd2 && jlv) begin
			den <= 12'd512 - 12'(nt);
			dr  <= 11'd0;
		end else if (dn != 5'd0 && !dn_h) begin
			dr <= dge ? dsb[10:0] : drn[10:0];
			dq <= {dq[17:0], dge};
		end
		if (k5 == K_COL && e5p) begin
			vo[0] <= vo[1];
			vo[1] <= vo[2];
			vo[2] <= vt > 10'd31 ? 5'd31 : vt[4:0];
			if (c5 == 2'd0) vof <= vt > 10'd31 ? 4'hF : vs[2][8:5];
		end
		if (rst) begin
			k1   <= K_NONE;
			k2   <= K_NONE;
			k3   <= K_NONE;
			k4   <= K_NONE;
			k5   <= K_NONE;
			vo_f <= 1'b0;
		end else if (k5 == K_COL && e5p && c5 == 2'd2) vo_f <= !vo_f;
	end

endmodule

// Two signed 11 x 19 products in one Cyclone V DSP block, registered on both sides. Instantiated by hand, as
// inference gives each product a block of its own.
module gpu3d_gxl_mul2 (
	input  logic               clk,
	input  logic signed [10:0] a0,
	a1,
	input  logic signed [18:0] b0,
	b1,
	output logic signed [29:0] p0,
	p1
);
`ifdef ALTERA_RESERVED_QIS
	wire [63:0] r0;
	wire [36:0] r1;
	cyclonev_mac #(
		.operation_mode  ("m18x18_full"),
		.ax_width        (11),
		.ay_scan_in_width(19),
		.result_a_width  (64),
		.bx_width        (11),
		.by_width        (19),
		.result_b_width  (37),
		.signed_max      ("true"),
		.signed_may      ("true"),
		.signed_mbx      ("true"),
		.signed_mby      ("true"),
		.ax_clock        ("0"),
		.ay_scan_in_clock("0"),
		.bx_clock        ("0"),
		.by_clock        ("0"),
		.output_clock    ("0")
	) u_mac (
		.clk    ({2'b00, clk}),
		.ena    (3'b111),
		.aclr   (2'b00),
		.ax     (a0),
		.ay     (b0),
		.bx     (a1),
		.by     (b1),
		.resulta(r0),
		.resultb(r1)
	);
	assign p0 = r0[29:0];
	assign p1 = r1[29:0];
`else
	logic signed [10:0] a0_r, a1_r;
	logic signed [18:0] b0_r, b1_r;
	always_ff @(posedge clk) begin
		a0_r <= a0;
		b0_r <= b0;
		a1_r <= a1;
		b1_r <= b1;
		p0   <= a0_r * b0_r;
		p1   <= a1_r * b1_r;
	end
`endif
endmodule

// 256 x 40, written on clk in lanes of 10, read on clk_2x through an output register.
module gpu3d_gxlram (
	input  logic  clk,
	clk_2x,
	we,
	input  logic [ 7:0] wa,
	input  logic [ 3:0] be,
	input  logic [39:0] wd,
	input  logic [ 7:0] ra,
	output logic [39:0] q
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (40),
		.widthad_a                         (8),
		.numwords_a                        (256),
		.width_b                           (40),
		.widthad_b                         (8),
		.numwords_b                        (256),
		.width_byteena_a                   (4),
		.byte_size                         (10),
		.address_reg_b                     ("CLOCK1"),
		.rdcontrol_reg_b                   ("CLOCK1"),
		.outdata_reg_b                     ("CLOCK1"),
		.address_aclr_b                    ("NONE"),
		.outdata_aclr_b                    ("NONE"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.clock1   (clk_2x),
		.wren_a   (we),
		.address_a(wa),
		.data_a   (wd),
		.byteena_a(be),
		.address_b(ra),
		.q_b      (q)
	);
`else
	logic [39:0] mem[0:255];
	logic [39:0] r;
	initial for (int k = 0; k < 256; k++) mem[k] = '0;
	always_ff @(posedge clk) if (we) for (int l = 0; l < 4; l++) if (be[l]) mem[wa][10*l+:10] <= wd[10*l+:10];
	always_ff @(posedge clk_2x) begin
		r <= mem[ra];
		q <= r;
	end
`endif
endmodule
