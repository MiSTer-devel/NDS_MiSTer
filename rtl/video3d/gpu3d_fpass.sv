// Final pass of gpu3d_raster: edge marking, fog and antialiasing of line f once line f+1 is rendered, several
// clocks a pixel, clearing line f-1 (whose ring slot line f+3 reuses) as it goes. Owns the fog-density and
// edge-colour tables.
module gpu3d_fpass (
	input  logic        edl_on,  // edge marking on (DISP3DCNT bit 5)
	input  logic        clk,
	input  logic        rst,
	input  logic        rd_gnt,  // the line buffer's read is the pass's this clock
	output logic        rd_urg,  // the pass waits for nothing but its read
	input  logic [15:0] dispcnt,
	input  logic [20:0] fog_color,
	input  logic [14:0] fog_offset,
	input  logic        tbl_we,
	input  logic [ 1:0] tbl_sel,
	input  logic [ 4:0] tbl_addr,
	input  logic [14:0] tbl_data,
	input  logic        frame_go,
	// line buffer (its own read copies, address {slot, x}): reads of lines fp_y-1, fp_y, fp_y+1, and a clear
	// of line fp_y-1 at fp_x when granted
	input  logic [ 7:0] lines_done,
	output logic [ 9:0] top_raddr,
	output logic [ 9:0] bot_raddr,
	input  logic [70:0] top_q,
	input  logic [70:0] bot_q,
	output logic        fp_clr_req,
	output logic [ 9:0] fp_clr_addr,
	input  logic        fp_clr_ack,
	input  logic        px_hold,  // the pixel may not go out yet (3D ring staging)
	output logic [ 7:0] fp_y,
	output logic [ 7:0] fp_done,
	output logic        fp_run,
	output logic        fp_act,   // a line in progress
	output logic        px_valid,
	output logic [ 7:0] px_x,
	output logic [ 7:0] px_y,
	output logic [22:0] px_color
);
	localparam int LW = 71;  // {attr (packed) 24, depth 24, colour 23}
	function automatic [5:0] exp5(input [4:0] c);  // 5-bit -> 6-bit colour
		exp5 = (c != 0) ? {c, 1'b1} : 6'd0;
	endfunction

	// line-buffer entry fields. The attribute keeps only the bits a write can set (0-4, 8-12, 15, 16-22,
	// 24-29), packed to 24.

	function automatic [31:0] a_unpack(input [23:0] p);
		a_unpack = {2'b0, p[23:18], 1'b0, p[17:11], p[10], 2'b0, p[9:5], 3'b0, p[4:0]};
	endfunction
	function automatic [22:0] e_color(input [LW-1:0] e);
		e_color = e[22:0];
	endfunction
	function automatic [23:0] e_depth(input [LW-1:0] e);
		e_depth = e[46:23];
	endfunction
	function automatic [31:0] e_attr(input [LW-1:0] e);
		e_attr = a_unpack(e[70:47]);
	endfunction
	function automatic [5:0] e_pid(input [LW-1:0] e);
		e_pid = e[70:65];
	endfunction

	// ---- tables
	// edge colours: MLAB, read combinationally
	logic [ 2:0] et_ra;
	logic [14:0] et_q;
	gpu3d_lram #(
		.W (15),
		.AW(3)
	) u_edge_tbl (
		.clk,
		.we   (tbl_we && tbl_sel == 2'd1),
		.waddr(tbl_addr[2:0]),
		.wdata(tbl_data),
		.raddr(et_ra),
		.rdata(et_q)
	);
	// Fog density table, entry k at address k. It is read twice a layer: T[id] the clock the index is formed,
	// then T[id-1]. DS: RenderFogDensityTable[0] = T[0] and [k] = T[k-1], so entry id is T[id-1] (T[0] for id
	// 0). Below the fog offset it is T[0], and T[31] for id >= 32.
	logic [6:0] fog_q;
	logic [4:0] fog_a;
	wire        fog_we = tbl_we && tbl_sel[1];

	gpu3d_ram #(
		.W    (7),
		.AW   (5),
		.STYLE("MLAB")
	) u_fog (
		.clk,
		.we   (fog_we),
		.waddr(tbl_addr),
		.wdata(tbl_data[6:0]),
		.raddr(fog_a),
		.rdata(fog_q)
	);

	// The final pass runs beside the renderer: line f starts once line f+1 is rendered, and clears line f-1
	// (slot of f+3) as it goes.
	typedef enum logic [3:0] {
		F_IDLE,
		F_P0,
		F_P1,
		F_0,
		F_1,
		F_2,
		F_3,
		F_3B,
		F_4A,
		F_EM,
		F_FT,
		F_4W,
		F_4,
		F_5
	} fstate_t;
	fstate_t       fst;
	logic    [7:0] fp_x;
	// three line slots (line mod 3); fy3 = fp_y mod 3 and fd3 = fp_done mod 3 are counted alongside (timing)
	logic [1:0] fy3, fd3;
	wire [1:0] fy3_n = (fy3 == 2'd2) ? 2'd0 : fy3 + 2'd1;
	wire [1:0] fp_sl = fy3;

	wire [1:0] fp_dn = fy3_n;
	logic [LW-1:0] fp_cur, fp_nxt, fp_bot;
	// The neighbours (left, above, below) are compared only by polygon ID and depth, and the lower layer
	// gives only colour, depth and fog flag: the other bits are latched as 0, so they need no registers.

	localparam logic [LW-1:0] M_BOT = {13'h0, 1'b1, 7'h0, 3'b110, 24'hFFFFFF, 23'h7FFFFF};

	logic nx_iss, nx_have;
	logic bl_iss, bl_have, e_lh, e_lhn, e_acc, ec_done;  // edge marking
	wire ef = edl_on && fp_cur[47];
	wire eh = e_lh || e_acc;
	always_comb begin
		case (fst)
			F_0, F_P0: top_raddr = {fp_sl, 8'd0};
			F_2:       top_raddr = {fp_sl, 8'(fp_x + 8'd1)};
			F_3:       top_raddr = {fp_sl, 8'(fp_x + 8'd1)};
			default:   top_raddr = {fp_sl, 8'(fp_x + 8'd1)};
		endcase
		if (fst != F_0 && fst != F_P0) top_raddr = {nx_have ? fp_dn : fp_sl, 8'(fp_x + 8'(!nx_have))};
		bot_raddr = {fp_sl, fp_x};
	end
	// the next pixel's read (from F_2 on, once, when the port is the pass's), landing a clock later

	wire nx_win = fst != F_IDLE && fst != F_P0 && fst != F_P1 && fst != F_0 &&
		fst != F_1;  // F_2 .. F_5 (Quartus Standard: no 'inside' in a wire)
	// not in F_2: that read would land in F_3, when the line above is at the comparator
	wire nx_go = nx_win && !nx_have && !nx_iss && rd_gnt && !(fst == F_2);
	// ef: the current pixel has an edge flag; eh: a neighbour so far marks it; bl_go: read the line below
	wire bl_go = nx_win && nx_have && ef && !eh && !bl_have && !bl_iss && rd_gnt;
	wire e_rdy = !ef || (eh ? ec_done : bl_have);
	// DS: with edge marking alone the last step takes one of the two layers: the lower one under a side edge that
	// the fill rules leave out, if they give it to the lower one, both are flat or both steep, and the upper one is
	// neither marked nor under something translucent. The coverage has the upper one's edge (gpu3d_raster).
	wire e_out = dispcnt[5] && !dispcnt[4] && !fp_cur[64] && fp_cur[53];
	wire e_low = e_out && fp_bot[48] && fp_bot[49] == fp_cur[56];
	// the lower layer is read for this pixel (an edge, with antialiasing or left out); that read lands at F_3
	wire b_need = fp_cur[47] && (dispcnt[4] || e_out);

	// the pass waits for a read it has not made
	wire e_rdw = (!nx_have && !nx_iss) || (nx_have && ef && !eh && !bl_have && !bl_iss);
	wire f_wt = fst == F_5 || (!e_rdy && (fst == F_FT || (fst == F_EM && !dispcnt[7])));
	assign rd_urg = (fst == F_0 || (f_wt && e_rdw) || (fst == F_2 && b_need));
	assign fp_act = fst != F_IDLE;
	logic clr_p;  // the clear of x is waiting
	assign fp_clr_req  = clr_p;
	assign fp_clr_addr = {fp_sl, fp_x};

	// Fog table index, for the top layer (fp_cur, F_2) and the lower one (fp_bot, F_3B):
	// (depth - fog offset) >> 2 << fog shift; id is bits 21:17 and frac the 17 bits below.
	logic [23:0] fd_z;
	assign fd_z = (fst == F_3B) ? e_depth(fp_bot) : e_depth(fp_cur);
	logic       [ 4:0] fz_id;  // the table index's low 5 bits ...
	logic              fz_ge;  // ... and id >= 32 (off the table: T[31])
	logic       [16:0] fz_frac;
	logic              fz_lt;  // depth below the fog offset
	// density = T0 + (((T1 - T0) * frac) >>> 17); exact, as T0 << 17 is a multiple of 2^17

	logic       [16:0] fm_b;
	// The shift is a multiply by 1 << shift (a DSP block, not a barrel shifter). Only depth >= offset uses
	// the result; the subtract's borrow says "below the offset".
	logic       [31:0] fd_zz;

	logic              fd_lt;

	// The subtract is in the multiplier's pre-adder (operands sized for one 27x27 block): ((z >> 2) - (offset
	// << 7)) * (1 << shift), signed. z's low two bits never reach bits 23:2 of the difference (the offset's
	// low nine are 0). Below the offset the upper bits differ from an unsigned product: only fz_ge takes
	// them, and fz_lt overrides it at every read.
	wire signed [25:0] fq_z = $signed({4'b0, fd_z[23:2]});

	wire signed [25:0] fq_o = $signed({4'b0, fog_offset, 7'b0});

	wire signed [26:0] fq_d = fq_z - fq_o;
	wire signed [16:0] fq_h = $signed({1'b0, 16'd1 << dispcnt[11:8]});
	wire signed [43:0] fq_p = fq_d * fq_h;
	assign fd_zz = fq_p[31:0];
	assign fd_lt = fq_p[43];

	// table reads: T[id] with the index (F_2 top, F_3B lower layer), then T[id-1] or the off-table entry from
	// the registered index (F_3, F_4A)
	wire       fz_spec = fz_lt || fz_ge;
	// T[id-1] or the off-table entry, from the registered index
	wire [4:0] fz_a0 = fz_lt ? 5'd0 : fz_ge ? 5'd31 : (fz_id == 5'd0) ? 5'd0 : fz_id - 5'd1;
	always_comb
		if (fst == F_3 || fst == F_4A) fog_a = fz_a0;
		else fog_a = fd_zz[21:17];
	logic fr_spec;
	logic [6:0] fr_t0, fr_t1;  // T0 (or the off-table entry), T1

	// The product takes T1 from fm_t1 (fr_t1 a clock later, no enable) and subtracts T0 (fr_t0, the same T0
	// the sum adds) in the multiplier's pre-adder. The top layer's T1 is in fm_t1 from the end of F_3B
	// through F_EM, the lower layer's from the end of F_EM past F_4W.
	logic [6:0] fm_t1;

	always_ff @(posedge clk) fm_t1 <= fr_t1;

	logic       [ 7:0] fm_dn;

	wire signed [16:0] fn_1 = $signed({10'b0, fm_t1});
	wire signed [16:0] fn_0 = $signed({10'b0, fr_t0});
	wire signed [17:0] fn_d = fn_1 - fn_0;
	wire signed [17:0] fn_f = $signed({1'b0, fm_b});
	wire signed [35:0] fn_p = fn_d * fn_f;
	logic       [ 7:0] fn_pq;  // the product of the clock before
	always_ff @(posedge clk) fn_pq <= fn_p[24:17];
	assign fm_dn = 8'(fr_t0) + fn_pq;

	logic [ 7:0] fog_d;  // the density: the top's is registered at F_EM, the lower layer's at F_4W
	logic [ 7:0] fog_dt;
	logic [22:0] fp_ecol;  // top colour after edge marking
	wire  [ 7:0] fog_dn = (fr_spec ? {1'b0, fr_t0} : fm_dn);  // off the table: the entry read
	wire         fog_mx;  // 127 counts as 128
	// registered, not behind the product and the adder (timing)

	wire         fx_n = gpu3d_pkg::fog_full(fr_spec, fr_t0, fm_t1, fm_b);
	logic        fx_q;  // the test of the clock before
	always_ff @(posedge clk) fx_q <= fx_n;
	assign fog_mx = fx_q;

	assign fog_d  = {fog_mx, fog_mx ? 7'd0 : fog_dn[6:0]};

	logic [22:0] fp_col, fp_bcol;
	logic [31:0] fp_attr;

	// fp_cur's colour and attribute as the fog and AA steps see them. (em is tied low: the marking itself is
	// done by the registers below.)
	logic [22:0] em_col;
	logic [31:0] em_attr;

	always_comb begin
		logic [ 5:0] pid;
		logic        em;
		logic [14:0] ec;
		ec      = '0;
		em_attr = e_attr(fp_cur);
		em_col  = e_color(fp_cur);
		pid     = em_attr[29:24];
		et_ra   = pid[5:3];
		em      = 1'b0;
		if (em) begin
			ec            = et_q;
			em_col        = {em_col[22:18], exp5(ec[14:10]), exp5(ec[9:5]), exp5(ec[4:0])};
			em_attr[12:8] = 5'h10;
		end
	end
	// F_5: the pixel goes out
	wire e_adv = fst == F_5 && !px_hold && (!clr_p || fp_clr_ack) && nx_have && e_rdy;
	// Edge marking: the line above (u_above), the depth / polygon ID comparator and the marked pixel's colour
	logic e_hc, e_hb;  // the current pixel is in front of the neighbour; the neighbour in front of it
	logic [17:0] e_col;

	logic [29:0] ab_q;
	gpu3d_ram #(
		.W    (30),
		.AW   (8),
		.STYLE("M10K")
	) u_above (
		.clk,
		.we   (fst == F_P1 || e_adv),
		.waddr(fp_x),
		.wdata({e_pid(fp_cur), e_depth(fp_cur)}),
		.raddr(fp_x),
		.rdata(ab_q)
	);
	wire [29:0] nb = fst == F_3 ? ab_q : {e_pid(top_q), e_depth(top_q)};
	wire [24:0] nd = {1'b0, nb[23:0]} - {1'b0, e_depth(fp_cur)};
	wire        np = nb[29:24] != e_pid(fp_cur);

	assign e_hc = np && !nd[24] && nd[23:0] != 24'd0;

	assign e_hb = np && nd[24];
	logic [14:0] ec;
	gpu3d_lram #(
		.W (15),
		.AW(3)
	) u_col (
		.clk,
		.we   (tbl_we && tbl_sel == 2'd1),
		.waddr(tbl_addr[2:0]),
		.wdata(tbl_data),
		.raddr(fp_cur[70:68]),
		.rdata(ec)
	);
	assign e_col = {exp5(ec[14:10]), exp5(ec[9:5]), exp5(ec[4:0])};

	// AA blend of fp_col over fp_bcol (F_5)
	logic [22:0] fp_out;
	// colour being fogged (top in F_FT, lower layer in F_4)
	wire  [22:0] fog_c = (fst == F_FT) ? fp_ecol : e_color(fp_bot);
	wire  [22:0] fc6 = {fog_color[20:16], exp5(fog_color[14:10]), exp5(fog_color[9:5]), exp5(fog_color[4:0])};

	logic [22:0] fog_ln;  // the lanes' result (the fogged colour)
	assign fp_attr = em_attr;
	assign fp_ecol = em_col;

	assign fp_col  = fp_ecol;

	assign fp_bcol = e_color(fp_bot);
	genvar gv_g_flane;

	// Four lanes, out = base + (((x - base) * f) >>> 7), two to a DSP block (gpu3d_lane2). Fog (F_FT the top,
	// F_4 the lower layer): x the fog colour, base the colour being fogged, f the density. AA (F_5): x the
	// top colour, base the lower layer's (fog_c in F_5), f = (coverage + 1) * 4, so (d * 4f) >>> 7 = (d * f)
	// >>> 5, exact.
	wire        ln_aa = fst == F_5;
	wire [22:0] ln_x = ln_aa ? fp_col : fc6;

	wire [ 7:0] ln_f = ln_aa ? {6'(fp_attr[12:8]) + 6'd1, 2'b00} : fog_dt;

	wire [12:0] ln_p0, ln_p1, ln_p2, ln_p3;
	gpu3d_lane2 u_ln01 (
		.f (ln_f),
		.x0(ln_x[5:0]),
		.b0(fog_c[5:0]),
		.x1(ln_x[11:6]),
		.b1(fog_c[11:6]),
		.p0(ln_p0),
		.p1(ln_p1)
	);
	gpu3d_lane2 u_ln23 (
		.f (ln_f),
		.x0(ln_x[17:12]),
		.b0(fog_c[17:12]),
		.x1({1'b0, ln_x[22:18]}),
		.b1({1'b0, fog_c[22:18]}),
		.p0(ln_p2),
		.p1(ln_p3)
	);
	wire [22:0] ln_o = {
		5'(fog_c[22:18] + ln_p3[11:7]),
		6'(fog_c[17:12] + ln_p2[12:7]),
		6'(fog_c[11:6] + ln_p1[12:7]),
		6'(fog_c[5:0] + ln_p0[12:7])
	};

	assign fog_ln = ln_o;
	// Which goes out, the lanes' blend, the lower layer or the top one, is known from registers before the lanes'
	// result (timing). DS: coverage 0 shows the lower pixel, but over a transparent one the top colour stays, with
	// its alpha 0. Coverage 31 gives factor 128, so each lane returns the top colour with no test.
	always_comb begin
		logic aa, c0, opaque;
		aa            = dispcnt[4] && fp_cur[47];
		c0            = fp_attr[12:8] == 5'd0;
		opaque        = fp_bcol[22:18] != 5'd0;
		fp_out[17:0]  = aa && !c0 && opaque ? ln_o[17:0] :
			(aa ? c0 && opaque : b_need && e_low) ? fp_bcol[17:0] : fp_col[17:0];
		fp_out[22:18] = aa && !c0 ? ln_o[22:18] : aa || (b_need && e_low) ? fp_bcol[22:18] : fp_col[22:18];
	end

	// ---- the engine
	// line f starts once line f+1 is rendered: lines_done - fp_done >= 2 (one 9-bit subtract)
	wire [8:0] fp_ahead = {1'b0, lines_done} - {1'b0, fp_done};
	always_ff @(posedge clk) begin
		px_valid <= 1'b0;

		if (fp_clr_ack) clr_p <= 1'b0;
		// the next pixel's read lands (its address went out with the port last clock)
		nx_iss <= nx_go;
		if (nx_iss) begin
			fp_nxt  <= top_q;

			nx_have <= 1'b1;
		end
		// the lower layer's read lands at F_3: take the top's coverage[4:2]

		if (fst == F_3) fp_cur[56:54] <= bot_q[56:54];
		begin
			bl_iss <= bl_go;
			if (bl_iss) bl_have <= 1'b1;

			if ((fst == F_3 || nx_iss || bl_iss) && e_hc) e_acc <= 1'b1;

			if (nx_iss) e_lhn <= e_hb;
			if (nx_win && fst != F_2 && ef && eh && !ec_done) begin
				fp_cur[17:0]  <= e_col;

				fp_cur[56:52] <= 5'h10;  // (the coverage break)

				ec_done       <= 1'b1;
			end
		end
		if (rst) begin
			fst     <= F_IDLE;
			fp_run  <= 1'b0;
			clr_p   <= 1'b0;
			nx_iss  <= 1'b0;
			nx_have <= 1'b0;
			begin
				bl_iss  <= 1'b0;
				bl_have <= 1'b0;
				e_acc   <= 1'b0;
				ec_done <= 1'b0;
			end
		end else if (frame_go) begin
			begin
				fst  <= F_P0;
				fp_x <= 8'd0;
				fy3  <= 2'd0;
			end
			fp_done <= 8'd0;
			fd3     <= 2'd0;
			fp_run  <= 1'b1;
		end else
			case (fst)
				F_IDLE: begin
					// line f needs line f+1 rendered (or the frame done)

					if (fp_run && fp_done != 8'd192 &&
						((!fp_ahead[8] && fp_ahead[7:1] != 7'd0) || lines_done == 8'd192)) begin

						fp_y <= fp_done;
						fy3  <= fd3;
						fst  <= F_0;
					end
				end
				// Edge marking, as a frame starts: the renderer clears line 0 (slot 0) from x = 0; eight
				// clocks on, that entry is the clear plane. It goes into the line-above RAM at every x, and
				// stays in fp_cur as line 0's left neighbour.
				F_P0: begin
					fp_x   <= fp_x + 8'd1;
					fp_cur <= top_q;
					if (fp_x == 8'd7) fst <= F_P1;
				end
				F_P1: begin
					fp_x <= fp_x + 8'd1;
					if (fp_x == 8'd7) fst <= F_IDLE;
				end
				F_0:     if (rd_gnt) fst <= F_1;  // read x = 0 of the line, when the port is the pass's
				F_1: begin
					fp_cur <= top_q;
					e_lh   <= e_hb;  // fp_cur was the clear plane

					fp_x   <= 8'd0;
					fst    <= F_2;
				end
				F_2: begin
					// read the line above and the lower layer; top fog table index. F_2 holds while the lower
					// layer's read waits for the port.
					fz_id   <= fd_zz[21:17];
					fz_ge   <= fd_zz[31:22] != 10'd0;
					fz_frac <= fd_zz[16:0];
					fz_lt   <= fd_lt;
					clr_p   <= 1'b1;  // up as x is read: its clear may go from F_3 on
					if (!b_need || rd_gnt) fst <= F_3;
				end
				F_3: begin
					// read the line below; top fog table lookup

					fp_bot <= bot_q & M_BOT;
					fr_t1  <= fog_q;  // top: T1
					begin
						fm_b    <= fz_frac;
						fr_spec <= fz_spec;
					end  // the top's fraction for F_EM's product

					fst <= F_3B;
				end
				F_3B: begin
					// read x+1; top fog density product; lower-layer table index

					begin
						fr_t0   <= fog_q;  // top: T0 (F_EM's product)
						fz_id   <= fd_zz[21:17];
						fz_ge   <= fd_zz[31:22] != 10'd0;
						fz_frac <= fd_zz[16:0];
						fz_lt   <= fd_lt;
					end
					fst <= F_4A;
				end
				F_4A: begin
					// top density; lower-layer table lookup

					fr_t1 <= fog_q;
					fst   <= F_EM;
				end
				F_EM: begin
					// lower-layer density product

					fog_dt <= fog_d;  // top density
					begin
						fr_t0   <= fog_q;
						fr_spec <= fz_spec;  // lower: T0
					end
					if (!dispcnt[7]) begin
						if (e_rdy) begin  // the marking is final
							fst <= F_5;
						end
					end else begin
						// fog: lower layer's fraction

						fm_b <= fz_frac;

						fst  <= F_FT;
					end
				end
				F_FT:
				if (e_rdy) begin  // the marking is final

					// fog on the top pixel; lower-layer density. Alpha-only fog (dispcnt[6]) keeps the
					// colour.
					if (dispcnt[7] && fp_attr[15]) begin
						fp_cur[22:18] <= fog_ln[22:18];

						if (!dispcnt[6]) fp_cur[17:0] <= fog_ln[17:0];

					end

					fm_b <= fz_frac;  // lower-layer density product
					fst  <= b_need ? F_4W : F_5;
				end
				F_4W: begin
					fog_dt <= fog_d;  // lower-layer density
					fst    <= F_4;
				end
				F_4: begin
					// fog on the lower pixel (only seen through AA)

					if (dispcnt[7] && fp_bot[47+10]) begin
						fp_bot[22:18] <= fog_ln[22:18];
						if (!dispcnt[6]) fp_bot[17:0] <= fog_ln[17:0];
					end

					fst <= F_5;
				end
				F_5:
				if (e_adv) begin
					// output; the line above is no longer needed at x (the clear waits while the renderer
					// writes)
					px_valid <= 1'b1;
					px_x     <= fp_x;
					px_y     <= fp_y;
					px_color <= fp_out;
					nx_have  <= 1'b0;
					begin
						e_lh    <= e_lhn;
						e_acc   <= 1'b0;
						bl_have <= 1'b0;
						ec_done <= 1'b0;
					end

					fp_cur <= fp_nxt;
					fp_x   <= fp_x + 8'd1;
					if (fp_x == 8'd255) begin
						fp_done <= fp_y + 8'd1;
						fd3     <= fy3_n;
						if (fp_y == 8'd191) begin

							fp_run <= 1'b0;
						end
						fst <= F_IDLE;
					end else fst <= F_2;
				end
				default: fst <= F_IDLE;
			endcase
	end

endmodule

// Two of the final pass's lanes in one DSP block: p = (x - b) * f, the subtract in the block's pre-adder
// (Cyclone V "m18x18_full": two multipliers, each with its own pre-adder). x, b unsigned 6 bits, f unsigned
// 8; p is the low 13 bits of the signed product. Instantiated because inferred multipliers are paired into
// shared blocks only unreliably.
module gpu3d_lane2 (
	input  logic [ 7:0] f,
	input  logic [ 5:0] x0,
	b0,
	x1,
	b1,
	output logic [12:0] p0,
	p1
);
`ifdef ALTERA_RESERVED_QIS
	wire [63:0] r0;
	wire [36:0] r1;
	cyclonev_mac #(
		.operation_mode     ("m18x18_full"),
		.ax_width           (8),
		.ay_scan_in_width   (18),
		.az_width           (18),
		.result_a_width     (64),
		.bx_width           (8),
		.by_width           (18),
		.bz_width           (18),
		.result_b_width     (37),
		.operand_source_may ("preadder"),
		.preadder_subtract_a("true"),
		.operand_source_mby ("preadder"),
		.preadder_subtract_b("true"),
		.signed_max         ("false"),
		.signed_may         ("true"),
		.signed_mbx         ("false"),
		.signed_mby         ("true")
	) u_mac (
		.ax     (f),
		.ay     ({12'b0, x0}),
		.az     ({12'b0, b0}),
		.bx     (f),
		.by     ({12'b0, x1}),
		.bz     ({12'b0, b1}),
		.resulta(r0),
		.resultb(r1)
	);
	assign p0 = r0[12:0];
	assign p1 = r1[12:0];
`else
	wire signed [ 7:0] d0 = $signed({2'b0, x0}) - $signed({2'b0, b0});
	wire signed [ 7:0] d1 = $signed({2'b0, x1}) - $signed({2'b0, b1});
	wire signed [16:0] q0 = d0 * $signed({1'b0, f});
	wire signed [16:0] q1 = d1 * $signed({1'b0, f});
	assign p0 = q0[12:0];
	assign p1 = q1[12:0];
`endif
endmodule
