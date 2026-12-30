// DS 3D rasterizer, in scanline order, rendering as the DS does. Span setup (gpu3d_front) hands each span to
// a pixel pipeline, one pixel a clock, through a descriptor slot. Per frame, for y in 0..191: request line
// y's polygon stream; for each polygon on the line set up its edges and span; walk the span's three parts
// (left edge, inside, right edge). Beside it gpu3d_fpass does edge marking, fog and antialiasing of line f
// once line f+1 is rendered, sends the pixels out and clears line f-1. Edge state is recomputed from the
// vertices every line, with the same result as stepping it.
//
// Line buffer: three line slots, two layers (topmost and the one beneath, for antialiasing), each entry
// {attr, depth[23:0], colour[22:0]} with colour r[5:0] g[11:6] b[17:12] a[22:18].
module gpu3d_raster #(
	parameter bit QFE       = 1'b0,
	parameter bit DS_LIN17  = 1'b1,
	parameter bit FEAT_AA   = 1'b1,
	parameter bit FEAT_EDGE = 1'b1,
	parameter bit FEAT_FOG  = 1'b1,
	parameter bit TR3       = 1'b1,
	parameter int EQT       = 32,
	parameter int EQP       = 16,
	parameter int EQW       = 5,
	parameter int EQWP      = 5
) (
	input  logic  clk,
	// latched render state
	input  logic         rst,
	input  logic [ 15:0] dispcnt,
	input  logic [  4:0] alpharef,   // effective (0 when the alpha test is off)
	input  logic [ 31:0] clear_attr1,
	input  logic [ 14:0] clear_depth,
	input  logic [ 15:0] clear_off,  // the rear bitmap's {y, x} offset (CLRIMAGE_OFFSET)
	input  logic [ 20:0] fog_color,  // [14:0] colour, [20:16] alpha
	input  logic [ 14:0] fog_offset,
	input  logic         tbl_we,
	input  logic [  1:0] tbl_sel,    // 0 toon, 1 edge colour, 2 fog density
	input  logic [  4:0] tbl_addr,
	input  logic [ 14:0] tbl_data,
	input  logic         frame_start,
	output logic         busy,
	input  logic         px_hold,    // the final pass may not write its line's pixels yet (3D ring staging)
	output logic [  7:0] fp_line,    // the final pass's line
	output logic         fp_act,     // ... a line of it in progress
	// late-line read of slot ll_slot (unused: ll_ack and ll_q are tied low)
	input  logic [  1:0] ll_slot,
	output logic         ll_ack,
	output logic [ 22:0] ll_q,
	// polygon stream, re-sent for every line
	output logic         ps_line_req,
	output logic [  7:0] ps_line_y,
	input  logic         ps_valid,
	output logic         ps_ready,
	input  logic [  1:0] ps_type,   // 0 header, 1 vertex, 3 end of line
	input  logic [127:0] ps_data,   // a header beat's data (type 0)
	input  logic [127:0] ps_vdata,  // a vertex beat's data (type 1)
	// texture and palette VRAM (16-bit word at addr & ~1, any latency, answered in order)
	output logic         tex_req,
	output logic [ 18:0] tex_addr,
	input  logic         tex_valid,
	input  logic [ 15:0] tex_data,
	output logic         pal_req,
	output logic [ 16:0] pal_addr,
	input  logic         pal_valid,
	input  logic [ 15:0] pal_data,
	// finished pixels, line by line
	output logic         px_valid,
	output logic [  7:0] px_x,
	output logic [  7:0] px_y,
	output logic [ 22:0] px_color
);
	// With antialiasing the lower layer is a second RAM beside the top's, read at the same address. An
	// entry's coverage is split: the low two bits in the top's entry, the high three in the lower layer's at
	// the same address (written with every push-down; a lower-layer-only write keeps them). Both layers start a
	// line as the rear plane.

	logic adv_f, adv_m, adv_b;  // P0-P16, P17-P18 and P19-P20 each advance on their own
	localparam int EN1 = $clog2(EQT + 1), EN2 = $clog2(EQP + 1);
	logic [EN1-1:0] q1_n;  // pixels between P16 and P17
	logic [EN2-1:0] q2_n;  // ... and between P18 and P19
	logic [    4:0] cv_ra;  // P22's {span number, side}
	logic [   19:0] cv_q;  // ... its {cstart, cinc}
	wire  [   15:0] dcnt = dispcnt & ~{8'h00, !FEAT_FOG, !FEAT_FOG, !FEAT_EDGE, !FEAT_AA, 4'h0};
	wire  [    4:0] aref = alpharef;

	// Pipeline tags, declared before the line buffers use T20/T22 (Quartus needs struct-typed signals
	// declared before a member access).
	typedef struct packed {
		logic       lp;      // its line's parity (wk_tag and P20-P22 only)
		logic       v;       // stage holds a pixel
		logic       slot;    // its span descriptor
		logic       ghost;   // linear-path step only (no fetch, no write)
		logic       first;   // first pixel of the span
		logic       last;    // last pixel of the span (frees the slot)
		logic       covrst;  // first pixel of part 1 / part 3 (resets xcov)
		logic [1:0] part;
		logic [7:0] x;
		logic [9:0] ix;
	} ptag_t;
	ptag_t T0, T10, T13, T15, T17, T19, T20, T21, T22, wk_tag;

	function automatic [5:0] exp5(input [4:0] c);  // 5-bit -> 6-bit colour
		exp5 = (c != 0) ? {c, 1'b1} : 6'd0;
	endfunction

	// The palette-info address of a 4x4 texel: 0x20000 + (a & 0x1FFFC) / 2 (+ 0x10000 from slot 2 on). No
	// carries, just wires of the texel address.
	function automatic [18:0] s1addr(input [18:0] a);
		s1addr = {2'b01, a[18], a[16:2], 1'b0};
	endfunction

	wire [23:0] clearz = {clear_depth, 9'h1FF};

	// ------------------------------------------------------------------
	// line buffers
	// ------------------------------------------------------------------
	// Three lines in a ring, addressed {slot, x}: while line y renders, the final pass reads the lines behind
	// it and clears the oldest. One RAM a layer with one read port, shared: the pipeline's address when it
	// reads, else the final pass's.
	localparam int LW = 71;
	logic lbt_we, lbb_we;
	logic [9:0] lbt_waddr, lbb_waddr;
	logic [LW-1:0] lbt_wdata, lbb_wdata;
	logic [9:0] fpt_raddr, fpb_raddr;
	logic [LW-1:0] lt_top, lt_bot, fpt_q, fpb_q;

	logic       fp_rgnt;  // the final pass has the read this clock (the pipeline does not read)
	logic       adv;  // the pixel pipeline advances
	logic       fp_urg;  // the final pass waits for its read alone: P20 holds a clock for it
	wire  [1:0] sl20;

	wire        pp_rd = T20.v;  // the pipeline reads this clock
	wire  [1:0] s_cur;
	// the line slot of the P20 / P22 pixel (the front may be a line on)
	wire  [1:0] s_prev = (s_cur == 2'd0) ? 2'd2 : s_cur - 2'd1;
	logic [7:0] y;
	assign sl20 = (T20.lp == y[0]) ? s_cur : s_prev;
	wire [1:0] sl22 = (T22.lp == y[0]) ? s_cur : s_prev;
	genvar gv_g_lb;

	// The attribute's bits, beside the coverage (12:8), fog (15) and the opaque ID (29:24): 0 an edge pixel; 4 the
	// last opaque pixel here faced back; 17:16 its edge_kind; 22 something translucent is the last thing drawn
	// here; 21 a translucent ID counts here, whose number is in u_stencil. In the lower layer too: 1 a side edge
	// that the fill rules give this pixel, 2 it is flat.
	// The top layer's RAM entry is 60 bits. An entry whose alpha is not 31 holds no opaque pixel, so its opaque
	// ID is the clear plane's and it has no edge; its field holds the alpha instead. Layout: {cov[1:0], pid[5:4],
	// bit 22, bit 21, 00, bits 17, 16, 4, fog, alpha 31, depth, alpha or {edge, pid[3:0]}, colour}. Without
	// antialiasing the coverage is {flat, given, 0, left out, 0}, see edge_mark.

	localparam int LS = 60;
	function automatic [LS-1:0] lb_st(input [LW-1:0] e);
		lb_st = LS'({
			e[53:52],
			e[70:69],
			e[64:63],
			2'd0,
			e[59:58],
			e[51],
			e[57],
			e[22:18] == 5'd31,
			e[46:23],
			e[22:18] == 5'd31 ? {e[47], e[68:65]} : e[22:18],
			e[17:0]
		});
	endfunction
	// The lower layer's entry: {coverage[4:2] (the top's at this address), alpha 31, pid or {0, alpha}, bits 22,
	// 21, 1, 2, 17, 16, 4, fog, depth, colour}. Its own edge flag and coverage are never read.
	function automatic [59:0] lbb_st(input [LW-1:0] e);
		logic o;
		o = e[22:18] == 5'd31;

		lbb_st = {
			e[56:54],
			o,
			o ? e[70:65] : {1'b0, e[22:18]},
			e[64:63],
			e[48],
			e[49],
			e[59:58],
			e[51],
			e[57],
			e[46:23],
			e[17:0]
		};

	endfunction
	function automatic [LW-1:0] lbb_ld(input [59:0] r);
		logic o;
		o = r[56];
		lbb_ld = {
			o ? r[55:50] : clear_attr1[29:24],
			r[49:48],
			3'd0,
			r[45:44],
			r[42],
			r[59:57],
			2'd0,
			r[43],
			1'b0,
			r[46],
			r[47],
			1'b0,
			r[41:18],
			o ? 5'd31 : r[54:50],
			r[17:0]
		};
	endfunction
	function automatic [LW-1:0] lb_ld(input [LS-1:0] r);

		logic o;  // alpha is 31
		logic [59:0] ra;
		ra = 60'(r);
		o = ra[47];
		lb_ld = LW'({
			o ? {ra[57:56], ra[21:18]} : clear_attr1[29:24],
			ra[55:54],
			3'd0,
			ra[51:50],
			ra[48],
			3'd0,
			ra[59:58],
			ra[49],
			3'd0,
			o && ra[22],
			ra[46:23],
			o ? 5'd31 : ra[22:18],
			ra[17:0]
		});

	endfunction

	assign ll_ack = 1'b0;

	// One read port: the pipeline's address when P20 reads and advances (P21 uses the data of the clock its
	// pixel left P20), else the final pass's (fp_rgnt); both readers see the one output.
	wire pp_take = pp_rd && adv_b;

	assign fp_rgnt = !pp_take;

	wire  [   9:0] lb1_ra = pp_take ? {sl20, T20.x} : fpt_raddr;
	logic [LS-1:0] lb1_q;

	gpu3d_ram #(
		.W (LS),
		.AW(10)
	) u_top (
		.clk,
		.we   (lbt_we),
		.waddr(lbt_waddr),
		.wdata(lb_st(lbt_wdata)),
		.raddr(lb1_ra),
		.rdata(lb1_q)
	);

	generate
		for (gv_g_lb = 0; gv_g_lb < (TR3 ? 3 : 4); gv_g_lb = gv_g_lb + 1) begin : g_lq

		end
	endgenerate
	assign ll_q   = '0;
	assign lt_top = lb_ld(lb1_q);
	assign fpt_q  = lb_ld(lb1_q);

	// the lower layer, addressed like the top
	wire  [ 9:0] lbb_ra = pp_take ? {sl20, T20.x} : fpb_raddr;
	wire  [59:0] lbb_wst = lbb_st(lbb_wdata);
	logic [59:0] lbb1_q;

	gpu3d_ram #(
		.W (60),
		.AW(10)
	) u_bot (
		.clk,
		.we   (lbb_we),
		.waddr(lbb_waddr),
		.wdata(lbb_wst),
		.raddr(lbb_ra),
		.rdata(lbb1_q)
	);

	assign lt_bot = lbb_ld(lbb1_q);
	assign fpb_q  = lbb_ld(lbb1_q);

	// Shadow stencil, two bits a pixel, and beside it the ID of the last translucent polygon drawn on each layer:
	// {lower, top, stencil}. Two lines by y parity; the stencil stays from line to line and frame to frame.
	logic       st_we;
	logic [8:0] st_waddr;
	logic [1:0] st_rdata;
	localparam int STW = 14;
	logic [STW-1:0] st_wdata;
	wire  [STW-1:0] st_q;
	logic           st_clr;  // the front clears the stencil at clr_x of its line: read ...
	logic [    8:0] clr_x;
	logic           stc_v;  // ... and written a clock later, with the IDs as they are
	logic [    8:0] stc_a;
	gpu3d_ram #(
		.W (STW),
		.AW(9)
	) u_stencil (
		.clk,
		.we   (st_we),
		.waddr(st_waddr),
		.wdata(st_wdata),
		.raddr(st_clr ? {y[0], clr_x[7:0]} : {T20.lp, T20.x}),
		.rdata(st_q)
	);
	assign st_rdata = 2'(st_q);
	// line-buffer entry fields
	// The attribute keeps only the bits any write can set (0-4, 8-12, 15, 16-22, 24-29), packed to 24.
	function automatic [23:0] a_pack(input [31:0] a);
		a_pack = {a[29:24], a[22:16], a[15], a[12:8], a[4:0]};
	endfunction
	function automatic [31:0] a_unpack(input [23:0] p);
		a_unpack = {2'b0, p[23:18], 1'b0, p[17:11], p[10], 2'b0, p[9:5], 3'b0, p[4:0]};
	endfunction

	function automatic [23:0] e_depth(input [LW-1:0] e);
		e_depth = e[46:23];
	endfunction
	function automatic [31:0] e_attr(input [LW-1:0] e);
		e_attr = a_unpack(e[70:47]);
	endfunction

	// ------------------------------------------------------------------
	// line-buffer writes: the pixel pipeline (or a clear) has the write port; the final pass's clear of line
	// fp_y-1 waits for a clock in which nothing else writes the top layer
	// ------------------------------------------------------------------
	logic pxt_we, pxb_we;
	logic fp_run, fp_clr_req;
	logic [9:0] fp_clr_addr;
	logic [7:0] fp_y, fp_done;
	logic clr_we;
	logic rb_we;
	wire  fp_clr_ack = fp_clr_req && !pxt_we && !pxb_we && !clr_we && !rb_we;
	assign fp_line = fp_y;
	logic       frame_go;
	logic [7:0] lines_done;
	gpu3d_fpass u_fpass (
		.clk,
		.rst,
		.edl_on   (dcnt[5]),
		.dispcnt  (dcnt),
		.fog_color,
		.fog_offset,
		.rd_gnt   (fp_rgnt),
		.rd_urg   (fp_urg),
		.tbl_we,
		.tbl_sel,
		.tbl_addr,
		.tbl_data,
		.frame_go,
		.lines_done,
		.top_raddr(fpt_raddr),
		.bot_raddr(fpb_raddr),
		.top_q    (fpt_q),
		.bot_q    (fpb_q),
		.fp_clr_req,
		.fp_clr_addr,
		.fp_clr_ack,
		.px_hold,
		.fp_act,
		.fp_y,
		.fp_done,
		.fp_run,
		.px_valid,
		.px_x,
		.px_y,
		.px_color
	);

	logic [LW-1:0] pxt_wdata, pxb_wdata;
	wire [LW-1:0] clear_entry = {
		a_pack(clear_attr1 & 32'h3F008000),
		clearz,
		clear_attr1[20:16],
		exp5(clear_attr1[14:10]),
		exp5(clear_attr1[9:5]),
		exp5(clear_attr1[4:0])
	};
	// ---- the rear-plane bitmap (DISP3DCNT bit 14): before a line's polygons, with the pipeline empty, its
	// 256
	// colours (texture slot 2: 15 bits and opaque) and depths (slot 3: 15 bits and fog) are read through the
	// texture cache, a pixel's colour and depth in turn, at most 12 requests out, and written as the line's
	// clear.
	logic rear_go, rb_txd, rb_sel;  // all requested; the next answer is a depth; the pixel's write
	logic [8:0] rb_tx;  // the next request: {x, depth}
	logic [7:0] rb_x;  // the pixel written next
	logic [15:0] rb_col, rb_z;
	wire [ 7:0] rb_vx = rb_tx[8:1] + clear_off[7:0], rb_vy = y + clear_off[15:8];
	wire [ 4:0] rb_out = rb_tx[4:0] - {rb_x[3:0], 1'b0};
	wire        rb_req = rear_go && !rb_txd && rb_out < 5'd12;
	wire [18:0] rb_addr = {1'b1, rb_tx[0], rb_vy, rb_vx, 1'b0};
	wire        rear_end = rb_we && (&rb_x);
	always_ff @(posedge clk)
		if (rst || !rear_go) begin
			rb_tx  <= '0;
			rb_x   <= '0;
			rb_txd <= 1'b0;
			rb_sel <= 1'b0;
			rb_we  <= 1'b0;
		end else begin
			if (rb_req) {rb_txd, rb_tx} <= {1'b0, rb_tx} + 10'd1;
			if (tex_valid) begin
				rb_sel <= !rb_sel;
				if (rb_sel) rb_z <= tex_data;
				else rb_col <= tex_data;
			end
			rb_we <= tex_valid && rb_sel;
			if (rb_we) rb_x <= rb_x + 8'd1;
		end

	wire [LW-1:0] rear_entry = {
		a_pack({2'd0, clear_attr1[29:24], 8'd0, rb_z[15], 15'd0}),
		rb_z[14:0],
		9'h1FF,

		{5{rb_col[15]}},
		exp5(rb_col[14:10]),
		exp5(rb_col[9:5]),
		exp5(rb_col[4:0])
	};

	always_comb begin
		logic [9:0] ra;  // the rear plane goes into both layers
		ra = clr_we ? {s_cur, clr_x[7:0]} : rb_we ? {s_cur, rb_x} : fp_clr_addr;
		lbt_we = pxt_we || clr_we || rb_we || fp_clr_ack;
		lbt_waddr = pxt_we ? {sl22, T22.x} : ra;
		lbt_wdata = pxt_we ? pxt_wdata : rb_we ? rear_entry : clear_entry;
		lbb_we = pxb_we || clr_we || rb_we || fp_clr_ack;
		lbb_waddr = pxb_we ? {sl22, T22.x} : ra;
		lbb_wdata = pxb_we ? pxb_wdata : rb_we ? rear_entry : clear_entry;
	end

	logic        pp_tex_req;
	logic [18:0] pp_tex_addr;
	assign tex_req  = pp_tex_req;
	assign tex_addr = pp_tex_addr;
	logic [16:0] pp_pal_addr;
	logic        pp_pal_req;
	assign pal_req  = pp_pal_req;
	assign pal_addr = pp_pal_addr;

	// Keep the polygon mode, depth, fog, alpha and ID. Texture coordinate transforms are complete before
	// vertices get here. The other bits are masked before the header RAM.
	wire [127:0] render_header = {
		ps_data[127:64], ps_data[63:32] & 32'h3FFF_FFFF, ps_data[31:0] & 32'h3F1F_C830
	};

	typedef gpu3d_pkg::span_t span_t;
	span_t       fe_desc;
	logic        fe_wr;
	logic        nx_hold;
	wire         pipe_idle;
	logic  [1:0] pipe_lp;
	logic  [1:0] y3;

	gpu3d_front u_front (
		.clk,
		.rst,
		.dispcnt (dcnt),
		.fill_all(dispcnt[4] || dispcnt[5]),
		.alpharef(aref),
		.frame_start,
		.ps_line_req,
		.ps_line_y,
		.ps_valid,
		.ps_ready,
		.ps_type,
		.ps_data (render_header),
		.ps_vdata,
		.fe_desc,
		.fe_wr,
		.nx_full (nx_hold),
		.pipe_idle,
		.pipe_lp,
		.y,
		.y3,
		.clr_x,
		.clr_we,
		.st_clr,
		.rear_go,
		.rear_end,
		.lines_done,
		.lines_go(),
		.frame_go,
		.fp_done,
		.fp_run,
		.busy,
		.cv_ra,
		.cv_q
	);

	// ==================================================================
	// pixel pipeline: one pixel a clock
	// ==================================================================
	// A walker issues a span's pixels in order; every pixel carries its slot.
	//   P0      walker output (x, part)
	//   P1-P2   perspective numerator / denominator (DS interpolator)
	//   P3-P10  perspective factor, by reciprocal
	//   P11-P13 Z and the five attributes
	//   P14     toon lookup, texture address
	//   P15     texture request(s)        P17  texel decode, palette request(s)
	//   P19     palette data -> texel     P20  shading, line-buffer / stencil read
	//   P21     depth test, alpha test, shadow stencil
	//   P22     plot (write)
	// Three parts advance on their own, with queues between them: P0-P16 (adv_f), P17-P18 (adv_m) and P19-P20
	// (adv_b); P21-P22 always drain. P20 holds while a pixel of the same x is in P21 / P22.

	// The span stage writes the next span to sd_nx. The walker takes it into sd_cur, which P0-P13 read (a new
	// span starts once P0-P13 hold no pixel of the last one). The span's first pixel entering P14 copies it
	// to sd_late (P15-P16), and it goes on to sd_e17 (P17) and sd_late2 (P19-P22).
	span_t sd_nx, sd_cur, sd_late, sd_late2;
	logic  sd_late2_tx;  // sd_late2's texture format != 0 (textured)
	span_t sd_e17;  // the P17 pixel's descriptor

	// y mod 3, counted by gpu3d_front: the ring slot of the line being rendered
	assign s_cur = y3;
	logic nx_full;  // sd_nx holds a span not yet walked

	logic pipe_any;  // some stage holds a pixel
	logic wk_act;
	assign pipe_idle = !nx_full && !wk_act && !pipe_any;
	// The pipeline's spans and pixels by line parity: pixels counted in at P0 and out at P22, plus the
	// walker's and the next span.
	localparam int LPX = 23 + (EQT + EQP);
	localparam int LPW = $clog2(LPX + 1);
	logic [LPW-1:0] lp_n    [0:1];

	logic           wk_emit;
	always_ff @(posedge clk)
		for (int b = 0; b < 2; b++)
			if (rst) lp_n[b] <= '0;
			else lp_n[b] <= lp_n[b] + LPW'(wk_emit && wk_tag.lp == 1'(b)) - LPW'(T22.v && T22.lp == 1'(b));

	always_comb
		for (int b = 0; b < 2; b++)
			pipe_lp[b] = lp_n[b] != '0 || (wk_act && sd_cur.lp == 1'(b)) || (nx_full && sd_nx.lp == 1'(b));

	// DS attribute bits a polygon writes; shadow mask; textured
	function automatic [31:0] s_polyattr(input span_t d);
		s_polyattr = (d.attr & 32'h3F008000) | {27'b0, ~d.facing, 4'b0};
	endfunction
	function automatic s_mask(input span_t d);
		s_mask = (d.attr & 32'h3F000030) == 32'h00000030;
	endfunction
	function automatic s_textured(input span_t d);
		s_textured = dcnt[0] && d.texparam[28:26] != 0;
	endfunction

	// Tags as plain vectors (Yosys mishandles arrays of structs); T<n> is the struct view of stage n.
	localparam int TGW = 27;  // $bits(ptag_t)
	localparam int TV  = 25;  // ptag_t bit v
	localparam int TL  = 21;  // ptag_t bit last

	logic [TGW-1:0] tg                                                                    [0:22];

	// Delay lines for values that only pass through stages: a ring written on every adv at dly_wp, so the
	// copy in stage k is at dly_wp - (k+1), as a chain of registers enabled by adv would hold it.
	logic [    4:0] dly_wp;
	logic [   11:0] dt_x20;  // {lp, covrst, part, x} of the P20 pixel
	logic [    9:0] dt_ix10;  // ix of the P10 pixel (registered: the ring is read for P9)
	logic [    9:0] dt_ix9;
	// early depth's P13 {covrst, part, lp, x}
	localparam int EXW = 12;
	logic [EXW-1:0] ed_x13;
	// the clocks dly_wp moves on
	wire            dly_en = adv && !rst;

	logic [23:0] p13_z, p20_z;
	// a W-buffer's depth from the pixel's W (16 bits), see span_t
	function automatic [23:0] w_depth(input [23:0] w, input [2:0] sh);
		case (sh)
			3'd1:    w_depth = {4'd0, w[15:0], 4'd0};
			3'd2:    w_depth = {w[15:0], 8'd0};
			3'd5:    w_depth = {12'd0, w[15:4]};
			3'd6:    w_depth = {16'd0, w[15:8]};
			3'd7:    w_depth = {20'd0, w[15:12]};
			default: w_depth = w;
		endcase
	endfunction
	// Pixel numbers, the index of every per-pixel RAM and queue: in P13 to P16 (w13 counts, the others follow
	// with adv_f), next to enter P17 (r17) and P19 (r19), in P17, P18 (i17, i18) and P19 (i19).
	localparam int EQA = $clog2(EQT + EQP + 10);
	logic [EQA-1:0] w13, w14, w15, w16, r17, i17, i18, r19, i19;

	logic [35:0] dq;
	gpu3d_sram_en #(
		.W (36),
		.AW(EQA)
	) u_depth (
		.clk,
		.we   (adv_f && tg[13][TV]),
		.waddr(w13),
		.wdata(36'({ed_x13, p13_z})),
		.en   (adv_b),
		.raddr(i19),
		.rdata(dq)
	);
	assign p20_z  = dq[23:0];

	assign dt_x20 = {dq[32], dq[35], dq[34:33], dq[31:24]};

	gpu3d_dring u_dt10 (
		.clk,
		.we   (adv),
		.en   (dly_en),
		.wp   (dly_wp),
		.wdata(wk_tag.ix),
		.rdata(dt_ix9)
	);

	// register the ring's output with the stage, so P11's factor multiply starts from a register (timing)
	always_ff @(posedge clk) if (adv) dt_ix10 <= dt_ix9;
	logic [TGW-1:0] tg20f, tg10f;  // tg[20], tg[10] with those fields from the rings
	// (bit slices of ptag_t: {covrst, part, x} = [20:10], ix = [9:0]; a struct-typed local here made Yosys
	// drop everything after P20)
	wire [TGW-1:0] tg_dl = tg[10];  // the last divider stage
	assign tg20f = {dt_x20[11], tg[20][TGW-2:21], dt_x20[10:0], tg[20][9:0]};
	assign tg10f = {tg_dl[TGW-1:10], dt_ix10};

	assign T0    = tg[0];
	assign T10   = tg10f;
	assign T13   = tg[13];
	assign T15   = tg[15];
	assign T17   = tg[17];
	assign T19   = tg[19];
	assign T20   = tg20f;
	assign T21   = tg[21];
	assign T22   = tg[22];

	// ---------------- walker ----------------
	logic               wk_first;
	logic        [ 1:0] wk_k;
	logic signed [11:0] wk_x;
	span_t              wd;
	assign wd = sd_cur;
	logic early_busy;  // P0-P13 hold a pixel
	always_comb begin
		early_busy = 1'b0;
		for (int i = 0; i <= 13; i++) early_busy |= tg[i][TV];
		pipe_any = 1'b0;
		for (int i = 0; i <= 22; i++) pipe_any |= tg[i][TV];
		pipe_any |= q1_n != '0 || q2_n != '0;

	end
	function automatic seg_ne(input span_t d, input [1:0] k);  // segment k (1-3) has pixels
		seg_ne = d.en[k-2'd1] && d.sb[k-2'd1] < d.se[k-2'd1];
	endfunction
	logic wk_ghost, wk_last;

	wire        wk_go = wk_act;

	logic [3:2] wk_ne;  // seg_ne(sd_cur, 2 / 3)
	logic [1:0] wk_nk;  // next nonempty segment after wk_k (0: none)
	always_comb begin
		logic signed [11:0] sek;
		sek      = wd.se[wk_k-2'd1];
		// Only linear spans without DS_LIN17 start before a segment; with it every segment is walked from its
		// sb, so no pixel is a ghost.
		wk_ghost = 1'b0;
		wk_nk    = 2'd0;
		if (wk_k == 2'd1 && wk_ne[2]) wk_nk = 2'd2;
		else if (wk_k != 2'd3 && wk_ne[3]) wk_nk = 2'd3;
		wk_emit = wk_go && adv;
		wk_last = !wk_ghost && wk_x + 12'sd1 >= sek && wk_nk == 2'd0;
	end

	always_comb begin
		wk_tag        = '0;
		wk_tag.v      = wk_go;
		wk_tag.lp     = wd.lp;
		wk_tag.ghost  = wk_ghost;
		wk_tag.first  = wk_first;
		wk_tag.last   = wk_last;
		// P22 reads covrst only for the AA coverage, part also for the edge flags
		wk_tag.covrst = !wk_ghost && wk_x == wd.sb[wk_k-2'd1] && wk_k != 2'd2;
		wk_tag.part   = wk_k;
		wk_tag.x      = wk_x[7:0];
		wk_tag.ix     = 10'(wk_x - wd.xs);
	end

	// sd_nx is never written in a clock where the walker may load sd_cur from it (timing)

	// the span the walker loads next, and its first nonempty segment (0: nothing to draw). The segment
	// compares and the walk's start are taken with sd_nx, so sd_nx -> wk_x has no compare.
	span_t nx_d;
	assign nx_d = sd_nx;
	function automatic [1:0] first_k(input span_t d);
		first_k = seg_ne(d, 2'd1) ? 2'd1 : seg_ne(d, 2'd2) ? 2'd2 : seg_ne(d, 2'd3) ? 2'd3 : 2'd0;
	endfunction
	function automatic logic signed [11:0] start_x(input span_t d, input [1:0] k);
		start_x = (d.lin && !DS_LIN17) ? d.xs : d.sb[k-2'd1];
	endfunction
	logic        [ 1:0] nx_kq = 2'd0;
	logic        [ 3:2] nx_neq;
	logic signed [11:0] nx_x0q;
	wire         [ 1:0] fe_k = first_k(fe_desc);
	always_ff @(posedge clk)
		if (!rst && fe_wr) begin
			nx_kq  <= fe_k;
			nx_neq <= {seg_ne(fe_desc, 2'd3), seg_ne(fe_desc, 2'd2)};
			nx_x0q <= start_x(fe_desc, fe_k);
		end
	wire [1:0] nx_k = nx_kq;

	// a span loads once P0-P13 are empty

	wire       ld_ok = !early_busy;

	// The spans in the pipeline (loaded, last pixel not through P22) and the number of the last one out: the
	// front's coverage store (16 spans) and the descriptor queues hold a span until then, so the walker takes
	// (or drops) a span only within 12 numbers of it.
	logic [3:0] sp_n, sp_out, sp_ci;  // sp_ci: d22.ci, assigned after d22's declaration (Quartus)
	wire  [3:0] sp_d = nx_d.ci - sp_out;

	wire        sp_ok = sp_n == 4'd0 || sp_d <= 4'd12;

	logic       sd_load;
	always_ff @(posedge clk)
		if (rst) sp_n <= 4'd0;
		else begin
			sp_n <= sp_n + 4'(sd_load) - 4'(T22.v && T22.last);
			if (sd_load && (sp_n == 4'd0))
				// (an empty pipeline: dropped spans took numbers since)
				sp_out <= nx_d.ci - 4'd1;
			else if (T22.v && T22.last) sp_out <= sp_ci;
		end
	assign nx_hold = nx_full;
	// The span's attribute bases and linear steps (abase, aqs) are not in sd_cur but in u_dram, written with
	// it. A load waits for P0-P13 to empty, so P10 first reads them well after the write.

	assign sd_load = !rst && !wk_act && nx_full && nx_k != 2'd0 && ld_ok && sp_ok;

	localparam int DW = 80;
	logic [   4:0][15:0] sd_aqs;
	logic [DW-1:0]       sd_dq;

	gpu3d_dword u_dram (
		.clk,
		.we(sd_load),
		.wd(DW'({nx_d.abase, nx_d.aqs})),
		.q (sd_dq)
	);
	assign sd_aqs = sd_dq[79:0];

	always_ff @(posedge clk) begin
		if (rst) begin
			wk_act  <= 1'b0;
			nx_full <= 1'b0;
		end else begin
			if (fe_wr) begin
				sd_nx   <= fe_desc;
				nx_full <= 1'b1;
			end
			// load: first nonempty segment; a linear span without DS_LIN17 walks from xs, so its steppers
			// start at ix = 0
			if (!wk_act && nx_full) begin
				if (!(!sp_ok))
					if (nx_k == 2'd0) nx_full <= 1'b0;  // nothing to draw

					else if (ld_ok) begin

						nx_full  <= 1'b0;
						sd_cur   <= nx_d;

						wk_ne    <= nx_neq;
						wk_act   <= 1'b1;
						wk_k     <= nx_k;
						wk_x     <= nx_x0q;
						wk_first <= 1'b1;
					end
			end else if (wk_emit) begin
				wk_first <= 1'b0;
				wk_x     <= wk_x + 12'sd1;
				if (!wk_ghost && wk_x + 12'sd1 >= wd.se[wk_k-2'd1]) begin
					if (wk_nk == 2'd0) wk_act <= 1'b0;
					else begin
						wk_k <= wk_nk;
						if (!wd.lin || DS_LIN17) wk_x <= wd.sb[wk_nk-2'd1];
					end
				end
			end
		end
	end

	// ---------------- per-stage data ----------------
	// x * w0 is multiplied from P1's registers; p2_num is the product's register
	logic [15:0] p1_wl;
	// The denominator x * w0 + (xdiff - x) * w1 is one sum-of-two multiply in P2; its zero tests come from
	// the operands.
	logic [9:0] p1_ix, p1_xr;
	logic p1_z1, p1_z2;  // x * w0 = 0, (xdiff - x) * w1 = 0
	logic [31:0] p2_num;
	logic [24:0] p2_den;
	logic p2_den0, p2_256;
	localparam int DVL = 10;  // the last divider stage

	logic [ 7:0] pd_q  [3:11];
	logic        pd_z  [3:11];  // denominator 0: factor 0
	logic        pd_256[3:11];  // factor exactly 256

	// The perspective factor by reciprocal. q = floor(256 * m1 / den) with m1 = num >> 8 < den, so q < 256
	// (256 and den = 0 are flagged): P3 den's leading zeros; P4 m1 and den normalised by multiplies by 2^lz;
	// P5 table read; P6 q0 = (mn * R) >> 26 (q or q - 1); P7 (q0 + 1) * dn; P8 picks q0 or q0 + 1 by
	// comparing that product with 256 * mn. P9 and P10 carry q. r3_oh is 2^lz as P3 finds it (den's leading
	// one, mirrored; den = 0 gives 2^24, as den = 1): one-hot, the operand of both normalising multiplies.
	logic [24:0] r3_oh;
	logic [23:0] r3_m1;
	logic [24:0] r3_den, r4_mn, r4_dn, r5_mn, r5_dn;
	// q0 is q or q - 1 (R = floor(2^20 / (1025 + i)), mn < dn, dn >= 2^24: q0 >= 256 * mn / dn - 0.75), so
	// 256 * mn - (q0 + 1) * dn lies in [-dn, dn) and the sign of its low 26 bits is the compare.
	logic [17:0] r6_mn;
	// kept a fabric register: packed into the multiplier's input register it failed hold across the DSP's
	// clock skew
	(* preserve *)logic [24:0] r6_dn;
	logic [17:0] r7_mn;
	logic [9:0] r6_q0, r7_q0;
	logic [25:0] r7_p;

	wire  [25:0] r7_d = {r7_mn, 8'b0} - r7_p;  // 256 * mn - (q0 + 1) * dn, mod 2^26
	wire         r7_ge = !r7_d[25];

	wire  [10:0] next_q = {1'b0, r6_q0} + 11'd1;
	logic [10:0] fr_q;
	// The read is registered and advances with adv (the table's clock enable), so fr_q always belongs to the
	// P5 pixel.

	gpu3d_frecip u_frecip (
		.clk,
		.en  (adv),
		.addr(r4_dn[23:14]),
		.q   (fr_q)
	);

	always_ff @(posedge clk)
		if (adv) begin
			logic [24:0] oh;
			logic        seen;
			oh   = '0;
			seen = 1'b0;
			for (int i = 24; i >= 0; i--) begin
				oh[24-i] = p2_den[i] && !seen;
				seen     = seen || p2_den[i];
			end
			if (!seen) oh[24] = 1'b1;

			r3_oh     <= oh;
			r3_m1     <= p2_num[31:8];
			r3_den    <= p2_den;
			r4_mn     <= 25'(50'(r3_m1) * 50'(r3_oh));
			r4_dn     <= 25'(50'(r3_den) * 50'(r3_oh));
			r5_mn     <= r4_mn;
			r5_dn     <= r4_dn;
			r6_q0     <= 10'((36'(r5_mn) * 36'(fr_q)) >> 26);
			r6_mn     <= r5_mn[17:0];
			r6_dn     <= r5_dn;
			r7_p      <= 26'(next_q * r6_dn);
			r7_q0     <= r6_q0;
			r7_mn     <= r6_mn;

			pd_q[8]   <= 8'(r7_q0 + 10'(r7_ge));

			pd_q[9]   <= pd_q[8];
			pd_q[10]  <= pd_q[9];
			pd_z[3]   <= p2_den0;
			pd_256[3] <= p2_256;
			for (int i = 4; i <= 10; i++) begin
				pd_z[i]   <= pd_z[i-1];
				pd_256[i] <= pd_256[i-1];
			end
		end

	logic [16:0] p11_lf;  // linear spans: f = floor((ix << 17) / xdiff) of the P11 pixel
	logic [ 9:0] p11_ix;
	// 2^17 - f (mod 2^17) and f = 0 (2^17 - f is then 2^17), from the registered f (timing)
	wire  [16:0] p11_lfn;
	wire         p11_lf0;

	assign {p11_lf0, p11_lfn} = 18'(18'h20000 - {1'b0, p11_lf});

	// P12-P13: each attribute as one multiply-add in a DSP, left * (2^17 - f) + right * f, >> 17: f is the
	// linear
	// 17-bit factor, or (the perspective factor) << 9. DS: s, t with snap go up to a whole texel (16 units) from less
	// than 1/32 unit below it.

	logic [4:0][16:0] p12_left, p12_right;
	logic [17:0] p12_left_weight, p12_right_weight;
	logic [4:0][15:0] p13_weighted;

	genvar k;
	generate
		for (k = 0; k < 5; k = k + 1) begin : g_channel
			(* multstyle = "dsp" *) wire signed [35:0] sum;
			assign sum = $signed(
				p12_left[k]
			) * $signed(
				{1'b0, p12_left_weight}
			) + $signed(
				p12_right[k]
			) * $signed(
				{1'b0, p12_right_weight}
			);
			if (k >= 3) assign p13_weighted[k] = {sum[32:21] + 12'(sd_cur.snap[k-3] && (&sum[20:12])), sum[20:17]};
			else assign p13_weighted[k] = sum[32:17];
		end
	endgenerate

	logic [ 9:0]       p12_ta;  // toon: the same for the red without the 0xF fill
	logic [17:0]       p12_tf;
	logic [ 8:0]       p12_tc;

	logic [ 8:0]       p13_tv;  // ... the result (the toon index << 4)

	logic [ 8:0]       tv13;  // ... as read (lane 0)
	logic [35:0]       p12_zm;

	logic [ 4:0][15:0] p13_av;
	assign tv13 = p13_av[0][8:0];
	// P14 onward: Z, vertex colour {b, g, r} and toon colour pass through in per-pixel RAMs
	logic [17:0] p19_sv, p20_sv;
	logic [5:0] p19_tr6;  // highlight: the fill-less red >> 3 of the P19 pixel
	logic [14:0] p14_toon, p19_toon;
	localparam int SVW = 18;
	wire  [SVW-1:0] dsv_wd = SVW'({p13_tv[8:3], p13_av[2][8:3], p13_av[1][8:3], p13_av[0][8:3]});
	logic [SVW-1:0] dsv_q;
	assign p19_sv  = dsv_q[17:0];
	assign p19_tr6 = dsv_q[5:0];
	logic [SVW-1:0] p14_dsv;  // P13's colours beside P14's toon colour, one word a pixel
	always_ff @(posedge clk) if (adv_f) p14_dsv <= dsv_wd;

	gpu3d_sram_en #(
		.W (15 + SVW),
		.AW(EQA)
	) u_dst (
		.clk,
		.we   (adv_f && tg[14][TV]),
		.waddr(w14),
		.wdata({p14_toon, p14_dsv}),
		.en   (adv_b),
		.raddr(r19),
		.rdata({p19_toon, dsv_q})
	);

	// toon table: a RAM read for the pixel entering P14, output p14_toon (the address holds while the
	// pipeline stalls)
	logic [4:0] p14_toon_a;
	gpu3d_ram #(
		.W    (15),
		.AW   (5),
		.STYLE("MLAB")
	) u_toon (
		.clk,
		.we   (tbl_we && tbl_sel == 2'd0),
		.waddr(tbl_addr),
		.wdata(tbl_data),
		.raddr(adv ? tv13[8:4] : p14_toon_a),
		.rdata(p14_toon)
	);
	logic [18:0] p15_ta;  // texel address
	wire  [18:0] p15_s1 = s1addr(p15_ta);  // 4x4 slot-1 palette-info address
	wire         p15_slot1 = p15_ta[18:17] == 2'b01;  // the texel address is in slot 1
	logic p16_slot1, p17_slot1;
	logic p16_b1, p17_b1;  // texel address bit 0 (byte select)
	logic [1:0] p15_ss, p16_ss, p17_ss;  // s & 3 (sub-byte texel select)
	logic p15_sent, p17_sent;
	logic [1:0] p15_ntex, p16_ntex, p17_ntex;  // texture reads
	logic p15_tex;  // p14_tex a stage on
	logic [3:0] p16_cd, p17_cd;

	logic [1:0] p18_npal, p19_npal;  // palette reads

	logic [1:0] p18_mix, p19_mix;  // 1: 1:1, 2: 5:3, 3: 3:5
	logic p18_c4, p19_c4;  // a 4x4 block in palette mode 1 or 3
	logic [15:0] p18_tc, p19_tc;  // texel colour when no palette read
	logic [4:0] p18_ta, p19_ta;  // texel alpha

	logic [4:0] p20_tal;
	logic [17:0] p20_hl, p20_tt;  // toon colour and texel, 6 bits per channel
	logic [22:0] p21_sh, p22_sh;  // shaded pixel {a, b, g, r}
	logic [23:0] p21_z, p22_z;
	logic p22_kill, p22_bot, p22_low;
	logic [1:0] p22_sv;  // the stencil at x, with a mask's new bits
	logic [5:0] p22_tt, p22_tl;  // the translucent IDs at x: top, lower
	logic [31:0] p22_dattr;  // the destination attribute at plot time
	logic [LW-1:0] p22_top, p22_lo;  // line-buffer entries read at x
	logic [10:0] xcov;  // bit 10: past 32 x 32 (coverage saturated; xcov only grows)

	// descriptor of the pixel in stage N
	span_t d0, d1, d11, d12, d13, d14, d15, d17, d19, d20, d21, d22;

	localparam int TF = 22;

	assign d0    = sd_cur;
	assign d1    = sd_cur;

	assign d11   = sd_cur;
	assign d12   = sd_cur;
	assign d13   = sd_cur;
	assign d14   = d15;
	assign d15   = sd_late;
	assign d17   = sd_e17;
	assign d19   = d20;
	assign d20   = sd_late2;
	assign d21   = sd_late2;
	assign d22   = sd_late2;
	assign sp_ci = d22.ci;

	// ---------------- texture / palette response FIFOs ----------------
	// Requests go out in order; responses are queued (any latency) and consumed in order by P17 (texture) and
	// P19 (palette), from MLAB.
	localparam int QA = EQW;
	localparam int QB = EQWP;  // the palette's
	localparam int QN = QA + 1, QM = QB + 1;
	logic [QA-1:0] tq_rd, tq_wr;
	logic [QB-1:0] pq_rd, pq_wr;
	logic [QA:0] tq_n;
	logic [QB:0] pq_n;
	logic tq_pop, pq_pop;
	logic [QA-1:0] tq_rd_a, tq_rd_s;  // the pointers and counts after this cycle's pops, advancing or not
	logic [QB-1:0] pq_rd_a, pq_rd_s;
	logic [QA:0] tq_n_a, tq_n_s;
	logic [QB:0] pq_n_a, pq_n_s;
	logic [15:0] tq_h0, pq_h0;
	// (rear_go: the answers are the bitmap's, the queue stays empty)
	wire fq_rst = rst || frame_go || rear_go;
	// The texel queue's head is kept in a register (tq_hq = the word at tq_rd), with the MLAB read one slot
	// ahead, so the path to the stall logic starts at a flip-flop (timing).
	logic [15:0] tq_hq, tq_m1;
	wire [QA-1:0] tq_rd1 = tq_rd + 1'b1;
	wire          tq_we = tex_valid && !fq_rst;
	gpu3d_lram #(
		.W (16),
		.AW(QA),
		.FE(QFE)
	) u_tq (
		.clk,
		.we   (tq_we),
		.waddr(tq_wr),
		.wdata(tex_data),
		.raddr(tq_rd1),
		.rdata(tq_m1)
	);
	assign tq_h0 = tq_hq;

	gpu3d_lram #(
		.W (16),
		.AW(QB),
		.FE(QFE)
	) u_pq (
		.clk,
		.we   (pal_valid && !fq_rst),
		.waddr(pq_wr),
		.wdata(pal_data),
		.raddr(pq_rd),
		.rdata(pq_h0)
	);
	// a pixel that needs two entries takes the first one a clock early
	logic p17_w0v, p19_w0v;  // first entry held
	logic [15:0] p17_w0, p19_w0;
	always_ff @(posedge clk) begin
		if (fq_rst) begin
			tq_rd <= '0;
			tq_wr <= '0;
			tq_n  <= '0;
			pq_rd <= '0;
			pq_wr <= '0;
			pq_n  <= '0;
		end else begin
			if (tex_valid) tq_wr <= tq_wr + 1'b1;
			if (pal_valid) pq_wr <= pq_wr + 1'b1;
			// pops are selected by adv at the last mux (timing)
			tq_rd <= adv_m ? tq_rd_a : tq_rd_s;
			pq_rd <= adv_b ? pq_rd_a : pq_rd_s;
			tq_n  <= adv_m ? tq_n_a : tq_n_s;
			pq_n  <= adv_b ? pq_n_a : pq_n_s;

		end
	end

	// ---------------- texture lookup: wrap / clamp into P14, address into P15 ----------------
	logic [18:0] tx_a;

	logic [9:0] tx_sw, tx_tw;
	logic [9:0] p14_sw, p14_tw;
	logic p14_tex;  // the pixel reads texture
	function automatic logic [9:0] tex_wrap(input logic [11:0] pos, input logic [2:0] size,
											input logic repeat_, flip);
		logic [9:0] mask;
		logic [7:0] upper;
		logic clamp_high, mirror, pass;
		for (int i = 0; i < 10; i++) mask[i] = i < 3 || size >= 3'(i - 2);
		upper      = pos[10:3];
		clamp_high = !repeat_ && !pos[11] && (pos[10] || |(pos[9:0] & ~mask));
		// odd repeats reflect the low bits, including negative positions

		mirror     = upper[size] && flip && repeat_;

		pass       = repeat_ || !pos[11];
		return mask & ({10{clamp_high}} | ((pos[9:0] ^ {10{mirror}}) & {10{pass}}));
	endfunction

	assign tx_sw = tex_wrap(p13_av[3][15:4], d13.texparam[22:20], d13.texparam[16], d13.texparam[18]);
	assign tx_tw = tex_wrap(p13_av[4][15:4], d13.texparam[25:23], d13.texparam[17], d13.texparam[19]);
	always_comb begin
		logic [2:0] szs;
		logic [9:0] t, col;
		logic [19:0] off;
		logic [18:0] base, sc;
		logic        f5;
		logic [31:0] tp;
		tp   = d14.texparam;
		szs  = tp[22:20];
		base = {tp[15:0], 3'b0};
		f5   = tp[28:26] == 3'd5;
		// A 4x4 block uses t/4 with the normal row stride and the low two bits of t in place of s's. Select t
		// before the size shift.
		t    = f5 ? {2'b0, p14_tw[9:2]} : p14_tw;

		col  = f5 ? {p14_sw[9:2], p14_tw[1:0]} : p14_sw;

		off  = ({7'b0, t, 3'b0} << szs) | {10'b0, col};
		case (tp[28:26])
			3'd2:    sc = 19'(off >> 2);
			3'd3:    sc = 19'(off >> 1);
			3'd7:    sc = 19'(off << 1);
			default: sc = 19'(off);
		endcase
		tx_a = base + sc;

	end

	// ---------------- P17: texel decode, palette addresses ----------------
	logic [1:0] tx_npal, tx_mix;
	logic tx_c4;
	logic [16:0] tx_pa0, tx_pa1;
	logic [15:0] tx_tc;
	logic [ 4:0] tx_ta;
	// One adder for the palette address: base + a per-format offset. The palette base (texpal << 4) has its
	// low 4 bits clear and 4x4 adds info << 2.
	always_comb begin
		logic [15:0] w, info;
		logic [7:0] byt, px8, val;
		logic [4:0] a0;
		logic [16:0] pbase, off;
		logic [1:0] md, k;
		logic [31:0] tp;
		tp      = d17.texparam;
		pbase   = (tp[28:26] == 3'd2) ? {1'b0, d17.texpal, 3'b0} : {d17.texpal, 4'b0};
		w       = (p17_ntex == 2'd2) ? p17_w0 : tq_h0;  // 4x4: the texel word came first
		byt     = p17_b1 ? w[15:8] : w[7:0];
		a0      = tp[29] ? 5'd0 : 5'd31;
		tx_npal = 2'd1;
		tx_mix  = 2'd0;
		tx_tc   = '0;
		tx_ta   = 5'd31;
		tx_c4   = 1'b0;
		px8     = '0;
		val     = '0;
		info    = '0;
		md      = '0;
		k       = 2'd0;
		off     = '0;
		case (tp[28:26])
			3'd7: begin
				tx_tc   = w;
				tx_ta   = w[15] ? 5'd31 : 5'd0;
				tx_npal = 2'd0;
			end
			3'd5: begin
				// compressed: texel word, then palette-info word (slot 1 alone when the texel address is
				// itself in slot 1); colour k of the block's palette at pb + 2k, pb = base + (info << 2)
				info  = tq_h0;
				val   = p17_slot1 ? 8'd0 : (byt >> (2 * p17_ss));
				md    = info[15:14];
				tx_c4 = md[0];
				case (val[1:0])
					2'd0: ;
					2'd1: k = 2'd1;
					2'd2: begin
						if (md == 2'd1 || md == 2'd3) begin
							tx_npal = 2'd2;
							tx_mix  = (md == 2'd1) ? 2'd1 : 2'd2;
						end else k = 2'd2;
					end
					default: begin
						if (md == 2'd2) k = 2'd3;
						else if (md == 2'd3) begin
							tx_npal = 2'd2;
							tx_mix  = 2'd3;
						end else begin
							tx_npal = 2'd0;
							tx_tc   = 16'd0;
							tx_ta   = 5'd0;
						end
					end
				endcase
				// (+ k[1] at bit 2 is the adder's carry in, below)
				off = {1'b0, info[13:0], k[0], 1'b0};
			end
			3'd1: begin
				tx_ta = 5'({byt[7:5], 2'b0} + {3'b0, byt[7:6]});
				off   = {11'b0, byt[4:0], 1'b0};
			end
			3'd2: begin
				px8   = (byt >> {p17_ss, 1'b0}) & 8'h3;
				tx_ta = (px8 == 0) ? a0 : 5'd31;
				off   = {14'b0, px8[1:0], 1'b0};
			end
			3'd3: begin
				px8   = p17_ss[0] ? {4'b0, byt[7:4]} : {4'b0, byt[3:0]};
				tx_ta = (px8 == 0) ? a0 : 5'd31;
				off   = {12'b0, px8[3:0], 1'b0};
			end
			3'd4: begin
				tx_ta = (byt == 0) ? a0 : 5'd31;
				off   = {8'b0, byt, 1'b0};
			end
			default: begin  // 6: A5I3
				tx_ta = byt[7:3];
				off   = {13'b0, byt[2:0], 1'b0};
			end
		endcase
		// DS: 4x4's pb + 4k carries out of the info field into the address
		tx_pa0 = {15'(pbase[16:2] + off[16:2] + 15'(tp[28:26] == 3'd5 && k[1])), off[1:0]};

		tx_pa1 = {tx_pa0[16:2], 2'b10};  // pb + 2 (two-colour 4x4 modes)
	end

	// ---------------- P19: texel colour from the palette ----------------
	// DS: a 4x4 block in palette mode 1 or 3 has colours of 6 bits, c0 + c1 or (5 c0 + 3 c1) / 4 where they mix, else
	// c << 1
	logic [15:0] tx_col;
	logic [ 5:0] mixed_b;
	wire  [11:0] mixed_rg;
	gpu3d_palette_mix_pair u_mix_rg (
		.first_colour (p19_w0[9:0]),
		.second_colour(pq_h0[9:0]),
		.mode         (p19_mix),
		.colour       (mixed_rg)
	);
	always_comb begin
		logic [4:0] b0, b1, heavy;
		logic [5:0] sum;
		logic [6:0] part;
		logic [7:0] weighted;
		tx_col   = (p19_npal == 2'd0) ? p19_tc : pq_h0;
		b0       = p19_w0[14:10];
		b1       = pq_h0[14:10];
		heavy    = p19_mix == 2'd2 ? b0 : b1;
		sum      = {1'b0, b0} + {1'b0, b1};
		part     = {1'b0, sum} + {2'b0, heavy};
		weighted = {2'b0, sum} + {part, 1'b0};
		mixed_b  = p19_mix == 2'd1 ? sum : weighted[7:2];
	end

	// ---------------- P20: shading ----------------
	// (declared before the shade pairs that read them: a use before the declaration is an implicit 1-bit net
	// in some tools)
	logic [4:0] palpha, talpha;
	logic [1:0]      blend;
	logic [2:0][5:0] shade_rgb;
	logic [4:0]      shade_alpha;
	// The shade pairs make the P20 colour and alpha of every pixel. An untextured pixel goes in as a decal
	// with texel alpha 0, which gives the vertex colour.

	// The pairs' selects that depend on the span alone (decal, the texel alpha weights) and the wireframe
	// test (polygon alpha 0) are registered at P19 -> P20, so the DSP inputs start at flip-flops (timing).

	logic p20_shdec, p20_wire;
	logic [4:0] p20_pa;  // the polygon's alpha, registered for the same reason

	wire sh_decal = p20_shdec;

	wire sh_wire = p20_wire;

	logic [5:0] p20_wx, p20_wy;

	gpu3d_shade_pair u_rg (
		.decal    (sh_decal),
		.wx       (p20_wx),
		.wy       (p20_wy),
		.lo_t     (p20_tt[5:0]),
		.lo_v     (p20_sv[5:0]),
		.hi_t     (p20_tt[11:6]),
		.hi_v     (p20_sv[11:6]),
		.lo_colour(shade_rgb[0]),
		.hi_colour(shade_rgb[1])
	);
	wire [5:0] alpha;
	gpu3d_shade_pair #(
		.ALPHA_TOP(1'b1)
	) u_ba (
		.decal    (sh_decal),
		.wx       (p20_wx),
		.wy       (p20_wy),
		.lo_t     (p20_tt[17:12]),
		.lo_v     (p20_sv[17:12]),
		.hi_t     ({1'b0, talpha}),
		.hi_v     ({1'b0, palpha}),
		.lo_colour(shade_rgb[2]),
		.hi_colour(alpha)
	);
	assign shade_alpha = alpha[4:0];

	// operands: vertex colour after toon / highlight, texel

	always_comb begin
		blend  = d20.attr[5:4];
		palpha = p20_pa;
		talpha = p20_tal;

	end
	// The highlight addition (the toon colour added per channel, saturated at 63) is P22's, one stage after
	// the shade pairs (timing). p21_sh's other readers take only its alpha, which the addition does not
	// change.
	logic        p21_hon;  // the P21 pixel takes the highlight addition
	logic [17:0] p21_hl;  // ... its toon colour {b, g, r}, 6 bits per channel
	function automatic [22:0] hilite_add(input [22:0] sh, input [17:0] hl);
		logic [6:0] sr, sg, sb;
		sr = {1'b0, sh[5:0]} + {1'b0, hl[5:0]};
		sg = {1'b0, sh[11:6]} + {1'b0, hl[11:6]};
		sb = {1'b0, sh[17:12]} + {1'b0, hl[17:12]};
		return {sh[22:18], sb[6] ? 6'd63 : sb[5:0], sg[6] ? 6'd63 : sg[5:0], sr[6] ? 6'd63 : sr[5:0]};
	endfunction
	wire         p20_hon = blend == 2 && dcnt[1];
	logic [22:0] p21_shh;  // the P21 pixel's colour with the highlight addition
	always_comb begin

		p21_shh = p21_hon ? hilite_add(p21_sh, p21_hl) : p21_sh;

	end
	logic [22:0] rp_col;
	always_comb begin
		logic [5:0] rp_r, rp_g, rp_b;
		logic [4:0] rp_a;
		begin
			{rp_b, rp_g, rp_r} = shade_rgb;
			rp_a               = shade_alpha;
		end
		if (sh_wire) rp_a = 5'd31;  // wireframe (polygon alpha 0)
		rp_col = {rp_a, rp_b, rp_g, rp_r};
	end

	// ---------------- P21: depth test, shadow stencil ----------------
	logic dt_pass, dt_bot;
	logic dt_low;  // the lower layer's own depth test passes
	logic [31:0] dt_attr;
	logic [ 1:0] dt_sv;  // mask: new stencil value
	// DS depth test. One comparison per layer (one subtract gives the equal window, = and <). At equal depth a
	// line that faces front passes where the last opaque pixel faced back.
	function automatic [2:0] dcmp(input [23:0] dstz, input [23:0] z, input wbuf);
		// {equal window, z = dstz, z < dstz}
		logic signed [25:0] diff;
		diff = $signed({2'b0, dstz}) - $signed({2'b0, z});
		// equal window: |diff| <= 255 (W-buffer) or < 512 (Z), from the high bits
		dcmp[2] = wbuf ? (diff[25:8] == 0 || (&diff[25:8] && diff[7:0] != 0)) :
			(diff[25:9] == 0 || (&diff[25:9] && diff[8:0] != 0));
		dcmp[1] = diff == 0;
		dcmp[0] = !diff[25] && diff != 0;
	endfunction
	function automatic dsel(input [2:0] c, input [31:0] dstattr, input eq, input facing);
		dsel = eq ? c[2] : c[0] || c[1] && facing && dstattr[4];
	endfunction
	// DS: where two polygons share an edge and are equally deep, the one that has the edge's pixels by the fill
	// rules ends up on top, also if it is drawn later. A left edge has them unless it is X-major and rising, a
	// right edge only then; of a level edge the first line has them, the last one not. edge_kind is {1, flat} on
	// the side that has them (own) or on the other, else {0, -}: the other's goes into the line buffer, and own
	// passes at equal depth where it finds the same, but not with a back face over a front one.
	function automatic [1:0] edge_kind(input own, input span_t d, input [1:0] part);
		logic [1:0] k;
		k = part[1] ? d.rk : d.lk;
		if (part[0]) edge_kind = {((k == 2'b10) == part[1]) == own, k[1]};
		else edge_kind = {d.yedge[0] && d.yedge[1] == own, 1'b1};
	endfunction
	function automatic edge_wins(input [1:0] k, input [31:0] dstattr, input facing);
		edge_wins = k[1] && dstattr[17] && !dstattr[22] && k[0] == dstattr[16] && (facing || dstattr[4]);
	endfunction
	// An opaque pixel's side edge for the last step without antialiasing: {flat, the fill rules give it the pixel,
	// they leave it out}. An upright right edge counts as given here.
	function automatic [2:0] edge_mark(input span_t d, input [1:0] part);
		logic [1:0] k;
		logic       own;
		k         = part[1] ? d.rk : d.lk;
		own       = part[1] ? k[1] != k[0] : k != 2'b10;
		edge_mark = {k[1], own, !own} & {3{part[0]}};
	endfunction
	always_comb begin
		logic [31:0] ta, ba;
		logic [1:0] k;
		logic eq, b0, wb, fc;
		logic [2:0] ct, cb;
		logic t_top, t_bot_ta, t_bot_ba;
		ta       = e_attr(lt_top);
		ba       = e_attr(lt_bot);
		eq       = d21.attr[14];
		wb       = d21.wbuf;
		fc       = d21.facing && d21.attr[5:4] != 2'd3;  // DS: masks and shadows pass only where nearer
		ct       = dcmp(e_depth(lt_top), p21_z, wb);
		cb       = dcmp(e_depth(lt_bot), p21_z, wb);
		t_top    = dsel(ct, ta, eq, fc);
		t_bot_ta = dsel(cb, ta, eq, fc);
		t_bot_ba = dsel(cb, ba, eq, fc);
		dt_low   = t_bot_ba;
		k        = edge_kind(1'b1, d21, T21.part);
		if (!eq && d21.attr[5:4] != 2'd3) begin
			if (ct[1] && edge_wins(k, ta, fc)) t_top = 1'b1;
			if (cb[1] && edge_wins(k, ba, fc)) t_bot_ba = 1'b1;
		end
		// mask: stencil bit 0 = top fails, bit 1 = lower fails, or without antialiasing and an edge the top; both
		// stay set
		dt_sv    = st_rdata | {!(dcnt[4] || ta[0] ? t_bot_ba : t_top), !t_top};
		// shadows: stencil bit 0 picks the layer, bit 1 keeps the edge flags; the attribute tested stays the
		// top one even on the lower layer
		b0 = 1'b0;
		if (d21.attr[5:4] == 2'd3 && !s_mask(d21)) begin
			b0 = !st_rdata[0];
			if (!st_rdata[1]) ta[0] = 1'b0;
		end
		dt_pass = 1'b0;
		dt_bot  = b0;
		dt_attr = ta;
		if (d21.attr[5:4] == 2'd3 && !s_mask(d21) && st_rdata == 0) dt_pass = 1'b0;

		else if (b0 ? t_bot_ta : t_top) dt_pass = 1'b1;
		else if (ta[0] && !b0 && t_bot_ba) begin
			dt_pass = 1'b1;
			dt_bot  = 1'b1;
			dt_attr = ba;
		end
	end

	// ---------------- P22: alpha blend, plot, writes ----------------
	// The two weights sum to 32, so both products fit the DSP with no add around it. alpha + 1 is registered
	// with the P22 pixel.
	logic [5:0] p22_src_f;

	// bl: the blended rgb; tid: the last translucent ID drawn on this layer. An opaque pixel leaves that ID as it
	// is (DS), so the same polygon ID isn't drawn over it again. A shadow also stops at its ID under it. One of
	// alpha 31 leaves both IDs and the depth as they are.
	function automatic [LW:0] plot(input [LW-1:0] dst, input span_t d, input [22:0] sh, input [23:0] z,
								   input logic [17:0] bl, input [5:0] tid);
		// returns {we, entry}
		logic [31:0] da, na, pa;
		logic [4:0] sa, dal;
		logic [22:0] col;
		logic        shadow, keep;
		pa     = s_polyattr(d);
		shadow = d.attr[5:4] == 2'd3 && !s_mask(d);
		keep   = &sh[22:18];  // (only a shadow gets here with alpha 31)
		da     = e_attr(dst);
		na     = da & 32'hFF609F1F;
		if (!pa[15]) na[15] = 1'b0;
		if (!keep) na[22:21] = 2'b11;
		sa  = sh[22:18];
		dal = dst[22:18];
		if (dal == 0) col = sh;
		else if (dcnt[3]) col = {(sa > dal) ? sa : dal, bl};
		else col = {(sa > dal) ? sa : dal, sh[17:0]};
		plot[LW] = !(shadow && da[29:24] == pa[29:24] || (shadow ? da[22] : da[21]) && tid == pa[29:24]);
		plot[LW-1:0] = {a_pack(na), d.attr[11] && !keep ? z : e_depth(dst), col};
	endfunction

	// The two layers' blends (a translucent pixel on the top layer, and on the lower one under an edge or as
	// its own write) use the same source and weights, so their six channels go two to a DSP block
	// (gpu3d_blend2).
	logic [17:0] bl_t, bl_b;

	wire [4:0] p22_dst_f = ~p22_sh[22:18];

	gpu3d_blend2 u_bl0 (
		.s0(p22_sh[5:0]),
		.d0(p22_top[5:0]),
		.s1(p22_sh[11:6]),
		.d1(p22_top[11:6]),
		.sf(p22_src_f),
		.df(p22_dst_f),
		.o0(bl_t[5:0]),
		.o1(bl_t[11:6])
	);

	gpu3d_blend2 u_bl1 (
		.s0(p22_sh[17:12]),
		.d0(p22_top[17:12]),
		.s1(p22_sh[17:12]),
		.d1(p22_lo[17:12]),
		.sf(p22_src_f),
		.df(p22_dst_f),
		.o0(bl_t[17:12]),
		.o1(bl_b[17:12])
	);
	gpu3d_blend2 u_bl2 (
		.s0(p22_sh[5:0]),
		.d0(p22_lo[5:0]),
		.s1(p22_sh[11:6]),
		.d1(p22_lo[11:6]),
		.sf(p22_src_f),
		.df(p22_dst_f),
		.o0(bl_b[5:0]),
		.o1(bl_b[11:6])
	);

	logic w_top, w_bot;
	logic [LW-1:0] w_topd, w_botd;
	logic [10:0] w_xcov;  // xcov after this pixel
	logic [5:0] w_tt, w_tl;  // the translucent IDs after it

	assign cv_ra = {d22.ci, T22.part[1]};  // part 1 is the left side (0), part 3 the right (1)

	always_comb begin
		logic [31:0] attr;
		logic [ 3:0] edge_f;
		logic aa_here, opaque;
		logic [2:0] em;
		logic [10:0] xc0;
		logic [ 4:0] cov;
		logic [LW:0] pt, pb;
		logic lft;
		lft     = 1'b0;
		pt      = plot(p22_top, d22, p22_sh, p22_z, bl_t, p22_tt);
		pb      = plot(p22_lo, d22, p22_sh, p22_z, bl_b, p22_tl);
		w_tt    = p22_tt;
		w_tl    = p22_tl;
		attr    = '0;
		aa_here = 1'b0;
		em      = edge_mark(d22, T22.part);
		cov     = 5'd0;
		w_top   = 1'b0;
		w_bot   = 1'b0;
		w_topd  = '0;
		w_botd  = '0;
		// xcov restarts at the left (part 1) and right (part 3) edge. A Y-major edge's coverage comes in the
		// same fields (cstart {cov5, 0} on the left, {~cov5, 0} on the right, step 0): one datapath.
		// The coverage steps at every pixel of the edge, drawn or not. 10 bits + a 10-bit step: bit 10 is the
		// carry past 1024, kept once set.
		xc0     = xcov;
		if (T22.covrst) xc0 = 11'(cv_q[19:10]);
		w_xcov = xc0[10] ? xc0 : 11'({1'b0, xc0[9:0]} + 11'(cv_q[9:0]));
		edge_f = {3'd0, T22.part != 2'd2 || d22.yedge[0]};
		opaque = p22_sh[22:18] == 5'd31 && d22.attr[5:4] != 2'd3;  // DS: a shadow is never drawn as opaque
		if (!(!T22.v || T22.ghost || p22_kill))
			if (opaque) begin
				attr    = s_polyattr(d22) | {28'b0, edge_f} | {14'b0, edge_kind(1'b0, d22, T22.part), 16'b0};
				attr[2:1]  = em[2:1];
				attr[12:8] = dcnt[4] ? 5'd0 : {em[2:1], 1'b0, em[0], 1'b0};
				attr[21]   = p22_bot ? p22_lo[63] : p22_top[63];
				aa_here = (dcnt[4] || dcnt[5]) && edge_f[0];
				if (aa_here) begin
					// left edge (part 1) or right edge (part 3)
					lft = T22.part == 2'd1;
					if (T22.part == 2'd2) cov = 5'h1F;
					else begin
						if (xc0[10]) cov = lft ? 5'd31 : 5'd0;
						else cov = lft ? xc0[9:5] : 5'(5'd31 - xc0[9:5]);
					end
					if (dcnt[4]) attr[12:8] = cov;
					if (!p22_bot) begin
						// push down, with the old top's edge_mark from its coverage. The lower layer's entry carries
						// the new top pixel's coverage[4:2]
						w_bot         = 1'b1;
						w_botd        = p22_top;
						w_botd[49:48] = {p22_lo[56], p22_lo[55] && p22_top[47]};
						w_botd[56:54] = attr[12:10];
						w_tl          = p22_tt;
					end
				end
				if (p22_bot) begin
					w_bot         = 1'b1;
					w_botd        = {a_pack(attr), p22_z, p22_sh};


					w_botd[56:54] = p22_lo[56:54];  // a lower-layer-only write keeps the top's coverage[4:2]

				end else begin
					w_top  = 1'b1;
					w_topd = {a_pack(attr), p22_z, p22_sh};
				end
			end else if (p22_bot) begin
				w_bot  = pb[LW];
				w_botd = pb[LW-1:0];
				if (pb[LW] && !(&p22_sh[22:18])) w_tl = d22.attr[29:24];
			end else begin
				// translucent on the top layer: blend into the pixel beneath too when the top one is an edge, if
				// it passes the depth test there as well; a shadow of alpha 31 is drawn on one layer only
				w_top  = pt[LW];
				w_topd = pt[LW-1:0];
				if (pt[LW] && !(&p22_sh[22:18])) w_tt = d22.attr[29:24];
				if (p22_dattr[0] && p22_low && !(&p22_sh[22:18])) begin
					w_bot  = pb[LW];
					w_botd = pb[LW-1:0];
					if (pb[LW]) w_tl = d22.attr[29:24];
				end
			end
	end
	assign pxt_we    = w_top;
	assign pxb_we    = w_bot;
	assign pxt_wdata = w_topd;
	assign pxb_wdata = w_botd;

	// stencil: cleared by the input stage (st_clr, which waits until everything before it has drained), changed
	// by a mask's pixels in P22, as the IDs are by what is drawn
	always_ff @(posedge clk) begin
		stc_v <= st_clr && !rst;
		stc_a <= {y[0], clr_x[7:0]};
	end
	always_comb begin
		st_we    = stc_v || pxt_we || pxb_we || (T22.v && !T22.ghost && s_mask(d22));
		st_waddr = stc_v ? stc_a : {T22.lp, T22.x};
		st_wdata = stc_v ? {st_q[13:2], 2'd0} : {w_tl, w_tt, p22_sv};
	end

	// ---------------- texture reads of a pixel ----------------
	// P15: the first read is a 4x4's texel word, else the only one; a 4x4 also reads its palette-info word.

	wire f5_15 = d15.texparam[28:26] == 3'd5;
	assign p15_ntex = !p15_tex ? 2'd0 : (f5_15 && !p15_slot1) ? 2'd2 : 2'd1;

	wire  [1:0] t15_ca = 2'd0;

	wire  [1:0] t15_cb = 2'd0;
	wire  [1:0] t15_n = p15_ntex;

	wire  [1:0] t17_n = p17_ntex;

	// ---------------- early depth ----------------
	// A copy of the top layer's depth (top EDB bits), read a clock ahead so its output belongs to the pixel in
	// P13. A pixel that is certain to fail the depth test at P21 reads no texture: the pixels between P13 and the
	// write can only lower the stored depth, except those of the equal-depth mode (attr[14]), so none skips while
	// a span of that mode is in the pipeline. Masks and shadow polygons read no texel anyway. No skip if the
	// copy's address was written that clock or its slot changed.
	logic       ed_skip13;

	localparam int EDB = 20;

	// An entry with edge flags lets a pixel pass on the lower layer, so it is stored as hiding nothing (all
	// ones).
	wire  [   23:0] ed_wz = lbt_wdata[47] ? 24'hFFFFFF : e_depth(lbt_wdata);
	logic [EXW-1:0] ed_x12;  // {covrst, part, lp, x} at P12 (the ring tap)
	gpu3d_lram #(
		.W (EXW),
		.AW(5)
	) u_edx (
		.clk,
		.we   (adv),
		.waddr(dly_wp),
		.wdata(EXW'({wk_tag.covrst, wk_tag.part[1], wk_tag.part[0], wk_tag.lp, wk_tag.x})),
		.raddr(dly_wp - 5'd13),
		.rdata(ed_x12)
	);
	always_ff @(posedge clk) if (adv) ed_x13 <= ed_x12;
	function automatic logic [1:0] ed_sl(input logic lp);
		ed_sl = (lp == y[0]) ? s_cur : s_prev;
	endfunction
	wire  [    8:0] ed_xr = 9'(adv ? ed_x12 : ed_x13);  // the pixel P13 holds next clock
	wire  [    9:0] ed_ra = {ed_sl(ed_xr[8]), ed_xr[7:0]};
	logic [EDB-1:0] ed_q;
	gpu3d_lram #(
		.W (EDB),
		.AW(10),
		.SY(1'b1)
	) u_edc (
		.clk,
		.we   (lbt_we),
		.waddr(lbt_waddr),
		.wdata(ed_wz[23-:EDB]),
		.raddr(ed_ra),
		.rdata(ed_q)
	);
	logic       ed_col;  // that read's address was written the same clock
	logic [1:0] ed_slq;
	always_ff @(posedge clk) begin
		ed_col <= lbt_we && lbt_waddr == ed_ra;
		ed_slq <= ed_ra[9:8];
	end
	wire        ed_hid = p13_z[23-:EDB] > ed_q;
	logic       eq_in;  // an equal-depth span is in the pipeline: the last one's number
	logic [3:0] eq_ci;
	always_ff @(posedge clk)
		if (rst) eq_in <= 1'b0;
		else if (sd_load && nx_d.attr[14]) begin
			eq_in <= 1'b1;
			eq_ci <= nx_d.ci;
		end else if (T22.v && T22.last && sp_ci == eq_ci) eq_in <= 1'b0;

	wire           eg_hit = 1'b0;

	assign ed_skip13 = T13.v && !T13.ghost && s_textured(
		d13
	) && !s_mask(
		d13
	) && !eq_in && !(d13.attr[5:4] == 2'd3) && !ed_col && ed_slq == ed_sl(
		ed_x13[8]
	) && ed_hid && !eg_hit;

	// ---------------- stalls ----------------
	// P15: a 4x4 texel needs two texture reads (two clocks)
	wire p15_need = T15.v && !T15.ghost && p15_ntex != 2'd0;
	wire hold15 = p15_need && t15_n == 2'd2 && !p15_sent;
	// P17: wait for the texture data; two palette reads take two clocks
	wire p17_need = T17.v && !T17.ghost && p17_ntex != 2'd0;
	wire p17_rd = p17_need && t17_n != 2'd0;
	wire wait17 = p17_rd && tq_n == '0;
	wire take17 = p17_rd && !wait17 && t17_n == 2'd2 && !p17_w0v;  // first of two
	// Only 4x4 has two palette reads. Its test uses the registered texel word and the queue head's mode bits,
	// which keeps the head's texel byte out of the stall (timing).
	wire [7:0] p17_wb = p17_b1 ? p17_w0[15:8] : p17_w0[7:0];
	wire [1:0] p17_wv = 2'(p17_wb >> {p17_ss, 1'b0});
	wire [1:0] p17_md = tq_h0[15:14];

	wire p17_4x4 = p17_ntex == 2'd2;

	wire tx_np2f = p17_4x4 && p17_wv[1] && p17_md[0] && (!p17_wv[0] || p17_md[1]);

	wire tx_np2 = tx_np2f;

	wire hold17 = p17_need && !wait17 && !take17 && tx_np2 && !p17_sent;
	// P19: wait for the palette data
	wire p19_need = T19.v && !T19.ghost && p19_npal != 2'd0;
	wire wait19 = p19_need && pq_n == '0;
	wire take19 = p19_need && !wait19 && p19_npal == 2'd2 && !p19_w0v;
	// P20: the line-buffer / stencil read must see the writes of P21 / P22
	wire hz20 = T20.v && !T20.ghost &&
		((T21.v && !T21.ghost && T21.x == T20.x) || (T22.v && !T22.ghost && T22.x == T20.x));
	// the late-line read has the slot P20 reads (ll_ack is tied low)
	wire ll20 = ll_ack && T20.v && !T20.ghost && sl20 == ll_slot;
	// the final pass waits for its line-buffer read alone: P20 holds a clock and the read is the pass's
	wire lb20 = fp_urg && T20.v;

	assign adv = adv_f;
	// ---------------- the three parts and the queues between them ----------------
	localparam int EA1 = $clog2(EQT), EA2 = $clog2(EQP);
	logic [15:0] q1_q;  // {b1, slot1, ss, ntex, cd, ci, first, last}
	logic [31:0] q2_q;  // {npal, mix, c4, tc, ta, ci, first, last}
	span_t dq1_q, dq2_q;
	logic dq2_tx;
	logic [3:0] p17_ci, p18_ci;  // the pixel's span number
	logic [QA:0] to_n;  // texture words asked for and not yet used
	logic [QB:0] po_n;  // and palette words
	wire         t16v = tg[16][TV], t18v = tg[18][TV];
	// P19 takes a span's first pixel only once P19-P21 are empty: P19-P22 read one descriptor (sd_late2)

	wire         gap19 = q2_q[1] && (tg[19][TV] || tg[20][TV] || tg[21][TV]);

	wire         q1_push = adv_f && t16v;
	wire         q1_pop = adv_m && q1_n != '0;
	wire         q2_push = adv_m && t18v;
	wire         q2_pop = adv_b && q2_n != '0 && !gap19;
	// That first pixel meets no stall of adv_b (every one needs a pixel in P19 or P20), so sd_late2 loads
	// without waiting on it (timing).

	wire         sd2_ld = q2_n != '0 && q2_q[1] && !(tg[19][TV] || tg[20][TV] || tg[21][TV]);

	assign adv_f = !(hold15 || (p15_need && to_n >= (QA + 1)'((1 << QA) - 2)) || (t16v && q1_n == EN1'(EQT)));

	assign adv_m = !(wait17 || take17 || hold17 || (p17_need && po_n >= (QB + 1)'((1 << QB) - 2)) ||
					 (t18v && q2_n == EN2'(EQP)));

	assign adv_b = !(wait19 || take19 || hz20 || ll20 || lb20);
	gpu3d_lram #(
		.W (16),
		.AW(EA1)
	) u_q1 (
		.clk,
		.we   (q1_push),
		.waddr(w16[EA1-1:0]),
		.wdata({p16_b1, p16_slot1, p16_ss, p16_ntex, p16_cd, sd_late.ci, tg[16][TF], tg[16][TL]}),
		.raddr(r17[EA1-1:0]),
		.rdata(q1_q)
	);
	gpu3d_lram #(
		.W (32),
		.AW(EA2)
	) u_q2 (
		.clk,
		.we   (q2_push),
		.waddr(i18[EA2-1:0]),
		.wdata({p18_npal, p18_mix, p18_c4, p18_tc, p18_ta, p18_ci, tg[18][TF], tg[18][TL]}),
		.raddr(r19[EA2-1:0]),
		.rdata(q2_q)
	);
	// The span's descriptor is stored as its first pixel leaves P16, once for P17 and once for P19-P22, at
	// the span's number, which the pixels carry (spans in the pipeline have different ones: sp_ok), so no
	// pointers are needed.
	wire [3:0] dq2_a = q2_q[5:2];

	gpu3d_lram #(
		.W ($bits(span_t)),
		.AW(4)
	) u_dq1 (
		.clk,
		.we   (q1_push && tg[16][TF]),
		.waddr(sd_late.ci),
		.wdata(sd_late),
		.raddr(q1_q[5:2]),
		.rdata(dq1_q)
	);
	gpu3d_lram #(
		.W ($bits(span_t) + 1),
		.AW(4)
	) u_dq2 (
		.clk,
		.we   (q1_push && tg[16][TF]),
		.waddr(sd_late.ci),
		.wdata({sd_late.texparam[28:26] != 3'd0, sd_late}),
		.raddr(dq2_a),
		.rdata({dq2_tx, dq2_q})
	);
	always_ff @(posedge clk)
		if (rst) begin
			q1_n <= '0;
			q2_n <= '0;
			w13  <= '0;
			r17  <= '0;
			r19  <= '0;
		end else begin
			q1_n <= q1_n + EN1'(q1_push) - EN1'(q1_pop);
			q2_n <= q2_n + EN2'(q2_push) - EN2'(q2_pop);
			if (adv_f && tg[13][TV]) w13 <= w13 + 1'b1;
			if (q1_pop) r17 <= r17 + 1'b1;
			if (q2_pop) r19 <= r19 + 1'b1;
		end
	always_ff @(posedge clk) begin
		if (q1_pop && q1_q[1]) sd_e17 <= dq1_q;
		// (a bubble takes the next pixel's number along; nothing reads it)
		if (adv_f) begin
			w14 <= w13;
			w15 <= w14;
			w16 <= w15;
		end
		if (adv_m) begin
			i17    <= r17;
			i18    <= i17;
			p17_ci <= q1_q[5:2];
			p18_ci <= p17_ci;
		end
		if (adv_b) i19 <= r19;
	end
	always_ff @(posedge clk)
		if (fq_rst) begin
			to_n <= '0;
			po_n <= '0;
		end else begin
			to_n <= to_n + (QA + 1)'(hold15 || (adv_f && p15_need && t15_n != 2'd0)) - (QA + 1)'(tq_pop);
			po_n <= po_n + (QB + 1)'(hold17 || (adv_m && p17_need && tx_npal != 2'd0)) - (QB + 1)'(pq_pop);
		end

	assign tq_pop = take17 || (adv_m && p17_rd);
	assign pq_pop = take19 || (adv_b && p19_need);
	// the queues' next pointers and counts with adv and without (take17 / take19 only when not advancing)

	wire        tq_pa = take17 || p17_rd;

	wire        pq_pa = take19 || p19_need;
	// the texel queue's registered head (u_tq above)
	wire        tq_pnow = adv_m ? tq_pa : take17;  // this cycle's pop

	wire [15:0] tq_hp = (tq_we && tq_wr == tq_rd1) ? tex_data : tq_m1;

	wire [15:0] tq_hs = (tq_we && tq_wr == tq_rd) ? tex_data : tq_hq;
	always_ff @(posedge clk) tq_hq <= tq_pnow ? tq_hp : tq_hs;
	// A read pointer steps by 0 or 1: its incremented copy is selected.
	wire [QB-1:0] pq_rd1 = pq_rd + 1'b1;
	assign tq_rd_a = tq_pa ? tq_rd1 : tq_rd;
	assign tq_rd_s = take17 ? tq_rd1 : tq_rd;

	assign pq_rd_a = pq_pa ? pq_rd1 : pq_rd;
	assign pq_rd_s = take19 ? pq_rd1 : pq_rd;

	// A count moves by -1, 0 or +1: one adder each way, shared by the advancing and the holding value.
	wire [QA:0] tq_np = tq_n + QN'(tex_valid), tq_nm = tq_n - QN'(!tex_valid);
	wire [QB:0] pq_np = pq_n + QM'(pal_valid), pq_nm = pq_n - QM'(!pal_valid);
	assign tq_n_a = tq_pa ? tq_nm : tq_np;
	assign tq_n_s = take17 ? tq_nm : tq_np;

	assign pq_n_a = pq_pa ? pq_nm : pq_np;
	assign pq_n_s = take19 ? pq_nm : pq_np;

	// ---------------- stage registers ----------------

	always_ff @(posedge clk) begin
		pp_tex_req <= 1'b0;
		pp_pal_req <= 1'b0;

		if (rst) begin
			for (int i = 0; i <= 22; i++) tg[i] <= '0;
			p15_sent <= 1'b0;
			p17_sent <= 1'b0;
			p17_w0v  <= 1'b0;
			p19_w0v  <= 1'b0;
		end else begin
			// P21, P22 always drain
			tg[22]    <= tg[21];

			tg[21]    <= adv_b ? tg20f : '0;
			p21_sh    <= rp_col;
			p21_z     <= p20_z;
			p21_hon   <= p20_hon;
			p21_hl    <= p20_hl;
			p22_sh    <= p21_shh;
			p22_z     <= p21_z;
			p22_src_f <= {1'b0, p21_sh[22:18]} + 6'd1;
			p22_kill  <= !dt_pass || p21_sh[22:18] <= aref || s_mask(d21) ||
				T21.part[0] && d21.thin[T21.part[1]] && (&p21_sh[22:18]);
			p22_bot   <= dt_bot;
			p22_low   <= dt_low;
			p22_sv    <= s_mask(d21) ? dt_sv : st_rdata;
			{p22_tl, p22_tt} <= st_q[13:2];
			p22_dattr <= dt_attr;
			p22_top   <= lt_top;
			p22_lo    <= lt_bot;
			if (T22.v && !T22.ghost) xcov <= w_xcov;

			if (rb_req) begin
				pp_tex_req  <= 1'b1;
				pp_tex_addr <= rb_addr;
			end  // the pipeline is empty
			// the second texture / palette read of a pixel goes out first, alone
			if (hold15) begin
				pp_tex_req  <= 1'b1;
				pp_tex_addr <= p15_ta;
				p15_sent    <= 1'b1;
			end
			if (take17) begin
				p17_w0  <= tq_h0;
				p17_w0v <= 1'b1;
			end
			if (take19) begin
				p19_w0  <= pq_h0;
				p19_w0v <= 1'b1;
			end
			if (adv_m) p17_w0v <= 1'b0;
			if (adv_b) p19_w0v <= 1'b0;
			if (hold17) begin
				pp_pal_req  <= 1'b1;
				pp_pal_addr <= tx_pa0;
				p17_sent    <= 1'b1;
			end

			if (sd_load) begin
				for (int k = 0; k < 5; k++) begin
					p12_left[k]  <= {nx_d.alt[k], nx_d.abase[k]};
					p12_right[k] <= nx_d.ad[k];
				end
			end
			if (adv) begin
				// the span's late fields follow its first pixel into P14
				if (T13.v && T13.first) sd_late <= sd_cur;

				for (int i = 16; i > 0; i--) tg[i] <= tg[i-1];
				// P0: walker
				tg[0]      <= wk_tag;

				dly_wp     <= dly_wp + 5'd1;

				// P1: x, w0, (xdiff - x) * w1

				p1_wl      <= d0.wl;

				p1_ix      <= T0.ix;
				p1_xr      <= 10'(d0.xdiff - T0.ix);
				p1_z1      <= T0.ix == 10'd0 || d0.wl == 16'd0;
				p1_z2      <= 10'(d0.xdiff - T0.ix) == 10'd0 || d0.wr == 16'd0;
				// P2: num = (x * w0) << 8 (u32, wraps as on the DS), den
				p2_num     <= {24'(26'(p1_ix * p1_wl)), 8'b0};
				p2_den     <= 25'(26'(p1_ix * d1.wl) + 26'(p1_xr * d1.wr));
				p2_den0    <= p1_z1 && p1_z2;  // the sum stays below 2^25: no wrap to 0
				// 256 * a / (a + b) is exactly 256 when b = 0 (a = x * w0 < 2^24 for x <= 255, so a << 8
				// never wraps); otherwise it is below 256
				p2_256     <= p1_z2 && !p1_z1;

				pd_q[11]   <= pd_q[DVL];
				pd_z[11]   <= pd_z[DVL];
				pd_256[11] <= pd_256[DVL];

				// linear factor, registered for P12
				begin
					logic [16:0] f;
					f = 17'((48'(T10.ix) * 48'(38'(sd_aqs))) >> 20);
					p11_lf <= f;  // < 2^17 (ix < xdiff)
					p11_ix <= T10.ix;
				end
				// P12: the weights
				begin
					logic [8:0] yf;
					yf = pd_z[11] ? 9'd0 : pd_256[11] ? 9'd256 : {1'b0, pd_q[11]};

					begin
						// the weights sum to 2^17 (linear f and 2^17 - f; perspective yf and 256 - yf, << 9)
						logic [17:0] rw;
						rw = d11.lin ? {1'b0, p11_lf} : {yf, 9'd0};

						p12_left_weight  <= 18'(18'h20000 - rw);

						p12_right_weight <= rw;
					end
					begin

						p12_ta <= d11.tad;
						p12_tc <= d11.tbase;
						p12_tf <= d11.lin ? (d11.talt ? {1'b0, p11_lf} : {p11_lf0, p11_lfn}) :
							{(d11.talt ? yf : 9'd256 - yf), 9'd0};
					end
					// Z: one multiply for both buffers, the W-buffer's difference by the perspective factor or
					// the Z-buffer's step by the pixel's number
					begin
						logic signed [24:0] delta;
						logic signed [10:0] weight;

						delta  = $signed({d11.wbuf && d11.zlt, d11.dz});

						weight = $signed({1'b0, d11.wbuf ? {1'b0, yf} : p11_ix});
						p12_zm <= 36'(delta * weight);
					end

				end
				// P13: attribute values (mod 2^16), Z
				for (int k = 0; k < 5; k++) begin

					p13_av[k] <= p13_weighted[k];
				end
				// for signed deltas the slice is the low 24 bits of the signed floor, added to the left
				// endpoint
				p13_z      <= w_depth(d12.zbase + (d12.wbuf ? p12_zm[31:8] : p12_zm[23:0] ^ {24{d12.zlt}}) +
					24'(!d12.wbuf && d12.zlt), d12.wsh);
				p13_tv     <= 9'((36'(p12_ta) * 36'(p12_tf) + {p12_tc, 17'd0}) >> 17);
				// P14: toon, texture address
				p14_toon_a <= tv13[8:4];
				p14_sw     <= tx_sw;
				p14_tw     <= tx_tw;
				p14_tex    <= !(T13.ghost || !s_textured(d13) || s_mask(d13) || ed_skip13);
				// P15: texture request(s): a 4x4 texel reads the texel word (during hold15), then the slot-1
				// palette info
				p15_ta     <= tx_a;
				p15_ss     <= p14_sw[1:0];
				p15_tex    <= p14_tex;
				if (p15_need && t15_n != 2'd0) begin
					pp_tex_req <= 1'b1;
					pp_tex_addr <= (p15_ntex == 2'd2 || (d15.texparam[28:26] == 3'd5 && p15_slot1)) ? p15_s1 :
						p15_ta;
				end
				p16_cd    <= {t15_ca, t15_cb};
				p15_sent  <= 1'b0;
				// P16: in flight
				p16_b1    <= p15_ta[0];
				p16_slot1 <= p15_slot1;
				p16_ss    <= p15_ss;
				p16_ntex  <= p15_ntex;
			end
			if (adv_m) begin
				tg[17] <= {1'b0, q1_pop, 2'b00, q1_q[1], q1_q[0], 21'd0};
				tg[18] <= tg[17];
				// P17: texel decode, palette request(s)
				{p17_b1, p17_slot1, p17_ss, p17_ntex, p17_cd} <= q1_q[15:6];
				p18_npal <= p17_need ? tx_npal : 2'd0;
				p18_mix <= tx_mix;
				p18_tc <= tx_tc;
				p18_ta <= tx_ta;
				p18_c4 <= tx_c4;
				if (p17_need && tx_npal != 2'd0) begin
					pp_pal_req  <= 1'b1;
					pp_pal_addr <= (tx_npal == 2'd2) ? tx_pa1 : tx_pa0;
				end
				p17_sent <= 1'b0;
			end
			if (sd2_ld) begin
				sd_late2    <= dq2_q;
				sd_late2.ci <= q2_q[5:2];
				sd_late2_tx <= dq2_tx;
			end
			if (adv_b) begin
				tg[19]                                      <= {1'b0, q2_pop, 2'b00, q2_q[1], q2_q[0], 21'd0};
				tg[20]                                      <= tg[19];

				// P18: in flight
				{p19_npal, p19_mix, p19_c4, p19_tc, p19_ta} <= q2_q[31:6];
				// P19: palette -> texel
				p20_tal                                     <= p19_ta;
				begin
					logic [5:0] vr, vg, vb, hr, hg, hb, xr, xg, xb;

					logic [31:0] at;
					logic [ 4:0] pa;
					logic        tx;
					at = d19.attr;
					pa = at[20:16];
					// P20's span-only shade selects
					tx = dcnt[0] && sd_late2_tx;

					p20_shdec <= at[4] || !tx;

					p20_wx    <= !tx ? 6'd0 : &p19_ta ? 6'h20 : {1'b0, p19_ta};

					p20_wy    <= !tx || p19_ta == 5'd0 ? 6'h20 : {1'b0, ~p19_ta};
					p20_wire  <= pa == 5'd0;
					p20_pa    <= pa;
					vr = p19_sv[5:0];
					vg = p19_sv[11:6];
					vb = p19_sv[17:12];
					hr = exp5(p19_toon[4:0]);
					hg = exp5(p19_toon[9:5]);
					hb = exp5(p19_toon[14:10]);
					// toon / highlight
					if (at[5:4] == 2'd2) begin
						if (dcnt[1]) begin
							vr = p19_tr6;  // the fill-less red (DS)
							vg = vr;
							vb = vr;
						end else begin
							vr = hr;
							vg = hg;
							vb = hb;
						end
					end
					p20_sv <= {vb, vg, vr};
					// highlight adds c << 1 (DS)
					p20_hl <= {p19_toon[14:10], 1'b0, p19_toon[9:5], 1'b0, p19_toon[4:0], 1'b0};
					if (p19_npal == 2'd2) {xb, xg, xr} = {mixed_b, mixed_rg};
					else if (p19_c4) begin
						xr = {tx_col[4:0], 1'b0};
						xg = {tx_col[9:5], 1'b0};
						xb = {tx_col[14:10], 1'b0};
					end else begin
						xr = exp5(tx_col[4:0]);
						xg = exp5(tx_col[9:5]);
						xb = exp5(tx_col[14:10]);
					end
					// DS: a wire frame shows a transparent texel of a palette texture in black
					p20_tt <= pa == 5'd0 && p19_ta == 5'd0 && p19_npal != 2'd0 ? 18'd0 : {xb, xg, xr};

				end
			end
		end
	end

endmodule

// Two independent 12-bit digits in one sum-of-products DSP. A decal digit is at most 63 * 32, a modulated one
// at most 63 * 64.
module gpu3d_shade_pair #(
	parameter bit ALPHA_TOP = 1'b0
) (
	input  logic       decal,
	input  logic [5:0] wx,
	input  logic [5:0] wy,
	input  logic [5:0] lo_t,
	input  logic [5:0] lo_v,
	input  logic [5:0] hi_t,
	input  logic [5:0] hi_v,
	output logic [5:0] lo_colour,
	output logic [5:0] hi_colour
);
	// The packed digits' colours are t (low digit, a) and v (high digit, b) themselves when decal, + 1 when
	// modulating. ALPHA_TOP's decal high digit is unused.

	wire [ 5:0] at1 = lo_t + 6'(!decal);  // modulate: t + 1, wrapping to 0 at 63

	wire [ 5:0] bv1 = hi_v + 6'(!decal);  // modulate: v + 1, wrapping to 0 at 63
	// The unpacked operands go to 64: at 63 a modulated digit is (c + 1) * 64, whose minus one >> 6 is c, so
	// only the packed side's 63 needs a special case.

	wire [ 6:0] lv1 = {1'b0, lo_v} + 7'd1;

	// ALPHA_TOP: the alpha digit has no special case; its operands are below 32
	wire [ 6:0] ht1 = ALPHA_TOP ? {1'b0, 6'(hi_t + 6'd1)} : {1'b0, hi_t} + 7'd1;
	wire [17:0] a = {decal && !ALPHA_TOP ? hi_t : 6'd0, 6'd0, at1};
	wire [17:0] b = {bv1, 6'd0, decal ? lo_v : 6'd0};
	// decal: (t * ta + v * (31 - ta)) >> 5; ta 31 gives the texel and ta 0 the vertex colour whole (x or y =
	// 32)

	wire [ 6:0] x = decal ? ({1'b0, wx}) : lv1;
	wire [ 6:0] y = decal ? ({1'b0, wy}) : ht1;
	(* multstyle = "dsp" *)wire [29:0] sum = a * x + b * y;
	// A digit minus one is used from bit 6 (alpha: bit 5) up, so its low bits only lend a borrow:
	// (d - 1) >> k is (d >> k) - (d's low k bits == 0).

	wire [ 5:0] low_minus_one = sum[11:6] - 6'(sum[5:0] == 6'd0);  // (sum[11:0] - 1) >> 6

	wire [ 5:0] high_minus_one = sum[23:18] - 6'(sum[17:12] == 6'd0);  // (sum[23:12] - 1) >> 6
	wire [ 4:0] alpha_minus_one = sum[21:17] - 5'(sum[16:12] == 5'd0);  // ((sum[23:12] - 1) >> 5) & 31

	// When one modulation operand is 64 the result is the other original colour.
	assign lo_colour = decal ? sum[10:5] : (&lo_t) ? lo_v : low_minus_one;
	assign hi_colour = ALPHA_TOP ? (decal ? hi_v : {1'b0, alpha_minus_one}) :
		decal ? sum[22:17] : (&hi_v) ? hi_t : high_minus_one;
endmodule

module gpu3d_palette_mix_pair (
	input  logic [9:0] first_colour,
	second_colour,
	input  logic [1:0] mode,
	output logic [11:0] colour
);
	wire [ 2:0] first_weight = mode == 2'd1 ? 3'd4 : mode == 2'd2 ? 3'd5 : 3'd3;
	wire [ 2:0] second_weight = 3'd0 - first_weight;
	wire [12:0] first_digits = {first_colour[9:5], 3'b000, first_colour[4:0]};
	wire [12:0] second_digits = {second_colour[9:5], 3'b000, second_colour[4:0]};
	// both weighted sums are at most 31 * 8, with no carry from red to green
	(* multstyle = "dsp" *)wire [15:0] mixed = first_digits * first_weight + second_digits * second_weight;
	assign colour = {mixed[15:10], mixed[7:2]};
endmodule
