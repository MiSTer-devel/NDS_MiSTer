// OBJ side of the 2D engine: renders one engine's OBJs for a coming line into an OBJ line buffer.
// OAM is scanned an entry a clock; each OBJ on the line gets a short setup (affine: four
// parameter reads into one shared multiplier), then a pixel a clock through P0 (texel address),
// P1 (texel cache; palette or ext-palette address, line-buffer read) and P2 (colour, priority
// read-modify-write). The pipeline drains between OBJs so two never race on one entry.
// The palette is looked up here, not at composite time, so a palette write between the two
// does not show in the line.
module gpu2d_obj
	import gpu2d_pkg::*;
#(
	parameter int TEX_IDXW     = 8,
	parameter int EXT_IDXW     = 6,
	parameter bit EXT_TAG_MLAB = 1'b1,
	parameter int OHASH        = 2
) (
	input  logic              clk,
	input  logic              rst,
	input  logic              start,
	input  logic              clr,     // the line buffer still holds an unread line: clear it first
	input  logic              eng,
	input  logic       [ 7:0] line,    // the line being prepared
	output logic              busy,
	input  eng_state_t        st,
	input  logic              vram_wr,
	input  blk_t              vw_blk,  // the block of a CPU/DMA write through a BG/OBJ view
	// fills: 0 texel, 1 ext palette
	output logic [ 2:0] fill_req,  // [2]: texel prefetch, never stalls
	output blk_t [ 2:0] fill_blk,
	// the block each request asks for
	input  logic        pf_ack,
	input  logic [ 1:0] fill_we,
	input  blk_t        fill_fblk,
	input  logic [ 1:0] fill_beat,
	input  logic        fill_first,
	input  logic        fill_last,
	input  logic [63:0] fill_data,
	output logic [ 7:0] oam_raddr,  // {engine, entry}
	input  logic [63:0] oam_rdata,
	output logic [ 8:0] pal_raddr,
	input  logic [31:0] pal_rdata,
	output logic [ 8:0] olb_raddr,  // {engine, x}
	input  logic [28:0] olb_rdata,
	output logic        olb_we,
	output logic [ 8:0] olb_waddr,
	output logic [28:0] olb_wdata,
	output logic        stat_stall
);
	typedef enum logic [3:0] {
		O_IDLE,
		O_CLR,
		O_INIT,
		O_PREQ,
		O_PSCAN,
		O_PBASE,
		O_PPUSH,
		O_REQ,
		O_SCAN,
		O_BASE,
		O_AFF,
		O_DRAW,
		O_DRAIN
	} ost_t;
	ost_t       os;
	logic       j_eng;
	logic [7:0] j_line;
	logic [6:0] n;
	logic       stall;

	// ---------------------------------------------------------------- OAM entry decode
	// p - 1 for a power of two p (the OBJ sizes): the ones below its bit
	function automatic logic [6:0] ones_below(input logic [6:0] p);
		for (int i = 0; i < 7; i++) ones_below[i] = |(p >> (i + 1));
	endfunction
	// the affine tiled row shift, as o_ysh holds it (less 5): a 3-input table, no adder
	function automatic logic [2:0] ysh_tile(input logic [1:0] w, input logic b8);
		case ({
			w, b8
		})
			3'd0:       ysh_tile = 3'd0;
			3'd1, 3'd2: ysh_tile = 3'd1;
			3'd3, 3'd4: ysh_tile = 3'd2;

			3'd5, 3'd6: ysh_tile = 3'd3;

			default: ysh_tile = 3'd4;
		endcase
	endfunction
	logic [15:0] a0, a1, a2;
	logic [1:0] e_type;
	logic       e_win;
	logic [6:0] e_w, e_h;  // 8..64
	logic [7:0] e_bw, e_bh;  // bound size
	logic [7:0] e_bwm, e_bhm;  // bound size - 1 (every size is a power of two: a ones mask)
	logic [7:0] e_yy, e_ym, e_ypos;
	logic signed [9:0] e_xpos;
	logic        [7:0] e_xneg;  // -xpos (mod 256): the x offset into an OBJ left of the screen
	logic e_on, e_skip;
	always_comb begin
		a0     = oam_rdata[15:0];
		a1     = oam_rdata[31:16];
		a2     = oam_rdata[47:32];
		e_type = a0[9:8];
		e_win  = a0[11:10] == 2'd2;
		case ({
			a1[15:14], a0[15:14]
		})
			4'h0: begin
				e_w = 7'd8;
				e_h = 7'd8;
			end
			4'h1: begin
				e_w = 7'd16;
				e_h = 7'd8;
			end
			4'h2: begin
				e_w = 7'd8;
				e_h = 7'd16;
			end
			4'h4: begin
				e_w = 7'd16;
				e_h = 7'd16;
			end
			4'h5: begin
				e_w = 7'd32;
				e_h = 7'd8;
			end
			4'h6: begin
				e_w = 7'd8;
				e_h = 7'd32;
			end
			4'h8: begin
				e_w = 7'd32;
				e_h = 7'd32;
			end
			4'h9: begin
				e_w = 7'd32;
				e_h = 7'd16;
			end
			4'hA: begin
				e_w = 7'd16;
				e_h = 7'd32;
			end
			4'hC: begin
				e_w = 7'd64;
				e_h = 7'd64;
			end
			4'hD: begin
				e_w = 7'd64;
				e_h = 7'd32;
			end
			4'hE: begin
				e_w = 7'd32;
				e_h = 7'd64;
			end
			default: begin
				e_w = 7'd8;
				e_h = 7'd8;
			end
		endcase
		e_bw = e_type == 2'd3 ? {e_w, 1'b0} : {1'b0, e_w};
		e_bh = e_type == 2'd3 ? {e_h, 1'b0} : {1'b0, e_h};
		e_bwm = e_type == 2'd3 ? {ones_below(e_w), 1'b1} : {1'b0, ones_below(e_w)};
		e_bhm = e_type == 2'd3 ? {ones_below(e_h), 1'b1} : {1'b0, ones_below(e_h)};
		e_yy = j_line - a0[7:0];
		e_xpos = {a1[8], a1[8:0]};
		e_xneg = 8'(-e_xpos[7:0]);
		// (power-of-two sizes: y < bh is a zero test of the bits at and above
		// bh, and xpos + bw > 0 for a negative xpos is xpos >= -bw (the bits
		// at and above bw all ones) and xpos != -bw)
		e_on = e_type != 2'd2 && (e_yy & ~e_bhm) == 8'd0 &&
			(!e_xpos[9] || ((a1[7:0] | e_bwm) == 8'hFF && (a1[7:0] & e_bwm) != 8'd0));
		e_ym = st.obj_mos_line - a0[7:0];
		e_ypos = (a0[12] && !e_win) ? ((e_ym & ~e_bhm) != 8'd0 ? 8'd0 : e_ym) : e_yy;
		// bitmap OBJs with alpha 0, and bitmap OBJs in the reserved mode, draw nothing
		e_skip = !e_win && a0[11:10] == 2'd3 && (a2[15:12] == 4'd0 || (st.dispcnt[6] && st.dispcnt[5]));
	end

	// OBJ rendering time, in DS terms and independent of our stalls. A normal OBJ costs its width,
	// even off the right edge; a disabled entry costs 2; an OBJ not on the line is free; an affine
	// one costs 10 + 2 x its bound width (the affine formula is assumed, not measured). DISPCNT
	// bit 23 = 0 gives 2124 units a line; with 1 (not measured) there is no limit.
	logic        work_limit;
	logic [11:0] work_left;
	logic [ 8:0] e_work;
	logic [7:0] e_end_x, e_end;
	logic        [11:0] e_pixels;
	logic               e_full;
	logic        [ 7:0] e_dxn;
	logic               e_dxk;
	logic signed [ 8:0] e_dx;
	logic               e_dyk;
	logic signed [ 8:0] e_dy;
	// the affine charge's work_left - 10: its borrow is work_left < 10 (at 10
	// and 11 the halved remainder is 0 either way)
	wire         [12:0] work_aff = {1'b0, work_left} - 13'd10;
	always_comb begin
		// Doubling the bound leaves four zero low bits for the affine charge.
		e_work = e_type[0] ? {e_bw[7:3], 4'd10} : e_type == 2'd2 ? 9'd2 : {2'd0, e_w};
		e_pixels = e_type[0] ? (work_aff[12] ? 12'd0 : {1'b0, work_aff[11:1]}) : work_left;
		// the budget covers the bound: e_pixels >= e_bw, a power of two, is a
		// bit at or above it

		e_full = !work_limit || (e_pixels & ~{4'd0, e_bwm}) != 12'd0;

		// (e_bw is e_w except for double size; xpos + bw > 256: the bits at and
		// above bw all ones, and some below them set: the end is then below bw)
		e_end_x = e_xpos >= 0 && (e_xpos[7:0] | e_bwm) == 8'hFF && (e_xpos[7:0] & e_bwm) != 8'd0 ? e_xneg :
			e_bw;
		// the allowance: e_bw (never below e_end_x) or e_pixels (below e_bw),
		// so only e_pixels is compared
		e_end = !e_full && e_pixels[7:0] < e_end_x ? e_pixels[7:0] : e_end_x;
		// affine: dx = xn - bw/2, xn = -xpos (0 for xpos >= 0). On a drawn line xn < bw, so the bits
		// below bw/2 are xn's and the bits from bw/2 up all copy ~xn's bw/2 bit: no subtractor
		e_dxn = e_xpos[9] ? e_xneg : 8'd0;

		e_dxk = (e_dxn & {1'b0, e_bw[7:1]}) != 8'd0;

		e_dx = $signed(({1'b0, e_dxn} & {2'b0, e_bwm[7:1]}) | ({9{!e_dxk}} & ~{2'b0, e_bwm[7:1]}));
		// affine: dy = y - bh/2. O_AFF reads the value loaded on the last scan clock of an OBJ on the
		// line, where y < bh, so as for dx no subtractor is needed.

		e_dyk = (e_ypos & {1'b0, e_bh[7:1]}) != 8'd0;

		e_dy = $signed(({1'b0, e_ypos} & {2'b0, e_bhm[7:1]}) | ({9{!e_dyk}} & ~{2'b0, e_bhm[7:1]}));
	end

	// ---------------------------------------------------------------- per-OBJ registers
	logic o_aff, o_win, o_bmp, o_bpp8, o_ext, o_xflip;
	logic [1:0] o_prio;
	logic       o_mos;
	logic [7:0] o_flag;
	logic [3:0] o_pal;
	logic [6:0] o_w, o_h;
	logic [7:0] o_xo, o_xend;  // sprite-local x, end
	logic [ 7:0] o_sx;  // screen x
	logic [17:0] o_base;  // OBJ VRAM byte address of the row / sprite
	// affine: the row shift, less the bits the row value below carries: 2 for a bitmap, 5 for tiles (0..7)
	logic [ 2:0] o_ysh;
	// Affine field displacements are at most 64 per axis. Even
	// with two signed 16-bit coefficients and the texture centre,
	// a 23-bit residue cannot alias an out-of-window point into the
	// texture. The address itself only uses the low bits.
	logic signed [22:0] o_rx, o_ry;
	logic signed [15:0] o_pa, o_pc;
	logic signed [8:0] o_dx, o_dy;
	logic [ 2:0] o_k;  // affine parameter step
	logic [17:0] o_mask;
	logic [17:0] o_mask_n;
	assign o_mask_n = j_eng ? 18'h1FFFF : 18'h3FFFF;

	// base addresses of normal and affine OBJs
	logic [ 7:0] yp;
	logic [17:0] tb;  // tiled: tile-number base in 32-byte units
	logic [17:0] bb;  // bitmap base
	logic [ 3:0] wl;  // log2(w / 8)

	always_comb begin

		wl = e_w[6] ? 4'd3 : e_w[5] ? 4'd2 : e_w[4] ? 4'd1 : 4'd0;
		// vertical flip: h - 1 - y. yp matters only for an OBJ on the line, where y < h, a power of
		// two, so y's bits below h are inverted.

		yp = e_ypos ^ ((e_type[0] == 1'b0 && a1[13]) ? {1'b0, ones_below(e_h)} : 8'd0);

		tb = st.dispcnt[4] ? ({8'd0, a2[9:0]} << st.dispcnt[21:20]) : {8'd0, a2[9:0]};
		if (st.dispcnt[6]) bb = st.dispcnt[22] ? {a2[9:0], 8'd0} : {1'b0, a2[9:0], 7'd0};
		else if (st.dispcnt[5]) bb = {9'd0, a2[4:0], 4'd0} + {1'b0, a2[9:5], 12'd0};
		else bb = {10'd0, a2[3:0], 4'd0} + {1'b0, a2[9:4], 11'd0};
	end

	// The row's texel address of a normal OBJ and the 32-byte blocks the row covers, for the
	// prefetch scan. The scans register the decoded pieces (d_*) and the row base is formed a clock
	// later (timing).
	logic e_bmp;
	assign e_bmp = a0[11:10] == 2'd3 && !e_win;
	logic [ 7:0] d_yp;
	logic [17:0] d_b;  // the bitmap base (d_bmp) or the tile-number base
	logic [ 3:0] d_wl;
	logic d_bmp, d_bpp8;
	always_ff @(posedge clk) begin
		d_yp   <= yp;
		d_b    <= e_bmp ? bb : tb;
		d_wl   <= wl;
		d_bmp  <= e_bmp;
		d_bpp8 <= a0[13];
	end
	// the width's one-hot bits 64, 32, 16 decoded from d_wl (wl encodes the one-hot e_w, both registered
	// every clock): no second register of the same width
	logic [6:4] d_wh;

	assign d_wh = {d_wl[1:0] == 2'd3, d_wl[1:0] == 2'd2, d_wl[1:0] == 2'd1};

	logic [17:0] e_base, e_row, e_sum;
	logic [3:0] e_lastblk;
	wire  [5:0] tile_y = d_bpp8 ? {d_yp[7:3], 1'b0} : {1'b0, d_yp[7:3]};
	always_comb begin
		// (d_wl is 0..3, registered from wl: the 1D shift is 4 plus d_wl's two bits)
		if (d_bmp)
			e_row = st.dispcnt[6] ?
				{6'd0, d_yp, 4'd0} << d_wl[1:0] : (st.dispcnt[5] ? {1'b0, d_yp, 9'd0} : {2'd0, d_yp, 8'd0});
		else begin
			e_row = st.dispcnt[4] ? ({12'd0, tile_y} << d_wl[1:0]) : {8'd0, d_yp[7:3], 5'd0};
			// An 8bpp tile row spans two blocks and leaves bit 0 free.
			e_row[0] |= d_bpp8 && d_yp[2];
		end
		e_sum = d_b + e_row;
		if (d_bmp) e_base = e_sum;
		else e_base = {e_sum[12:0], d_bpp8 ? {d_yp[1:0], 3'd0} : {d_yp[2:0], 2'd0}};
		// Last block relative to the base, the width w a power of two (8..64; d_wh its bits 64, 32, 16).
		// Tiled: one block per 8-pixel tile, w/8 - 1, a ones mask. Bitmap: the row's 2*w bytes start at
		// byte 0 or 16 of the block (e_base[3:0] is 0: base and row are multiples of 16), so
		// (e_base[4:0] + 2*w - 1) >> 5 is w/16 from byte 16 and (w/8 - 1) >> 1 from byte 0

		e_lastblk = !d_bmp ? {1'b0, d_wh[6], |d_wh[6:5], |d_wh[6:4]} :
			e_base[4] ? {1'b0, d_wh[6:4]} : {2'b0, d_wh[6], |d_wh[6:5]};

	end

	// ---------------------------------------------------------------- caches
	logic dirty, cclear;
	logic w_big, w_on, w_inv;
	blk_t w_blk;
	gpu2d_wrange #(
		.SP(SP_OBJ)
	) u_wr (
		.clk,
		.rst,
		.vw_blk,
		.take  (os == O_IDLE && start && st.enabled && (clr || st.obj_enable)),
		.ok    (!fill_we[0]),
		.big   (w_big),
		.sw_on (w_on),
		.sw_blk(w_blk)
	);
	assign w_inv  = w_on && !fill_we[0];
	assign cclear = os == O_INIT && dirty;
	always_ff @(posedge clk)
		if (rst) dirty <= 1'b1;
		else if (vram_wr || w_big) dirty <= 1'b1;
		else if (cclear) dirty <= 1'b0;
	blk_t t_ablk, e_ablk;
	logic [1:0] t_aword, e_aword, t_aword_h;
	logic [63:0] t_q, e_q;
	logic t_hit, e_hit;
	blk_t t_cur, e_cur;

	// one generation and scrub counter for this side's caches (gpu2d_cgen)
	// (the ext-palette cache with its tag in the data words scrubs words: EXT_IDXW + 2 bits)
	localparam int ESW = EXT_IDXW + 2;
	localparam int CSW = ESW;
	logic [9:0] c_gen;
	logic [CSW-1:0] c_scrub, c_scrub_q;
	logic c_scrub_v;
	gpu2d_cgen u_cgen (
		.clk,
		.clear  (cclear),
		.idle   (os == O_IDLE),
		.gen    (c_gen),
		.scrub  (c_scrub),
		.scrub_q(c_scrub_q),
		.scrub_v(c_scrub_v)
	);
	// Every block in this cache is {SP_OBJ, engine, 0, 13 bits}, so VLO 13: the tag keeps the engine
	// bit and bits 12:IDXW.

	gpu2d_cache #(
		.IDXW(TEX_IDXW),
		.HASH(OHASH),
		.HALF(1),
		.VLO (13)
	) u_tc (
		.clk,
		.idle    (os == O_IDLE),
		.rows    (2'd0),
		.gen     (c_gen),
		.lgen    (c_gen),
		.lvol    (2'b00),
		.inv_v   (w_inv),
		.inv_blk (w_blk),
		.scrub   (c_scrub[TEX_IDXW-1:0]),
		.scrub_q (c_scrub_q[TEX_IDXW-1:0]),
		.scrub_v (c_scrub_v),
		.hold    (stall),
		.a_blk   (t_ablk),
		.a_word  (t_aword),
		.a_half  (t_aword_h),
		.q       (t_q),
		.hit     (t_hit),
		.cur_blk (t_cur),
		.fill_we (fill_we[0]),
		.fill_blk(fill_fblk),
		.fill_beat,
		.fill_first,
		.fill_last,
		.fill_data
	);
	gpu2d_cache #(
		.IDXW    (EXT_IDXW),
		.TAG_DATA(EXT_TAG_MLAB),
		.VLO     (8)
	) u_ec (
		.clk,
		.idle    (os == O_IDLE),
		.rows    (2'd0),
		.gen     (c_gen),
		.lgen    (c_gen),
		.lvol    (2'b00),
		.inv_v   (1'b0),
		.inv_blk ('0),
		.scrub   (c_scrub[ESW-1:0]),
		.scrub_q (c_scrub_q[ESW-1:0]),
		.scrub_v (c_scrub_v),
		.hold    (stall),
		.a_blk   (e_ablk),
		.a_word  (e_aword),
		.a_half  (2'd0),
		.q       (e_q),
		.hit     (e_hit),
		.cur_blk (e_cur),
		.fill_we (fill_we[1]),
		.fill_blk(fill_fblk),
		.fill_beat,
		.fill_first,
		.fill_last,
		.fill_data
	);

	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		logic [17:0] a;   // texel byte address
		logic        hi;  // 4bpp: high nibble
	} p1_t;
	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		logic        op;
		logic [15:0] dc;      // bitmap colour
		logic        pal_hi;
		logic [12:0] ea;      // ext palette address
	} p2_t;
	p1_t  p1;
	p2_t  p2;
	// P1 needs its texel whenever it holds a pixel
	logic p2_need;

	assign fill_req[0] = p1.v && !t_hit;

	assign fill_req[1] = p2.v && p2_need && !e_hit;
	assign fill_blk[0] = t_cur;
	assign fill_blk[1] = e_cur;

	assign stall       = |fill_req[1:0];

	// texel prefetch: a first OAM scan queues the row blocks of every normal
	// OBJ on the line (2^PFQW deep, in a RAM) before the drawing scan, whose
	// pixels then overlap the fills. A drawing miss on the head takes that
	// entry over (from the last clock's miss: no tag compare reaches the
	// queue's RAM address); the queue is emptied at the job's start.
	localparam int PFQW = 6;
	logic pf_push, pf_pop, pf_take;
	logic [PFQW-1:0] pf_wp, pf_rp;
	logic [PFQW:0] pf_n;
	blk_t pf_rd, pf_byp, pf_head, pf_in;
	logic [6:0] pf_rdi, pf_bypi, pf_headi, p_idx;  // OAM index of the entry's OBJ
	logic pf_stale;
	logic pf_bypv, tmiss_q;
	blk_t        tcur_q;
	// the scan decodes an entry in one clock (O_PSCAN) into p_* and pushes its blocks from there
	// (O_PPUSH) (timing)
	logic [ 2:0] p_lft;  // additional blocks after the current push (e_lastblk is at most 7)
	logic        p_last;  // the entry being pushed is entry 127
	logic [17:0] p_base;
	logic        p_s64;  // the row step is 64 bytes (an 8bpp tiled row), else 32: one flag, not a value
	wire  [17:0] p_step = p_s64 ? 18'd64 : 18'd32;
	logic        pf_ok;
	assign pf_ok   = os == O_PSCAN && e_on && !e_skip && !e_type[0];
	assign pf_push = os == O_PPUSH && !pf_n[PFQW];
	assign pf_in   = {SP_OBJ, j_eng, 1'b0, 13'((p_base & o_mask_n) >> 5)};
	// The block looked up in O_PPUSH (pf_c*) is queued a clock later if the cache missed it (t_hit
	// answers that lookup) and the queue still has room.
	logic pf_cv = 1'b0, pf_push_e;
	blk_t pf_cblk, pf_in_e;
	logic [6:0] pf_idx_e;
	always_ff @(posedge clk) begin
		pf_cv   <= !rst && pf_push;
		pf_cblk <= pf_in;
	end
	assign pf_push_e = pf_cv && !t_hit && !pf_n[PFQW];
	// (a candidate's engine bit is always j_eng, so pf_cblk and pf_byp need not keep it)
	assign pf_in_e   = {pf_cblk[17:15], j_eng, pf_cblk[13:0]};
	// p_idx still holds the candidate's OAM index a clock later: it changes only in O_PSCAN

	assign pf_idx_e  = p_idx;

	// (a texel miss stalls in the clock it shows, so t_cur still holds its block)
	always_ff @(posedge clk) tmiss_q <= fill_req[0];
	assign tcur_q = t_cur;
	logic       pfr_v;
	blk_t       pfr_blk;
	logic [6:0] pfr_idx;
	assign pf_take  = tmiss_q && pfr_v && tcur_q == pfr_blk;
	// an entry for an OBJ the drawing scan has passed is dropped, not issued:
	// its block was fetched on demand, and fetching it again would take it
	// away while it is in use (a fill invalidates its slot first)
	// the arbiter sees a one-entry register (pfr_*) loaded from the queue
	// head, never the queue RAM; it reloads a clock after it empties
	assign pf_stale = os >= O_REQ && pfr_idx < n;
	assign pf_pop   = pf_n != 0 && !pfr_v;
	gpu2d_ram #(
		.W ($bits(blk_t) + 7),
		.AW(PFQW)
	) u_pfq (
		.clk,
		.we   (pf_push_e),
		.waddr(pf_wp),
		.wdata({pf_idx_e, pf_in_e}),
		.raddr(pf_pop ? pf_rp + 1'b1 : pf_rp),
		.rdata({pf_rdi, pf_rd})
	);

	assign pf_head     = pf_bypv ? {pf_byp[17:15], j_eng, pf_byp[13:0]} : pf_rd;

	assign pf_headi    = pf_bypv ? pf_bypi : pf_rdi;
	assign fill_req[2] = pfr_v && !pf_stale;
	assign fill_blk[2] = pfr_blk;
	always_ff @(posedge clk) begin
		pf_bypv <= pf_push_e && (pf_n == 0 || (pf_n == 1 && pf_pop));
		pf_byp  <= pf_in_e;
		pf_bypi <= pf_idx_e;
		if (rst || os == O_INIT) begin
			pf_wp   <= '0;
			pf_rp   <= '0;
			pf_n    <= '0;
			pf_bypv <= 1'b0;
			pfr_v   <= 1'b0;
		end else begin
			if (pf_pop) begin
				pfr_v   <= 1'b1;
				pfr_blk <= pf_head;
				pfr_idx <= pf_headi;
			end else if (pf_ack || pf_take || (pfr_v && pf_stale)) pfr_v <= 1'b0;
			if (pf_push_e) pf_wp <= pf_wp + 1'b1;
			if (pf_pop) pf_rp <= pf_rp + 1'b1;
			pf_n <= pf_n + (pf_push_e ? 1'b1 : 1'b0) - (pf_pop ? 1'b1 : 1'b0);
		end
	end
	assign stat_stall = stall;

	// ---------------------------------------------------------------- P0: texel address
	logic p0_v, p0_in;
	logic [17:0] p0_a;
	logic        p0_hi;
	logic [ 7:0] tx;
	logic [17:0] arow, p0_off;
	always_comb begin
		p0_v  = os == O_DRAW && o_xo < o_xend;
		// horizontal flip: w - 1 - x. Only a normal OBJ flips, and it draws x below w (a power of
		// two), so x's bits below w are inverted.

		tx    = o_xo ^ (o_xflip ? {1'b0, ones_below(o_w)} : 8'd0);

		// the row is y[14:8] (bitmap) or y[14:11] (tiles): a drawn pixel has y's bits 22:15 clear.
		// The tiles' low bits are cleared and two bits of the shift are built in, so o_ysh is 3 bits.

		arow  = 18'({o_ry[14:11], o_bmp ? o_ry[10:8] : 3'd0, 2'b00}) << o_ysh;

		p0_in = 1'b1;
		p0_hi = 1'b0;
		// one add path, base + row + offset; each offset's fields are in
		// disjoint bits, so they are ORed
		if (!o_aff) begin
			if (o_bmp) p0_off = {9'd0, tx, 1'b0};
			else if (o_bpp8) p0_off = {7'd0, tx[7:3], 6'd0} | {15'd0, tx[2:0]};
			else begin
				p0_off = {8'd0, tx[7:3], 5'd0} | {16'd0, tx[2:1]};
				p0_hi  = tx[0];
			end
		end else begin
			// 0 <= r < size << 8, size a power of two: the bits at and above it are 0
			p0_in = o_rx[22:15] == 8'd0 && (o_rx[14:8] & ~ones_below(o_w)) == 7'd0 && o_ry[22:15] == 8'd0 &&
				(o_ry[14:8] & ~ones_below(o_h)) == 7'd0;
			if (o_bmp) p0_off = {9'd0, o_rx[15:8], 1'b0};
			else if (o_bpp8)
				p0_off = {12'd0, o_ry[10:8], 3'd0} | {7'd0, o_rx[15:11], 6'd0} | {15'd0, o_rx[10:8]};
			else begin
				p0_off = {13'd0, o_ry[10:8], 2'd0} | {8'd0, o_rx[15:11], 5'd0} | {16'd0, o_rx[10:9]};
				p0_hi  = o_rx[8];
			end
		end
		// (a drawn affine pixel's row and its offset in the row are in disjoint bits too: the row
		// shift is the row's size, a power of two, and x < w keeps the offset below it. One adder)

		p0_a   = o_base + ((o_aff ? arow : 18'd0) | p0_off);

		t_ablk = {SP_OBJ, j_eng, 1'b0, 13'((p0_a & o_mask) >> 5)};
		if (os == O_PPUSH) t_ablk = pf_in;  // the scan's candidate, answered next clock
		t_aword   = p0_a[4:3];
		t_aword_h = p0_a[2:1];
	end

	// ---------------------------------------------------------------- P1: colour index, palette address
	logic [ 7:0] b1;
	logic [15:0] h1;
	logic [ 7:0] ci;
	logic        op1;
	logic [12:0] ea1;
	always_comb begin
		b1      = p1.a[0] ? t_q[15:8] : t_q[7:0];  // (t_q: the halfword p1.a[2:1])
		h1      = t_q[15:0];
		ci      = o_bpp8 ? b1 : {4'd0, p1.hi ? b1[7:4] : b1[3:0]};
		op1     = o_bmp ? h1[15] : ci != 8'd0;
		ea1     = {o_pal, ci, 1'b0};
		e_ablk  = {SP_OBJEXT, j_eng, 1'b0, 13'(ea1 >> 5)};
		e_aword = ea1[4:3];
	end
	// OBJ palette: halfword 0x100 of the engine's 512
	logic [7:0] palidx;
	assign palidx = o_bpp8 ? ci : {o_pal, ci[3:0]};
	always_comb begin
		// the palette and line-buffer reads are held over a stall by the RAM blocks
		pal_raddr = {j_eng, 1'b1, palidx[7:1]};
		olb_raddr = {j_eng, p1.x};
	end

	// ---------------------------------------------------------------- P2: colour and priority
	logic [15:0] col;
	logic [28:0] old, nw;
	logic pri_ok;
	always_comb begin
		col = o_bmp ? {1'b0, p2.dc[14:0]} :
			o_ext ? e_q[p2.ea[2:1]*16+:16] : (p2.pal_hi ? pal_rdata[31:16] : pal_rdata[15:0]);
		old = olb_rdata;
		nw = old;
		pri_ok = o_prio < old[26:25];
		if (o_win) begin
			if (p2.op) nw[28] = 1'b1;
		end else if (p2.op && (!old[27] || pri_ok)) begin
			nw[27:0] = {1'b1, o_prio, o_mos, o_flag, col};
		end else if (!p2.op && !old[27]) begin
			nw[26:24] = {o_prio, o_mos};
		end
	end
	logic [7:0] clr_x;
	assign olb_we    = os == O_CLR || (p2.v && !stall);
	assign olb_waddr = os == O_CLR ? {j_eng, clr_x} : {j_eng, p2.x};
	// (O_CLR zeroes bits 28:24, as the BG side's clear does: see gpu2d)

	assign olb_wdata = os == O_CLR ? {2'b00, {3'd0, nw[23:0]}} : nw;

	// ---------------------------------------------------------------- affine multiply
	logic signed [15:0] m_b;  // parameter read last clock

	logic signed [ 8:0] m_a;
	logic signed [24:0] m_p;
	logic signed [24:0] mp_q;  // the registered product

	always_comb begin
		m_b = $signed(oam_rdata[63:48]);
		m_a = (o_k == 3'd1 || o_k == 3'd3) ? o_dx : o_dy;
		m_p = mp_q;
	end
	always_ff @(posedge clk) mp_q <= m_a * m_b;

	// ---------------------------------------------------------------- sequencing
	logic [ 4:0] o_dx_g;  // affine group
	wire  [12:0] work_after_obj = {1'b0, work_left} - {4'd0, e_work};
	always_comb begin
		oam_raddr = {j_eng, n};
		// prefetch scan: the next entry is read while this one is decoded
		if (os == O_PSCAN && n != 7'd127) oam_raddr = {j_eng, n + 7'd1};
		// the scan reads the next entry whether or not this one is drawn, so the OAM data does not
		// steer the OAM address (timing); O_REQ reads it again after an OBJ
		if (os == O_SCAN && n != 7'd127) oam_raddr = {j_eng, n + 7'd1};
		if (os == O_AFF) oam_raddr = {j_eng, o_dx_g, o_k[1:0]};
	end
	assign busy = os != O_IDLE;
	logic pipe_empty;
	assign pipe_empty = !p1.v && !p2.v;

	always_ff @(posedge clk) begin

		if (rst) begin
			os   <= O_IDLE;
			p1.v <= 1'b0;
			p2.v <= 1'b0;
		end else begin
			case (os)
				O_IDLE:
				if (start) begin
					j_eng  <= eng;
					j_line <= line;
					clr_x  <= 8'd0;
					// a line skipped by the scheduler left its OBJs here
					if (st.enabled && clr) os <= O_CLR;
					else if (st.enabled && st.obj_enable) os <= O_INIT;

				end
				O_CLR: begin
					clr_x <= clr_x + 8'd1;
					if (clr_x == 8'd255) begin
						if (st.obj_enable) os <= O_INIT;
						else begin
							os <= O_IDLE;
						end
					end
				end
				O_INIT:
				if (!w_on) begin
					n          <= 7'd0;
					os         <= O_PREQ;
					work_limit <= !st.dispcnt[23];
					work_left  <= 12'd2124;
				end
				O_PREQ:  os <= O_PSCAN;
				O_PSCAN: begin
					p_idx <= n;

					p_s64 <= !e_bmp && a0[13];

					if (pf_ok) os <= O_PBASE;
					else if (n == 7'd127) begin
						n  <= 7'd0;
						os <= O_REQ;
					end
					if (n != 7'd127) n <= n + 7'd1;
					if (pf_ok && n == 7'd127) p_last <= 1'b1;
					else p_last <= 1'b0;
				end
				O_PBASE: begin
					p_base <= e_base;
					p_lft  <= e_lastblk[2:0];
					os     <= O_PPUSH;
				end
				O_PPUSH: begin
					// a full queue ends the scan: the rest is fetched on demand
					if (pf_n[PFQW]) begin
						n  <= 7'd0;
						os <= O_REQ;
					end else begin
						p_base <= p_base + p_step;
						p_lft  <= p_lft - 3'd1;

						if (p_lft == 3'd0) begin

							if (p_last) begin
								n  <= 7'd0;
								os <= O_REQ;
							end else os <= O_PSCAN;
						end
					end
				end
				O_REQ:   os <= O_SCAN;
				O_SCAN: begin
					// Only O_AFF reads these fields. Capture the scanned entry
					// before the visibility/budget check selects the next state.
					o_dy <= e_dy;
					o_dx_g <= a1[13:9];
					// The draw pipe is empty at a new scan.
					// (a bitmap OBJ's alpha + 1, 1..16, bit by bit: no carry chain)

					o_flag <= e_bmp ? {3'b110, &a2[15:12], a2[15] ^ &a2[14:12], a2[14] ^ &a2[13:12], a2[13] ^
									   a2[12], !a2[12]} : (a0[11:10] == 2'd1 && !e_win) ? 8'h80 : 8'h10;

					if (work_limit && ((e_on && !e_skip) || e_type == 2'd2))
						work_left <= work_after_obj[12] ? 12'd0 : work_after_obj[11:0];
					if (work_limit && work_left == 12'd0) os <= O_DRAIN;
					else if (e_on && !e_skip) begin
						o_aff   <= e_type[0];
						o_win   <= e_win;
						o_bmp   <= !e_win && a0[11:10] == 2'd3;
						o_bpp8  <= a0[13];
						o_ext   <= !e_win && a0[11:10] != 2'd3 && a0[13] && st.dispcnt[31];
						o_xflip <= !e_type[0] && a1[12];
						o_prio  <= a2[11:10];
						// (a window OBJ writes only the window bit, so its mosaic bit is unread.
						// o_pal is read only for 4bpp and, with DISPCNT bit 31, the extended palette)

						o_mos   <= a0[12];
						o_pal   <= a2[15:12];

						o_w     <= e_w;
						o_h     <= e_h;
						o_mask  <= j_eng ? 18'h1FFFF : 18'h3FFFF;
						if (e_xpos >= 0) begin
							o_xo <= 8'd0;
							o_sx <= e_xpos[7:0];
						end else begin
							o_xo <= e_xneg;
							o_sx <= 8'd0;
						end
						o_xend <= e_end;
						// sprite base address
						if (!e_type[0]) begin
							os <= O_BASE;
						end else begin
							if (a0[11:10] == 2'd3 && !e_win) begin
								o_base <= bb;
								o_ysh <= st.dispcnt[6] ?
									3'({1'b0, wl[1:0]} + 3'd2) : (st.dispcnt[5] ? 3'd7 : 3'd6);
							end else begin
								o_base <= tb << 5;
								o_ysh  <= st.dispcnt[4] ? ysh_tile(wl[1:0], a0[13]) : 3'd5;
							end
							o_dx <= e_dx;
							o_k  <= 3'd0;
							// the texture centre; O_AFF adds both products to it
							o_rx <= $signed({9'd0, e_w, 7'd0});
							o_ry <= $signed({9'd0, e_h, 7'd0});
							os   <= O_AFF;
						end
					end else begin
						if (n == 7'd127) os <= O_DRAIN;
						else n <= n + 7'd1;
					end
				end
				O_BASE: begin
					o_base <= e_base;
					os     <= O_DRAW;
				end
				O_AFF: begin
					// parameter k (A, B, C, D) is read at k, multiplied into a register, and used at k + 2
					o_k <= o_k + 3'd1;

					if (o_k == 3'd1) o_pa <= m_b;

					if (o_k == 3'd3) o_pc <= m_b;
					if (o_k == 3'd5) os <= O_DRAW;

				end
				O_DRAW:
				if (!stall) begin
					if (o_xo < o_xend) begin
						o_xo <= o_xo + 8'd1;
						o_sx <= o_sx + 8'd1;
					end else os <= O_DRAIN;
				end
				O_DRAIN:
				if (pipe_empty) begin
					if (n == 7'd127 || (work_limit && work_left == 12'd0)) begin
						os <= O_IDLE;
					end else begin
						n  <= n + 7'd1;
						os <= O_REQ;
					end
				end
				default: os <= O_IDLE;
			endcase

			// one adder per axis: the parameter products in O_AFF (k = 2, 3 for
			// x, 4, 5 for y; no fill is pending there, O_DRAIN emptied the
			// pipe), the steps PA/PC while an affine OBJ draws
			if (os == O_AFF ?
				(o_k == 3'd2 || o_k == 3'd3) : (os == O_DRAW && !stall && o_aff && o_xo < o_xend))
				o_rx <= o_rx + (os == O_AFF ? 23'(m_p) : 23'(o_pa));
			if (os == O_AFF ?
				(o_k == 3'd4 || o_k == 3'd5) : (os == O_DRAW && !stall && o_aff && o_xo < o_xend))
				o_ry <= o_ry + (os == O_AFF ? 23'(m_p) : 23'(o_pc));
			if (!stall) begin
				p1.v      <= p0_v && p0_in;
				p1.x      <= o_sx;
				p1.a      <= p0_a;
				p1.hi     <= p0_hi;
				p2.v      <= p1.v;
				p2.x      <= p1.x;
				p2.op     <= op1;
				p2.dc     <= h1;
				p2.pal_hi <= palidx[0];
				p2.ea     <= ea1;
				p2_need   <= p1.v && op1 && o_ext;
			end
		end
	end
endmodule
