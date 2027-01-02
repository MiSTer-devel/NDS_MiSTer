// BG side of the 2D engine: renders one line of one engine: BG and 3D layers, OBJ interleave,
// windows, colour effects, display mode, master brightness and display capture.
//
// A job runs passes over x = 0..255, a pixel a clock. There is one pass per enabled layer, back
// to front (priority 3..0, BG3..BG0), painting into a 256-entry line buffer that keeps the two
// front-most pixels {top, second}; the OBJ pixel of a priority is painted just before the first
// layer in front of it. A composite pass then applies effects, display mode, brightness and
// capture. Stages: S0 coordinates -> map cache; S1 tile entry -> texel cache; S2 texel ->
// palette RAM / ext-palette cache, line buffers, 3D; S3 colour, window, mosaic, paint; S4 write
// (BG) or colour effect (composite); S5 display, brightness, capture; S6 output.
// A miss in any cache stalls the whole pipeline; every RAM re-reads its held address meanwhile.
//
// A layer with extended palettes runs in two halves, or it would wait for one palette block after another:
//
//   S0 S1 S2 -> u_ix, the line's palette entries -> P1 P2 S3 S4
//      |                                                  |
//      asks for palette blocks ahead (pp_*)               waits for a block that is still missing
//
// The second half follows as entries come in, at most LEAD pixels behind. P1 and P2 carry the pixel being
// painted; in the other passes they move with S1 and S2.
module gpu2d_bg
	import gpu2d_pkg::*;
#(
	parameter bit CFL          = 1'b1,
	parameter int THASH        = 4,
	parameter int MAP_IDXW     = 6,
	parameter int TEX_IDXW     = 8,
	parameter int EXT_IDXW     = EXTW,
	parameter bit EXT_TAG_MLAB = 1'b1,
	parameter int LEAD         = 32
) (
	input  logic              clk,
	input  logic              rst,
	input  logic              start,
	input  logic              eng,        // 0 = engine A, 1 = engine B
	input  logic        [7:0] line,       // the line to render
	output logic              busy,
	output logic              done,
	input  eng_state_t        st,         // state of `eng`, constant during the job
	output logic        [4:0] rf_raddr,   // state word of `eng`, read data next clock
	input  logic       [31:0] rf_rdata,
	input  logic              rf_free,    // rf_raddr is taken (else the state copy has the port)
	input  logic              pre,        // DISPCNT, BGnCNT, misc are in st: find the first layer
	input  logic       [31:0] capcnt,
	input  logic              cap_en,
	input  logic        [3:0] lcdc_map,   // banks A-D mapped to LCDC
	input  logic              vram_wr,    // VRAM or VRAMCNT changed: clear the caches
	input  logic        [1:0] vram_wr_e,  // a visible-line write through engine [e]'s BG view
	input  blk_t              vw_blk,
	// fills: request per cache (0 map, 1 texel, 2 ext palette)
	output logic  [4:0] fill_req,   // [3], [4]: texel and ext palette prefetch, never stall
	output blk_t  [4:0] fill_blk,   // the block each request asks for
	output logic        map_rows,   // a turned map: a map block's neighbour isn't wanted
	input  logic        pf_ack,     // prefetch taken (or dropped as already in flight)
	input  logic        pp_ack,     // the palette's
	input  logic  [2:0] fill_we,
	input  blk_t        fill_fblk,  // block the beats belong to
	input  logic  [1:0] fill_beat,
	input  logic        fill_first,
	input  logic        fill_last,
	input  logic [63:0] fill_data,
	// palette RAM (BG copy), word = 2 halfwords
	output logic  [8:0] pal_raddr,
	input  logic [31:0] pal_rdata,
	// OBJ line buffer entry {win, opaque, prio[1:0], mosaic, flag[7:0], colour[15:0]}
	output logic  [8:0] olb_raddr,
	input  logic [28:0] olb_rdata,
	output logic        olb_we,  // composite pass clears each entry after reading it
	output logic  [8:0] olb_waddr,
	output              logic
		lbx_we,  // a paint pass writes these 7 bits of the line buffer entry, kept in the OBJ buffer's RAM
	output logic [6:0] lbx_wdata,
	input  logic [6:0] lbx_rdata,  // ... read back with the OBJ entry
	// 3D line, read data next clock
	output logic  [7:0] l3d_raddr,
	input  logic [31:0] l3d_rdata,
	// main memory display: the line's pixel, read data at once
	output logic  [7:0] mm_raddr,
	input  logic [15:0] mm_rdata,
	// pixels after master brightness: r[5:0] g[11:6] b[17:12]
	output logic        out_valid,
	output logic        out_eng,
	output logic  [7:0] out_x,
	input  logic  [1:0] eng_dark,  // engine {B, A}'s screen has its backlight off
	output logic [17:0] out_rgb,
	// capture writes: halfword address {bank[1:0], index[15:0]}
	output logic        cap_we,
	output logic [17:0] cap_addr,
	output logic [15:0] cap_data,
	input  logic        cap_ready,
	// statistics (testbench)
	output logic  stat_stall
);
	typedef enum logic [2:0] {
		K_TEXT,
		K_AFF,
		K_EXT16,
		K_BMP8,
		K_BMPD,
		K_LARGE,
		K_3D,
		K_COMP
	} kind_t;
	typedef enum logic [2:0] {
		J_IDLE,
		J_INIT,
		J_BACK,
		J_PLAN,
		J_SETUP,
		J_RUN,
		J_DRAIN
	} jst_t;

	typedef struct packed {
		logic [17:0] c;
		logic [7:0]  f;
	} px_t;
	typedef struct packed {
		px_t         top;
		logic        top_target2;
		logic [17:0] sec_colour;
		logic        sec_target2;
		logic        done;         // OBJ pixel already painted
	} lbe_t;

	// ---------------------------------------------------------------- job
	jst_t         js;
	logic         j_eng;
	logic  [ 7:0] j_line;

	logic  [ 4:0] plan_k;  // {end, prio, bg} counting down from 15
	logic         first;  // no layer painted yet
	logic  [17:0] backdrop;
	logic         stall;  // S3 and on, P1, P2
	logic         f_stall;  // S0 to S2

	// pass configuration
	kind_t        c_kind;
	logic c_comp, c_3d;  // c_kind == K_COMP / K_3D, registered with it (timing)
	logic c_pf;  // prefetch pass: tile rows only, no pixels
	logic [1:0] c_bg, c_prio;
	logic        c_mos;
	logic        c_bpp8;  // text: 256 colours
	logic        c_ext;  // extended palette lookup
	logic        c_split;  // this pass runs in two halves
	logic [ 1:0] c_slot;
	logic [18:0] c_map;  // text: map row base; affine: map base; bitmap: base
	logic [18:0] c_tile;
	logic        c_wide;
	logic [ 2:0] c_yfine;
	logic [ 1:0] c_size;
	logic [2:0] c_kx, c_ky;  // a coordinate is outside the layer when its bits k and up are not all 0:
	// [2] such a limit, [1:0] k - 15 (k is 15..18)
	// composite
	logic c_capline, c_capB, c_vdisp;
	// the capture width, 128 or 256: one flag (c_capf: 256), so x < width is !(width 128 && x[7])
	logic        c_capf;
	wire  [ 8:0] c_capw = {c_capf, !c_capf, 7'd0};
	logic [ 1:0] c_dmode;

	logic [ 8:0] x;  // S0 pixel (256 = pass issued)
	logic [ 3:0] mcnt;
	logic [15:0] tx0;  // text: x scroll
	// The affine accumulators keep 28 bits (the DS's BGxX/BGxY width). From a
	// 28-bit reference, 192 lines of PB and 256 pixels of PA stay within
	// +-(2^27 + 2^24): a value the 32-bit sum would hold beyond +-2^27 wraps
	// to one that is out of range too (a layer is at most 2^18 in 20.8), and
	// the low bits that address the layer are the same: the pixels are too
	logic [27:0] rx, ry;
	logic [15:0] h_col;  // BG mosaic: the block's first pixel (S3), its colour and opaque bit
	logic        h_op;
	logic [15:0] ra, rc;
	// the next layer's words {VOFS, HOFS}, X ref, Y ref, {PC, PA}; before the composite pass, words
	// 18 and 19 (BLDALPHA:BLDCNT, MASTER_BRIGHT:BLDY) in n_scr and n_x
	logic [31:0] n_scr, n_x, n_y, n_rr;
	function automatic logic [4:0] ev16(input logic [4:0] v);
		return v > 5'd16 ? 5'd16 : v;
	endfunction
	logic [13:0] bldcnt;
	logic [4:0] c_eva, c_evb, c_evy;
	logic [15:0] mbright;
	assign bldcnt  = n_scr[13:0];
	assign c_eva   = ev16(n_scr[20:16]);
	assign c_evb   = ev16(n_scr[28:24]);
	assign c_evy   = ev16(n_x[4:0]);
	assign mbright = n_x[31:16];

	logic [2:0] mode;

	assign mode = st.dispcnt[2:0];
	logic bg0_3d;
	assign bg0_3d = !j_eng && st.dispcnt[3];
	logic [1:0] pk_bg;
	assign pk_bg = plan_k[1:0];
	function automatic logic [3:0] kind_of(input logic [1:0] b, input logic [2:0] m, input logic is3d,
										   input logic [13:0] cnt);
		// {valid, kind}
		kind_t ex;
		ex = cnt[7] ? (cnt[2] ? K_BMPD : K_BMP8) : K_EXT16;
		case (b)
			2'd0: kind_of = is3d ? {1'b1, K_3D} : (m == 3'd6 ? 4'b0 : {1'b1, K_TEXT});
			2'd1: kind_of = m == 3'd6 ? 4'b0 : {1'b1, K_TEXT};
			2'd2:
			case (m)
				3'd2, 3'd4: kind_of = {1'b1, K_AFF};
				3'd5:       kind_of = {1'b1, ex};
				3'd6:       kind_of = {1'b1, K_LARGE};
				3'd7:       kind_of = 4'b0;
				default:    kind_of = {1'b1, K_TEXT};
			endcase
			default:
			case (m)
				3'd0:             kind_of = {1'b1, K_TEXT};
				3'd1, 3'd2:       kind_of = {1'b1, K_AFF};
				3'd3, 3'd4, 3'd5: kind_of = {1'b1, ex};
				default:          kind_of = 4'b0;
			endcase
		endcase
	endfunction

	logic [15:0] pk_cnt;
	logic [ 3:0] pk_kind;
	logic        pk_ok;
	always_comb begin
		pk_cnt = st.bgcnt[pk_bg];
		pk_kind = kind_of(pk_bg, mode, bg0_3d, pk_cnt);
		pk_ok = !plan_k[4] && pk_kind[3] && st.layer_enable[pk_bg] && pk_cnt[1:0] == plan_k[3:2] &&
			st.enabled && !st.forced_blank;
	end

	// text map row: map base + Y part
	logic [15:0] t_yoff;
	logic [18:0] t_map, t_tile, a_map, a_tile;
	always_comb begin
		t_yoff = n_scr[31:16] + (pk_cnt[6] ? {7'd0, st.bg_mos_line} : {8'd0, j_line});
		a_map = (j_eng ? 19'd0 : {st.dispcnt[29:27], 16'd0}) | {3'd0, pk_cnt[12:8], 11'd0};  // disjoint bits
		a_tile = (j_eng ? 19'd0 : {st.dispcnt[26:24], 16'd0}) + {pk_cnt[5:2], 14'd0};
		// 64 bytes per map row; a 512-tall map adds its second 2 KB screen (on bit 11, or on bit 12
		// past the two screens of a 512-wide map)

		t_map = {
			8'(a_map[18:11] +
			   {6'd0, pk_cnt[15] && pk_cnt[14] && t_yoff[8], pk_cnt[15] && !pk_cnt[14] && t_yoff[8]}),
			t_yoff[7:3],
			6'd0
		};  // (a_map's low 11 bits are 0)

		t_tile = a_tile;
	end

	// overflow masks, fixed per pass: the layer's size, or none when it wraps
	function automatic logic [5:0] oob_masks(input kind_t k, input logic [1:0] sz, input logic wrap);
		logic [3:0] bx, by;
		case ({
			k == K_LARGE, sz
		})
			3'b000: begin
				bx = 4'd7;
				by = 4'd7;
			end
			3'b001: begin
				bx = 4'd8;
				by = 4'd8;
			end
			3'b010: begin
				bx = 4'd9;
				by = 4'd8;
			end
			3'b011: begin
				bx = 4'd9;
				by = 4'd9;
			end
			3'b100: begin
				bx = 4'd9;
				by = 4'd10;
			end
			3'b101: begin
				bx = 4'd10;
				by = 4'd9;
			end
			3'b110: begin
				bx = 4'd9;
				by = 4'd8;
			end
			default: begin
				bx = 4'd9;
				by = 4'd9;
			end
		endcase
		// as {x, y}: limit present, k - 15
		if (wrap) return 6'd0;
		if (k == K_AFF || k == K_EXT16) return {2{1'b1, sz}};
		if (k == K_BMP8 || k == K_BMPD || k == K_LARGE) return {1'b1, 2'(bx - 4'd7), 1'b1, 2'(by - 4'd7)};
		return 6'd0;
	endfunction
	// some bit k and up of v is set
	function automatic logic oob_of(input logic [27:0] v, input logic [2:0] kk);
		return kk[2] && (|v[27:18] || (kk[1:0] <= 2'd2 && v[17]) || (kk[1:0] <= 2'd1 && v[16]) ||
						 (kk[1:0] == 2'd0 && v[15]));
	endfunction

	// The pass's layer fields, from its BGnCNT: plan_k (so pk_bg and pk_cnt)
	// stays put from the clock the plan picks the layer until its pass has
	// drained, and the state is constant for the job, so these need no copy
	assign c_bg   = pk_bg;
	assign c_prio = plan_k[3:2];
	assign c_bpp8 = pk_cnt[7];
	assign c_tile = t_tile;

	logic [1:0] sz_r;

	always_ff @(posedge clk) sz_r <= pk_cnt[15:14];

	assign c_size       = sz_r;
	assign c_wide       = sz_r[0];

	assign {c_kx, c_ky} = oob_masks(kind_t'(pk_kind[2:0]), pk_cnt[15:14], pk_cnt[13]);

	// capture geometry
	logic [1:0] cap_sz;
	logic       cap_hit;
	always_comb begin
		cap_sz = capcnt[21:20];
		cap_hit = !j_eng && cap_en && lcdc_map[capcnt[17:16]] &&
			(cap_sz == 2'd0 ? j_line < 8'd128 : {1'b0, j_line} < {cap_sz, 6'd0} + 9'd0);
	end

	// ---------------------------------------------------------------- pipeline regs
	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		logic        oob;        // affine/bitmap outside the layer
		logic [2:0]  xf,    yf;  // fine coordinates (text: xf only)
		logic [18:0] taddr;      // bitmap texel address (from S0)
	} s1_t;
	typedef struct packed {
		logic       v;
		logic [7:0] x;
		logic       mh;  // BG mosaic: repeat the block's first pixel (S3's hold)
	} p_t;
	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		logic        oob;
		logic [18:0] taddr;
		logic        hi;     // 4bpp: high nibble
		logic [3:0]  pal;    // tile palette
	} s2_t;
	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		logic        op;      // opaque BG pixel (before window)
		logic        direct;  // colour in dcol, no palette
		logic        pal_hi;  // palette RAM halfword select
		logic        ext;     // colour from the ext-palette cache
		logic [15:0] dcol;    // direct colour
		logic        mh;
	} s3_t;
	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		lbe_t        e;
		logic [5:0]  ka,   kb;  // colour-effect factors (from S3)
		logic        b63;       // brightness up: b = 63
		logic [15:0] fifo;
	} s4_t;
	typedef struct packed {
		logic v;
		logic [7:0] x;
		logic [17:0] o2d;  // 2D output, before display mode
		logic [15:0]
			ca;  // capture source A (CAPCNT bit 24: the 3D pixel, else the 2D output), chosen at S4 -> S5
		logic [15:0] vdisp, cbs;  // VRAM or main memory display pixel, capture source B (CAPCNT bit 25's: the FIFO or VRAM)
		logic cbn;  // source B is null (VRAM, its bank not LCDC)
		logic [4:0] ceva;  // source A's (EVA, at most 16)
		logic [4:0] cevbg;  // source B's factor (EVB, at most 16), 0 when B is null or transparent
	} s5_t;
	typedef struct packed {
		logic        v;
		logic [7:0]  x;
		logic [17:0] rgb;
		logic        cw;     // capture write
		logic [15:0] cdata;
	} s6_t;

	s1_t         s1;
	s2_t         s2;
	p_t          p1,         p2;
	s3_t         s3;
	s4_t         s4;
	s5_t         s5;
	s6_t         s6;


	logic [18:0] s1_maddr_q;  // map read address, latched with S1
	logic [14:0] s3_eaddr_q;  // ext-palette read address, latched with S3


	// caches
	blk_t m_ablk, t_ablk, e_ablk;
	logic [1:0] m_aword, t_aword, e_aword;
	logic [1:0] m_ahalf, t_ahalf;  // the halfword of the word (HALF caches)
	logic [63:0] m_q, t_q, e_q;
	logic m_hit, t_hit, e_hit;
	blk_t m_cur, t_cur, e_cur;

	logic cclear;
	logic w_big, w_on, w_inv;
	blk_t w_blk;
	gpu2d_wrange #(
		.SP(SP_BG)
	) u_wr (
		.clk,
		.rst,
		.vw_blk,
		.take  (js == J_IDLE && start),
		.ok    (!(|fill_we[1:0])),
		.big   (w_big),
		.sw_on (w_on),
		.sw_blk(w_blk)
	);
	assign w_inv = w_on && !(|fill_we[1:0]);

	// one generation and scrub counter for this side's caches (gpu2d_cgen)
	// (the ext-palette cache with its tag in the data words scrubs words: EXT_IDXW + 2 bits)
	localparam int ESW = EXT_IDXW + 2;
	localparam int CSW = ESW;
	logic [9:0] c_gen;
	logic [9:0] l_gen = 10'd1;  // CFL: job number, the generation of LCDC blocks in the texel cache (never 0)
	always_ff @(posedge clk) if (js == J_INIT) l_gen <= l_gen == 10'h3ff ? 10'd1 : l_gen + 10'd1;
	logic [CSW-1:0] c_scrub, c_scrub_q;
	logic c_scrub_v;

	gpu2d_cgen #(
		.SW(CSW)
	) u_cgen (
		.clk,
		.clear  (cclear),
		.idle   (js == J_IDLE),
		.gen    (c_gen),
		.scrub  (c_scrub),
		.scrub_q(c_scrub_q),
		.scrub_v(c_scrub_v)
	);
	logic [1:0]
		vol, vpend, vwr;  // see below: engines volatile, to become so at the next restart, written this frame
	logic [1:0] tc_vol;

	assign tc_vol = vol;

	// a bitmap turned so far that a line crosses a row at least every four pixels. It changes only between two layers, when
	// the pipeline is empty; a block that lands later gets a slot by the new rule, which its tag tells
	logic [1:0] t_rows, m_rows;
	wire        steep = rc[15] ? rc < 16'hFFC0 : rc >= 16'h0040;
	wire        bmp8 = c_kind == K_BMP8, bmpd = c_kind == K_BMPD;
	// the same for a map, if it crosses one of its rows at least every 16 pixels
	wire        msteep = rc[15] ? rc < 16'hFF80 : rc >= 16'h0080;
	always_ff @(posedge clk)
		if (js == J_SETUP)
			t_rows <= !steep ? 2'd0 : bmp8 && c_size == 2'd1 || bmpd && c_size == 2'd0 ? 2'd1 :
				bmp8 && c_size[1] || bmpd && c_size != 2'd0 ? 2'd2 : 2'd0;
	always_ff @(posedge clk)
		if (js == J_SETUP)
			m_rows <= !msteep ? 2'd0 : c_kind == K_EXT16 ? c_size : c_kind == K_AFF && c_size != 2'd0 ? c_size - 2'd1 : 2'd0;
	assign map_rows = m_rows != 2'd0;
	// (the map and texel caches give the halfword addressed: HALF)
	gpu2d_cache #(
		.IDXW(MAP_IDXW),
		.HASH(1),
		.HALF(1),
		.LGEN(CFL),
		.ROWS(1'b1),
		.RLO (0)
	) u_mc (
		.clk,
		.idle    (js == J_IDLE),
		.rows    (m_rows),
		.gen     (c_gen),
		.lgen    (l_gen),
		.lvol    (vol),
		.inv_v   (w_inv),
		.inv_blk (w_blk),
		.scrub   (c_scrub[MAP_IDXW-1:0]),
		.scrub_q (c_scrub_q[MAP_IDXW-1:0]),
		.scrub_v (c_scrub_v),
		.hold    (f_stall),
		.a_blk   (m_ablk),
		.a_word  (m_aword),
		.a_half  (m_ahalf),
		.q       (m_q),
		.hit     (m_hit),
		.cur_blk (m_cur),
		.fill_we (fill_we[0]),
		.fill_blk(fill_fblk),
		.fill_beat,
		.fill_first,
		.fill_last,
		.fill_data
	);
	gpu2d_cache #(
		.IDXW(TEX_IDXW),
		.HASH(THASH),
		.HALF(1),
		.LGEN(CFL),
		.ROWS(1'b1)
	) u_tc (
		.clk,
		.idle    (js == J_IDLE),
		.rows    (t_rows),
		.gen     (c_gen),
		.lgen    (l_gen),
		.lvol    (tc_vol),
		.inv_v   (w_inv),
		.inv_blk (w_blk),
		.scrub   (c_scrub[TEX_IDXW-1:0]),
		.scrub_q (c_scrub_q[TEX_IDXW-1:0]),
		.scrub_v (c_scrub_v),
		.hold    (f_stall),
		.a_blk   (t_ablk),
		.a_word  (t_aword),
		.a_half  (t_ahalf),
		.q       (t_q),
		.hit     (t_hit),
		.cur_blk (t_cur),
		.fill_we (fill_we[1]),
		.fill_blk(fill_fblk),
		.fill_beat,
		.fill_first,
		.fill_last,
		.fill_data
	);
	gpu2d_cache #(
		.IDXW    (EXT_IDXW),
		.TAG_DATA(EXT_TAG_MLAB),
		.HASH    (3),
		.VLO     (10)
	) u_ec (
		.clk,
		.idle    (js == J_IDLE),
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
		.fill_we (fill_we[2]),
		.fill_blk(fill_fblk),
		.fill_beat,
		.fill_first,
		.fill_last,
		.fill_data
	);

	// S1/S2/S3 track which cache read their pixel needs (latched with the address)
	logic s1_nm, s2_nt, s3_ne;
	logic s4_nm, s4_nt;  // composite: capture B / VRAM display needed (looked up at S3)
	assign fill_req[0] = ((s1.v && s1_nm) || (s4.v && s4_nm)) && !m_hit;
	assign fill_req[1] = ((s2.v && s2_nt) || (s4.v && s4_nt)) && !t_hit;
	assign fill_req[2] = s3.v && s3_ne && !e_hit;
	assign fill_blk[0] = m_cur;
	assign fill_blk[1] = t_cur;
	assign fill_blk[2] = e_cur;

	logic pipe_empty;
	logic [8:0] p_n;  // split: the next pixel to paint
	assign pipe_empty = !s1.v && !s2.v && !p1.v && !p2.v && !s3.v && !s4.v && !s5.v && !s6.v && (!c_split || p_n[8]);
	// texel prefetch: the prefetch pass queues each missing tile-row block
	// (2^PFQW deep, in a RAM) and ends; the pixel pass then overlaps those
	// fills. A pixel-pass miss on the block at the head of the queue takes
	// that entry over; what is left when the layer ends is dropped.
	localparam int PFQW = 5;
	logic pf_miss, pf_bp, pf_push, pf_pop, pf_take;
	logic [PFQW-1:0] pf_wp, pf_rp;
	logic [PFQW:0] pf_n;
	blk_t pf_rd, pf_byp, pf_head;
	logic pf_bypv;
	blk_t pf_last;  // the block queued last (a bitmap row repeats a block)
	logic pf_lastv;
	assign pf_miss = s2.v && c_pf && !s2.oob && !t_hit && !(pf_lastv && t_cur == pf_last);
	assign pf_bp   = pf_miss && pf_n[PFQW];
	assign pf_push = pf_miss && !f_stall;
	always_ff @(posedge clk) begin
		if (js == J_SETUP) pf_lastv <= 1'b0;
		else if (pf_push) begin
			pf_lastv <= 1'b1;
			pf_last  <= t_cur;
		end
	end
	// taking over the queue head is only a hint; it uses the miss of the last
	// clock so no tag compare reaches the queue's RAM address
	logic tmiss_q;
	blk_t tcur_q;
	// (a texel miss stalls in the clock it shows, so t_cur still holds its block)
	always_ff @(posedge clk) tmiss_q <= fill_req[1];
	assign tcur_q = t_cur;
	// the arbiter sees a one-entry register (pfr_*) loaded from the queue head, never the queue RAM
	// (timing); it reloads a clock after it empties
	logic pfr_v;
	blk_t pfr_blk;
	assign pf_take = tmiss_q && pfr_v && tcur_q == pfr_blk;
	assign pf_pop  = pf_n != 0 && !pfr_v;

	(* keep *)wire [PFQW:0] pf_n0 = pf_pop ? pf_n - 1'b1 : pf_n;  // the next count without a push ...

	(* keep *)wire [PFQW:0] pf_n1 = pf_pop ? pf_n : pf_n + 1'b1;  // ... and with one

	wire [PFQW:0] pf_nn = (pf_push ? pf_n1 : pf_n0);

	gpu2d_ram #(
		.W    ($bits(blk_t)),
		.AW   (PFQW),
		.STYLE("MLAB")
	) u_pfq (
		.clk,
		.we   (pf_push),
		.waddr(pf_wp),
		.wdata(t_cur),
		.raddr(pf_pop ? pf_rp + 1'b1 : pf_rp),
		.rdata(pf_rd)
	);
	assign pf_head     = pf_bypv ? pf_byp : pf_rd;
	assign fill_req[3] = pfr_v;
	assign fill_blk[3] = pfr_blk;
	wire   cap_wait    = s6.v && s6.cw && !cap_ready;
	assign f_stall     = |fill_req[1:0] || pf_bp || cap_wait;
	assign stall       = fill_req[2] || cap_wait || (!c_split && (|fill_req[1:0] || pf_bp));

	// ---- split passes: the line's palette entries {opaque, palette, colour}
	logic       ix_we;
	logic [8:0] ix_n;  // written so far
	logic s2_op;
	logic [7:0] s2_ci;  // colour index
	logic [12:0] ix_q;
	assign ix_we = c_split && s2.v && !f_stall;
	gpu2d_ram_as #(
		.W (13),
		.AW(8)
	) u_ix (
		.clk,
		.we    (ix_we),
		.waddr (s2.x),
		.wdata ({s2_op, s2.pal, s2_ci}),
		.astall(stall),
		.raddr (p1.x),
		.rdata (ix_q)
	);
	always_ff @(posedge clk)
		if (js == J_SETUP) ix_n <= 9'd0;
		else if (ix_we) ix_n <= ix_n + 9'd1;
	wire p_issue = c_split && js != J_SETUP && p_n != ix_n;

	// The palette blocks they need, asked for ahead: u_pt says what each slot of the cache holds or will
	// hold. It is a hint alone; the lookup at S3 has the last word.
	localparam int PGW = 3;  // bits of the generation kept
	logic pp_v;
	logic [9:0] pp_a;  // the entry's block: slot, palette, colour's upper half
	always_ff @(posedge clk) begin
		pp_v <= ix_we && s2_op;
		pp_a <= {c_slot, s2.pal, s2_ci[7:4]};
	end
	blk_t pp_blk;
	assign pp_blk = {SP_BGEXT, j_eng, 4'd0, pp_a};
	wire [EXT_IDXW-1:0] pp_ix = ext_slot(pp_blk);
	localparam int PTW = PGW + 1 + 10 - EXT_IDXW;
	wire [PTW-1:0] pp_new = {c_gen[PGW-1:0], j_eng, pp_a[9:EXT_IDXW]};
	logic [PTW-1:0] pp_old;
	logic [3:0] pp_wp, pp_rp;
	logic [4:0] pp_n;
	logic pp_rv;  // the request register
	blk_t pp_rb;
	logic [9:0] pp_hd;
	wire pp_push = pp_v && pp_old != pp_new && pp_n != 5'd16;
	wire pp_pop = pp_n != 5'd0 && !pp_rv;
	gpu3d_lram #(
		.W (PTW),
		.AW(EXT_IDXW)
	) u_pt (
		.clk,
		.we   (pp_push),
		.waddr(pp_ix),
		.wdata(pp_new),
		.raddr(pp_ix),
		.rdata(pp_old)
	);
	gpu3d_lram #(
		.W (10),
		.AW(4)
	) u_ppq (
		.clk,
		.we   (pp_push),
		.waddr(pp_wp),
		.wdata(pp_a),
		.raddr(pp_rp),
		.rdata(pp_hd)
	);
	always_ff @(posedge clk) begin
		pp_n <= pp_n + 5'(pp_push) - 5'(pp_pop);
		if (pp_push) pp_wp <= pp_wp + 4'd1;
		if (pp_pop) begin
			pp_rp <= pp_rp + 4'd1;
			pp_rv <= 1'b1;
			pp_rb <= {SP_BGEXT, j_eng, 4'd0, pp_hd};
		end else if (pp_ack) pp_rv <= 1'b0;
		if (rst || js == J_SETUP) begin
			pp_n  <= 5'd0;
			pp_wp <= 4'd0;
			pp_rp <= 4'd0;
			pp_rv <= 1'b0;
		end
	end
	assign fill_req[4] = pp_rv;
	assign fill_blk[4] = pp_rb;
	assign stat_stall  = stall;

	// line buffer
	lbe_t        lb_q;
	logic [ 7:0] lb_raddr;
	lbe_t        s3_lb;  // its entry for S3 (read at S1, the backdrop for the first layer)
	logic [31:0] s3_l3d;  // the 3D line's pixel for S3 (the 3D pass reads it at S1)
	logic        s3_l3op;  // that pixel's alpha is not 0
	localparam int LBW = 40;
	wire  [   46:0] s4_e = s4.e;
	logic [LBW-1:0] lbr_q;
	assign lbx_we    = s4.v && !stall && c_kind != K_COMP;
	assign lbx_wdata = s4_e[19:13];
	assign lb_q      = lbe_t'({lbr_q[39:13], lbx_rdata, lbr_q[12:0]});
	gpu2d_ram_as #(
		.W (LBW),
		.AW(8)
	) u_lb (
		.clk,
		.we   (s4.v && !stall && c_kind != K_COMP),
		.waddr(s4.x),
		.wdata(LBW'({s4_e[46:20], s4_e[12:0]})),

		.astall(stall),

		.raddr(lb_raddr),
		.rdata(lbr_q)
	);

	function automatic logic [15:0] hw_of(input logic [63:0] w, input logic [1:0] a);
		return w[a*16+:16];
	endfunction
	function automatic blk_t blk_of(input logic [2:0] sp, input logic e, input logic [18:0] a);
		return {sp, e, a[18:5]};
	endfunction

	// ---------------------------------------------------------------- S0
	logic [16:0] t_xpos;
	logic [27:0] fx, fy;
	logic s0_oob;
	logic [18:0] s0_off, s0_sum;
	// s0_sum is both the map address and the bitmap texel address, ungated: a
	// kind without a map read has s0_nm = 0, and s1.taddr is the texel address
	// only for the bitmap kinds (the tiled ones form theirs at S1; K_3D has
	// s1_nt = 0, K_COMP its own lookups)
	logic [6:0] a_tx, a_ty;
	logic [9:0] b_px, b_py;
	logic [1:0] bx, by;
	logic [18:0] tile_off, bitmap_off;
	logic        s0_nm;
	logic [15:0] c3_cb;
	logic        c3_nm;
	always_comb begin
		// BG mosaic: every pixel is fetched at its own x; S3 repeats the block's first pixel (h_col, h_op)
		t_xpos = {1'b0, tx0 + {7'd0, x}};
		fx     = rx;
		fy     = ry;
		// Tile bitmaps have a power-of-two stride and at least seven
		// coordinate bits. Decode only the three optional high bits.
		a_tx   = fx[17:11] & {c_size == 2'd3, c_size >= 2'd2, c_size != 2'd0, 4'hF};
		a_ty   = fy[17:11] & {c_size == 2'd3, c_size >= 2'd2, c_size != 2'd0, 4'hF};
		case ({
			c_kind == K_LARGE, c_size
		})
			3'b000: begin
				bx = 2'd0;
				by = 2'd0;
			end
			3'b001: begin
				bx = 2'd1;
				by = 2'd1;
			end
			3'b010: begin
				bx = 2'd2;
				by = 2'd1;
			end
			3'b100: begin
				bx = 2'd2;
				by = 2'd3;
			end
			3'b101: begin
				bx = 2'd3;
				by = 2'd2;
			end
			3'b110: begin
				bx = 2'd2;
				by = 2'd1;
			end
			default: begin
				bx = 2'd2;
				by = 2'd2;
			end
		endcase
		b_px       = {bx == 2'd3 && fx[17], bx >= 2'd2 && fx[16], bx != 2'd0 && fx[15], fx[14:8]};
		b_py       = {by == 2'd3 && fy[17], by >= 2'd2 && fy[16], by != 2'd0 && fy[15], fy[14:8]};
		// Form the word index first. Only the 16-bit formats shift it by one.
		tile_off   = ({8'd0, a_ty, 4'd0} << c_size) | {12'd0, a_tx};
		bitmap_off = ({2'd0, b_py, 7'd0} << bx) | {9'd0, b_px};
		s0_oob     = 1'b0;
		s0_nm      = 1'b0;
		s0_off     = '0;
		case (c_kind)
			K_TEXT: begin
				s0_off = {10'd0, t_xpos[7:3], 1'b0} | ((c_wide && t_xpos[8]) ? 19'h800 : 19'd0);
				s0_nm  = 1'b1;
			end
			K_AFF, K_EXT16: begin
				s0_oob = oob_of(fx, c_kx) || oob_of(fy, c_ky);
				s0_off = c_kind == K_EXT16 ? {tile_off[17:0], 1'b0} : tile_off;
				s0_nm  = !s0_oob;
			end
			K_BMP8, K_BMPD, K_LARGE: begin
				s0_oob = oob_of(fx, c_kx) || oob_of(fy, c_ky);
				s0_off = c_kind == K_BMPD ? {bitmap_off[17:0], 1'b0} : bitmap_off;
			end
			default: ;
		endcase
		s0_sum = c_map + s0_off;
		// the composite pass looks up capture source B for S3's pixel, checks
		// the miss in S4 and registers the halfword into S5, where the capture
		// uses it (source B offset + x, wrapping in the bank); the other passes
		// look up their map entry for S0's
		// (the offset is a multiple of 0x4000 halfwords: only line bits 7:6 add)

		c3_cb  = {2'(j_line[7:6] + (c_dmode != 2'd2 ? capcnt[27:26] : 2'd0)), j_line[5:0], s3.x};

		c3_nm  = c_capB && !(c_capw[7] && s3.x[7]) && !c_vdisp;

		if (c_kind == K_COMP) begin
			m_ablk  = blk_of(SP_LCDC, j_eng, {st.dispcnt[19:18], c3_cb, 1'b0});
			m_aword = c3_cb[3:2];
			m_ahalf = c3_cb[1:0];
		end else begin
			m_ablk  = blk_of(SP_BG, j_eng, s0_sum & (!j_eng ? 19'h7FFFF : 19'h1FFFF));
			m_aword = s0_sum[4:3];
			m_ahalf = s0_sum[2:1];
		end
	end

	// ---------------------------------------------------------------- S1
	logic [15:0] s1_ent;
	logic [ 9:0] s1_num;
	logic [2:0] s1_row, s1_col;
	logic [18:0] s1_taddr, s1_off, s1_sum;
	logic s1_nt;
	always_comb begin
		s1_ent = m_q[15:0];  // (the halfword s1_maddr_q[2:1])
		if (c_kind == K_AFF) s1_ent = {8'd0, s1_maddr_q[0] ? m_q[15:8] : m_q[7:0]};
		s1_num = s1_ent[9:0];
		s1_row = (c_kind == K_TEXT) ?
			(s1_ent[11] ? ~c_yfine : c_yfine) : (s1_ent[11] && c_kind == K_EXT16 ? ~s1.yf : s1.yf);
		s1_col = (s1_ent[10] && c_kind != K_AFF) ? ~s1.xf : s1.xf;
		s1_taddr = s1.taddr;
		s1_nt = 1'b0;
		// one adder for the tile base (the offsets are concatenations)
		case (c_kind)
			K_AFF:   s1_off = {3'd0, s1_ent[7:0], s1.yf, s1.xf};
			K_EXT16: s1_off = {3'd0, s1_num, s1_row, s1_col};
			default: s1_off = c_bpp8 ? {3'd0, s1_num, s1_row, s1_col} : {4'd0, s1_num, s1_row, s1_col[2:1]};
		endcase
		s1_sum = c_tile + s1_off;
		case (c_kind)
			K_TEXT: begin
				s1_taddr = s1_sum;
				s1_nt    = 1'b1;
			end
			K_AFF: begin
				s1_taddr = s1_sum;
				s1_nt    = !s1.oob;
			end
			K_EXT16: begin
				s1_taddr = s1_sum;
				s1_nt    = !s1.oob;
			end
			K_BMP8, K_BMPD, K_LARGE: s1_nt = !s1.oob;
			default:                 ;
		endcase
		// composite: the VRAM display pixel, likewise looked up for S3's pixel
		if (c_kind == K_COMP) begin
			t_ablk  = blk_of(SP_LCDC, j_eng, {st.dispcnt[19:18], j_line, s3.x, 1'b0});
			t_aword = s3.x[3:2];
			t_ahalf = s3.x[1:0];
		end else begin
			t_ablk  = blk_of(SP_BG, j_eng, s1_taddr & (!j_eng ? 19'h7FFFF : 19'h1FFFF));
			t_aword = s1_taddr[4:3];
			t_ahalf = s1_taddr[2:1];
		end
	end

	// ---------------------------------------------------------------- S2
	// window mask, per pixel: x2 ends the window, else x1 starts it, else the state stays. Pixels
	// reach S2 in order, so w_in starts each pass at the line's state (wNact bit 1) and takes
	// each valid pixel's result. (A prefetch pass steps it out of order; the pixel pass after it
	// starts over.)
	function automatic logic hwin(input logic s, input logic [7:0] x1, input logic [7:0] x2,
								  input logic [7:0] i);

		if (x2 == i) return 1'b0;
		return x1 == i ? 1'b1 : s;

	endfunction
	logic [1:0] w_in;  // per window: inside after the last pixel S2 passed on
	logic [1:0] w_cur;
	always_ff @(posedge clk)
		if (js == J_SETUP) w_in <= {st.w1act[1], st.w0act[1]};
		else if (p2.v && !stall) w_in <= w_cur;
	logic [ 7:0] s2_byte;
	logic [15:0] s2_hw;
	logic s2_direct;
	logic [ 8:0] s2_palh;  // palette halfword within the engine's 512
	logic [14:0] p2_eaddr;
	logic [ 1:0] s2_win;
	logic [ 5:0] s2_wmask;
	always_comb begin
		s2_byte   = s2.taddr[0] ? t_q[15:8] : t_q[7:0];  // (t_q: the halfword s2.taddr[2:1])
		s2_hw     = t_q[15:0];
		s2_ci     = (c_kind == K_TEXT && !c_bpp8) ? {4'd0, s2.hi ? s2_byte[7:4] : s2_byte[3:0]} : s2_byte;
		s2_direct = c_kind == K_BMPD;
		s2_op     = !s2.oob && (s2_direct ? s2_hw[15] : s2_ci != 8'd0);
		s2_palh   = (c_kind == K_TEXT && !c_bpp8) ? {1'b0, s2.pal, s2_ci[3:0]} : {1'b0, s2_ci};
		p2_eaddr  = {c_slot, ix_q[11:0], 1'b0};
		e_ablk    = blk_of(SP_BGEXT, j_eng, {4'd0, p2_eaddr});
		// the window hits depend only on x and the window registers, so they are taken a stage early
		// (timing)
		w_cur[0]  = hwin(w_in[0], st.win0[0], st.win0[1], p2.x);
		w_cur[1]  = hwin(w_in[1], st.win1[0], st.win1[1], p2.x);
		s2_win[0] = st.w0act[0] && w_cur[0];
		s2_win[1] = st.w1act[0] && w_cur[1];
		e_aword   = p2_eaddr[4:3];
		// window (st is constant during the job)
		if (st.dispcnt[15:13] == 3'd0) s2_wmask = 6'h3F;
		else begin
			s2_wmask = 6'(st.wincnt[2]);
			if (st.dispcnt[15] && olb_rdata[28]) s2_wmask = 6'(st.wincnt[3]);
			if (st.dispcnt[14] && s2_win[1]) s2_wmask = 6'(st.wincnt[1]);
			if (st.dispcnt[13] && s2_win[0]) s2_wmask = 6'(st.wincnt[0]);
		end
	end

	// ---------------------------------------------------------------- S3

	// ob is the OBJ entry after the X mosaic (applied left to right): loaded from the line buffer as
	// a pixel enters S3 if it latches, else it keeps the last valid pixel's.
	logic [27:0] ob;  // OBJ entry after mosaic (bit 28, the window bit, is not read here)
	logic [ 3:0] omx;
	logic        ob_ld;
	logic [ 5:0] wmask;  // (registered with ob: timing)
	// the layer's window bit and the OBJ-over-layer compare are also registered then (timing)
	logic s3_wbg, ob_gt;
	logic [ 7:0] c_bf;  // 8'd1 << c_bg
	logic [15:0] s3_col;
	logic [17:0] s3_c18;
	px_t         s3_bg;
	logic s3_bgop, s3_pre, objq;
	logic t2_ob, t2_bg;
	lbe_t s3_in, s3_e;
	// Blend targets come from word 18 in st, the line's snapshot: n_scr holds scroll data until the
	// composite pass.
	function automatic logic t2_of(input logic [7:0] f, input logic [5:0] targets);
		return f[7] ? targets[4] : f[6] ? targets[0] : |(targets & f[5:0]);
	endfunction
	always_comb begin
		// OBJ X mosaic: does the entering pixel latch? omx is taken as S3 will see it.

		ob_ld = p2.v && (st.obj_mos_w == 4'd0 || (s3.v ? omx == st.obj_mos_w : omx == 4'd0) ||
								  !olb_rdata[24] || !ob[24] || olb_rdata[26:25] < ob[26:25]);
		// BG colour
		s3_col = s3.direct ? {1'b0, s3.dcol[14:0]} :
			s3.ext ? hw_of(e_q, s3_eaddr_q[2:1]) : (s3.pal_hi ? pal_rdata[31:16] : pal_rdata[15:0]);

		if (s3.mh) s3_col = h_col;

		s3_c18 = c15to18(s3_col);
		if (c_3d) begin
			s3_bg   = {s3_l3d[21:16], s3_l3d[13:8], s3_l3d[5:0], s3_l3d[31:24] | 8'h40};
			s3_bgop = s3_l3op && s3_wbg;
		end else begin
			s3_bg   = {s3_c18, c_bf};
			s3_bgop = (s3.mh ? h_op : s3.op) && s3_wbg;
		end
		t2_ob  = t2_of(ob[23:16], st.blendcnt[13:8]);
		t2_bg  = t2_of(s3_bg.f, st.blendcnt[13:8]);
		s3_in  = s3_lb;
		objq   = st.layer_enable[4] && ob[27] && wmask[4];
		s3_pre = !s3_in.done && objq && ob_gt;
		s3_e   = s3_in;
		if (s3_pre) begin
			s3_e.sec_colour  = s3_e.top.c;
			s3_e.sec_target2 = s3_e.top_target2;
			s3_e.top         = px_t'({c15to18(ob[15:0]), ob[23:16]});
			s3_e.top_target2 = t2_ob;
			s3_e.done        = 1'b1;
		end
		if (s3_bgop) begin
			s3_e.sec_colour  = s3_e.top.c;
			s3_e.sec_target2 = s3_e.top_target2;
			s3_e.top         = s3_bg;
			s3_e.top_target2 = t2_bg;
		end
	end

	// ---------------------------------------------------------------- S4: colour effects
	// Every effect is (a*ka + b*kb + 16) >> 5 per channel. The factors are chosen from S3's pixel
	// and registered into s4, so S4 holds only the multiply (timing). The blend registers change
	// only between passes, so S3 and S4 see the same values.
	function automatic logic [5:0] ch(input logic [17:0] c, input int i);
		return c[i*6+:6];
	endfunction
	logic [7:0] f1;
	logic       t2;
	logic [5:0] ka, kb;
	logic              b63;  // brightness up: b = 63
	logic [17:0]       eff;
	logic [ 2:0][12:0] esum;
	logic [17:0]       o2d;
	always_comb begin
		f1 = s3_e.top.f;
		// Preserve the direct selects ahead of the blend-factor logic.
		t2 = s3_bgop ?
			(s3_pre ? t2_ob : s3_in.top_target2) : (s3_pre ? s3_in.top_target2 : s3_in.sec_target2);
		ka = 6'd32;
		kb = 6'd0;
		b63 = 1'b0;
		if (f1[7] && t2) begin
			if (f1[6]) begin
				ka = {f1[4:0], 1'b0};
				kb = 6'(6'd32 - {f1[4:0], 1'b0});
			end else begin
				ka = {c_eva, 1'b0};
				kb = {c_evb, 1'b0};
			end
		end else if (f1[6] && t2) begin
			ka = {1'b0, f1[4:0]} + 6'd1;
			// 32 - (alpha + 1) = 31 - alpha: the 5-bit complement, no subtractor

			kb = {1'b0, ~f1[4:0]};

		end else if (|(bldcnt[5:0] & (f1[7] ? 6'h10 : f1[6] ? 6'h01 : f1[5:0])) && wmask[5]) begin
			case (bldcnt[7:6])
				2'd1:
				if (t2) begin
					ka = {c_eva, 1'b0};
					kb = {c_evb, 1'b0};
				end
				2'd2: begin
					ka  = 6'(6'd32 - {c_evy, 1'b0});
					kb  = {c_evy, 1'b0};
					b63 = 1'b1;
				end
				2'd3:    ka = 6'(6'd32 - {c_evy, 1'b0});
				default: ;
			endcase
		end
	end
	always_comb begin
		for (int i = 0; i < 3; i++) begin
			// (for brightness up, S4's load has put 63 in every channel of sec_colour)
			esum[i]     = 13'(ch(s4.e.top.c, i) * s4.ka) + 13'(ch(s4.e.sec_colour, i) * s4.kb) + 13'd16;
			eff[i*6+:6] = esum[i][12:5] > 8'd63 ? 6'd63 : esum[i][10:5];
		end
		if (!st.enabled) o2d = j_eng ? 18'h3FFFF : 18'h0;
		else if (st.forced_blank) o2d = 18'h3FFFF;
		else o2d = eff;
	end

	// ------------------------------------------------------------ S5: display, master brightness, capture
	function automatic logic [17:0] c15to18n(input logic [15:0] c);  // VRAM/FIFO display: no bit-15 green
		return {c[14:10], 1'b0, c[9:5], 1'b0, c[4:0], 1'b0};
	endfunction
	logic [17:0] disp, mb;
	// a screen that is off (white) or has no backlight (dark) runs the brightness unit at its full
	// factor, up or down, which gives 63 or 0 whatever the pixel
	logic        white;

	wire         dark = eng_dark[j_eng];

	logic [17:0] bright_rgb;
	logic [15:0] ca, cb, cbs, cw;
	// capture source B at S4 (m_q holds the VRAM halfword, t_q the VRAM display's)
	wire  [15:0] cbs_n = capcnt[25] ? s4.fifo : c_vdisp ? t_q[15:0] : m_q[15:0];
	logic        cbnull;

	(* dont_merge *)logic [14:0] q_cb;  // source B's colour, registered for the multipliers alone
	(* dont_merge *)logic [ 4:0] q_fb;
	logic [ 4:0] q_fa;  // source A's factor, 0 when A is transparent
	(* keep *)wire  [15:0] c_cpy = capcnt[29] ? cb : ca;
	always_comb begin
		white = 1'b0;
		disp  = s5.o2d;
		if (!j_eng)
			case (st.dispcnt[17:16])
				2'd0:    white = 1'b1;
				2'd2:    disp = lcdc_map[st.dispcnt[19:18]] ? c15to18n(s5.vdisp) : 18'd0;
				2'd3:    disp = c15to18n(s5.vdisp);
				default: ;
			endcase
		else if (!st.dispcnt[16]) white = 1'b1;
	end
	// (dark goes to the unit by itself, not through mode and factor: timing)
	gpu2d_brightness_rgb u_brightness (
		.colour(disp),
		.mode  (white ? 2'd1 : mbright[15:14]),
		.dark,

		.factor({mbright[4] || white, mbright[3:0]}),
		.result(bright_rgb)
	);

	assign mb = bright_rgb;

	always_comb begin
		// capture
		ca     = s5.ca;
		// (B's null gates its factor at S4 -> S5, so both products and the rounding fit one DSP block
		// per channel; CAPCNT, the LCDC map and DISPCNT change only between jobs)
		cbnull = s5.cbn;
		cbs    = s5.cbs;
		cb     = cbnull ? 16'd0 : cbs;
		// (A's factor is registered there too)

	end

	always_comb begin
		// (a sum is at most 31 * 32 + 8 = 1000: past 31 is its bit 9 alone)
		for (int i = 0; i < 3; i++) begin
			automatic logic [10:0] sm = 11'(s5.ca[i*5+:5] * q_fa) + 11'(q_cb[i*5+:5] * q_fb) + 11'd8;

			cw[i*5+:5] = capcnt[30] ? sm[8:4] | {5{sm[9]}} : c_cpy[i*5+:5];

		end
		cw[15] = capcnt[30] ? q_fa != 5'd0 || s5.cevbg != 5'd0 : c_cpy[15];
	end


	// ---------------------------------------------------------------- sequencing
	// the RAM read of a just-written head is not ready yet: bypass it
	always_ff @(posedge clk) begin
		pf_bypv <= pf_push && (pf_n == 0 || (pf_n == 1 && pf_pop));
		pf_byp  <= t_cur;
		if (rst || (js == J_DRAIN && pipe_empty && !c_pf)) begin
			pf_wp   <= '0;
			pf_rp   <= '0;
			pf_n    <= '0;
			pf_bypv <= 1'b0;
			pfr_v   <= 1'b0;
		end else begin
			if (pf_pop) begin
				pfr_v   <= 1'b1;
				pfr_blk <= pf_head;
			end else if (pf_ack || pf_take) pfr_v <= 1'b0;
			if (pf_push) pf_wp <= pf_wp + 1'b1;
			if (pf_pop) pf_rp <= pf_rp + 1'b1;
			pf_n <= pf_nn;
		end
	end
	// Look-ahead: from the start of the job (pre) and of each layer's own pass, scan the plan order
	// on from the current layer (it depends only on state constant for the job) and read the next
	// layer's four words into n_*, one a clock when the port is free. The reads finish before the
	// plan reaches that layer: they overlap the 21-clock state copy or a pass of 256+ clocks.
	logic [ 4:0] la_k;
	logic        la_on;
	logic [ 1:0] la_bg;
	logic [ 2:0] f_n;  // reads still to issue (4..1), 0 = none
	logic        la_comp;  // no layer left: the composite pass's words 18, 19 into n_scr, n_x
	logic        f_v;  // a read was taken last clock
	logic [ 1:0] f_w;  // which word it was
	logic [15:0] la_cnt;
	logic [ 3:0] la_kind;
	logic        la_ok;
	always_comb begin
		la_cnt = st.bgcnt[la_k[1:0]];
		la_kind = kind_of(la_k[1:0], mode, bg0_3d, la_cnt);
		la_ok = !la_k[4] && la_kind[3] && st.layer_enable[la_k[1:0]] && la_cnt[1:0] == la_k[3:2] &&
			st.enabled && !st.forced_blank;
		if (la_comp) rf_raddr = f_n == 3'd2 ? 5'd18 : 5'd19;
		else
			case (3'd4 - f_n)
				3'd0:    rf_raddr = 5'd3 + {3'd0, la_bg};
				3'd1:    rf_raddr = 5'd7 + {3'd0, la_bg[0], 1'b0};
				3'd2:    rf_raddr = 5'd8 + {3'd0, la_bg[0], 1'b0};
				default: rf_raddr = 5'd11 + {4'd0, la_bg[0]};
			endcase
	end
	always_ff @(posedge clk) begin
		f_v <= 1'b0;
		if (rst) begin
			la_on <= 1'b0;
			f_n   <= 3'd0;
		end else begin
			if (pre) begin
				la_on   <= 1'b1;
				la_k    <= 5'd15;
				f_n     <= 3'd0;
				la_comp <= 1'b0;
			end else if (js == J_SETUP && !c_pf && !plan_k[4]) begin
				la_on   <= 1'b1;
				la_k    <= plan_k - 5'd1;
				f_n     <= 3'd0;
				la_comp <= 1'b0;
			end else if (la_on) begin
				if (la_ok) begin
					la_on <= 1'b0;
					la_bg <= la_k[1:0];
					f_n   <= 3'd4;
				end else if (la_k[4]) begin
					la_on   <= 1'b0;
					la_comp <= 1'b1;
					f_n     <= 3'd2;
				end else la_k <= la_k - 5'd1;
			end else if (f_n != 3'd0 && rf_free) begin
				f_n <= f_n - 3'd1;
				f_v <= 1'b1;
				f_w <= la_comp ? (f_n == 3'd2 ? 2'd0 : 2'd1) : 2'(3'd4 - f_n);
			end
			if (f_v)
				case (f_w)
					2'd0:    n_scr <= rf_rdata;
					2'd1:    n_x <= rf_rdata;
					2'd2:    n_y <= rf_rdata;
					default: n_rr <= rf_rdata;
				endcase
		end
	end

	logic issue;
	// (the first half of a split pass stays within LEAD pixels of the second)
	logic x_hold;
	always_ff @(posedge clk) x_hold <= c_split && 9'(x - p_n) >= 9'(LEAD);
	wire x_end = c_pf ? x > 9'd256 : x[8];
	assign issue = js == J_RUN && !x_end && !x_hold;
	assign busy  = js != J_IDLE;
	// the caches start a new generation only after VRAM was written
	logic [1:0] dirty;
	assign cclear = js == J_INIT && dirty[1'b0];
	wire [1:0] vw_new = vram_wr_e & ~vol;
	always_ff @(posedge clk)
		if (rst) dirty <= 2'b11;
		else
			for (int e = 0; e < 2; e++)
				if ((vram_wr || (|vw_new)) || w_big) dirty[e] <= 1'b1;
				else if (cclear) dirty[e] <= 1'b0;
	always_ff @(posedge clk)
		if (rst) begin
			vol   <= 2'b00;
			vpend <= 2'b00;
			vwr   <= 2'b00;
		end else
			for (int e = 0; e < 2; e++) begin
				if (cclear) begin
					vol[e]   <= vol[e] | vpend[e];
					vpend[e] <= vw_new[e];
				end else if (vw_new[e]) vpend[e] <= 1'b1;
				if (js == J_INIT && j_eng == 1'(e) && j_line == 8'd0) begin
					vwr[e] <= vram_wr_e[e];
					if (!cclear && !vwr[e]) vol[e] <= 1'b0;
				end else if (vram_wr_e[e]) vwr[e] <= 1'b1;
			end

	// RAM read addresses. The palette and line buffers hold theirs over a stall in the RAM block
	// (address clock enable): the address of the last clock the pipeline advanced.
	logic [7:0] l3_a_q;
	always_comb begin
		pal_raddr = (js == J_INIT) ? {j_eng, 8'd0} : {j_eng, s2_palh[8:1]};
		// the line buffer is read a stage early and registered into S3 (timing). A pass reads each x
		// once, before that pixel's own S4 write, and passes do not overlap. A stalled read is that of
		// S2's pixel.
		lb_raddr  = p1.x;
		// the OBJ line buffer is read with it (timing: S3's OBJ alpha starts at a flop). Each entry is
		// cleared at S4 by its own pixel, after this read.
		olb_raddr = {j_eng, lb_raddr};
		// the 3D pass reads the line at S1, into S3; the composite pass reads it at S3, into S5 for
		// capture source A (timing)
		l3d_raddr = stall ? l3_a_q : c_kind == K_COMP ? s3.x : p1.x;

	end

	always_ff @(posedge clk) begin
		l3_a_q <= l3d_raddr;
		done   <= 1'b0;
		if (rst) begin
			js   <= J_IDLE;
			// a split pass paints in any js: in J_IDLE the palette cache reads the scrubber's address, and the
			// first lookup would never hit
			c_split <= 1'b0;
			s1.v <= 1'b0;
			s2.v <= 1'b0;
			p1.v <= 1'b0;
			p2.v <= 1'b0;
			s3.v <= 1'b0;
			s4.v <= 1'b0;
			s5.v <= 1'b0;
			s6.v <= 1'b0;
		end else begin
			case (js)
				J_IDLE:
				if (start) begin
					js     <= J_INIT;
					j_eng  <= eng;
					j_line <= line;
				end
				J_INIT:  if (!w_on) js <= J_BACK;  // caches clear, backdrop read issued
				J_BACK: begin  // backdrop arrives
					backdrop <= c15to18(pal_rdata[15:0]);
					first    <= 1'b1;
					plan_k   <= 5'd15;
					js       <= J_PLAN;
				end
				J_PLAN: begin
					if (pk_ok) begin
						c_kind <= kind_t'(pk_kind[2:0]);
						c_bf <= 8'd1 << pk_bg;
						c_comp <= kind_t'(pk_kind[2:0]) == K_COMP;
						c_3d <= kind_t'(pk_kind[2:0]) == K_3D;
						c_pf <= kind_t'(pk_kind[2:0]) != K_3D;
						c_split <= 1'b0;
						c_mos <= pk_cnt[6] && st.bg_mos_w != 4'd0;
						c_ext <= st.dispcnt[30] && ((kind_t'(pk_kind[2:0]) == K_TEXT && pk_cnt[7]) ||
													kind_t'(pk_kind[2:0]) == K_EXT16);
						c_slot <= (kind_t'(pk_kind[2:0]) == K_TEXT && !pk_bg[1] && pk_cnt[13]) ?
							{1'b1, pk_bg[0]} : pk_bg;
						c_map <= kind_t'(pk_kind[2:0]) == K_TEXT ?
							t_map : (kind_t'(pk_kind[2:0]) == K_BMP8 || kind_t'(pk_kind[2:0]) == K_BMPD) ?
							{pk_cnt[12:8], 14'd0} : kind_t'(pk_kind[2:0]) == K_LARGE ? 19'd0 : a_map;
						c_yfine <= t_yoff[2:0];
						begin
							tx0 <= n_scr[15:0];
							rx  <= n_x[27:0];
							ry  <= n_y[27:0];
							ra  <= n_rr[15:0];
							rc  <= n_rr[31:16];
						end
						js <= J_SETUP;
					end else if (plan_k[4]) begin
						c_kind <= K_COMP;
						c_comp <= 1'b1;
						c_3d <= 1'b0;
						c_pf <= 1'b0;
						c_split <= 1'b0;
						c_dmode <= j_eng ? {1'b0, st.dispcnt[16]} : st.dispcnt[17:16];
						c_capline <= cap_hit;
						c_capf <= cap_sz != 2'd0;
						c_capB <= cap_hit && capcnt[30:29] != 2'd0 && !capcnt[25] &&
							lcdc_map[st.dispcnt[19:18]];
						c_vdisp <= !j_eng && st.dispcnt[17:16] == 2'd2 && lcdc_map[st.dispcnt[19:18]];

						c_mos <= 1'b0;
						js <= J_SETUP;
					end
					if (!pk_ok && !plan_k[4]) plan_k <= plan_k - 5'd1;
				end
				J_SETUP: begin
					x    <= 9'd0;
					p_n   <= 9'd0;
					mcnt <= 4'd0;
					omx  <= 4'd0;
					// again after a prefetch pass
					begin
						rx <= n_x[27:0];
						ry <= n_y[27:0];
					end
					js <= J_RUN;
				end
				J_RUN:   if (!f_stall && x_end) js <= J_DRAIN;
				J_DRAIN:
				if (pipe_empty) begin
					if (c_pf) begin
						c_pf    <= 1'b0;
						c_split <= c_ext;
						js      <= J_SETUP;
					end  // now the layer itself
					else if (c_kind == K_COMP) begin
						js   <= J_IDLE;
						done <= 1'b1;
					end else begin
						first  <= 1'b0;
						plan_k <= plan_k - 5'd1;
						js     <= J_PLAN;
					end
				end
				default: js <= J_IDLE;
			endcase

			if (!f_stall) begin
				// S0 -> S1
				s1.v       <= issue;
				s1.x       <= x[7:0];
				s1.oob     <= s0_oob;
				s1.xf      <= c_kind == K_TEXT ? t_xpos[2:0] : fx[10:8];
				s1.yf      <= fy[10:8];
				s1.taddr   <= s0_sum;
				s1_nm      <= s0_nm;
				s1_maddr_q <= s0_sum;
				// a prefetch pass samples one pixel in 8 (x = 0..256): one adder
				// per axis, the step scaled by 8 there
				if (issue) begin
					x  <= x + (c_pf ? 9'd8 : 9'd1);
					rx <= rx + (c_pf ? {{9{ra[15]}}, ra, 3'd0} : {{12{ra[15]}}, ra});
					ry <= ry + (c_pf ? {{9{rc[15]}}, rc, 3'd0} : {{12{rc[15]}}, rc});
				end
				// S1 -> S2
				s2.v       <= s1.v;
				s2.x       <= s1.x;
				s2.oob     <= s1.oob;
				s2.taddr   <= s1_taddr;
				s2.hi      <= s1_col[0];
				s2.pal     <= s1_ent[15:12];
				s2_nt      <= s1_nt && s1.v && !c_pf;
			end
			if (!stall) begin
				// the pixel to paint
				p1.v  <= c_split ? p_issue : issue && !c_pf;
				p1.x  <= c_split ? p_n[7:0] : x[7:0];
				p1.mh <= c_mos && mcnt != 4'd0;
				if (c_split ? p_issue : issue && !c_pf) begin
					p_n   <= p_n + 9'd1;
					mcnt <= mcnt == st.bg_mos_w ? 4'd0 : mcnt + 4'd1;
				end
				p2 <= p1;
				// S2 or the line's entries -> S3
				s3.v       <= p2.v;
				s3.x       <= p2.x;
				s3.mh      <= p2.mh;
				s3.op      <= c_split ? ix_q[12] : s2_op;
				s3.direct  <= s2_direct;
				s3.pal_hi  <= s2_palh[0];
				s3.ext     <= c_split;
				s3.dcol    <= s2_hw;
				s3_ne      <= p2.v && c_split && ix_q[12];
				s3_eaddr_q <= p2_eaddr;
				wmask      <= s2_wmask;
				// c_comp folded in, as it holds for the pass (timing)
				s3_wbg     <= !c_comp && (c_3d ? s2_wmask[0] : s2_wmask[c_bg]);
				if (ob_ld) begin
					ob    <= olb_rdata[27:0];
					ob_gt <= c_comp || olb_rdata[26:25] > c_prio;
				end
				s3_lb   <= first ? lbe_t'({backdrop, 8'h20, st.blendcnt[13], 20'd0}) : lb_q;
				s3_l3d  <= l3d_rdata;
				s3_l3op <= l3d_rdata[31:24] != 8'd0;
				// S3 -> S4
				s4.v    <= s3.v;
				s4.x    <= s3.x;
				s4_nm   <= c3_nm && s3.v && c_kind == K_COMP;
				s4_nt   <= c_vdisp && s3.v && c_kind == K_COMP;
				s4.e    <= s3_e;
				// brightness up is applied here, to sec_colour, to keep the late select off the capture path;
				// in the composite pass nothing else reads sec_colour

				if (c_comp && b63) s4.e.sec_colour <= 18'h3FFFF;

				s4.ka   <= ka;
				s4.kb   <= kb;
				s4.b63  <= b63;
				s4.fifo <= mm_rdata;
				if (s3.v && !s3.mh) begin
					h_col <= s3_col;
					h_op  <= s3.op;
				end
				if (s3.v) omx <= omx == st.obj_mos_w ? 4'd0 : omx + 4'd1;
				// S4 -> S5 (composite only)
				s5.v <= s4.v && c_kind == K_COMP;
				s5.x <= s4.x;
				s5.o2d <= o2d;
				// capture source A is chosen here, as source B is (timing)

				s5.ca <= capcnt[24] ? {l3d_rdata[31:24] != 8'd0, l3d_rdata[21:17], l3d_rdata[13:9],
									   l3d_rdata[5:1]} : {1'b1, o2d[17:13], o2d[11:7], o2d[5:1]};

				s5.vdisp <= c_dmode == 2'd3 ? s4.fifo : t_q[15:0];  // (the halfword s4.x[1:0])
				s5.cbs <= cbs_n;
				q_cb <= cbs_n[14:0];

				q_fa <= capcnt[24] && l3d_rdata[31:24] == 8'd0 ? 5'd0 :
					capcnt[4:0] > 5'd16 ? 5'd16 : capcnt[4:0];

				q_fb <= !capcnt[25] && !lcdc_map[st.dispcnt[19:18]] || !cbs_n[15] ? 5'd0 :
					capcnt[12:8] > 5'd16 ? 5'd16 : capcnt[12:8];
				s5.cbn <= !capcnt[25] && !lcdc_map[st.dispcnt[19:18]];

				s5.ceva <= capcnt[4:0] > 5'd16 ? 5'd16 : capcnt[4:0];

				// (source B's alpha gates its factor here too)

				s5.cevbg <= !capcnt[25] && !lcdc_map[st.dispcnt[19:18]] || !cbs_n[15] ? 5'd0 :
					capcnt[12:8] > 5'd16 ? 5'd16 : capcnt[12:8];

				// S5 -> S6
				s6.v <= s5.v;
				s6.x <= s5.x;
				s6.rgb <= mb;
				s6.cw <= s5.v && c_capline && !(c_capw[7] && s5.x[7]);
				s6.cdata <= cw;
			end
		end
	end


	// OBJ line buffer clear: the composite pass is its last reader
	assign olb_we = s4.v && !stall && c_kind == K_COMP;
	assign olb_waddr = {j_eng, s4.x};

	assign mm_raddr = s3.x;

	assign out_valid = s6.v && !stall;
	assign out_eng = j_eng;
	assign out_x = s6.x;
	assign out_rgb = s6.rgb;
	assign cap_we = s6.v && s6.cw && !(|fill_req[2:0]) && !pf_bp;
	// cap_we needs x < width (s6.cw), so line * width + x is a concatenation; only the offset adds
	assign cap_addr = {
		capcnt[17:16],
		2'(capcnt[19:18] + (c_capw[8] ? j_line[7:6] : {1'b0, j_line[7]})),
		c_capw[8] ? {j_line[5:0], s6.x} : {j_line[6:0], s6.x[6:0]}
	};
	assign cap_data = s6.cdata;
endmodule

// Three 10-bit digits share one gain. For brightening take the rounded-up
// distance from white; for darkening take the rounded-down original.
// dark (the backlight off) gives 0 whatever the mode, factor and colour, as mode 2 at factor 16 does. It
// clears the scale (so the product is 0 and the operand's inversion needs no dark term) and the
// inversion after the multiply (0 ^ 0 - 0 = 0)
module gpu2d_brightness_rgb (
	input  logic [17:0] colour,
	input  logic [ 1:0] mode,
	input  logic [ 4:0] factor,
	input  logic        dark,
	output logic [17:0] result
);
	wire        up0 = mode == 2'd1;
	wire        active = up0 || mode == 2'd2;

	wire        up = up0 && !dark;

	wire [ 4:0] scale = dark || (active && factor[4]) ? 5'd0 : !active ? 5'd16 : 5'd16 - factor;
	wire [17:0] input_rgb = colour ^ {18{up0}};
	wire [25:0] rgb_digits = {input_rgb[17:12], 4'd0, input_rgb[11:6], 4'd0, input_rgb[5:0]};
	(* multstyle = "dsp" *)wire [29:0] product = rgb_digits * scale;

	genvar channel;
	generate
		for (channel = 0; channel < 3; channel = channel + 1) begin : g_channel
			wire [9:0] digit = product[10*channel+:10];
			assign result[6*channel+:6] = (digit[9:4] ^ {6{up}}) - 6'(up && (|digit[3:0]));
		end
	endgenerate
endmodule
