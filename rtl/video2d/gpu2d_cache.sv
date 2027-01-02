// Block cache of the 2D engine: direct-mapped, 2^IDXW blocks of 32 bytes (4 x 64-bit words), one
// read port. The address given at t is read at t+1 (q, hit); while `hold` is high the last
// address is read again every clock, so a stalled pipeline sees a fill land. The owner turns
// `need && !hit` into a fill request, and gpu2d writes the block's four beats through the fill
// port; that may be a prefetch, so the slot's tag is invalidated on the first beat.
//
// Clearing without valid bits: each tag holds the generation it was filled in and a hit needs
// the current one. gpu2d_cgen's `clear` starts a new generation (the owner does so after VRAM
// writes). Generation 0 is never current. While the owner is idle a scrubber rewrites entries of
// older generations as generation 0, long before their number comes round again. One cgen
// serves all of a side's caches; a smaller cache takes the counter's low bits.
module gpu2d_cgen #(
	parameter int SW = 8,
	parameter int GW = 10
) (
	input  logic          clk,
	input  logic          clear,
	input  logic          idle,
	output logic [GW-1:0] gen,
	output logic [SW-1:0] scrub,
	output logic [SW-1:0] scrub_q,
	output logic          scrub_v
);
	logic [GW-1:0] g = GW'(1);  // power-up value

	assign gen = g;

	always_ff @(posedge clk) begin

		if (clear) g <= g == {GW{1'b1}} ? GW'(1) : g + GW'(1);

		if (idle) scrub <= scrub + 1'b1;
		scrub_q <= scrub;
		scrub_v <= idle;
	end

endmodule

module gpu2d_cache
	import gpu2d_pkg::*;
#(
	parameter int IDXW     = 6,
	parameter int GW       = 10,
	parameter int HASH     = 0,
	parameter int VLO      = $bits(blk_t),
	parameter bit TAG_DATA = 0,
	parameter bit HALF     = 0,
	parameter bit LGEN     = 0,
	parameter bit ROWS     = 0,
	parameter int RLO      = 2
) (
	input  logic                                    clk,
	input  logic                                    idle,     // owner idle: scrub
	input  logic                              [1:0] rows,     // ROWS: 0, or a turned layer with 2^(rows + RLO) blocks a row, 16 at most
	input  logic                           [GW-1:0] gen,      // gpu2d_cgen
	input  logic                           [GW-1:0] lgen,     // LCDC blocks' generation
	input  logic                              [1:0] lvol,     // engines with job-local BG
	input  logic                                    inv_v,    // drop inv_blk's slot
	input  blk_t                                    inv_blk,
	input  logic [(TAG_DATA ? IDXW + 2 : IDXW)-1:0] scrub,
	input  logic [(TAG_DATA ? IDXW + 2 : IDXW)-1:0] scrub_q,
	input  logic                                    scrub_v,
	input  logic                                    hold,
	input  blk_t                                    a_blk,    // address for the next read (when !hold)
	input  logic                              [1:0] a_word,
	input  logic                              [1:0] a_half,   // HALF: which halfword of the word
	output logic                             [63:0] q,
	output logic                                    hit,
	output blk_t                                    cur_blk,  // block of the latched address (fill request)
	input  logic                                    fill_we,
	input  blk_t                                    fill_blk,
	input  logic                              [1:0] fill_beat,
	input  logic                                    fill_first,  // first beat of the fill
	input  logic                                    fill_last,
	input  logic                             [63:0] fill_data
);
	localparam bit SEP_ENG = VLO <= 14;
	localparam int TW = VLO - IDXW + (SEP_ENG ? 1 : 0) + (ROWS ? 6 : 0);
	function automatic logic [TW-1:0] tag_of(input blk_t b, input logic [1:0] r);
		if (SEP_ENG) return TW'({b[14], b[VLO-1:IDXW]});
		if (ROWS) return TW'({r, r != 2'd0 ? b[3:0] : 4'd0, b[VLO-1:IDXW]});
		return TW'(b[VLO-1:IDXW]);
	endfunction

	localparam int GX = GW + (LGEN ? 1 : 0);
	function automatic logic [GX-1:0] gsel(input blk_t b);
		if (LGEN && (b[17:15] == SP_LCDC || (b[17:15] == SP_BG && lvol[b[14]]))) return GX'({1'b1, lgen});
		return GX'(gen);
	endfunction
	blk_t q_blk;

	always_ff @(posedge clk)
		if (!hold) begin
			q_blk <= a_blk;
		end
	// The RAMs hold a stalled lookup's address themselves (the M10K's address clock enable). The
	// scrubber's index goes in only while idle, and hold is never high then or on the clock after.
	wire [IDXW-1:0] a_idx = idx_of(a_blk, rows);

	wire            c_ast = hold;

	// The index folds higher block-address bits in: BG map bases are 2 KB apart and char bases 16 KB,
	// so with the low bits alone the layers evict each other every line. The tag keeps all the upper
	// bits that vary (VLO), so a block is still identified exactly. HASH picks the index, with c0,
	// c1 the IDXW-bit fields of the block address from the bottom:
	//   0: c0 ^ c1 (OBJ ext-palette cache)
	//   1: (IDXW 6, BG map cache) layers and engines meet only in different rows, which one line doesn't
	//      need together. The 32 rows a line crosses in a turned map, 4 or 8 blocks apart, keep their own slots
	//   2: OBJ tiles. A row of a 64-wide OBJ takes eight blocks. Fold b[10:8] above those three
	//      bits so that OBJs 8 KiB apart keep their rows (The Legend of Kage 2).
	//   3: (IDXW EXTW, BG ext-palette cache) a block is one 16-colour group: ext_slot
	// A line of a turned bitmap crosses up to 256 of its rows, one of a turned map that is shrunk up to 64, and needs one or
	// two blocks of each, mostly those of the line before. With `rows` a slot is a row, so they don't evict each other. The tag then has the block's place in the
	// row, and `rows` itself.
	//   4: (IDXW 8, BG texel cache) each bit is one of b[7:0] ^ some of b[14], b[11:8], so the tag
	//      still identifies the block; tiles a power of two apart do not meet on one slot, nor do the
	//      rows of a turned map 128 bytes wide, blocks 4 apart (b[8] is in three bits for that)
	function automatic logic [IDXW-1:0] idx_of(input blk_t b, input logic [1:0] r);
		logic [3*IDXW-1:0] w;
		logic [IDXW-1:0] c0, c1;
		w  = (3 * IDXW)'(b);
		c0 = w[IDXW-1:0];
		c1 = w[2*IDXW-1:IDXW];
		if (ROWS && r == 2'd1) return b[1+RLO+:IDXW];
		if (ROWS && r == 2'd2) return b[2+RLO+:IDXW];
		if (ROWS && r == 2'd3) return b[3+RLO+:IDXW];
		if (HASH == 1 && IDXW == 6)
			return c0 ^ IDXW'({b[12] ^ b[10] ^ b[8] ^ b[6], b[11] ^ b[9] ^ b[7], b[14] ^ b[9] ^ b[8], b[13] ^ b[7], b[6], b[14]});
		if (HASH == 2 && IDXW == 8) return c0 ^ IDXW'({b[15:14], b[10:8], b[13:11]});
		if (HASH == 3) return IDXW'(ext_slot(b));
		if (HASH == 4)
			return IDXW'({
				b[14] ^ b[7],
				b[9] ^ b[6],
				b[8] ^ b[5],
				b[14] ^ b[4],
				b[11] ^ b[3],
				b[8] ^ b[2],
				b[9] ^ b[1],
				b[10] ^ b[8] ^ b[0]
			});
		return c0 ^ c1;
	endfunction
	// `rows` may change while a block lands. All of it goes where its first beat went
	logic [1:0] f_rows_q;
	wire  [1:0] f_rows = fill_first ? rows : f_rows_q;
	always_ff @(posedge clk) if (fill_we) f_rows_q <= f_rows;
	logic [IDXW-1:0] fidx;
	assign fidx = idx_of(fill_blk, f_rows);

	logic [GX+TW-1:0] tag_q;
	logic [     63:0] q_c;  // the data RAM's word
	// the entry's generation against the current one, shared by the hit and the scrubber; an LGEN
	// block's {1, lgen} has its own compare
	wire  [   GX-1:0] tq_gen = tag_q[GX+TW-1:TW];
	wire              g_cur = tq_gen == GX'(gen);
	wire              g_lcl = LGEN && tq_gen == GX'({1'b1, lgen});

	wire              g_old = !g_cur;

	generate
		if (TAG_DATA) begin : g_td
			logic [79:0] d_q, d_wd;
			logic d_we, s_we;
			logic [IDXW+1:0] d_wa;
			assign tag_q = d_q[64+:GX+TW];
			// the scrub read of the last clock: clear that word's copy if it is
			// of an older generation (with whatever data: the word then misses)
			assign s_we  = !fill_we && scrub_v && g_old && tag_q[GX+TW-1:TW] != '0;
			assign d_we  = fill_we || s_we;
			assign d_wa  = fill_we ? {fidx, fill_beat} : scrub_q;
			assign d_wd  = {16'(fill_we ? {gsel(fill_blk), tag_of(fill_blk, f_rows)} : '0), fill_data};
			gpu2d_ram_as #(
				.W (80),
				.AW(IDXW + 2)
			) u_data (
				.clk,
				.we    (d_we),
				.waddr (d_wa),
				.wdata (d_wd),
				.astall(c_ast),
				.raddr (idle ? scrub : {a_idx, a_word}),
				.rdata (d_q)
			);
			assign q_c = d_q[63:0];
		end else begin : g_tt
			if (1) begin : g_h
				// lane 0: bytes 0, 2, 4, 6 of the word; lane 1: bytes 1, 3, 5, 7
				logic [7:0] q0, q1;
				// (both lanes stall on the same net, so their blocks stay merged)
				gpu2d_ram_w32r8 #(
					.AW(IDXW + 2)
				) u_d0 (
					.clk,
					.we    (fill_we),
					.waddr ({fidx, fill_beat}),
					.wdata ({fill_data[55:48], fill_data[39:32], fill_data[23:16], fill_data[7:0]}),
					.astall(c_ast),
					.raddr ({a_idx, a_word, a_half}),
					.rdata (q0)
				);
				gpu2d_ram_w32r8 #(
					.AW(IDXW + 2)
				) u_d1 (
					.clk,
					.we    (fill_we),
					.waddr ({fidx, fill_beat}),
					.wdata ({fill_data[63:56], fill_data[47:40], fill_data[31:24], fill_data[15:8]}),
					.astall(c_ast),
					.raddr ({a_idx, a_word, a_half}),
					.rdata (q1)
				);
				assign q_c = {48'd0, q1, q0};
			end

			logic             tag_we;
			logic [ IDXW-1:0] tag_wa;
			logic [GX+TW-1:0] tag_wd;
			always_comb begin
				tag_we = fill_we && (fill_last || fill_first);
				tag_wa = fidx;
				tag_wd = fill_last ? {gsel(fill_blk), tag_of(fill_blk, f_rows)} : '0;
				if (!tag_we && inv_v) begin
					tag_we = 1'b1;
					tag_wa = idx_of(inv_blk, rows);
					tag_wd = '0;
				end  // the scrub read of the last clock: retire it if it is an older generation
				else if (!tag_we && scrub_v && g_old && tag_q[GX+TW-1:TW] != '0) begin
					tag_we = 1'b1;
					tag_wa = scrub_q;
					tag_wd = '0;
				end
			end

			gpu2d_ram_as #(
				.W (GX + TW),
				.AW(IDXW)
			) u_tag (
				.clk,
				.we    (tag_we),
				.waddr (tag_wa),
				.wdata (tag_wd),
				.astall(c_ast),
				.raddr (idle ? scrub[IDXW-1:0] : a_idx),
				.rdata (tag_q)
			);

		end
	endgenerate

	assign q = q_c;

	// gsel(q_blk) as a choice between the two compares
	wire q_lsel = LGEN && (q_blk[17:15] == SP_LCDC || (q_blk[17:15] == SP_BG && lvol[q_blk[14]]));
	assign hit     = ((q_lsel ? g_lcl : g_cur) && tag_q[TW-1:0] == tag_of(q_blk, rows));
	assign cur_blk = q_blk;

endmodule

// gpu2d_wrange: the range of blocks (space SP) written by CPU or DMA since the owner's last job
// start. At the next start (take) it is swept, one block a clock while no fill writes a tag (ok),
// invalidating sw_blk's index. A range of SWMAX blocks or more is `big`: the owner clears its
// caches instead. `mine` is tied 0 below, so no range is ever recorded and sw_on stays low.
module gpu2d_wrange
	import gpu2d_pkg::*;
#(
	parameter logic [2:0] SP    = SP_BG,
	parameter int         SWMAX = 64
) (
	input  logic  clk,
	input  logic  rst,
	input  blk_t  vw_blk,
	input  logic  take,
	input  logic  ok,
	output logic  big,
	output logic  sw_on,
	output blk_t  sw_blk
);

	localparam int NE = 1;
	logic [NE-1:0] w_any;
	logic [14:0] w_lo[NE], w_hi[NE], n_lo[NE], n_hi[NE];
	logic [14:0] sw_cur, sw_end;

	wire        mine = 1'b0;
	wire [14:0] b = vw_blk[14:0];

	logic [NE-1:0] mine_e, big_e;
	always_comb
		for (int e = 0; e < NE; e++) begin
			mine_e[e] = mine;
			n_lo[e]   = w_lo[e];
			n_hi[e]   = w_hi[e];
			if (mine_e[e]) begin
				if (!w_any[e] || b < w_lo[e]) n_lo[e] = b;
				if (!w_any[e] || b > w_hi[e]) n_hi[e] = b;
			end
			big_e[e] = mine_e[e] && (n_hi[e] - n_lo[e]) >= 15'(SWMAX);
		end
	assign big    = |big_e;
	assign sw_blk = {SP, sw_cur};
	wire [NE-1:0] has = w_any | mine_e;
	always_ff @(posedge clk) begin
		if (rst) begin
			w_any <= '0;
			sw_on <= 1'b0;
		end else begin
			if (sw_on && ok) begin
				sw_cur <= sw_cur + 15'd1;
				if (sw_cur == sw_end) begin
					sw_on <= 1'b0;
				end
			end
			if (take) begin
				w_any <= '0;
				if (big) sw_on <= 1'b0;
				else begin
					sw_on  <= has[NE-1];
					sw_cur <= n_lo[NE-1];
					sw_end <= n_hi[NE-1];
				end
			end else if (big) w_any <= '0;
			else
				for (int e = 0; e < NE; e++)
				if (mine_e[e]) begin
					w_any[e] <= 1'b1;
					w_lo[e]  <= n_lo[e];
					w_hi[e]  <= n_hi[e];
				end
		end
	end
endmodule
