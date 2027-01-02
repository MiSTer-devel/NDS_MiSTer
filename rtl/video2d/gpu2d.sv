// The DS 2D engine: one engine at double rate that serves engines A and B line by line. The BG
// side (gpu2d_bg) renders a line of one engine while the OBJ side (gpu2d_obj) prepares the next
// line's OBJs; nds_disp schedules them. At 67.03 MHz an engine-line has 2,130 clocks.
// Held here: both engines' line state, palette RAM (a copy per side), OAM, the two OBJ line
// buffers (one per line parity) and the arbiter that serves the five caches' 32-byte fills from
// one VRAM block port: vr_req until vr_ack, then four 64-bit beats, blocks in request order.
//
// State port word map (per engine, st_addr 0..19; 20..21 are global):
//   0 DISPCNT           1 BG1CNT:BG0CNT     2 BG3CNT:BG2CNT
//   3..6 BGnVOFS:BGnHOFS (n = 0..3)
//   7 BG2 X ref (internal)  8 BG2 Y ref  9 BG3 X ref  10 BG3 Y ref
//   11 BG2 C:A          12 BG3 C:A
//   13 Win0 {y2,y1,x2,x1}   14 Win1     15 WINCNT {objwin,out,in1,in0}
//   16 misc: [0] enabled [1] forced blank [2] OBJ enable [7:3] layer enable
//      [9:8] window 0 state [11:10] window 1 state [15:12] BG mosaic W [19:16] OBJ mosaic W
//   17 [8:0] BG mosaic line, [23:16] OBJ mosaic line
//   18 BLDALPHA:BLDCNT as written ([13:0] BLDCNT, [20:16] EVA, [28:24] EVB)
//   19 [4:0] EVY as written, [31:16] MASTER_BRIGHT
//      (EVA, EVB and EVY are clamped to 16 here)
//   20 DISPCAPCNT       21 [3:0] VRAM A-D mapped to LCDC, [4] capture enabled this frame
module gpu2d
	import gpu2d_pkg::*;
#(
	parameter bit PF_OBJ_FIRST = 1'b0
) (
	input  logic  clk,
	input  logic  rst,
	// a CPU/DMA VRAM write (w_v) or VRAMCNT change (w_chg), for gpu2d_wdec: written by the ARM7; its view
	// (address bits 23:21: 0 A BG, 1 B BG, 2 A OBJ, 3 B OBJ, 4-7 LCDC); in VBlank
	input  logic        w_v,
	input  logic        w_arm7,
	input  logic [ 2:0] w_view,
	input  logic        w_vbl,
	input  logic        w_chg,
	// the block of a CPU/DMA write through a BG/OBJ view
	input  blk_t  vw_blk,
	// state words, see the map above
	input  logic        st_we,
	input  logic        st_eng,
	input  logic [ 4:0] st_addr,
	input  logic [31:0] st_data,
	// palette (2 KB) and OAM (2 KB) writes by the CPU, 32-bit word address
	input  logic        pal_we,
	input  logic [ 8:0] pal_waddr,
	input  logic [31:0] pal_wdata,
	input  logic [ 3:0] pal_be,
	output logic [31:0] pal_cq,   // CPU palette read: word pal_waddr, the clock after
	input  logic        oam_cre,  // a CPU OAM read of word oam_cra, held until oam_cgnt
	input  logic [ 8:0] oam_cra,
	output logic        oam_cgnt,
	output logic [31:0] oam_cq,   // the granted word, the clock after oam_cgnt
	input  logic        oam_we,
	input  logic [ 8:0] oam_waddr,
	input  logic [31:0] oam_wdata,
	input  logic [ 3:0] oam_be,
	input  logic        oam_go,   // pulse: a line begins, copy OAM for the OBJs of the next one
	input  logic        oam_odd,  // that is an odd line; stands during the copy
	// jobs
	input  logic        bg_start,
	input  logic        bg_eng,
	input  logic [ 7:0] bg_line,
	input  logic        bg_slot,
	output logic        bg_busy,
	output logic        bg_done,
	input  logic        obj_start,
	input  logic        obj_eng,
	input  logic [ 7:0] obj_line,
	input  logic        obj_slot,
	output logic        obj_busy,
	// external VRAM: 32-byte block reads, data in four 64-bit beats
	output logic        vr_req,
	output blk_t        vr_blk,
	output logic [ 1:0] vr_word,  // the block's first 64-bit word (always 0)
	input  logic        vr_ack,
	input  logic        vr_rvalid,
	input  logic [63:0] vr_rdata,
	// capture writes
	output logic        cap_we,
	output logic [17:0] cap_addr,
	output logic [15:0] cap_data,
	input  logic        cap_ready,
	// 3D line, read data the next clock
	output logic [ 7:0] l3d_raddr,
	input  logic [31:0] l3d_rdata,
	// main memory display line, read data at once
	output logic [ 7:0] mm_raddr,
	input  logic [15:0] mm_rdata,
	// pixels
	output logic        out_valid,
	output logic        out_eng,
	output logic [ 7:0] out_x,
	input  logic [ 1:0] eng_dark,  // engine {B, A}'s screen has its backlight off
	output logic [17:0] out_rgb,
	output logic        stat_bg_stall,
	output logic        stat_obj_stall
);

	// ---------------------------------------------------------------- state
	// Both engines' state words live in a register file (an M10K). A BG job first copies words of
	// its engine into the working copy wst (21 clocks), so state written during a line applies from
	// the next. Words 3..12 are not copied: the BG side reads them from the file itself, once the
	// copy has freed the port. The file is written only between jobs. The OBJ side needs only
	// DISPCNT, the enables and the OBJ mosaic line, kept in flip-flops per engine.
	logic [31:0]       capcnt;
	logic              cap_en;
	logic [ 3:0]       lcdc_map;
	logic [ 1:0][31:0] o_dispcnt;
	logic [1:0] o_en, o_oen;
	logic [1:0][7:0] o_mosl;

	always_ff @(posedge clk) begin
		if (st_we) begin
			if (st_addr == 5'd20) capcnt <= st_data;
			if (st_addr == 5'd21) begin
				lcdc_map <= st_data[3:0];
				cap_en   <= st_data[4];
			end
			if (st_addr == 5'd0) o_dispcnt[st_eng] <= st_data;
			if (st_addr == 5'd16) begin
				o_en[st_eng]  <= st_data[0];
				o_oen[st_eng] <= st_data[2];
			end
			if (st_addr == 5'd17) o_mosl[st_eng] <= st_data[23:16];
		end
	end

	function automatic logic [4:0] ev16(input logic [4:0] v);
		return v > 5'd16 ? 5'd16 : v;
	endfunction
	function automatic eng_state_t apply_word(input eng_state_t s, input logic [4:0] a, input logic [31:0] d);
		eng_state_t r;
		r = s;
		case (a)
			5'd0:    r.dispcnt = d;
			5'd1: begin
				r.bgcnt[0] = d[15:0];
				r.bgcnt[1] = d[31:16];
			end
			5'd2: begin
				r.bgcnt[2] = d[15:0];
				r.bgcnt[3] = d[31:16];
			end
			5'd3: begin
				r.bgxpos[0] = d[15:0];
				r.bgypos[0] = d[31:16];
			end
			5'd4: begin
				r.bgxpos[1] = d[15:0];
				r.bgypos[1] = d[31:16];
			end
			5'd5: begin
				r.bgxpos[2] = d[15:0];
				r.bgypos[2] = d[31:16];
			end
			5'd6: begin
				r.bgxpos[3] = d[15:0];
				r.bgypos[3] = d[31:16];
			end
			5'd7:    r.xref[0] = d;
			5'd8:    r.yref[0] = d;
			5'd9:    r.xref[1] = d;
			5'd10:   r.yref[1] = d;
			5'd11: begin
				r.rota[0] = d[15:0];
				r.rotc[0] = d[31:16];
			end
			5'd12: begin
				r.rota[1] = d[15:0];
				r.rotc[1] = d[31:16];
			end
			5'd13:   r.win0 = d;
			5'd14:   r.win1 = d;
			5'd15:   r.wincnt = d;
			5'd16: begin
				r.enabled      = d[0];
				r.forced_blank = d[1];
				r.obj_enable   = d[2];
				r.layer_enable = d[7:3];
				r.w0act        = d[9:8];
				r.w1act        = d[11:10];
				r.bg_mos_w     = d[15:12];
				r.obj_mos_w    = d[19:16];
			end
			5'd17: begin
				r.bg_mos_line  = d[8:0];
				r.obj_mos_line = d[23:16];
			end
			5'd18: begin
				r.blendcnt = d[13:0];
				r.eva      = ev16(d[20:16]);
				r.evb      = ev16(d[28:24]);
			end
			5'd19: begin
				r.evy     = ev16(d[4:0]);
				r.mbright = d[31:16];
			end
			default: ;
		endcase
		return r;
	endfunction

	logic [ 5:0] rf_ra;
	logic [31:0] rf_q;
	// (an M10K: written only while the engine is idle)
	gpu2d_m10k u_rf (
		.clk,
		.we   (st_we && st_addr < 5'd20),
		.waddr({st_eng, st_addr}),
		.wdata(st_data),
		.raddr(rf_ra),
		.rdata(rf_q)
	);

	eng_state_t wst;  // the BG job's working copy
	logic ld, ld_q, ld_go;
	logic [4:0] ld_k, ld_kq;
	logic ld_eng, ld_slot;
	logic [7:0] ld_line;
	logic [4:0] b_rf_ra;
	logic b_rf_free, b_pre;
	// copy order: words 0, 1, 2, 16 (what the BG side's look-ahead needs), then 13..15, 17..19;
	// slots 10..19 read nothing
	function automatic logic [4:0] lword(input logic [4:0] k);
		;
		if (k <= 5'd2) return k;
		if (k == 5'd3) return 5'd16;
		if (k <= 5'd6) return k + 5'd9;
		return k + 5'd10;
	endfunction
	wire ld_rd = ld_k < 5'd10;
	assign b_rf_free = !(ld && ld_rd);
	assign rf_ra     = {ld_eng, b_rf_free ? b_rf_ra : lword(ld_k)};
	always_ff @(posedge clk) begin
		ld_go <= 1'b0;
		ld_q  <= ld;
		ld_kq <= ld_k;
		if (ld_q && (ld_kq < 5'd10)) wst <= apply_word(wst, lword(ld_kq), rf_q);
		b_pre <= ld_q && ld_kq == 5'd3;
		if (rst) ld <= 1'b0;
		else if (bg_start) begin
			ld      <= 1'b1;
			ld_k    <= 5'd0;
			ld_eng  <= bg_eng;
			ld_slot <= bg_slot;
			ld_line <= bg_line;
		end else if (ld) begin
			if (ld_k == 5'd19) ld <= 1'b0;
			else ld_k <= ld_k + 5'd1;
		end
		// the last word lands the clock after it is read
		if (ld_q && ld_kq == 5'd19) ld_go <= 1'b1;
	end

	// ---------------------------------------------------------------- jobs
	logic obj_eng_q, bg_slot_q, obj_slot_q;
	always_ff @(posedge clk) begin
		if (bg_start) begin
			bg_slot_q <= bg_slot;
		end
		if (obj_start) begin
			obj_eng_q  <= obj_eng;
			obj_slot_q <= obj_slot;
		end
	end
	logic obj_e;
	assign obj_e = obj_start ? obj_eng : obj_eng_q;
	// the BG and OBJ sides' stalls, on their RAMs' address clock enables: [0] the palette copy,
	// [1] the line buffers
	logic [1:0] bg_astall, obj_astall;

	assign bg_astall  = {2{stat_bg_stall}};
	assign obj_astall = {2{stat_obj_stall}};

	// palette RAM: copy 0 serves the BG side, copy 1 the OBJ side
	logic [8:0] bpal_ra, opal_ra;
	logic [31:0] bpal_q, opal_q;
	// (copy 0 is true dual port: the CPU's palette reads come from its write port)
	nds_tdp_ram u_pal0 (
		.clk,
		.a_addr  (pal_waddr),
		.a_we    (pal_we ? pal_be : 4'd0),
		.a_d     (pal_wdata),
		.a_q     (pal_cq),
		.b_addr  (bpal_ra),
		.b_astall(bg_astall[0]),
		.b_we    (4'd0),
		.b_d     (32'd0),
		.b_q     (bpal_q)
	);
	gpu2d_ram_be_as #(
		.AW(9)
	) u_pal1 (
		.clk,
		.we    (pal_we),
		.be    (pal_be),
		.waddr (pal_waddr),
		.wdata (pal_wdata),
		.astall(obj_astall[0]),
		.raddr (opal_ra),
		.rdata (opal_q)
	);

	// OAM as 256 x 64: entry n of engine e is word {e, n}
	// A DS reads the entries for line n+1 from the start of line n on, two cycles each. Our OBJ engine
	// draws that line later, so it works from a copy made at the DS's time, one for odd and one for even
	// lines. Games that change OAM halfway down the screen (Contra 4) lost rows of OBJs without it:
	//
	//   line      | n                            | n+1
	//   copy      | entries for n+1              | for n+2
	//   engine    |                      draws n+1 ......... | draws n+2
	logic [7:0] oam_ra, o_oam_ra;
	logic [63:0] oam_q, oam_lq;
	logic [8:0] oc_n;  // clocks since the copy's start: {entry, 0, engine}, the others are the CPU's
	logic       oc_on, oc_we;
	logic [7:0] oc_wa;
	wire        oc_rd = oc_on && !oc_n[1];
	always_ff @(posedge clk) begin
		if (oam_go) {oc_on, oc_n} <= {1'b1, 9'd0};
		else if (oc_on) {oc_on, oc_n} <= {oc_n != 9'h1FF, oc_n + 9'd1};
		oc_we <= oc_rd;
		oc_wa <= {oc_n[0], oc_n[8:2]};
		if (rst) oc_on <= 1'b0;
	end
	nds_sdp_ram u_oam_copy_lo (
		.clk,
		.we   ({4{oc_we}}),
		.waddr({oam_odd, oc_wa}),
		.wdata(oam_lq[31:0]),
		.raddr({obj_slot_q, o_oam_ra}),
		.rdata(oam_q[31:0])
	);
	nds_sdp_ram u_oam_copy_hi (
		.clk,
		.we   ({4{oc_we}}),
		.waddr({oam_odd, oc_wa}),
		.wdata(oam_lq[63:32]),
		.raddr({obj_slot_q, o_oam_ra}),
		.rdata(oam_q[63:32])
	);
	logic        oam_ch;
	assign oam_cgnt = oam_cre && !oc_rd;
	assign oam_ra   = oc_rd ? {oc_n[0], oc_n[8:2]} : oam_cra[8:1];
	always_ff @(posedge clk) oam_ch <= oam_cra[0];
	assign oam_cq = oam_ch ? oam_lq[63:32] : oam_lq[31:0];
	gpu2d_ram_be_as #(
		.AW(8)
	) u_oam_lo (
		.clk,
		.we    (oam_we && !oam_waddr[0]),
		.be    (oam_be),
		.waddr (oam_waddr[8:1]),
		.wdata (oam_wdata),
		.astall(1'b0),
		.raddr (oam_ra),
		.rdata (oam_lq[31:0])
	);
	gpu2d_ram_be_as #(
		.AW(8)
	) u_oam_hi (
		.clk,
		.we    (oam_we && oam_waddr[0]),
		.be    (oam_be),
		.waddr (oam_waddr[8:1]),
		.wdata (oam_wdata),
		.astall(1'b0),
		.raddr (oam_ra),
		.rdata (oam_lq[63:32])
	);

	// OBJ line buffers, one per line parity; the BG side owns the one it reads
	logic [8:0] b_olb_ra, o_olb_ra, b_olb_wa, o_olb_wa;
	logic b_olb_we, o_olb_we;
	logic [28:0] o_olb_wd;
	logic [28:0] olb_q    [2];
	logic [8:0] olb_ra[2], olb_wa[2];
	logic        olb_we                            [2];
	logic [28:0] olb_wd                            [2];
	// The BG side's clear of an entry (and the OBJ side's O_CLR) zeroes bits 28:24: window, opaque,
	// priority and mosaic (the OBJ X mosaic reads the last two of any entry). Flags and colour are
	// read only under the opaque bit, so the OBJ side's data goes in there without a mux.

	wire  [28:0] b_olb_wd = {5'd0, o_olb_wd[23:0]};

	always_comb begin
		for (int p = 0; p < 2; p++) begin
			if (bg_busy && bg_slot_q == 1'(p)) begin

				olb_ra[p] = b_olb_ra;
				olb_we[p] = b_olb_we;
				olb_wa[p] = b_olb_wa;
				olb_wd[p] = b_olb_wd;

			end else begin
				olb_ra[p] = o_olb_ra;
				olb_we[p] = o_olb_we && obj_slot_q == 1'(p);
				olb_wa[p] = o_olb_wa;
				olb_wd[p] = o_olb_wd;
			end
		end
	end
	// each line buffer holds its read address over its owner's stall; the owner does not change
	// under a stall
	logic olb_st[2];
	always_comb
		for (int p = 0; p < 2; p++)

			olb_st[p] = (bg_busy && bg_slot_q == 1'(p)) ? bg_astall[1] : obj_astall[1];

	// An OBJ entry is 29 bits in two 512 x 20 blocks, so the upper block's top lane is free. The BG
	// side keeps 7 bits of its own line buffer there, in the slot it owns, sharing the OBJ entry's
	// addresses: it writes them in paint passes, and the OBJ entry only in the composite pass (the
	// clear). Leftovers in the lane are never read: a job's first pass writes every x and reads none.
	localparam int OLW = 20;
	logic [OLW-1:0] olr_q    [2];
	logic           b_lbx_we;
	logic [6:0] b_lbx_wd, lbx_q[2];
	gpu2d_ram_as #(
		.W (OLW),
		.AW(9)
	) u_olb0 (
		.clk,
		.we    (olb_we[0]),
		.waddr (olb_wa[0]),
		.wdata (olb_wd[0][OLW-1:0]),
		.astall(olb_st[0]),
		.raddr (olb_ra[0]),
		.rdata (olr_q[0])
	);
	gpu2d_ram_as #(
		.W (OLW),
		.AW(9)
	) u_olb1 (
		.clk,
		.we    (olb_we[1]),
		.waddr (olb_wa[1]),
		.wdata (olb_wd[1][OLW-1:0]),
		.astall(olb_st[1]),
		.raddr (olb_ra[1]),
		.rdata (olr_q[1])
	);
	generate
		if (1) begin : g_lbx
			genvar p;
			for (p = 0; p < 2; p++) begin : g_s
				logic [19:0] x_q;

				wire         x_we = bg_busy && bg_slot_q == 1'(p) && b_lbx_we;

				wire  [ 1:0] x_be = {1'b1, olb_we[p]};

				gpu2d_ram_l10_as u_olx (
					.clk,
					.we    (olb_we[p] || x_we),
					.be    (x_be),
					.waddr (olb_wa[p]),
					.wdata ({3'd0, b_lbx_wd, 1'b0, olb_wd[p][28:20]}),
					.astall(olb_st[p]),
					.raddr (olb_ra[p]),
					.rdata (x_q)
				);
				assign olb_q[p] = {x_q[8:0], olr_q[p]};
				assign lbx_q[p] = x_q[16:10];
			end
		end
	endgenerate

	// ---------------------------------------------------------------- fill arbiter
	// Requesters: 0..2 BG map/texel/ext-palette misses, 3..4 OBJ texel/ext-palette misses, 5 BG
	// texel prefetch, 6 OBJ texel prefetch, 7 BG ext-palette prefetch (they fill the misses' caches). Up
	// to NQ blocks are in flight, answered in order, so a list in order says which cache each arriving
	// block is for. A request for a block already in flight to the same cache, or landed in the last two
	// clocks (its tag is not readable yet), is not issued again: a miss waits for it, a prefetch is
	// dropped.
	logic [4:0] b_req;
	blk_t [4:0] b_blk;
	logic       b_rows;

	logic b_pf_ack, b_pp_ack, o_pf_ack;
	logic [2:0] o_req;
	blk_t [2:0] o_blk;

	// Miss requests are registered here (timing: tag RAM to vr_req), so a miss is issued a clock
	// late; the two-clock window after a block lands covers the delayed request. The prefetch queue
	// head (requester 5) comes from a RAM and stays direct: a delayed copy would ask again for the
	// head just issued. The block needs no copy: a miss stalls its side in the clock it shows, so
	// the cache's latched block is unchanged when the registered request is seen.
	logic [4:0] mreq;
	blk_t [4:0] mblk;
	always_ff @(posedge clk) mreq <= rst ? 5'd0 : {o_req[1:0], b_req[2:0]};
	assign mblk = {o_blk[1:0], b_blk[2:0]};
	logic [7:0] reqs;
	blk_t [7:0] rblk;
	assign reqs = {b_req[4], o_req[2], b_req[3], mreq};
	assign rblk = {b_blk[4], o_blk[2], b_blk[3], mblk};

	// in flight: entry 0 is the block whose beats come next; q_r is the requester, which also names
	// the cache
	localparam int NQ = 4;
	logic [NQ-1:0]      q_v;
	logic [NQ-1:0][2:0] q_r;
	blk_t [NQ-1:0]      q_blk;
	logic [1:0]      fbeat;  // the beat's 64-bit word in the block
	logic [1:0]      fk;  // beats of the head block received

	logic            rec_v;
	logic [1:0]      rec_n;
	logic [2:0]      rec_r;
	blk_t            rec_blk;
	logic [NQ-1:0][2:0] q_t;
	function automatic logic [2:0] tgt(input logic [2:0] r);
		return r == 3'd5 ? 3'd1 : r == 3'd6 ? 3'd3 : r == 3'd7 ? 3'd2 : r;
	endfunction
	always_comb for (int i = 0; i < NQ; i++) q_t[i] = tgt(q_r[i]);
	logic [2:0] rec_t;
	assign rec_t = tgt(rec_r);

	// The chosen request waits in an issue register (out_*) that drives vr_req/vr_blk until vr_ack,
	// so the pick never reaches the port or the in-flight list combinationally (timing).
	logic       out_v;
	logic [2:0] out_r;
	blk_t       out_blk;

	logic [2:0] out_t;
	assign out_t = tgt(out_r);

	// A miss requester has at most one fill outstanding: it waits while its own fill is waiting to
	// issue, in flight or just landed. A texel miss also waits for a prefetch of its block, and a
	// prefetch of a block already on its way is dropped. The duplicate checks compare only the low
	// DUPW bits: they only steer timing, so a false match costs a later fill, never a wrong pixel.
	localparam int DUPW = 8;
	function automatic logic dk(input blk_t a, input blk_t b);
		return a[DUPW-1:0] == b[DUPW-1:0];
	endfunction
	logic [7:0] mine, elig;
	logic tex_dup, pf_dup, otex_dup, opf_dup, ext_dup, pp_dup;
	logic [2:0] pick;
	logic       qfull;
	// A map row of 32 entries is two blocks: after a miss on one, the other is fetched too, as requester 0's
	logic       mn_v;
	blk_t       mn_blk;
	always_comb begin
		// mine, tex_dup and otex_dup matter only with !out_v, so they need no out_v term; pf_dup and
		// opf_dup also feed the ungated prefetch acks and do.
		for (int r = 0; r < 8; r++) mine[r] = rec_v && rec_r == 3'(r);
		tex_dup  = rec_v && rec_r == 3'd5 && dk(rec_blk, rblk[1]);
		otex_dup = rec_v && rec_r == 3'd6 && dk(rec_blk, rblk[3]);
		ext_dup  = rec_v && rec_r == 3'd7 && dk(rec_blk, rblk[2]);
		pf_dup   = (rec_v && rec_t == 3'd1 && dk(rec_blk, rblk[5])) || (out_v && out_t == 3'd1 && dk(out_blk, rblk[5]));
		opf_dup  = (rec_v && rec_t == 3'd3 && dk(rec_blk, rblk[6])) || (out_v && out_t == 3'd3 && dk(out_blk, rblk[6]));
		pp_dup   = (rec_v && rec_t == 3'd2 && dk(rec_blk, rblk[7])) || (out_v && out_t == 3'd2 && dk(out_blk, rblk[7]));
		for (int i = 0; i < NQ; i++)
			if (q_v[i]) begin
				mine[q_r[i]] = 1'b1;
				tex_dup  |= q_r[i] == 3'd5 && dk(q_blk[i], rblk[1]);
				otex_dup |= q_r[i] == 3'd6 && dk(q_blk[i], rblk[3]);
				ext_dup  |= q_r[i] == 3'd7 && dk(q_blk[i], rblk[2]);
				pf_dup   |= q_t[i] == 3'd1 && dk(q_blk[i], rblk[5]);
				opf_dup  |= q_t[i] == 3'd3 && dk(q_blk[i], rblk[6]);
				pp_dup   |= q_t[i] == 3'd2 && dk(q_blk[i], rblk[7]);
			end
		for (int r = 0; r < 5; r++) elig[r] = reqs[r] && !mine[r];
		elig[2] = elig[2] && !ext_dup;
		elig[1] = elig[1] && !tex_dup;
		elig[3] = elig[3] && !otex_dup;
		elig[5] = reqs[5] && !pf_dup;
		elig[6] = reqs[6] && !opf_dup;
		elig[7] = reqs[7] && !pp_dup;
		// misses first (OBJ, then BG), then the prefetch queues (PF_OBJ_FIRST
		// picks which goes first)
		pick = elig[3] ? 3'd3 : elig[4] ? 3'd4 : elig[0] ? 3'd0 :
			elig[1] ? 3'd1 : elig[2] ? 3'd2 : elig[7] ? 3'd7 : (elig[5] && (!elig[6] || !PF_OBJ_FIRST)) ? 3'd5 : 3'd6;
		qfull = q_v[NQ-1];
		vr_req = out_v && !qfull;
		vr_blk = out_blk;
		vr_word = 2'd0;
		// a prefetch is taken when it moves into the issue register
		b_pf_ack = (reqs[5] && pf_dup) || (!out_v && !qfull && !mn_v && |elig && pick == 3'd5);
		b_pp_ack = (reqs[7] && pp_dup) || (!out_v && !qfull && !mn_v && |elig && pick == 3'd7);
		o_pf_ack = (reqs[6] && opf_dup) || (!out_v && !qfull && !mn_v && |elig && pick == 3'd6);
	end

	logic pop, push;
	wire [NQ-1:0] q_l = pop ? q_v >> 1 : q_v;  // the list without a block that ends now
	assign pop   = vr_rvalid && fk == 2'd3;
	assign fbeat = fk;
	assign push  = vr_req && vr_ack;
	always_ff @(posedge clk)
		if (rst) out_v <= 1'b0;
		else if (push) out_v <= 1'b0;
		// committed only while a slot is free: a miss arriving meanwhile still
		// goes ahead of a prefetch
		else if (!out_v && !qfull && (mn_v || |elig)) out_v <= 1'b1;
	// (not gated by push, which needs out_v: timing)
	always_ff @(posedge clk)
		if (!out_v && !qfull) begin
			out_r   <= mn_v ? 3'd0 : pick;
			out_blk <= mn_v ? mn_blk : rblk[pick];
			mn_v    <= !rst && !mn_v && elig[0] && pick == 3'd0 && !b_rows;
			mn_blk  <= rblk[0] ^ blk_t'(1);
		end
	always_ff @(posedge clk) begin
		if (rst) begin
			q_v   <= '0;
			fk    <= 2'd0;
			rec_v <= 1'b0;
		end else begin
			if (vr_rvalid) fk <= fk + 2'd1;
			// shift out the head on its last beat, append accepted requests
			if (pop) begin
				rec_v   <= 1'b1;
				rec_n   <= 2'd2;
				rec_r   <= q_r[0];
				rec_blk <= q_blk[0];
			end else if (rec_v) begin
				rec_n <= rec_n - 2'd1;
				if (rec_n == 2'd1) rec_v <= 1'b0;
			end
			q_v <= push ? {q_l[NQ-2:0], 1'b1} : q_l;
		end
	end
	// The slot a push would fill is loaded while the request waits (a free slot is read only under q_v), so
	// the ack's long path ends at q_v alone. vr_rvalid only comes for slot 0, which pop keeps filled first.
	always_ff @(posedge clk)
		for (int i = 0; i < NQ; i++)
			if (vr_req && !q_l[i]) begin
				q_r[i]   <= out_r;
				q_blk[i] <= out_blk;
			end else if (pop && i < NQ - 1) begin
				q_r[i]   <= q_r[(i+1)%NQ];
				q_blk[i] <= q_blk[(i+1)%NQ];
			end
	logic flast;
	assign flast = fk == 2'd3;
	logic ffirst;
	assign ffirst = fk == 2'd0;
	logic [2:0] b_fwe;
	assign b_fwe = {vr_rvalid && q_t[0] == 3'd2, vr_rvalid && q_t[0] == 3'd1, vr_rvalid && q_t[0] == 3'd0};
	logic [1:0] o_fwe;
	assign o_fwe = {vr_rvalid && q_t[0] == 3'd4, vr_rvalid && q_t[0] == 3'd3};
	blk_t fblk;
	assign fblk = q_blk[0];
	// ---------------------------------------------------------------- units
	eng_state_t st_obj;
	always_comb begin
		st_obj              = '0;
		st_obj.dispcnt      = o_dispcnt[obj_e];
		st_obj.enabled      = o_en[obj_e];
		st_obj.obj_enable   = o_oen[obj_e];
		st_obj.obj_mos_line = o_mosl[obj_e];
	end
	logic bg_ubusy;
	assign bg_busy = bg_ubusy || ld || ld_q || ld_go;

	logic vram_wr_b, vram_wr_o;
	logic [1:0] vram_wr_e;
	gpu2d_wdec u_wdec (
		.w_v,
		.w_arm7,
		.w_view,
		.w_vbl,
		.w_chg,
		.bg (vram_wr_b),
		.obj(vram_wr_o),
		.eng(vram_wr_e)
	);
	gpu2d_bg u_bg (
		.clk,
		.rst,
		.start     (ld_go),
		.eng       (ld_eng),
		.line      (ld_line),
		.busy      (bg_ubusy),
		.done      (bg_done),
		.st        (wst),
		.rf_raddr  (b_rf_ra),
		.rf_rdata  (rf_q),
		.rf_free   (b_rf_free),
		.pre       (b_pre),
		.capcnt,
		.cap_en,
		.lcdc_map,
		.vram_wr   (vram_wr_b),
		.vram_wr_e,
		.vw_blk,
		.fill_req  (b_req),
		.map_rows  (b_rows),
		.fill_blk  (b_blk),
		.pf_ack    (b_pf_ack),
		.pp_ack    (b_pp_ack),
		.fill_we   (b_fwe),
		.fill_fblk (fblk),
		.fill_beat (fbeat),
		.fill_first(ffirst),
		.fill_last (flast),
		.fill_data (vr_rdata),
		.pal_raddr (bpal_ra),
		.pal_rdata (bpal_q),
		.olb_raddr (b_olb_ra),
		.olb_rdata (olb_q[bg_slot_q]),
		.olb_we    (b_olb_we),
		.olb_waddr (b_olb_wa),
		.lbx_we    (b_lbx_we),
		.lbx_wdata (b_lbx_wd),
		.lbx_rdata (lbx_q[bg_slot_q]),
		.l3d_raddr,
		.l3d_rdata,
		.mm_raddr,
		.mm_rdata,
		.eng_dark,
		.out_valid,
		.out_eng,
		.out_x,
		.out_rgb,
		.cap_we,
		.cap_addr,
		.cap_data,
		.cap_ready,
		.stat_stall(stat_bg_stall)
	);

	// An OBJ line buffer slot is dirty from the OBJ job that fills it until the
	// BG job that reads it (whose composite pass clears it) is done. A job
	// starting on a dirty slot -- the scheduler skipped a late line's BG jobs
	// -- clears it first.
	logic [1:0][1:0] olb_dirty;  // [slot][engine]
	always_ff @(posedge clk)
		if (rst) olb_dirty <= '0;
		else begin
			if (bg_done) olb_dirty[ld_slot][ld_eng] <= 1'b0;
			if (obj_start) olb_dirty[obj_slot][obj_eng] <= 1'b1;
		end

	gpu2d_obj u_obj (
		.clk,
		.rst,
		.start     (obj_start),
		.clr       (olb_dirty[obj_slot][obj_eng]),
		.eng       (obj_eng),
		.line      (obj_line),
		.busy      (obj_busy),
		.st        (st_obj),
		.vram_wr   (vram_wr_o),
		.vw_blk,
		.fill_req  (o_req),
		.fill_blk  (o_blk),
		.pf_ack    (o_pf_ack),
		.fill_we   (o_fwe),
		.fill_fblk (fblk),
		.fill_beat (fbeat),
		.fill_first(ffirst),
		.fill_last (flast),
		.fill_data (vr_rdata),
		.oam_raddr (o_oam_ra),
		.oam_rdata (oam_q),
		.pal_raddr (opal_ra),
		.pal_rdata (opal_q),
		.olb_raddr (o_olb_ra),
		.olb_rdata (olb_q[obj_slot_q]),
		.olb_we    (o_olb_we),
		.olb_waddr (o_olb_wa),
		.olb_wdata (o_olb_wd),
		.stat_stall(stat_obj_stall)
	);
endmodule

// gpu2d_wdec: which 2D caches a VRAM write or VRAMCNT change restarts. The BG views are
// 0x06000000-0x063FFFFF (view 0-1), the OBJ views 0x06400000-0x067FFFFF (2-3), LCDC from
// 0x06800000 (4-7); a write through one reaches only banks mapped there.
//   bg:  all BG caches: an ARM7 or LCDC write, a VRAMCNT change, or a BG-view write in VBlank
//   obj: the OBJ caches: an ARM7, LCDC or OBJ-view write, or a VRAMCNT change
//   eng: per engine: a write through that engine's BG view in the visible lines, which also
//        turns it volatile (vol in gpu2d_bg)
module gpu2d_wdec (
	input  logic       w_v,
	input  logic       w_arm7,
	input  logic [2:0] w_view,
	input  logic       w_vbl,
	input  logic       w_chg,
	output logic       bg,
	output logic       obj,
	output logic [1:0] eng
);

	wire bgv = w_vbl;

	wire all = (w_v && (w_arm7 || w_view[2])) || w_chg;
	assign bg  = all || (w_v && !w_view[1] && bgv);
	assign obj = all || (w_v && w_view[1]);
	wire [1:0] own = {w_v && !w_arm7 && w_view == 3'd1, w_v && !w_arm7 && w_view == 3'd0};

	assign eng = own & {2{!w_vbl}};

endmodule
