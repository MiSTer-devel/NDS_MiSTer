// The ARM7's memory port: arm7_ds's fetch (F) and data (E3) accesses, their
// caches, and the paths to the SRAM (x_*) and the bus fabric (f_*). A request
// is answered in the next cycle (ok + data); one not answered is replayed by the
// core, unchanged: f_addr and f_be come straight from d_addr and d_be. The core
// asks for data at most every other clock.
//
// BIOS7, shared WRAM and ARM7 WRAM live in the external SRAM, at byte addresses:
//   0x00000-0x0FFFF  ARM7 WRAM (64 KiB, 0x03800000-)
//   0x10000-0x17FFF  shared WRAM (32 KiB, as WRAMCNT maps it)
//   0x18000-0x1BFFF  BIOS7 (16 KiB)
// In front of it sit a fetch cache (4 ways of 2 KiB, a tag and valid bit per
// word) and a write-through data cache (2 ways of 2 KiB), both with 16-byte
// lines indexed by SRAM address. A hit is answered next cycle; a miss is refused
// and its line filled, missed word first. Stores update a cached line, forget
// the fetch cache's copy of the word (the ARM7 wrote code) and go into a
// four-entry FIFO, which drains before a line is read, so a fill never reads
// older data than the ARM7 wrote. Writes by others (inv: ARM9, DMA) invalidate
// matching lines, and discard a line being filled.
//
// Everything else goes to the fabric, one access at a time:
//   - a store is posted into a one-entry buffer (refused while it is full). One to IME, IE or IF is
//     answered only when it is written, so that no interrupt comes behind "IME = 0";
//   - a load is refused, read, and its word kept for the replay. An LDM from main RAM or VRAM reads the
//     rest of its 32-byte line in one access, then the next lines it reaches, and its later words are
//     answered as they arrive;
//   - a fetch is refused and its line read from the missed word on, into one of two line buffers, which
//     then answer every fetch of a word that has arrived. With one, the two fetches the pipeline has in
//     flight evict each other for ever. Writes on the fabric (wr_*) invalidate the buffered lines.
//   - main RAM's answers wait for a DS's time (m7_due).
// Reads wait for the store buffer to drain, so they never pass an older store.
module nds_arm7_port import arm_pkg::*; #(
	parameter int IL = 9,
	parameter int DL = 7,
	parameter int IW = 4,
	parameter int DW = 2
) (
	input  logic        clk,
	input  logic        clk2,  // 2 x clk, phase 0, same PLL (data cache tags)
	input  logic        rst,
	input  logic        rst7,  // the core's own reset
	input  logic [ 1:0] wramcnt,
	input  logic        bios_lock,  // BIOSPROT is set
	// pipeline ports
	input  logic        i_req,
	input  logic [31:0] i_addr,
	output logic [31:0] i_rdata,
	output logic        i_ok,
	input  logic        i_hs,   // halfword select of this clock's request or answer (arm7_ds pc_f[1])
	output logic [15:0] i_rhw,  // i_hs ? i_rdata[31:16] : i_rdata[15:0], selected inside the way select
	input  logic [ 1:0] i_kind, // FK_*
	input  logic        i_half, // the fetch is a Thumb halfword
	output logic        i_wait, // code in main RAM is not answered yet: its data must wait
	input  logic        i_lost, // the core's cycle before only waited for an answer
	input  logic        d_req,
	input  logic        d_we,
	input  logic [ 3:0] d_be,
	input  logic [31:0] d_addr,
	input  logic [31:0] d_wdata,
	input  logic        d_lock,  // a SWP's load or store
	input  logic        d_next,  // a later word of an LDM or STM
	input  logic        d_more,  // a word of one that has another behind it
	input  logic [ 4:0] d_cnt,   // the words of the whole one
	output logic [31:0] d_rdata,
	output logic        d_ok,
	input  logic [31:0] i_boot_q,
	input  logic [31:0] d_boot_q,
	// SRAM (through nds_fr_arb): x_req held until x_done
	output logic        x_req,
	output logic        x_we,
	output logic [17:2] x_addr,
	output logic [ 3:0] x_be,
	output logic [31:0] x_wdata,
	output logic        x_stores,  // posted stores are waiting (others' reads wait)
	output logic        x_burst,   // with x_req: this word starts a fill's 4-word read burst
	input  logic        x_done,
	input  logic [31:0] x_rdata,
	input  logic        inv,       // someone else wrote the SRAM word inv_addr
	input  logic [17:2] inv_addr,
	// bus fabric: f_req held until f_ack, read data with it
	output logic        f_req,
	output logic        f_we,
	output logic [31:0] f_addr,
	output logic [ 3:0] f_be,
	output logic [31:0] f_wdata,
	output logic        f_lock,  // a SWP's read or write
	output logic        f_more,  // an STM's next word to main RAM is about to follow: the ARM9 must not come between
	output logic        f_n8,    // main RAM, VRAM: a block, words on f_rvalid from f_addr to the line's end
	                             // (main RAM: and around it), f_ack with the last
	input  logic        f_rvalid,
	input  logic        f_ack,
	input  logic [31:0] f_rdata,
	// writes completed on the fabric (any master): invalidate fetch lines
	input  logic        wr_mon,
	input  logic [31:0] wr_addr,
	input  logic        vram_chg  // VRAMCNT changed: fetch lines from VRAM may be another bank's
);
	// region: 2 SRAM, 0 fabric
	function automatic logic [1:0] reg_of(input logic [31:0] a);
		if (a[31:14] == 18'd0) return 2'd2;  // BIOS7
		if (a[31:13] == 19'h00004) return 2'd0;  // 0x8000-0x9FFF
		if (a[31:24] == 8'h03) return 2'd2;
		return 2'd0;
	endfunction
	function automatic logic [17:0] xa_of(input logic [31:0] a, input logic [1:0] wc);
		if (a[31:24] != 8'h03) return {4'b0110, a[13:0]};  // BIOS7
		if (a[23] || wc == 2'd0) return {2'b00, a[15:0]};  // ARM7 WRAM
		case (wc)
			2'd1:    return {3'b010, 1'b0, a[13:0]};
			2'd2:    return {3'b010, 1'b1, a[13:0]};
			default: return {3'b010, a[14:0]};
		endcase
	endfunction

	wire [ 1:0] ireg = reg_of(i_addr);
	wire [ 1:0] dreg = reg_of(d_addr);
	wire [17:0] ixa = xa_of(i_addr, wramcnt);
	wire [17:0] dxa = xa_of(d_addr, wramcnt);

	// ---- fill engine and store FIFO (SRAM side)
	logic fl_v, fl_i, fl_bad;
	logic [17:4] fl_a;
	logic [ 1:0] fl_k;  // words landed
	logic [ 1:0] fl_ws;
	// The word a fill started at (the missed one). Words land in order from it,
	// wrapping; fl_k counts them.
	function automatic logic fl_landed(input logic [1:0] w, input logic [1:0] ws, input logic [1:0] k);
		fl_landed = 2'(w - ws) < k;
	endfunction

	logic        ia_er;  // the last lookup is answered from the filling line
	logic        da_er;  // the last load is answered from the filling data line
	logic [ 1:0] dm_w;  // the remembered data miss's word
	wire  [ 1:0] fl_wi = fl_ws + fl_k;  // the word this access reads / writes
	// The store FIFO returns {address, byte enables, data} one cycle after
	// sf_rp moves.
	logic [51:0] sf_q;
	logic [1:0] sf_rp, sf_wp;
	logic [2:0] sf_n;
	logic xs_busy, xs_w;  // SRAM access in flight (a store?)
	// the line whose fill ended at the last edge: a lookup registered at that edge
	// read the tags before it was valid, so its miss starts no new fill
	logic        fd_v;
	// a data miss that could not start its fill gets the next free one before any
	// fetch fill: fetch misses running ahead of a refused load could otherwise
	// take every fill, and the load would never finish
	logic        dm_v;
	logic [17:4] dm_a;
	// ... and that line compared, in its last cycle, with what the next cycle checks
	// against it: the next fetch (fd_im), the next data address (fd_dm) and the
	// remembered miss (fd_mm)
	logic fd_im, fd_dm, fd_mm;
	assign x_stores = sf_n != 3'd0;

	// the data cache line a store updates this cycle: last cycle's store, whose
	// address is in da_xa (su_v lasts one cycle)
	logic su_v;
	logic [17:0] ia_xa, da_xa;  // last cycle's requests' SRAM addresses
	logic [17:0] ia_xr, da_xr;  // (their registers; only bits 17:14 are used)

	assign ia_xa = {ia_xr[17:14], ixa[13:0]};

	assign da_xa = {da_xr[17:14], dxa[13:0]};
	logic [ 3:0] su_be;
	logic [31:0] su_d;
	// ---- caches
	localparam int DTW = 18 - 4 - DL;
	logic [31:0] iq, dq;
	logic [15:0] iqh;  // iq's halfword by i_hs, selected per way beside the tag compare
	localparam int IS  = IL - 2;
	localparam int ITS = 18 - 4 - IS;
	localparam int NW  = IW;
	localparam int IFW = ITS + 1, IPW = NW * IFW;
	logic [IPW-1:0] itq;  // the fetch set's {valid, tag} per way

	// fills and store updates write port A
	logic ic_we, dc_we, dt_we;

	logic [DL+1:0] dc_wa;
	logic [   3:0] dc_wbe;
	logic [31:0] ic_wd, dc_wd;
	logic [1:0] fl_w;  // the way a fetch fill writes
	logic [3:0] ihw;  // last cycle's fetch hit, per way
	// the fetch cache's invalidation checks (below)
	logic itd_go, itd_c2, itd_scr, itd_cl;  // reading the ways; comparing; reset scrub; clearing
	logic [IS+1:0] itd_ra, itd_c2a, itd_sca;  // the check's word; at compare; the scrub's word
	logic [3:0] itd_clw;  // the ways whose word the clear writes
	logic [7:0] itd_sp[4];  // last read's spare bits per way: {valid, tag}
	logic [7:0] itd_l3[4];  // last read's top data byte per way
	wire fl_good;

	logic [31:0] iqw[4];
	logic [39:0] bq[4];
	genvar w;
	generate
		for (w = 0; w < NW; w++) begin : g_w
			// Lanes of 10 bits: {2 spare bits, data byte}; the 8 spare bits are the word's
			// {valid, tag}. Port A writes fills and the scrub; port B does lookups, the
			// checks' reads and their clears (top lane only).
			wire [7:0] sp_f = {fl_good, fl_a[17:IS+4]};
			nds_tdp40 u_ic (
				.clk,
				.a_we(itd_scr ? 4'hF : (ic_we && fl_w == 2'(w)) ? 4'hF : 4'h0),
				.a_addr(itd_scr ? itd_sca : {fl_a[IS+3:4], fl_wi}),
				.a_d(itd_scr ? 40'd0 : {sp_f[7:6], ic_wd[31:24], sp_f[5:4], ic_wd[23:16], sp_f[3:2],
										ic_wd[15:8], sp_f[1:0], ic_wd[7:0]}),
				.b_we((itd_cl && itd_clw[w]) ? 4'b1000 : 4'h0),
				.b_addr(itd_cl ? itd_c2a : itd_go ? itd_ra : ixa[IS+3:2]),
				.b_d({2'b00, itd_l3[w], 30'd0} | {1'b0, itd_sp[w][6], 38'd0}),
				.b_q(bq[w])
			);
			assign iqw[w]    = {bq[w][37:30], bq[w][27:20], bq[w][17:10], bq[w][7:0]};
			assign itd_sp[w] = {bq[w][39:38], bq[w][29:28], bq[w][19:18], bq[w][9:8]};
			assign itd_l3[w] = bq[w][37:30];
		end
	endgenerate
	assign iq = (ihw[0] ? iqw[0] : 32'd0) | (ihw[1] ? iqw[1] : 32'd0) | (ihw[2] ? iqw[2] : 32'd0) |
		(ihw[3] ? iqw[3] : 32'd0);
	// the halfword per way, selected while the tags compare, to keep it off the hit -> decode path
	logic [15:0] iqhw[4];
	generate
		for (w = 0; w < NW; w++) begin : g_h

			assign iqhw[w] = i_hs ? iqw[w][31:16] : iqw[w][15:0];

		end
	endgenerate
	assign iqh = (ihw[0] ? iqhw[0] : 16'd0) | (ihw[1] ? iqhw[1] : 16'd0) | (ihw[2] ? iqhw[2] : 16'd0) |
		(ihw[3] ? iqhw[3] : 16'd0);

	logic [31:0] dqw                                                                   [DW];
	logic        dc_ww;  // the way port A writes (a store: the hit way; a fill: fl_dw)
	logic        fl_dw;  // the way the data fill writes
	logic        d_rr;  // round-robin victim
	logic [DW-1:0] dhw, dvw;  // last cycle's data lookup per way: hit, valid
	// Last cycle's data lookup was masked in the tag store (a queued check, the sweep
	// or a fill of its line), so its valid bits say nothing: it is refused and
	// replayed, never filled. (A line valid in one way but masked would be filled into
	// the other too, and a store updates only one copy.)
	logic dmsk;
	// the data fill's set entry as its lookup saw it (a remembered miss: none), and
	// whether the set has been checked since
	localparam int DSW = 2 * (18 - 4 - DL + 1);
	wire  [        DSW-1:0] fl_dsnap;
	wire                    fl_dsinv;
	logic                   ck1d_s;
	logic [2*(18-4-DL)+1:0] dtqp_m;  // last cycle's data lookup, the whole set entry
	logic                   ckd_v;
	logic [           17:4] ckd_a;
	wire                    fl_dsck = ckd_v && ckd_a[DL+3:4] == fl_a[DL+3:4];
	genvar gd;
	generate
		for (gd = 0; gd < DW; gd++) begin : g_dcw
			nds_sdp_ram #(
				.AW(DL + 2)
			) u_dc (
				.clk,
				.we   ((dc_we && (dc_ww == 1'(gd))) ? dc_wbe : 4'd0),
				.waddr(dc_wa),
				.wdata(dc_wd),
				.raddr(dxa[DL+3:2]),
				.rdata(dqw[gd])
			);
		end
	endgenerate

	assign dq = dqw[da_er ? fl_dw : dhw[DW-1]];

	// Invalidation checks: a write forgets a cached line only if that line is the
	// one cached, by a tag compare in the next cycle. (Invalidating by index alone
	// lets every store to an aliasing address evict a code line: a livelock.) The
	// fetch cache checks the ARM7's stores and others' writes (one that meets a
	// store waits a cycle in ck_h*); the data cache checks others' writes only.
	logic cki_v, ck_h;
	logic [17:4] cki_a, ck_ha, cki_ra;
	logic [3:2] cki_w, ck_hw;  // the check's word
	wire [3:2] cki_rw = su_v ? da_xa[3:2] : ck_h ? ck_hw : inv_addr[3:2];

	assign cki_ra = su_v ? da_xa[17:4] : ck_h ? ck_ha : inv_addr[17:4];

	// ---- slow path state
	logic        wb_v;  // posted store
	// Fabric addresses: 28 bits, and bit 28 for 0x10000000 and up, where the ARM7 has nothing. A game that reads there
	// (Scooby-Doo! Unmasked, for sounds it has not loaded) must get 0, not a mirror.
	wire         i_far = i_addr[31:28] != 4'd0, d_far = d_addr[31:28] != 4'd0;
	logic [28:0] wb_a;
	logic [31:0] wb_d;
	logic [ 3:0] wb_be;
	logic        wb_l;
	logic [ 1:0] wb_il;  // it goes to that fetch line
	logic        st_p;  // the store the core repeats is already in the buffer
	wire         d_ims = d_addr[31:5] == 27'h0200010 && (d_addr[4:3] == 2'd1 || d_addr[4:3] == 2'd2);
	logic rp_v, rp_i, rp_n8;  // read on the fabric: for a fetch line (1) or a data word (0); a block
	logic [28:5] rp_a;  // the fetch line's address
	logic [ 2:0] rp_w, rp_k;  // the first word read, words landed
	logic        rp_f;  // the data read is not for an LDM's later word
	logic        rp_bad;  // a write met the fetch line
	logic        rb_v;  // that read's first word is there
	logic [15:0] dl_m;  // words there for an LDM's later loads, of two lines
	logic [27:5] dl_a;  // the line being read for data
	logic [ 1:0] dl_n;  // lines the LDM still reaches after it
	logic        dl_c;  // it is not the LDM's first
	wire  [ 5:0] dl_end = {3'd0, d_addr[4:2]} + {1'b0, d_cnt} - 6'd1;  // the LDM's last word, from its line's start
	logic [ 7:0] il_m[2];  // the fetch lines' words that are there
	logic [28:5] il_a[2];
	// The lines' words are in MLABs ({line, word}): a hit's word comes the cycle after the request
	logic [31:0] il_q, dl_q;
	logic        il_new;  // the line to fill next
	logic        il_f;  // the line being filled
	logic busy, busy_w;  // fabric access in flight (a store?)
	wire         rp_land = busy && !busy_w && (rp_n8 ? f_rvalid : f_ack);
	wire  [ 3:0] rp_at = {1'b0, rp_w} + {1'b0, rp_k};  // the landing word; [3]: around the line's end
	wire         rp_end = f_ack && (rp_n8 || !rp_i || rp_at[1:0] == 2'd3);

	// answers for the next cycle
	logic ia_v, ia_ok, da_v, da_ok, da_w, da_x, iv_q, dv_q;
	logic [1:0] ia_r, da_r;
	// last cycle's request was for the SRAM
	wire        ia_c = ia_v && ia_r == 2'd2;

	wire        da_c = da_v && da_r == 2'd2;
	logic       prot_q;

	// While a store to a held line waits, the line answers only a fetch that the core repeats after its
	// answer: on a DS the two instructions behind a STR were fetched before it stores, the third after.
	// (In Thumb the third can share the second's word.)
	wire        i_old = i_kind == FK_REPEAT && ic_ok;
	wire        il_hit0 = il_m[0][i_addr[4:2]] && il_a[0] == {i_far, i_addr[27:5]} && !vram_chg && (!wb_il[0] || i_old);
	wire        il_hit1 = il_m[1][i_addr[4:2]] && il_a[1] == {i_far, i_addr[27:5]} && !vram_chg && (!wb_il[1] || i_old);
	wire        il_ans = i_req && ireg == 2'd0 && (il_hit0 || il_hit1) && (!i_m || m7_ok);
	logic       d_blk;  // a fabric data read was refused the read slot (below)
	logic [4:0] d_blk_n;
	wire        d_hit = d_next ? dl_m[d_addr[5:2]] : rb_v;

	// Main RAM is slower on a DS. A first word takes 9 cycles, the last two after its data are there, and a
	// first halfword 8; each halfword that follows on in an LDM, STM or straight code takes 1. Two things end
	// such a run, so that its next word is a first one again: it began with the last word of a 32-byte block, or
	// it has lasted 245 cycles (119 words). A VRAM word takes 2 cycles.
	//   byte 20 24 28 | 32 36:  9 2 2 2 2         byte 28 | 32 36:  9 9 2
	// m7_due counts the clocks, two to the cycle, that a DS still needs; an access is answered when 6 are left,
	// as the answer takes 2. The count stops when the memory would be idle: 6 clocks after the answer, or 8 with
	// code in main RAM, whose next fetch a DS begins in an instruction's last internal cycle and we after it.
	// It goes below 0 while an answer from anywhere is late, and the next ones from main RAM make up for that,
	// but not past an I/O access: what others see of the ARM7 is never early.
	logic signed [6:0] m7_due;
	logic [ 2:0] m7_t;  // the clocks it still runs
	logic        m7_w;  // it runs because an answer is awaited
	logic        m7_l;  // the second clock of a lost cycle
	logic        m7_one;  // the last access was the first of a run and ends it
	logic [ 6:0] m7_n;  // words in the code's run
	logic        dc_v;  // the data access the core repeats is counted
	logic        ic_m;  // the code runs in main RAM
	logic        ic_ok;  // the last fetch was answered from a line
	logic        ia_m;  // last cycle's fetch went to main RAM
	wire         i_m = i_addr[27:24] == 4'h2;
	wire         d_m = !d_addr[27] && d_addr[25:24] == 2'b10;  // main RAM or VRAM
	wire         i_new = i_req && i_m && (i_kind == FK_NEXT || i_kind == FK_FIRST);
	wire         i_word = !(i_half && i_hs);  // it begins a word
	wire         i_1st = i_kind == FK_FIRST || i_word && (m7_one || m7_n == 7'd119);
	wire  [ 4:0] i_cost = i_1st ? (i_half ? 5'd16 : 5'd18) : i_half ? 5'd2 : 5'd4;
	wire         d_fab = d_req && dreg == 2'd0;
	wire         d_new = d_fab && d_m && !dc_v;
	wire         d_1st = !d_next || m7_one && !d_we && !d_addr[26];
	wire  [ 4:0] d_cost = !d_1st ? 5'd4 : d_addr[26] ? 5'd0 : &d_be ? 5'd18 : 5'd16;
	wire signed [6:0] m7_sum = m7_due + (d_new ? $signed({2'b00, d_cost}) : i_new ? $signed({2'b00, i_cost}) : 7'sd0);
	wire         m7_ok = m7_sum <= 7'sd6;
	wire         d_ans = (d_we ? st_p || !wb_v : d_hit) && m7_ok;
	wire         m7_ans = d_fab && d_m ? d_ans : il_ans && i_m;
	wire         m7_go = d_fab && d_m || i_new || m7_w;

	always_comb begin
		ihw = 4'd0;
		for (int w = 0; w < NW; w++) ihw[w] = iv_q && itq[w*IFW+ITS] && itq[w*IFW+:ITS] == ia_xa[17:IS+4];
	end

	wire ic_hit = ia_c && (|ihw);
	wire dc_hit = da_c && (|dhw);
	wire su_hit = su_v && da_xa[17:14] != 4'b0110 &&
		dc_hit;  // last cycle's store hits a line (su_v: da_w is 1, dc_hit has da_c)

	// BIOS read protection: a data read of BIOS7 gives 0xFFFFFFFF unless the code
	// runs inside it. With BIOSPROT set, code at 0x1204 and up can't read below that
	// either (the only value the BIOS ever sets). The last fetch address stands in
	// for the PC. lf_hi: that address was above the BIOS, lf_up: at 0x1204 or up.
	logic lf_hi, lf_up;

	// store updates and fills share the data cache's port A; a fill word that meets a
	// store update is dropped and its line discarded
	wire fill_w = xs_busy && !xs_w && x_done;
	// A fill ends without its line if a store or a write meets it on the last edge.
	// dx_fl: last cycle's data request's line is the fill's (the store's under su_v,
	// else the missing load's).
	wire dx_fl = da_xa[17:4] == fl_a;

	wire dxn_fl = dxa[17:4] == fl_a;  // this cycle's data request's line is the fill's
	wire fl_kill = (su_v && dx_fl) || (inv && inv_addr[17:4] == fl_a) ||
		(d_req && d_we && dreg == 2'd2 && dxn_fl);
	always_comb begin
		dc_we  = su_hit;
		dc_wa  = da_xa[DL+3:2];
		dc_wbe = su_be;
		dc_wd  = su_d;
		dc_ww  = dhw[DW-1];
		ic_we  = 1'b0;
		ic_wd  = x_rdata;
		if (fill_w && fl_i) ic_we = 1'b1;
		if (fill_w && !fl_i && !su_hit) begin
			dc_we  = 1'b1;
			dc_wa  = {fl_a[DL+3:4], fl_wi};
			dc_wbe = 4'hF;
			dc_wd  = x_rdata;
			dc_ww  = fl_dw;
		end

		dt_we = fill_w && !fl_i && fl_k == 2'd3;
	end

	// A line is invalid while it is being filled, and becomes valid at the fill's
	// end unless a store or a write met it.
	assign fl_good = !fl_bad && !(!fl_i && su_hit) && !fl_kill;
	logic dc_match;

	wire  dc_inv = ckd_v && dc_match;
	// The data fill writes the set's whole tag entry: the other way as the fill's
	// lookup saw it, plus the filled way. If the set was checked since that lookup
	// the other way may have been invalidated, so only the filled way stays valid.
	localparam int SNW = IPW;
	logic [SNW-1:0] fl_snap;
	logic           fl_sinv;
	assign fl_dsnap = fl_snap[DSW-1:0];
	assign fl_dsinv = fl_sinv;
	// a lookup's {valid, tag} count only if port B read the fetch's word (not a
	// check's or a clear's, not during the scrub)
	logic ivr;

	always_ff @(posedge clk)
		ivr <= !(itd_go || itd_cl || itd_scr || (ic_we && {fl_a[IS+3:4], fl_wi} == ixa[IS+3:2]));

	assign iv_q = ivr;
	assign itq  = {itd_sp[3], itd_sp[2], itd_sp[1], itd_sp[0]};

	// The fetch cache's checks: a queue of three words, read on port B in a clock
	// without a fetch (or when two wait) and compared the next clock. The matching
	// ways' valid bits are then cleared, unless a fill writes that word during the
	// read or the compare (its line replaces the checked one).
	logic [    2:0] qv;
	// The queue's head is a register (it addresses port B and feeds the compare);
	// the two entries behind it are in an MLAB ring: qm[rp] is second, qm[rp + 1] third.
	logic [   17:2] qh;
	(* ramstyle = "MLAB, no_rw_check" *)logic [   17:2] qm                          [0:3];
	logic [    1:0] rp;
	logic           qm_we;
	logic [    1:0] qm_wa;
	wire  [   17:2] q1 = qm[rp];
	logic [17:IS+4] c2t;
	logic [    3:0] c2m;
	wire  [   17:2] pa = {cki_a, cki_w};
	wire            push = cki_v && !itd_scr;
	wire  [ IS+1:0] fwa = {fl_a[IS+3:4], fl_wi};
	logic [    3:0] fw1h;
	always_comb begin
		fw1h = '0;
		if (ic_we) fw1h[fl_w] = 1'b1;
	end
	logic [3:0] mt;
	always_comb for (int k = 0; k < 4; k++) mt[k] = itd_sp[k][7] && itd_sp[k][6:0] == 7'(c2t);

	assign itd_clw = mt & ~c2m & ~((ic_we && fwa == itd_c2a) ? fw1h : 4'd0);

	assign itd_cl  = itd_c2 && |itd_clw;

	assign itd_go  = qv[0] && !itd_cl && !itd_scr && (!(i_req && ireg == 2'd2) || qv[1]);
	assign itd_ra  = qh[IS+3:2];
	// the ring's write (one a clock): a pop moves the places up a step
	always_comb begin
		qm_we = 1'b0;
		qm_wa = rp;
		if (!rst && push && !itd_scr) begin
			if (itd_go) begin
				if (qv[1] && !qv[2]) begin
					qm_we = 1'b1;
					qm_wa = rp + 2'd1;
				end else if (qv[2]) begin
					qm_we = 1'b1;
					qm_wa = rp + 2'd2;
				end

			end else if (qv[0] && !qv[1]) begin
				qm_we = 1'b1;
				qm_wa = rp;
			end else if (qv[1] && !qv[2]) begin
				qm_we = 1'b1;
				qm_wa = rp + 2'd1;
			end
		end
	end
	always_ff @(posedge clk) if (qm_we) qm[qm_wa] <= pa;
	always_ff @(posedge clk) begin
		itd_c2  <= itd_go;
		itd_c2a <= itd_ra;
		c2t     <= qh[17:IS+4];
		c2m     <= (ic_we && fwa == itd_ra) ? fw1h : 4'd0;
		if (rst) begin
			qv      <= '0;
			rp      <= 2'd0;
			itd_c2  <= 1'b0;
			itd_scr <= 1'b1;
			itd_sca <= '0;
		end else begin
			if (itd_scr) begin
				itd_sca <= itd_sca + 1'b1;
				if (&itd_sca) itd_scr <= 1'b0;
			end
			// pop the head when it goes (the ring steps), push the new check behind what stays
			if (itd_go) begin
				qh <= q1;
				rp <= rp + 2'd1;
				qv <= {1'b0, qv[2:1]};
				if (push) begin
					if (!qv[1]) begin
						qh    <= pa;
						qv[0] <= 1'b1;
					end else if (!qv[2]) qv[1] <= 1'b1;
					else qv[2] <= 1'b1;
				end
			end else if (push) begin
				if (!qv[0]) begin
					qh    <= pa;
					qv[0] <= 1'b1;
				end else if (!qv[1]) qv[1] <= 1'b1;
				else if (!qv[2]) qv[2] <= 1'b1;
			end
		end
	end

	// The victim is the lookup's first invalid way, else the next of a 2-bit counter
	// that every fetch fill advances.
	logic [1:0] fl_rr;
	logic [1:0] fl_wn;

	always_comb begin
		fl_wn = fl_rr;
		for (int w = NW - 1; w >= 0; w--) if (!(iv_q && itq[w*IFW+ITS])) fl_wn = 2'(w);
		// the way that already holds the line's tag, so a line never lives in two ways
		for (int w = NW - 1; w >= 0; w--) if (itq[w*IFW+:ITS] == ia_xa[17:IS+4]) fl_wn = 2'(w);

	end

	generate
		if (1) begin : g_dtp
			localparam int DFW = DTW + 1;  // a way's {valid, tag}
			logic [2*DFW-1:0] dtqp, d_word;
			logic dvp, dmp;
			nds_lcache u_dtag (
				.clk,
				.clk2   (clk2),
				.rst,
				.l_idx  (dxa[DL+3:4]),
				.l_v    (dvp),
				.l_m    (dmp),
				.l_tag  (dtqp),
				.c_idx  (inv_addr[DL+3:4]),
				.c_v    (),
				.c_hit  (dc_match),
				.f_busy (fl_v && !fl_i),
				.f_idx  (fl_a[DL+3:4]),
				.f_end  (dt_we),
				.f_tag  (d_word),
				.inv    (dc_inv),
				.inv_idx(ckd_a[DL+3:4]),
				.inv_tag({2{1'b1, ckd_a[17:DL+4]}})
			);
			genvar w;
			for (w = 0; w < 2; w++) begin : g_w
				assign dvw[w] = dvp && dtqp[w*DFW+DTW];
				assign dhw[w] = dvw[w] && dtqp[w*DFW+:DTW] == da_xa[17:DL+4];
			end
			always_comb
				for (int w = 0; w < 2; w++)

					d_word[w*DFW+:DFW] = fl_dw == 1'(w) ?
						{fl_good, fl_a[17:DL+4]} : (fl_dsinv || fl_dsck) ? DFW'(0) : fl_dsnap[w*DFW+:DFW];

			assign dmsk   = dmp;
			assign dv_q   = dvp;
			assign dtqp_m = dtqp;
		end
	endgenerate

	// A fill starts from one of three lines: a remembered data miss first, then a
	// fetch miss, then a data miss. The misses' checks only gate fs_go.
	wire i_miss = ia_c && !ic_hit && !ia_er && iv_q;
	wire d_miss = da_c && !da_w && !dc_hit && !(fd_v && fd_dm) && !da_er && !dmsk;
	wire fs_dm = !fl_v && dm_v;
	wire fs_go = !fl_v && (dm_v ? !(fd_v && fd_mm) : i_miss ? !(fd_v && fd_im) : d_miss);
	// a data miss is remembered (dm_a loads)
	wire dm_set = !fs_dm && d_miss && (fl_v || i_miss) && !(fl_v && !fl_i && dx_fl);

	always_ff @(posedge clk) begin
		ia_v <= i_req;
		ia_r <= ireg;
		ia_ok <= 1'b0;
		ia_xr <= ixa;
		// this lookup's word of the line being filled has landed
		ia_er <= 1'b0;

		da_v <= d_req;
		da_r <= dreg;
		da_ok <= 1'b0;
		da_xr <= dxa;
		// this load's word of the data line being filled has landed
		da_er <= d_req && !d_we && dreg == 2'd2 && fl_v && !fl_i && !fl_bad && !fl_kill &&
			dxa[17:4] == fl_a && fl_landed(
			dxa[3:2], fl_ws, fl_k
		);

		da_w <= d_we;
		da_x <= 1'b0;
		prot_q <= dreg == 2'd2 && d_addr[31:14] == 18'd0 &&
			(lf_hi || (bios_lock && lf_up && d_addr[13:2] < 12'h481));
		su_v <= 1'b0;
		fd_v <= 1'b0;
		// (used only with fd_v, the cycle after a fill's end, when fl_a and fl_i still hold)
		fd_im <= fl_i && fl_a == ixa[17:4];

		fd_dm <= !fl_i && dxn_fl;

		fd_mm <= !fl_i && (dm_set ? dx_fl : fl_a == dm_a);
		if (rst) begin
			wb_v    <= 1'b0;
			rp_v    <= 1'b0;
			busy    <= 1'b0;
			busy_w  <= 1'b0;
			d_blk   <= 1'b0;
			rb_v    <= 1'b0;
			il_m[0] <= 8'd0;
			il_m[1] <= 8'd0;
			dl_m    <= 16'd0;
			dl_n    <= 2'd0;
			dl_c    <= 1'b0;
			rp_bad  <= 1'b0;
			m7_due  <= 7'sd0;
			dc_v    <= 1'b0;
			f_more  <= 1'b0;
			m7_w    <= 1'b0;
			m7_l    <= 1'b0;
			m7_t    <= 3'd0;
			m7_one  <= 1'b0;
			m7_n    <= 7'd0;
			ic_m    <= 1'b0;
			ic_ok   <= 1'b0;
			ia_m    <= 1'b0;
			il_new  <= 1'b0;
			ia_v    <= 1'b0;
			da_v    <= 1'b0;
			ia_er   <= 1'b0;
			da_er   <= 1'b0;
			d_rr    <= 1'b0;
			fl_dw   <= 1'b0;
			fl_ws   <= 2'd0;
			lf_hi   <= 1'b0;
			lf_up   <= 1'b0;
			fl_rr   <= 2'd0;
			fl_v    <= 1'b0;
			xs_busy <= 1'b0;
			dm_v    <= 1'b0;
			sf_rp   <= 2'd0;
			sf_wp   <= 2'd0;
			sf_n    <= 3'd0;
			st_p    <= 1'b0;
			wb_il   <= 2'b00;
		end else begin
			if (i_req) begin
				lf_hi <= i_addr[31:16] != 16'd0 || i_addr[15:14] == 2'd1;  // (not the start-up program at 0x8000)
				lf_up <= i_addr[31:14] != 18'd0 || i_addr[13:2] >= 12'h481;
			end

			// ---- SRAM side: the store FIFO first, then the fill's words
			if (xs_busy && x_done) begin
				xs_busy <= 1'b0;
				if (xs_w) begin
					sf_rp <= sf_rp + 2'd1;
				end else begin
					fl_k <= fl_k + 2'd1;
					if (fl_k == 2'd3) begin
						fl_v <= 1'b0;
						fd_v <= 1'b1;
						// (the line is valid unless fl_good is low)
					end else if (!fl_i && su_hit) fl_bad <= 1'b1;
				end
			end else if (fill_w && !fl_i && su_hit) fl_bad <= 1'b1;
			if (xs_busy && x_done && !xs_w && fl_k != 2'd3) begin

				xs_busy <= 1'b1;
				xs_w    <= 1'b0;  // a burst's next word (no store between)

			end else if (!xs_busy || x_done) begin
				if (sf_n - ((xs_busy && x_done && xs_w) ? 3'd1 : 3'd0) != 3'd0) begin
					xs_busy <= 1'b1;
					xs_w    <= 1'b1;
				end else if (fl_v && !(xs_busy && x_done && !xs_w && fl_k == 2'd3)) begin
					xs_busy <= 1'b1;
					xs_w    <= 1'b0;
				end
			end

			// ---- last cycle's cached requests: a miss starts a fill
			if (!fl_v && dm_v) dm_v <= 1'b0;
			else if (dm_set) begin
				dm_v <= 1'b1;
				dm_a <= da_xa[17:4];
				dm_w <= da_xa[3:2];
			end
			if (fs_go) begin
				fl_v   <= 1'b1;
				fl_i   <= !fs_dm && i_miss;
				fl_a   <= fs_dm ? dm_a : i_miss ? ia_xa[17:4] : da_xa[17:4];
				fl_k   <= 2'd0;
				fl_bad <= 1'b0;
				fl_ws  <= fs_dm ? dm_w : i_miss ? ia_xa[3:2] : da_xa[3:2];
				// a data fill's way: an invalid one as the miss's lookup saw it, else the
				// round-robin's, which then steps
				if ((fs_dm || !i_miss)) begin
					fl_dw <= (!fs_dm && !dvw[0]) ? 1'b0 : (!fs_dm && !dvw[DW-1]) ? 1'b1 : d_rr;
					if (fs_dm || (dvw[0] && dvw[DW-1])) d_rr <= !d_rr;

					fl_snap <= SNW'((dv_q && !fs_dm) ? dtqp_m : '0);

					fl_sinv <= !fs_dm && ((ckd_v && ckd_a[DL+3:4] == da_xa[DL+3:4]) || ck1d_s);
				end
			end
			// a fetch fill's way
			if (fs_go && !fs_dm && i_miss) begin
				fl_w  <= fl_wn;
				fl_rr <= fl_rr + 2'd1;
			end
			// a store (accepted last cycle) goes into the FIFO
			if (su_v) begin
				if (da_xa[17:14] != 4'b0110) begin  // BIOS7 is read-only
					sf_wp <= sf_wp + 2'd1;
				end
				if (fl_v && dx_fl) fl_bad <= 1'b1;
			end
			sf_n <= sf_n + ((su_v && da_xa[17:14] != 4'b0110) ? 3'd1 : 3'd0) -
				((xs_busy && x_done && xs_w) ? 3'd1 : 3'd0);
			// someone else's write
			if (inv && fl_v && fl_a == inv_addr[17:4]) fl_bad <= 1'b1;
			// tag-checked invalidations
			cki_v  <= su_v || ck_h || inv;
			cki_a  <= cki_ra;
			cki_w  <= cki_rw;

			ck1d_s <= ckd_v && ckd_a[DL+3:4] == dxa[DL+3:4];
			if (fl_v && !fl_i && fl_dsck) fl_sinv <= 1'b1;
			ck_h <= su_v && (inv || ck_h);
			if (su_v && inv) begin
				ck_ha <= inv_addr[17:4];
				ck_hw <= inv_addr[3:2];
			end
			ckd_v <= inv;
			ckd_a <= inv_addr[17:4];

			// ---- a DS's time for main RAM
			// (VRAM's first word is always late here; the words behind it still take 2 cycles each)
			if (d_fab && d_m && d_addr[26] && d_1st && d_ans) m7_due <= 7'sd5;
			else if (d_fab && !d_m && !dc_v && m7_due[6]) m7_due <= 7'sd0;
			else m7_due <= m7_sum - 7'((m7_go || m7_t != 3'd0 || i_lost || m7_l) && m7_sum > -7'sd48);
			// (a core that is stopped in the middle asks no more: then the others go on)
			f_more <= d_req ? d_fab && d_m && !d_addr[26] && d_we && (d_more || d_next && wb_v && !st_p) : f_more && da_v;
			m7_l <= i_lost;
			m7_w <= m7_go && !m7_ans;
			if (m7_go && m7_ans) m7_t <= ic_m || i_new ? 3'd7 : 3'd5;
			else if (m7_t != 3'd0) m7_t <= m7_t - 3'd1;
			if (d_fab) dc_v <= 1'b1;
			if (d_new) begin
				m7_one <= d_1st && d_addr[4:2] == 3'd7;
			end else if (i_new && (i_word || i_1st)) begin
				m7_one <= i_1st && i_addr[4:2] == 3'd7;
				m7_n   <= i_1st ? 7'd1 : m7_n + 7'd1;
			end
			ia_m <= i_req && i_m;
			if (i_req) begin
				ic_m  <= i_m;
				ic_ok <= il_ans || i_old;
			end

			// ---- fabric completion
			if (busy && f_ack) begin
				busy <= 1'b0;
				if (busy_w) begin
					wb_v  <= 1'b0;
					wb_il <= 2'b00;
				end
				else if (rp_end)
					if (!rp_i && dl_n != 2'd0 && !(&dl_a[23:5])) begin  // the LDM's next line, if in the same memory
						dl_n  <= dl_n - 2'd1;
						dl_a  <= dl_a + 23'd1;
						dl_c  <= 1'b1;
						rp_n8 <= 1'b1;
						rp_f  <= 1'b0;
						rp_w  <= 3'd0;
					end else rp_v <= 1'b0;
			end
			if (rp_land) begin
				rp_k <= rp_end && !rp_i ? 3'd0 : rp_k + 3'd1;
				if (!rp_i) begin
					if (rp_f && rp_k == 3'd0) rb_v <= 1'b1;
					if (!rp_at[3]) dl_m[{dl_a[5], rp_at[2:0]}] <= 1'b1;
				end else if (!rp_bad) il_m[il_f][rp_at[2:0]] <= 1'b1;
			end
			// start the next fabric access: the store first
			if (!busy || f_ack) begin
				if (wb_v && !(busy && f_ack && busy_w)) begin
					busy   <= 1'b1;
					busy_w <= 1'b1;
				end else if (rp_v && !(busy && !busy_w && rp_end) && !(!rp_i && dl_c && |dl_m[{dl_a[5], 3'd0}+:8])) begin
					busy   <= 1'b1;
					busy_w <= 1'b0;
				end
			end
			// data access
			if (d_req) begin
				if (dreg == 2'd1) da_ok <= 1'b1;
				else if (dreg == 2'd2) begin
					if (d_we) begin
						// room: the FIFO counts this cycle's push (su_v). Not while a data fill of
						// its set runs: the set's lookups are masked, so the store would miss and
						// leave a stale copy in the other way, which the fill's end writes back
						// valid. It is replayed after the fill.
						if (sf_n + (su_v ? 3'd1 : 3'd0) < 3'd4 &&
							!(fl_v && !fl_i && dxa[DL+3:4] == fl_a[DL+3:4])) begin

							da_ok <= 1'b1;
							su_v  <= 1'b1;
							su_be <= d_be;
							su_d  <= d_wdata;
						end
					end else
						// (da_x stays 0: with data asked every other clock at most, a load never
						// reads in the clock a store updates the word)
						da_x <= 1'b0;
				end else if (d_we) begin
					if (st_p || !wb_v) begin
						if (!st_p) begin
							wb_v  <= 1'b1;
							wb_a  <= {d_far, d_addr[27:0]};
							wb_d  <= d_wdata;
							wb_be <= d_be;
							wb_l  <= d_lock;
							for (int n = 0; n < 2; n++)
								wb_il[n] <= il_a[n][27:24] == d_addr[27:24] && il_a[n][16:5] == d_addr[16:5];
							if (!busy || f_ack) begin
								busy   <= 1'b1;
								busy_w <= 1'b1;
							end
						end
						st_p <= 1'b1;
						if (d_ims ? st_p && !wb_v : !d_m || m7_ok) begin
							da_ok <= 1'b1;
							st_p  <= 1'b0;
							dc_v  <= 1'b0;
						end
					end
				end else if (d_hit) begin
					if (!d_m || m7_ok) begin
						da_ok <= 1'b1;
						dc_v  <= 1'b0;
						dl_m[d_addr[5:2]] <= 1'b0;
						if (!d_next) rb_v <= 1'b0;
					end
				end else if (!rp_v && !wb_v) begin
					rb_v  <= 1'b0;
					dl_m  <= 16'd0;
					dl_a  <= d_addr[27:5];
					dl_n  <= d_more && d_m && !d_far ? dl_end[4:3] : 2'd0;
					dl_c  <= 1'b0;
					rp_v  <= 1'b1;
					rp_i  <= 1'b0;
					rp_f  <= !d_next;
					rp_n8 <= d_more && d_m && !d_far && d_addr[4:2] != 3'd7;
					rp_w  <= d_addr[4:2];
					rp_k  <= 3'd0;
					if (!busy || f_ack) begin
						busy   <= 1'b1;
						busy_w <= 1'b0;
					end
				end
			end
			// A fabric data read found the read slot busy: no fetch refill may take the
			// slot until that read has issued. The core replays the load only every few
			// cycles, in step with its fetches, so a refill would win every time the slot
			// frees (a livelock with code and data both in main RAM). Lapses after 32
			// cycles without the request.
			if (d_req && dreg == 2'd0 && !d_we && !d_hit && (rp_v && rp_i || wb_v)) begin
				d_blk   <= 1'b1;
				d_blk_n <= 5'd31;
			end else if (d_req && dreg == 2'd0 && !d_we && !d_hit) d_blk <= 1'b0;  // it issues now
			else if (d_blk) begin
				d_blk_n <= d_blk_n - 5'd1;
				if (d_blk_n == 5'd0) d_blk <= 1'b0;
			end
			// fetch (the data side wins the read slot)
			if (i_req) begin
				if (ireg == 2'd1) ia_ok <= 1'b1;
				else if (!(ireg == 2'd2))
					if (il_hit0 || il_hit1) begin
						ia_ok  <= il_ans;
						il_new <= !il_hit1;  // keep the line in use
					end else if (!rp_v && !wb_v && !(d_req && dreg == 2'd0) && !d_blk) begin
						rp_v         <= 1'b1;
						rp_i         <= 1'b1;
						rp_n8        <= (i_m || i_addr[27:24] == 4'h6) && !i_far;
						rp_a         <= {i_far, i_addr[27:5]};
						rp_w         <= i_addr[4:2];
						rp_k         <= 3'd0;
						rp_bad       <= 1'b0;
						il_f         <= il_new;
						il_a[il_new] <= {i_far, i_addr[27:5]};
						il_m[il_new] <= 8'd0;
						if (!busy || f_ack) begin
							busy   <= 1'b1;
							busy_w <= 1'b0;
						end
					end
			end
			// a core that is reset does not ask again
			if (rst7) begin
				rb_v <= 1'b0;
				dl_m <= 16'd0;
				dl_n <= 2'd0;
				st_p <= 1'b0;
				dc_v <= 1'b0;
				m7_w <= 1'b0;
				f_more <= 1'b0;
			end
			// writes invalidate the fetch lines they hit, by any mirror's address
			if (wr_mon)
				for (int n = 0; n < 2; n++)
					if (il_a[n][27:24] == wr_addr[27:24] && il_a[n][16:5] == wr_addr[16:5]) begin
						il_m[n] <= 8'd0;
						// (before its first word a fill has only been asked for, and will read the new word)
						if (rp_v && rp_i && rp_k != 3'd0 && il_f == 1'(n)) rp_bad <= 1'b1;
					end
			if (vram_chg) begin
				il_m[0] <= 8'd0;
				il_m[1] <= 8'd0;
			end
		end
	end

	assign x_req   = xs_busy;
	assign x_burst = xs_busy && !xs_w && fl_k == 2'd0;

	assign x_we    = xs_w;
	wire         sf_push = su_v && da_xa[17:14] != 4'b0110;
	logic [39:0] sf_payload;
	logic [11:0] sf_meta;
	// the store FIFO, in two MLABs
	wire  [ 1:0] sf_ra = (xs_busy && x_done && xs_w) ? sf_rp + 2'd1 : sf_rp;

	gpu2d_mlab #(
		.W    (40),
		.AW   (2),
		.STYLE("MLAB")
	) u_sf (
		.clk,
		.we   (sf_push),
		.waddr(sf_wp),
		.wdata({da_xa[9:2], su_d}),
		.raddr(sf_ra),
		.rdata(sf_payload)
	);
	gpu2d_mlab #(
		.W    (12),
		.AW   (2),
		.STYLE("MLAB")
	) u_sf_meta (
		.clk,
		.we   (sf_push),
		.waddr(sf_wp),

		.wdata({da_xa[17:10], su_be}),
		.raddr(sf_ra),
		.rdata(sf_meta)
	);

	assign sf_q = {sf_meta[11:4], sf_payload[39:32], sf_meta[3:0], sf_payload[31:0]};
	gpu2d_mlab #(
		.W    (32),
		.AW   (4),
		.STYLE("MLAB")
	) u_il (
		.clk,
		.we   (rp_land && rp_i),
		.waddr({il_f, rp_at[2:0]}),
		.wdata(f_rdata),
		.raddr({il_hit1, i_addr[4:2]}),
		.rdata(il_q)
	);
	gpu2d_mlab #(
		.W    (32),
		.AW   (4),
		.STYLE("MLAB")
	) u_dl (
		.clk,
		.we   (rp_land && !rp_i),
		.waddr({dl_a[5], rp_at[2:0]}),
		.wdata(f_rdata),
		.raddr(d_addr[5:2]),
		.rdata(dl_q)
	);
	assign x_addr  = xs_w ? sf_q[51:36] : {fl_a, fl_wi};
	assign x_be    = xs_w ? sf_q[35:32] : 4'hF;
	assign x_wdata = sf_q[31:0];

	assign f_req   = busy;
	assign f_we    = busy_w;

	wire [28:0] f_a = busy_w ? wb_a : rp_i ? {rp_a, rp_at[2:0], 2'b00} : dl_c ? {1'b0, dl_a, 5'd0} : {d_far, d_addr[27:0]};
	assign f_addr  = {{4{f_a[28]}}, f_a[27:0]};

	// a data read goes out with the load's own byte enables (a 16-bit read of a
	// register with read side effects must stay 16 bits); fetch lines read words
	assign f_be    = busy_w ? wb_be : rp_i || rp_n8 ? 4'hF : d_be;
	assign f_n8    = !busy_w && rp_n8;

	assign f_wdata = wb_d;
	assign f_lock  = busy_w ? wb_l : !rp_i && d_lock;

	// ---- answers
	always_comb begin
		unique case (ia_r)
			2'd1:    i_rdata = i_boot_q;
			2'd2:    i_rdata = iq;
			default: i_rdata = il_q;
		endcase
		unique case (ia_r)
			2'd1:    i_rhw = i_hs ? i_boot_q[31:16] : i_boot_q[15:0];
			2'd2:    i_rhw = iqh;
			default: i_rhw = i_hs ? il_q[31:16] : il_q[15:0];
		endcase
		unique case (da_r)
			2'd1:    d_rdata = d_boot_q;
			2'd2:    d_rdata = prot_q ? 32'hFFFF_FFFF : dq;
			default: d_rdata = dl_q;  // the fabric read's word
		endcase
	end
	assign i_ok = ia_v && (ia_r == 2'd2 ? ic_hit || ia_er : ia_ok);
	assign i_wait = ia_m && !ia_ok;
	assign d_ok = da_v && (da_r == 2'd2 ? (da_w ? da_ok : (dc_hit || da_er) && !da_x) : da_ok);
endmodule

// Two ports on one 40-bit RAM of four 10-bit lanes (the ARM7 fetch cache's ways):
// port A writes, port B reads or writes (lane enables); registered read. A read of
// a word written in the same clock is undefined (the M10K's true dual-port mode
// with lanes has no old-data mode); the port never uses such a read.
module nds_tdp40 #(
	parameter int AW = 9
) (
	input  logic          clk,
	input  logic [   3:0] a_we,
	input  logic [AW-1:0] a_addr,
	input  logic [  39:0] a_d,
	input  logic [   3:0] b_we,
	input  logic [AW-1:0] b_addr,
	input  logic [  39:0] b_d,
	output logic [  39:0] b_q
);
	(* ramstyle = "M10K, no_rw_check" *) logic [3:0][9:0] mem[0:(1<<AW)-1];
	// (Quartus's true dual-port template)
	always_ff @(posedge clk) begin
		if (a_we[0]) mem[a_addr][0] <= a_d[9:0];
		if (a_we[1]) mem[a_addr][1] <= a_d[19:10];
		if (a_we[2]) mem[a_addr][2] <= a_d[29:20];
		if (a_we[3]) mem[a_addr][3] <= a_d[39:30];

	end
	always_ff @(posedge clk) begin
		if (b_we[0]) mem[b_addr][0] <= b_d[9:0];
		if (b_we[1]) mem[b_addr][1] <= b_d[19:10];
		if (b_we[2]) mem[b_addr][2] <= b_d[29:20];
		if (b_we[3]) mem[b_addr][3] <= b_d[39:30];
		b_q <= mem[b_addr];

	end
endmodule
