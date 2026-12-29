// The 3D polygon store at the DS's full capacity (2,048 polygons and 6,144 vertices a frame), in external
// memory, with the polygons that cover the current line in an on-chip pool. It sits between gpu3d_geom's
// records (po_*, so_*) and gpu3d_raster's per-line stream (ps_*).
//
// External memory (p_*: main-RAM addresses through nds_mr_arb), double-buffered:
//   0x400000 + bank * 0x100000  headers, 16 bytes per polygon index (2,048)
//   0x408000 + bank * 0x100000  vertex records, 16 bytes each, in arrival order
// A header keeps its polygon's first vertex record number in bits 127:114. Each polygon's vertices are
// written as records of its own (a strip's shared vertices again for every polygon), so a frame within the
// DS's limits writes up to 6,144 + 2 * 2,048 = 10,240 records; with the headers a bank holds 12,288 (192
// KiB).
//
// On chip, for the bank being drawn:
//   - Y table {skip, ytop, ybot} per polygon index, written with each header;
//   - render order (position -> index, from the sort);
//   - arrival lists: per line, the positions whose polygon starts there, in render order, built after the
//     swap (four clocks a position);
//   - a pool of 2^SL polygon slots and 2^CL vertex chunks: the loader reads each polygon once, line by line
//     ahead of the rasterizer, into a slot (its header) and a chain of chunks (its vertices);
//   - two active lists {position, slot} in render order: the polygons of the last line that reach the next.
//
// The writer sends a record as one 4-word block, or two vertex records 2k and 2k+1 of one polygon as an
// 8-word block when both are queued; the loader reads such a pair with one 8-word read.
//
// For line y the fetcher merges the active list with line y's arrivals by position. Each polygon is sent as a
// header and its vertices, then kept for y+1 if it reaches it (y + 1 < ybot) or freed; an end-of-line beat
// follows. A polygon the pool can't hold waits until lines retire, or is dropped when nothing could free
// room. A frame start drains what an unfinished frame left.
module nds_g3d_store #(
	parameter int SL    = 9,
	parameter int CL    = 10,
	parameter int WQ_AW = 6,
	parameter bit DROP  = 1'b1
) (
	input  logic  clk,
	// geometry engine
	input  logic        rst,
	input  logic        po_valid,
	output logic        po_ready,
	input  logic        po_type,
	input  logic [10:0] po_index,
	input  logic        po_wv,  // geom writes word po_wk of the next record
	input  logic  [1:0] po_wk,
	input  logic [31:0] po_wd,
	input  logic        so_we,
	input  logic [10:0] so_pos,
	input  logic [10:0] so_idx,
	input  logic        so_done,
	// rasterizer
	input  logic [11:0] so_count,
	// a frame is being drawn from the on-chip lists: a swap's sort output must wait
	output logic  drawing,
	output logic  lists_bld,  // the swap's lists are being built (a frame started now would find none)
	input  logic  frame_go,   // a frame starts (line 0 next)
	// the raster restarts unfinished (the clock before its frame_go): this frame stops
	input  logic         abort,
	input  logic         ps_line_req,
	input  logic   [7:0] ps_line_y,
	input  logic   [8:0] y_lim,    // the last line it may stream now (3D ring)
	output logic         ps_valid,
	input  logic         ps_ready,
	output logic   [1:0] ps_type,
	output logic [127:0] ps_data,  // a header beat's data (type 0)
	output               logic[127:0]
		ps_vdata,  // a vertex beat's data (type 1), on its own port: no 128-bit header/vertex mux
	// external memory: request held until ack; a read returns 4 words (p_rvalid), 8 with p_n8
	output logic        p_req,
	output logic        p_we,
	output logic [22:2] p_addr,
	output logic [31:0] p_wdata,
	output logic        p_n8,     // an 8-word read or block write
	output logic        p_w4,     // a 4-word block write
	input  logic        p_wnext,  // the block write's word on p_wdata is taken
	input  logic        p_ack,
	input  logic        p_rvalid,
	input  logic [31:0] p_rdata,
	output logic        p_urg     // the write queue is 3/4 full
);

	// ================================================================ write side
	logic         wb;  // bank geom writes
	// vertex records written this bank, counted from 0x800 (their place above the headers), so it serves as
	// the address and as the header's record number unchanged
	logic [ 13:0] vptr;
	logic         building;
	logic [146:0] wh;  // the queue's oldest entry {byte address [22:4], record}
	localparam int QA = WQ_AW;
	localparam bit WB = 1'b1;
	localparam int QN = QA + 1;
	logic [QA-1:0] wq_rp, wq_wp;  // 2^QA entries
	logic [QA:0] wq_n;
	logic [ 1:0] wk;  // word of the record being written
	// The access in flight (or the last one) is the loader's; it changes only as an access starts.

	logic        p_own_l = 1'b1;

	logic        p_busy;
	assign po_ready = wq_n < QN'((1 << QA) - 2) && !building;
	assign p_urg    = wq_n >= QN'(3 << (QA - 2));
	wire           po_go = po_valid && po_ready;
	wire  [  22:4] h_a = {2'b10, wb, 5'd0, po_index};  // 0x400000 + wb * 0x100000 + index * 16
	wire  [  22:4] v_a = {2'b10, wb, 2'b00, vptr};  // + 0x8000 + v * 16 (vptr has the 0x800)
	// the writer's word goes as the block write takes it (p_wnext); the ack then ends the access
	wire           w_step = p_busy && !p_own_l && p_wnext;
	wire           w_done = w_step && wk == 2'd3;
	// the writer's word and entry after this edge
	wire  [   1:0] wk_n = rst ? 2'd0 : wk + 2'(w_step);
	wire  [QA-1:0] wrp_n = rst ? '0 : wq_rp + QA'(w_done);
	logic [  18:0] wq_ha;  // the oldest entry's byte address [22:4]
	logic [  31:0] wq_d;  // ... and word wk of its record, as the writer sends it
	always_ff @(posedge clk) begin
		if (rst) begin
			wb    <= 1'b0;
			vptr  <= 14'h0800;
			wq_rp <= '0;
			wq_wp <= '0;
			wq_n  <= '0;
		end else begin
			if (po_go) begin
				wq_wp <= wq_wp + QA'(1);
				if (po_type) vptr <= vptr + 14'd1;
			end
			// the step as one operand, +1, 0 or -1: one adder
			wq_n  <= wq_n + {{QA{w_done && !po_go}}, w_done ^ po_go};

			wq_rp <= wrp_n;

			if (so_done) begin
				wb   <= !wb;
				vptr <= 14'h0800;
			end

		end
	end

	// The write queue. Geom's words go into entry wq_wp of the word RAM as they are written; the address,
	// vptr and type go with the push. Geom writes the next record's words only after its last push was taken,
	// when up to 2 entries wait: with 4 or more entries, the one being filled is never one that waits.
	logic [31:0] wq_lane [4];
	logic        wq_type;
	logic [13:0] wq_vptr;
	logic [22:4] wq_addr;

	genvar wl;

	// word RAM address {word, entry}; word k is at {k[1], k[1] ^ k[0]} (words 0, 1, 3, 2)
	logic [31:0] wq_w;
	gpu3d_ram #(
		.W    (32),
		.AW   (QA + 2),
		.STYLE("M10K")
	) u_wl (
		.clk,
		.we   (po_wv),
		.waddr({po_wk, wq_wp}),
		.wdata(po_wd),
		.raddr({wk_n[1], wk_n[1] ^ wk_n[0], wrp_n}),
		.rdata(wq_w)
	);
	gpu3d_ram #(
		.W    (34),
		.AW   (QA),
		.STYLE("M10K")
	) u_wa (
		.clk,
		.we   (po_go),
		.waddr(wq_wp),
		.wdata({po_type, po_type ? v_a : h_a, vptr}),
		.raddr(wq_rp),
		.rdata({wq_type, wq_addr, wq_vptr})
	);
	// all four lanes are the word read; only wh's address bits are used
	generate
		for (wl = 0; wl < 4; wl = wl + 1) begin : g_l
			assign wq_lane[wl] = wq_w;
		end
	endgenerate
	// lane 3 is word 2
	assign wq_d = (wk == 2'd2 && !wq_type) ? {wq_vptr, 6'd0, wq_w[11:0]} : wq_w;

	assign wh = {
		wq_addr, wq_type ? wq_lane[3] : {wq_vptr, 6'd0, wq_lane[3][11:0]}, wq_lane[2], wq_lane[1], wq_lane[0]
	};

	assign wq_ha = wh[146:128];

	// The vertex records left in the polygon whose header the writer sent last (its nv, header bits 80:77).
	logic [3:0] w_vrem;
	always_ff @(posedge clk)
		if (rst) w_vrem <= 4'd0;
		else if (w_done) w_vrem <= !wq_type ? wq_d[16:13] : w_vrem - 4'(w_vrem != 4'd0);
	// The oldest entry and the next go as one 8-word block when they are vertex records 2k and 2k+1 of one
	// polygon.

	wire w_pair = wq_type && !wq_vptr[0] && w_vrem >= 4'd2 && wq_n >= (QA + 1)'(2);

	// Y table, render order
	logic [10:0] yt_ra, or_ra, or_q;
	logic [16:0] yt_q;
	// the header's Y bits (107, 104:97, 96:89), taken from the words as written
	logic [ 6:0] yw2;  // word 2 bits 31:25 (header bits 95:89)
	logic [11:0] yw3;  // word 3 bits 11:0 (header bits 107:96)
	always_ff @(posedge clk)
		if (po_wv) begin
			if (po_wk == 2'd2) yw2 <= po_wd[31:25];
			if (po_wk == 2'd3) yw3 <= po_wd[11:0];
		end
	wire [107:89] yh = {yw3, yw2};
	gpu3d_ram #(
		.W (17),
		.AW(11)
	) u_ytab (
		.clk,
		.we   (po_go && !po_type),
		.waddr(po_index),
		.wdata({yh[107], yh[96:89], yh[104:97]}),
		.raddr(yt_ra),
		.rdata(yt_q)
	);

	localparam int ORW = 10;
	logic [ORW-1:0] or_d;
	logic           or_x;  // render order bit 10, read with the link at the same position
	logic           so_we_q;  // the clock after a sort write (so_pos and so_idx still hold)
	always_ff @(posedge clk) so_we_q <= so_we && !rst;

	wire ox_l = (so_we || so_we_q);  // the links' port A is the sort's: the loader waits

	assign or_q = {or_x, or_d[9:0]};
	gpu3d_ram #(
		.W (ORW),
		.AW(11)
	) u_ord (
		.clk,
		.we   (so_we),
		.waddr(so_pos),
		.wdata(so_idx[ORW-1:0]),
		.raddr(or_ra),
		.rdata(or_d)
	);

	// ================================================================ arrival lists
	// A bucket per line {tag, head}; a link per position to the next one. Port A serves the build and the
	// loader, port B the fetcher.
	logic tag;
	logic bk_we, lk_we;
	logic [7:0] bk_wa, bk_ra, bkf_ra;
	logic [22:0] bk_wd, bk_q, bkf_q;
	localparam int LINK_W = 12;
	logic [10:0] lkf_ra;
	logic [LINK_W-1:0] lk_wd, lk_q, lkf_q;

	assign bk_q[10:0]  = '0;
	assign bkf_q[10:0] = '0;
	gpu3d_tdp #(
		.W (12),
		.AW(8)
	) u_heads (
		.clk,
		.a_addr(bk_we ? bk_wa : bk_ra),
		.a_we  (bk_we),
		.a_d   (bk_wd[22:11]),
		.a_q   (bk_q[22:11]),
		.b_addr(bkf_ra),
		.b_q   (bkf_q[22:11])
	);

	// The links. Port A: the build's writes and the loader's reads (the loader waits for ready, so they never
	// overlap); port B: the fetcher. u_lkx holds {render order bit 10, link bits 11:10}: the sort's write
	// keeps the link's bits, the build's keeps the order's.
	localparam int LKW = 10;
	wire [10:0] lk_aa = (so_we || so_we_q ? so_pos : or_ra);
	gpu3d_tdp #(
		.W (LKW),
		.AW(11)
	) u_lk (
		.clk,
		.a_addr(lk_aa),
		.a_we  (lk_we),
		.a_d   (lk_wd[LKW-1:0]),
		.a_q   (lk_q[LKW-1:0]),
		.b_addr(lkf_ra),
		.b_q   (lkf_q[LKW-1:0])
	);

	logic [2:0] x_q, xf_q;

	wire [2:0] x_d = so_we_q ? {so_idx[10], x_q[1:0]} : {x_q[2], lk_wd[11:10]};

	gpu3d_tdp #(
		.W (3),
		.AW(11)
	) u_lkx (
		.clk,
		.a_addr(lk_aa),
		.a_we  (lk_we || so_we_q),
		.a_d   (x_d),
		.a_q   (x_q),
		.b_addr(lkf_ra),
		.b_q   (xf_q)
	);
	assign or_x         = x_q[2];
	assign lk_q[11:10]  = x_q[1:0];
	assign lkf_q[11:10] = xf_q[1:0];

	// position -> slot (the loader writes it, the fetcher reads it)
	logic        sp_we;
	logic [10:0] sp_ra;
	logic [SL+DROP-1:0] sp_wd, sp_q;  // with DROP, the top bit marks a dropped position

	logic        rb;  // bank being drawn
	logic [11:0] rcount;
	logic        ready;  // lists built, the bank's records in memory
	assign lists_bld = building;
	typedef enum logic [2:0] {
		B_IDLE,
		B_CLR,
		B_DRAIN,
		B_ORD,
		B_YT,
		B_BK,
		B_LINK
	} bst_t;
	bst_t        bst;
	logic [10:0] bpos;  // 191..0, then rcount - 1..0
	// one decrement for the walk's step and B_DRAIN's start at rcount - 1
	wire  [10:0] bpos_dec = (bst == B_DRAIN ? rcount[10:0] : bpos) - 11'd1;
	wire  [10:0] bpos_nx = bpos_dec;
	wire  [ 7:0] b_ytop = yt_q[15:8];
	wire         b_take = bst == B_LINK && !yt_q[16] && b_ytop < 8'd192;
	always_ff @(posedge clk) begin
		if (rst) begin
			bst      <= B_IDLE;
			building <= 1'b0;
			tag      <= 1'b0;
			ready    <= 1'b0;
			rb       <= 1'b1;
			rcount   <= 12'd0;
		end else
			case (bst)
				B_IDLE:
				if (so_done) begin
					building <= 1'b1;
					ready    <= 1'b0;
					rb       <= wb;
					rcount   <= so_count;
					tag      <= !tag;
					bpos     <= 11'd191;
					bst      <= B_CLR;
				end
				// every bucket starts empty: one this frame doesn't write would else keep a tag that matches
				// every second frame
				B_CLR: begin
					bpos <= bpos_nx;
					if (bpos == (11'd0)) begin
						bpos <= 11'd0;
						bst  <= B_DRAIN;
					end
				end
				B_DRAIN:
				if (wq_n == '0 && !(p_busy && !p_own_l)) begin
					if (rcount == 12'd0) begin
						building <= 1'b0;
						ready    <= 1'b1;
						bst      <= B_IDLE;
					end else begin

						bpos <= bpos_dec;

						bst  <= B_ORD;
					end
				end
				B_ORD: bst <= B_YT;  // order[bpos]
				B_YT:  bst <= B_BK;  // ytab[index]
				B_BK:  bst <= B_LINK;  // bucket[ytop]
				default: begin  // B_LINK: bpos joins its line
					bpos <= bpos_nx;
					if (bpos == 11'd0) begin
						building <= 1'b0;
						ready    <= 1'b1;
						bst      <= B_IDLE;
					end else bst <= B_ORD;
				end
			endcase
	end
	always_comb begin
		bk_we = b_take;
		bk_wa = b_ytop;
		bk_wd = {tag, bpos[10:0], bpos[10:0]};
		begin
			// Prepending in descending position order gives ascending playback order; the former head becomes
			// the next link.
			lk_we = b_take;
			lk_wd = LINK_W'({bk_q[22] != tag, bk_q[21:11]});
		end
		if (bst == B_CLR) begin
			bk_we = 1'b1;
			bk_wa = bpos[7:0];
			bk_wd = {!tag, 22'd0};
		end
	end

	// ================================================================ pool
	logic fs_pop, fs_push, fs_ok, fc_ok;
	logic fs_busy, fc_busy;  // the free lists refilling after reset or a clear
	logic [SL-1:0] fs_q;

	// The loader writes a header's and a vertex's memory words straight into their lanes: header words 0-2
	// into the next free slot as they arrive (it is taken only once the polygon has room), word 3 with the
	// first chunk once the vertices are in.
	logic          sh_we;
	logic [SL-1:0] sh_ra;
	logic [ 127:0] sh_q;  // header bits 106:0, first chunk in 127:128-CL
	logic [CL-1:0] ch_ra, cn_ra, cn_q;
	logic [115:0] ch_q;
	// A beat is valid from the clock after it is sent, and is the RAM data then: ch_re holds ch_q while a
	// vertex beat waits; a header's slot keeps its address until all the polygon's vertex beats are out.
	logic         ch_re;

	logic [3:0] hl_we, vl_we;  // header, vertex lane written by this beat
	logic [ 1:0] sh_hi;  // header bits 106:105 (lane 2's RAM)
	logic [33:0] hl_wd;  // a header lane's word (lane 2: with header bits 106:105)

	// (generate blocks with their own genvars: Quartus Standard rejects bare module-level for loops)
	genvar hk, vk;

	logic [31:0] hl0, hl1;
	always_ff @(posedge clk) begin

		if (hl_we[0]) hl0 <= hl_wd[31:0];

		if (hl_we[1]) hl1 <= hl_wd[31:0];
	end
	logic [97:0] q;
	gpu3d_ram #(
		.W (98),
		.AW(SL)
	) u_sh (
		.clk,
		.we   (hl_we[2]),
		.waddr(fs_q),
		.wdata({hl_wd, hl1, hl0}),
		.raddr(sh_ra),
		.rdata(q)
	);
	assign sh_q[95:0] = q[95:0];
	assign sh_hi      = q[97:96];

	wire  [CL-1:0] vl_wa;

	// The vertex record is packed: what a lane does not hold goes into the next beat's lane.
	wire  [  30:0] w0 = {p_rdata[31:17], p_rdata[15:0]};
	wire  [  21:0] w23 = {p_rdata[31:26], p_rdata[15:0]};
	logic [   4:0] spill;
	always_ff @(posedge clk) begin

		if (vl_we[0]) spill[0] <= w0[30];
		else if (vl_we[1]) spill[2:0] <= p_rdata[31:29];
		else if (vl_we[3]) spill <= w23[21:17];

	end
	logic [29:0] q0, q1;
	logic [19:0] q3;
	logic [26:0] q2;
	gpu3d_ram_re #(
		.W (30),
		.AW(CL)
	) u_word0 (
		.clk,
		.we   (vl_we[0]),
		.waddr(vl_wa),
		.wdata(w0[29:0]),
		.re   (ch_re),
		.raddr(ch_ra),
		.rdata(q0)
	);
	gpu3d_ram_re #(
		.W (30),
		.AW(CL)
	) u_word1 (
		.clk,
		.we   (vl_we[1]),
		.waddr(vl_wa),
		.wdata({p_rdata[28:0], spill[0]}),
		.re   (ch_re),
		.raddr(ch_ra),
		.rdata(q1)
	);
	gpu3d_ram_re #(
		.W (20),
		.AW(CL)
	) u_word3 (
		.clk,
		.we   (vl_we[3]),
		.waddr(vl_wa),
		.wdata({w23[16:0], spill[2:0]}),
		.re   (ch_re),
		.raddr(ch_ra),
		.rdata(q3)
	);
	gpu3d_ram_re #(
		.W (27),
		.AW(CL)
	) u_word2 (
		.clk,
		.we   (vl_we[2]),
		.waddr(vl_wa),
		.wdata({w23, spill}),
		.re   (ch_re),
		.raddr(ch_ra),
		.rdata(q2)
	);
	// {T, S, B9, G9, R9, F16, z24, y8, x9}
	assign ch_q = {
		q3[18:3],
		q2[20:5],
		q0[29:25],
		{4{q1[0]}},
		q2[3:0],
		q3[19],
		{4{q2[4]}},
		q2[25:21],
		{4{q2[26]}},
		q0[15:0],
		q3[2:0],
		q1[29:19],
		q1[10],
		q0[24:16],
		q1[18:11],
		q1[9:1]
	};

	logic [CL+8:0] sh3_q;
	assign sh_q[127:96] = {sh3_q[CL+8:9], {(21 - CL) {1'b0}}, sh_hi, sh3_q[8:0]};
	logic f_live, f_dead, f_clr, f_clr_go;  // an abandoned frame (below, with lgo)
	logic l_drop;  // DROP: the loader drops the arrival it can't place (the fetcher waits for it)
	logic f_drop;  // DROP: the fetcher's position is a dropped one
	assign drawing = f_live;

	// The free slots and chunks are linked lists, with head and tail pointers and a chunk count. After a
	// reset or clear, fl_init counts the tails up from 0, linking each entry to the next.
	logic [CL-1:0] c_head, c_tail;
	logic [SL-1:0] s_head, s_tail;
	logic [  CL:0] c_n;
	logic          fl_init;
	logic [SL-1:0] fl_slot;  // the polygon's slot (f_slot)
	logic          fl_adv;  // the fetcher is in F_ADV: port A of both link RAMs is the tail's
	logic          fl_free;  // ... and gives the polygon's slot and chunks back

	// ================================================================ loader
	typedef enum logic [3:0] {
		L_IDLE,
		L_LINE,
		L_LINE2,
		L_POS,
		L_POS2,
		L_HREQ,
		L_HDAT,
		L_ROOM,
		L_VREQ,
		L_VDAT,
		L_SLOT,
		L_LINK,
		L_DONE
	} lst_t;
	lst_t       lst;
	logic [8:0] ly;  // line whose arrivals load next; 192: all loaded
	logic       lgo;  // this bank's loading has started
	// The loader started on this bank while no frame was drawing and no frame has started since: if the next
	// swap comes first, its slots and chunks come back as for an abandoned frame.
	logic       l_undrawn;
	// A bank is drawn once per frame until the next swap (a game at 30 fps shows it twice), and every frame
	// frees the slots and chunks it drew, so the loader loads it again for each frame after the first (l_re;
	// the fetcher waits).
	logic l_drawn, l_re;
	// A frame the raster has not finished when the next swap starts is abandoned: its remaining lines go out
	// empty (f_dead), and at the swap both free lists start again once the fetcher is idle (f_clr; the loader
	// waits).
	always_ff @(posedge clk) begin
		if (rst || so_done) begin
			l_drawn <= 1'b0;
			l_re    <= 1'b0;
		end else begin
			if (frame_go) begin
				l_drawn <= 1'b1;
				if (l_drawn) l_re <= 1'b1;
			end
			if (l_re && (lst == L_IDLE || lst == L_LINE || lst == L_DONE)) l_re <= 1'b0;
		end
	end
	logic [10:0] lpos, lidx;
	logic [10:0] lh3;  // header bits 106:96
	logic [3:0] lnv, lk;
	// the pool has lnv (< 16) chunks free, with a 4-bit compare

	wire           fc_room = ((c_n >> 4) != '0 || 4'(c_n) > lnv) && !fl_free;

	logic [  13:0] lv;
	logic [   1:0] lw;
	// beat lw brings word lw_w: a record's words 2 and 3 are swapped in memory (p_wdata below)
	wire  [   1:0] lw_w = {lw[1], lw[1] ^ lw[0]};

	logic [CL-1:0] lc_first;
	// The enables are set as the loader enters L_LINK; position, slot and header hold until L_LINK advances.
	assign sp_wd = !sh_we ? (SL + DROP)'(1) << SL : (SL + DROP)'(s_head);
	gpu3d_ram #(
		.W (SL + DROP),
		.AW(11)
	) u_sp (
		.clk,
		.we   (sp_we),
		.waddr(lpos),
		.wdata(sp_wd),
		.raddr(sp_ra),
		.rdata(sp_q)
	);
	// The remaining header bits ride in lane 2.
	logic [CL+8:0] s_link;  // the head slot's word (its link in the first-chunk field)
	logic [CL-1:0] c_link;  // the head chunk's link
	wire  [CL-1:0] c_tnx = c_tail + 1'b1;

	// port A: the fetcher's header read, or the tail's link; port B: the head's link, or the loaded header
	gpu3d_tdpw u_sh3 (
		.clk,
		.a_addr(fl_init || fl_adv ? s_tail : sh_ra),
		.a_we  (fl_init || fl_free),
		.a_d   ({fl_init ? c_tnx : CL'(fl_slot), 9'd0}),
		.a_q   (sh3_q),
		.b_addr(s_head),
		.b_we  (sh_we),
		.b_d   ({lc_first, lh3[8:0]}),
		.b_q   (s_link)
	);

	// The chunk links. Port A: the fetcher's walk, or the tail's link to a returned polygon's first chunk;
	// port B: the head's link.

	wire fl_cwe = fl_init || fl_free;

	gpu3d_tdp #(
		.W (CL),
		.AW(CL)
	) u_cn (
		.clk,
		.a_addr(fl_init || fl_adv ? c_tail : cn_ra),
		.a_we  (fl_cwe),
		.a_d   (fl_init ? c_tnx : sh_q[127:128-CL]),
		.a_q   (cn_q),
		.b_addr(c_head),
		.b_q   (c_link)
	);

	logic        l_req;
	logic [22:2] l_addr;
	// The read is two vertex records (l_n8); l_sec: on the second one.
	logic l_n8, l_sec;

	assign vl_wa = c_head;
	wire l_ack = p_busy && p_own_l && p_ack;
	wire l_beat = p_rvalid;  // the loader is the only reader
	assign hl_wd = {lh3[10:9], p_rdata};
	always_comb begin
		hl_we = '0;
		vl_we = '0;
		if (l_beat && lst == L_HDAT && lw_w != 2'd3) hl_we[lw_w] = 1'b1;
		if (l_beat && lst == L_VDAT) vl_we[lw_w] = 1'b1;
	end
	always_ff @(posedge clk) begin
		sh_we <= 1'b0;
		sp_we <= 1'b0;
		if (rst || so_done) begin
			lst   <= L_IDLE;
			ly    <= 9'd192;
			l_req <= 1'b0;
			lgo   <= 1'b0;
			l_n8  <= 1'b0;
			l_sec <= 1'b0;
		end else if (l_re && (lst == L_IDLE || lst == L_LINE || lst == L_DONE)) begin
			// the bank is drawn again: load it again from line 0, from a state that holds no slot or chunk
			lst <= L_IDLE;
			ly  <= 9'd192;
			lgo <= 1'b0;
		end else
			case (lst)
				L_IDLE:
				if (ready && !lgo && !f_clr) begin
					lgo <= 1'b1;
					ly  <= 9'd0;
					lst <= L_LINE;
				end
				L_LINE: lst <= L_LINE2;  // bucket[ly]
				L_LINE2:
				if (bk_q[22] == tag) begin
					lpos <= bk_q[21:11];
					lst  <= L_POS;
				end else lst <= L_DONE;
				L_POS:  if (!ox_l) lst <= L_POS2;  // order[lpos]
				L_POS2: begin
					lidx <= or_q;
					lst  <= L_HREQ;
				end
				// the header's words go to the next free slot, so one must be there
				L_HREQ:
				if (fs_ok) begin
					l_req  <= 1'b1;
					l_addr <= {2'b10, rb, 5'd0, lidx, 2'b00};
					lw     <= 2'd0;
					l_n8   <= 1'b0;
					lst    <= L_HDAT;
				end else if (l_drop) begin
					sp_we <= 1'b1;
					lst   <= L_LINK;
				end
				L_HDAT: begin
					if (l_ack) l_req <= 1'b0;
					if (l_beat) begin
						lw <= lw + 2'd1;
						if (lw_w == 2'd3) begin
							lv  <= p_rdata[31:18];
							lh3 <= p_rdata[10:0];
						end
						if (lw_w == 2'd2) begin
							lnv <= p_rdata[16:13];
							lst <= L_ROOM;
						end  // header bits 80:77
					end
				end
				L_ROOM: begin
					lk <= 4'd0;
					if (fs_ok && fc_room) begin
						lst <= L_VREQ;
					end else if (l_drop) begin
						sp_we <= 1'b1;
						lst   <= L_LINK;
					end
				end
				L_VREQ:
				if (fc_ok) begin
					l_req  <= 1'b1;
					l_addr <= {2'b10, rb, 2'b00, lv, 2'b00};
					lw     <= 2'd0;  // lv: the header's record number
					// records lv (even) and lv + 1, both this polygon's, in one 8-word read

					l_n8   <= !lv[0] && lk + 4'd1 < lnv;

					l_sec  <= 1'b0;
					lst    <= L_VDAT;
				end
				L_VDAT: begin
					if (l_ack) l_req <= 1'b0;
					if (l_beat) begin
						lw <= lw + 2'd1;
						if (lw == 2'd3) begin
							if (lk == 4'd0) lc_first <= vl_wa;

							lk    <= lk + 4'd1;
							lv    <= lv + 14'd1;
							// the read's second record follows, into the next free chunk
							l_sec <= l_n8 && !l_sec;
							lst   <= l_n8 && !l_sec ? L_VDAT : lk + 4'd1 == lnv ? L_SLOT : L_VREQ;
						end
					end
				end
				L_SLOT:
				if (!ox_l) begin
					sh_we <= 1'b1;
					sp_we <= 1'b1;
					lst   <= L_LINK;  // link[lpos]
				end
				L_LINK:
				if (lk_q[LINK_W-1]) lst <= L_DONE;
				else begin
					lpos <= lk_q[10:0];
					lst  <= L_POS;
				end
				default: begin  // L_DONE
					if (ly == 9'd191) begin
						ly  <= 9'd192;
						lst <= L_IDLE;
					end else begin
						ly  <= ly + 9'd1;
						lst <= L_LINE;
					end
				end
			endcase
	end
	always_ff @(posedge clk)
		l_undrawn <= !rst && !so_done && !frame_go &&
			(l_undrawn || (lst == L_IDLE && ready && !lgo && !f_clr && !l_re && !f_live));
	assign fs_pop = lst == L_ROOM && fs_ok && fc_room;

	// the loader is past every line
	wire l_through = lgo && lst == L_IDLE;

	// ================================================================ memory port
	// the writer first; one access at a time
	always_ff @(posedge clk) begin
		wk <= wk_n;

		if (rst) begin
			p_busy  <= 1'b0;
			p_own_l <= 1'b1;
		end else if (!p_busy) begin
			if (wq_n != '0 && !(l_req && !p_own_l)) begin
				p_busy  <= 1'b1;
				p_own_l <= 1'b0;
			end else if (l_req) begin
				p_busy  <= 1'b1;
				p_own_l <= 1'b1;
			end
		end else if (p_ack) begin
			if (!p_own_l) begin
				p_busy <= 1'b0;  // the block's ack comes after its last word
			end else p_busy <= 1'b0;
		end
	end
	assign p_req   = p_busy;
	assign p_we    = !p_own_l;
	assign p_addr  = p_own_l ? l_addr : {wq_ha, wk};
	assign p_wdata = wq_d;  // words 0, 1, 3, 2 (the loader needs word 3 first)
	assign p_n8    = p_own_l ? l_n8 : WB;
	assign p_w4    = !p_own_l && !w_pair;

	// ================================================================ fetcher
	typedef enum logic [3:0] {
		F_IDLE,
		F_WAIT,
		F_HEADS,
		F_HEADS2,
		F_PICK,
		F_SP,
		F_SH,
		F_HDR,
		F_VRD,
		F_VOUT,
		F_ADV,
		F_ADV2,
		F_END
	} fst_t;
	fst_t       fst;
	logic [7:0] fy;

	assign f_clr_go = f_clr && fst == F_IDLE && lst == L_IDLE;  // the loader holds no slot or chunk
	logic fquiet;  // draining a frame's leftovers: nothing sent
	logic fa;  // which active list is read this line
	logic [SL:0] fa_n, fb_n, fa_i;
	logic al_we;
	logic [SL:0] al_wa, al_ra;
	logic [10+SL:0] al_q;  // {position, slot}
	logic ha_v, hr_v;  // heads valid: active list, arrivals
	logic [  10:0] hr_p;  // arrival head
	logic          f_arr;
	logic [  10:0] f_pos;
	logic [SL-1:0] f_slot;
	// The kept polygon's {position, slot} come straight from f_pos / f_slot, which hold through the clock of
	// the write.

	gpu3d_ram #(
		.W (11 + SL),
		.AW(SL + 1)
	) u_al (
		.clk,
		.we   (al_we),
		.waddr(al_wa),
		.wdata({f_pos, f_slot}),
		.raddr(al_ra),
		.rdata(al_q)
	);

	logic [   3:0] f_k;
	logic [CL-1:0] f_c;
	logic          f_keep;
	// l_av counts the arrivals of line ly in the pool that the fetcher has not taken. The line's next arrival
	// is in the pool when the loader has passed the line or l_av is not 0.
	logic [  SL:0] l_av;
	wire           f_lyeq = ly == {1'b0, fy};
	wire           f_got = l_through || (lgo && (ly > {1'b0, fy} || (f_lyeq && l_av != '0)));
	logic          rq_v;  // a line asked for, not yet started
	logic [   7:0] rq_y;
	wire           out_free = !ps_valid || ps_ready;
	always_ff @(posedge clk) begin
		if (rst) begin
			f_live <= 1'b0;
			f_dead <= 1'b0;
			f_clr  <= 1'b0;
		end else begin
			if (frame_go) begin
				f_live <= 1'b1;
				f_dead <= 1'b0;
			end else if (fst == F_END && !fquiet && out_free && fy == 8'd191) f_live <= 1'b0;
			if ((so_we || so_done) && f_live && !frame_go) begin
				f_live <= 1'b0;
				f_dead <= 1'b1;
			end
			if (so_done && (f_dead || f_live || l_undrawn)) f_clr <= 1'b1;
			else if (f_clr_go) f_clr <= 1'b0;
			// The raster restarts on a frame the store still draws: its slots and chunks come back as for an
			// abandoned frame (the next frame_go redraws the same bank). An abandoned frame already has its
			// clear from so_done.
			if (abort && f_live && !so_done) begin
				f_live <= 1'b0;
				f_clr  <= 1'b1;
			end
		end
	end

	wire [  10:0] ha_p = al_q[10+SL:SL];
	wire [SL-1:0] ha_s = al_q[SL-1:0];
	wire          f_take = fst == F_PICK && (ha_v || hr_v) && !(ha_v && (!hr_v || ha_p < hr_p)) && f_got;
	// The fetcher waits for the line's next arrival while the loader waits for room for it: nothing can move
	// until the next swap, so the arrival is dropped. (Free lists still refilling are not a full pool.)
	assign l_drop = fst == F_PICK && hr_v && !(ha_v && ha_p < hr_p) && !f_got && f_lyeq && lgo && !fs_busy &&
		!fc_busy && !ox_l;

	always_ff @(posedge clk)
		if (rst || so_done || lst == L_IDLE || lst == L_DONE) l_av <= '0;

		else l_av <= l_av + {{SL{f_take && f_lyeq && lst != L_LINK}}, (f_take && f_lyeq) ^ (lst == L_LINK)};

	always_comb begin
		yt_ra  = or_q;
		// The build reads order[bpos] in B_ORD and needs it on the port until B_BK, where it addresses the
		// Y-table read that B_LINK uses. The loader, the other user, never runs while the lists build.
		or_ra  = (bst == B_ORD || bst == B_YT || bst == B_BK || bst == B_LINK) ? bpos[10:0] : lpos;
		bk_ra  = (bst == B_BK || bst == B_LINK) ? b_ytop : ly[7:0];

		bkf_ra = fy;
		lkf_ra = hr_p;
		sp_ra  = hr_p;
		sh_ra  = f_slot;
		ch_ra  = f_c;
		cn_ra  = f_c;
		al_ra  = {fa, fa_i[SL-1:0]};
	end
	assign fs_push = fst == F_ADV && !f_keep && !f_drop;
	// In F_ADV f_c is still the polygon's last chunk and sh_q its header (vertex count, first chunk): the
	// tails' links name its slot and first chunk, and the tails move to its slot and last chunk.
	assign fl_adv  = fst == F_ADV;
	assign fl_slot = f_slot;
	assign fl_free = fs_push;

	assign fs_q    = s_head;
	assign fs_ok   = !fl_init && s_head != s_tail;
	assign fs_busy = fl_init;
	assign fc_ok   = 1'b1;
	assign fc_busy = fl_init;

	always_ff @(posedge clk) begin
		if (rst || f_clr_go) begin
			fl_init <= 1'b1;
			c_head  <= '0;
			c_tail  <= '0;
			s_head  <= '0;
			s_tail  <= '0;
			c_n     <= '0;
		end else if (fl_init) begin
			if (&c_tail) begin
				fl_init <= 1'b0;
				c_n     <= {1'b1, {CL{1'b0}}};
			end else begin
				c_tail <= c_tnx;
				s_tail <= c_tnx[SL-1:0];
			end
		end else begin
			// a chunk is full: the next one is the head's link
			if (lst == L_VDAT && l_beat && lw == 2'd3) c_head <= c_link;
			if (sh_we) s_head <= s_link[9+:SL];
			if (fl_free) begin
				s_tail <= f_slot;

				c_tail <= f_c;

			end
			// (the loader takes no room in a clock that returns some: fc_room)

			if (fl_free || fs_pop) c_n <= fl_free ? c_n + (CL + 1)'(sh_q[80:77]) : c_n - (CL + 1)'(lnv);

		end
	end

	assign ch_re    = !(ps_valid && !ps_ready && ps_type == 2'd1);
	// gpu3d_front takes a header's fields from ps_data on type 0 beats and a vertex's from ps_vdata on type 1
	assign ps_data  = {21'd0, sh_q[106:0]};
	assign ps_vdata = {12'd0, ch_q};

	wire [7:0] f_ybot = sh_q[104:97];
	// the polygon reaches the next line, fy + 1 < ybot, as ybot - fy >= 2 from one subtract
	wire [9:0] f_yd = {2'b0, f_ybot} - {2'b0, fy};
	always_ff @(posedge clk) begin
		al_we <= 1'b0;
		if (ps_valid && ps_ready) ps_valid <= 1'b0;
		if (ps_line_req) begin
			rq_v <= 1'b1;
			rq_y <= ps_line_y;
		end
		if (rst || abort && (f_live || f_dead)) begin
			// the stopped frame's beat, line request and lists go; its slots come back by f_clr
			fst      <= F_IDLE;
			fa       <= 1'b0;
			fa_n     <= '0;
			fb_n     <= '0;
			ps_valid <= 1'b0;
			fquiet   <= 1'b0;
			rq_v     <= 1'b0;
			ha_v     <= 1'b0;
			hr_v     <= 1'b0;
		end else
			case (fst)
				F_IDLE: begin
					if (f_clr) begin
						fa_n <= '0;
						fb_n <= '0;
					end  // the abandoned frame's lists go
					else if (frame_go && fa_n != '0) begin
						fquiet <= 1'b1;
						fst    <= F_HEADS;
						fa_i   <= '0;
						hr_v   <= 1'b0;
					end else if (rq_v && !ps_line_req) begin
						fy     <= rq_y;
						rq_v   <= 1'b0;
						fquiet <= 1'b0;
						fst    <= f_dead ? F_END : F_WAIT;
					end
				end
				F_WAIT: begin
					// the line's arrivals loaded and the 3D ring has room
					if (!l_re && (!ready || (lgo && (l_through || ly > {1'b0, fy} || ly == {1'b0, fy}) &&
											 {1'b0, fy} <= y_lim))) begin
						fa_i <= '0;
						fst  <= F_HEADS;
					end
				end
				F_HEADS: fst <= F_HEADS2;  // active head, bucket[fy]
				F_HEADS2: begin
					ha_v <= fa_i < fa_n;
					if (!fquiet) begin
						hr_v <= ready && lgo && bkf_q[22] == tag;
						hr_p <= bkf_q[21:11];
					end
					fst <= F_PICK;
				end
				F_PICK: begin
					f_drop <= 1'b0;
					if (!ha_v && !hr_v) fst <= F_END;
					else if (ha_v && (!hr_v || ha_p < hr_p)) begin
						f_arr  <= 1'b0;
						f_pos  <= ha_p;
						f_slot <= ha_s;
						fst    <= F_SH;
					end else if (f_got) begin
						f_arr <= 1'b1;
						f_pos <= hr_p;
						fst   <= F_SP;  // position -> slot
					end
				end
				F_SP: begin
					f_slot <= SL'(sp_q);
					f_drop <= sp_q[SL+DROP-1];
					// a dropped position: no beats, not kept, no slot back
					if (sp_q[SL+DROP-1]) begin
						f_keep <= 1'b0;
						fst    <= F_ADV;
					end else fst <= F_SH;
				end
				F_SH:    fst <= F_HDR;  // slot header
				F_HDR:
				if (out_free || fquiet) begin
					if (!fquiet) begin
						ps_valid <= 1'b1;
						ps_type  <= 2'd0;
					end
					f_k    <= sh_q[80:77];
					f_c    <= sh_q[127:128-CL];

					f_keep <= !fquiet && !f_yd[9] && f_yd[8:1] != 8'd0;

					fst    <= F_VRD;
				end
				F_VRD:   fst <= F_VOUT;  // chunk and its link
				F_VOUT:
				if (out_free || fquiet) begin
					if (!fquiet) begin
						ps_valid <= 1'b1;
						ps_type  <= 2'd1;
					end
					if (f_k != 4'd1) f_c <= cn_q;  // the last chunk is the tail to be
					f_k <= f_k - 4'd1;
					fst <= f_k == 4'd1 ? F_ADV : F_VRD;
				end
				F_ADV: begin
					if (f_keep) begin
						al_we <= 1'b1;
						al_wa <= {!fa, fb_n[SL-1:0]};
						fb_n  <= fb_n + 1'b1;
					end
					if (!f_arr) begin
						fa_i <= fa_i + 1'b1;
						fst  <= F_ADV2;
					end else if (lkf_q[LINK_W-1]) begin
						hr_v <= 1'b0;
						fst  <= F_PICK;
					end else fst <= F_ADV2;  // link[hr_p]
				end
				F_ADV2: begin
					if (f_arr) begin
						hr_p <= lkf_q[10:0];
						fst  <= F_PICK;
					end else begin
						ha_v <= fa_i < fa_n;
						fst  <= F_PICK;
					end  // the next active entry is read
				end
				default: begin  // F_END
					if (fquiet) begin
						fa     <= !fa;
						fa_n   <= '0;
						fb_n   <= '0;
						fquiet <= 1'b0;
						fst    <= F_IDLE;
					end else if (out_free) begin
						ps_valid <= 1'b1;
						ps_type  <= 2'd3;
						fa       <= !fa;
						fa_n     <= fb_n;
						fb_n     <= '0;
						fst      <= F_IDLE;
					end
				end
			endcase
	end

endmodule
