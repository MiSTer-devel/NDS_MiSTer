// 3D of the DS. gpu3d_geom takes the ARM9's GX writes (0x400-0x7FF) and makes polygon records and, at each
// swap, their render order; gpu3d_raster draws lines. This wrapper holds what lies between them: the render
// registers 0x320-0x3BF, latched at VBlank; the polygon store (nds_g3d_store, in external memory), which
// streams each line's polygons to the raster; the texture and texture-palette caches in front of the VRAM
// block port; and the ring of finished 3D lines that the 2D engine reads as BG0.
// Frames start at line 215.
module nds_gpu3d
	import gpu2d_pkg::*;
#(
	parameter bit GX_SKID2 = 1'b1,
	parameter bit IO_CR    = 1'b1
) (
	input  logic  clk,
	input  logic  clk_2x,  // 2 x clk, phase 0
	input         logic[6:0]
		ss_gxpage,  // save states: register-file page seen in the register window (0: the DS's own)
	input  logic        rst,
	input  logic        tick,
	input  logic        geom_en,   // POWCNT1 bit 3
	input  logic        rend_en,   // POWCNT1 bit 2; clear, 0x330 to 0x3BF keep their values
	input  logic        vblank,    // one-clock pulse: line 192 starts
	input  logic        line215,   // one-clock pulse: line 215 starts
	input  logic        sw_close,  // pulse: the late-swap window closes (some lines after 215)
	input  logic        sw_lim,    // pulse: the frame start waits no longer
	input  logic [15:0] disp3dcnt,
	// ARM9 I/O 0x320-0x7FF: io_req for one clock, io_ack when done
	input  logic        io_req,
	input  logic        io_cr,  // io_req on 0x340-0x35F, straight from nds_fabric
	input  logic        io_we,
	input  logic  [3:0] io_be,
	input  logic [11:2] io_addr,
	input  logic [31:0] io_wdata,
	output logic        io_ack,
	// A DMA unit's posted word to the GX FIFO or a command port: io_addr / io_wdata with dx_valid instead of
	// io_req, no io_ack. dx_ready while no posted word waits in the skid register.
	output logic [31:0] io_rdata,
	input  logic        dx_valid,
	output logic        dx_ready,
	output logic        dx_idle,  // no posted word pending: the ARM9's 3D accesses may go
	output logic        irq_gxfifo,
	output logic        dma_gx_low,
	output logic        ovf_set,
	output logic        udf_set,  // DISP3DCNT bit 12: a 3D line was composed before it was finished
	// external memory for the polygon store, in main-RAM words (through nds_mr_arb)
	output logic        p_req,
	output logic        p_we,
	output logic        p_urg,  // the store's write queue is nearly full
	output logic [22:2] p_addr,
	output logic [31:0] p_wdata,
	output logic        p_n8,   // a block of 4 words with p_w4
	output logic        p_w4,
	input  logic        p_wnext,
	input  logic        p_ack,
	input  logic        p_rvalid,
	input  logic [31:0] p_rdata,
	// VRAM block reads for the texture caches (through nds_blk_arb)
	input  logic        vram_wr,  // any VRAM write: flushes the caches
	output logic        t_req,
	output blk_t        t_blk,
	output logic        t_half,   // the block is 16 bytes: two beats from t_word
	output logic  [1:0] t_word,   // the block's first 64-bit beat
	input  logic        t_ack,
	input  logic        t_rvalid,
	input  logic [63:0] t_rdata,
	// 3D layer for the 2D engine
	input  logic       l3d_go,  // engine A's BG job for line l3d_line starts
	input  logic [7:0] l3d_line,
	input  logic [7:0] l3d_raddr,
	// the 3D line ring's memory port: block writes of 8 consecutive words (rg_wack per word) and 32-byte
	// block reads (rg_rack, then 8 rg_rvalid)
	output logic [31:0] l3d_rdata,
	output logic        rg_wreq,
	output logic [23:0] rg_waddr,  // word address
	output logic        rg_wlast,  // this write ends a block shorter than 8 words
	output logic [31:0] rg_wdata,
	input  logic        rg_wack,
	output logic        rg_rreq,
	output logic        rg_hurry,  // the read of the line now needed is late
	output logic [23:0] rg_raddr,
	input  logic        rg_rack,
	input  logic        rg_rvalid,
	input  logic [31:0] rg_rdata,
	// the shared write FIFO's fill and pop count
	input  logic [8:0] rg_wfill,
	input  logic [8:0] rg_wpcnt,
	input  logic       rg_wdrained,  // all ring writes so far have reached the memory controller
	// swap events: the DS model takes a swap at VBlank, the engine's sort of a swap ends, a frame starts
	output logic  ev_swtake,
	output logic  ev_swdone,
	output logic  ev_frgo
);
	// ------------------------------------------------------------------ I/O
	// 0x320-0x3BF is answered here in the next clock; 0x400-0x7FF goes to the geometry engine: writes are
	// held
	// while it signals io_wait, reads wait for its ack.
	wire own = io_addr[11:10] == 2'b00;  // 0x000-0x3FF
	logic g_req, g_we, g_busy, g_rd;
	logic        g_dx;  // the word in g_* is a posted DMA word (dx_valid): no io_ack
	// A posted word that arrives while g_* holds another waits in sk_*, and moves to g_* the clock after that
	// one completes (the engine's front needs a clock between a write's completion and the next word).
	logic        sk_v;
	logic [ 3:0] sk_be;
	logic [ 9:2] sk_addr;
	logic [31:0] sk_wdata;
	logic [20:0] sk_pre;
	// Posted words are spaced by the DS's cost of the word before: 1 + the FIFO entries it made, in 33 MHz
	// cycles. fl_t counts clocks since the last word was taken (saturating), fl_n holds its entry count.
	logic [ 3:0] fl_t;
	logic [ 2:0] fl_n;
	logic [ 2:0] g_wents;
	logic        g_wait;
	wire         g_cmpl = g_busy && !g_rd && !g_wait;  // the write in g_* completes this clock
	wire  [ 2:0] fl_ne = g_cmpl ? g_wents : fl_n;

	wire  [ 3:0] fl_lim = fl_ne == 3'd4 ? 4'd10 : fl_ne == 3'd3 ? 4'd8 : fl_ne == 3'd2 ? 4'd6 : 4'd4;

	wire         fl_ok = fl_t >= fl_lim;

	wire         g_wngo;

	// (ng_take is tied low: a posted word is not taken in the clock the one before completes)
	wire         ng_cond = g_dx && g_busy && g_wngo;
	wire         ng_take = 1'b0;
	// g_* takes a posted word this clock, from the skid first, else straight from the fabric
	wire         s2_load = (!g_busy || ng_cond) && fl_ok;

	wire         s2_fromsk = s2_load && sk_v;

	wire         s2_fromfab = s2_load && !s2_fromsk && dx_valid;

	wire         g_pload = s2_fromsk || s2_fromfab;
	assign dx_ready = !sk_v;

	assign dx_idle  = !g_busy && !sk_v;
	logic [3:0] g_be;
	logic [9:2] g_addr;
	logic [31:0] g_wdata, g_rdata;
	// the engine's decode of a packed command word, registered with g_wdata (timing)
	logic [20:0] g_wpre, io_pre;
	gpu3d_gxpre u_gxpre (
		.d  (io_wdata),
		.pre(io_pre)
	);
	logic g_ack;

	logic [31:0] clear_attr1, clear_attr2, fog_color;
	logic [14:0] fog_offset;
	logic [ 4:0] alpharef_val;
	// Table words (edge colours 0x330-0x33F, fog 0x360-0x37F, toon 0x380-0x3BF) are kept in a byte-enabled
	// RAM at index addr[7:2] and copied into the raster's tables at VBlank.
	logic [ 3:0] tw_we;
	logic [ 5:0] tr_a;
	logic [31:0] tr_q;

	assign tw_we = (io_req && io_we && own && rend_en && io_addr[9:8] == 2'b11 &&
					(io_addr[7:4] == 4'h3 || io_addr[7:5] == 3'b011 || io_addr[7:6] == 2'b10)) ? io_be : 4'd0;
	nds_sdp_ram #(
		.AW(6)
	) u_tab (
		.clk,
		.we   (tw_we),
		.waddr(io_addr[7:2]),
		.wdata(io_wdata),
		.raddr(tr_a),
		.rdata(tr_q)
	);

	logic [5:0] rdl;
	always_ff @(posedge clk) begin
		io_ack <= 1'b0;
		if (rst) begin
			g_busy       <= 1'b0;
			g_req        <= 1'b0;
			g_dx         <= 1'b0;
			sk_v         <= 1'b0;
			fl_t         <= 4'd15;
			fl_n         <= 3'd0;
			clear_attr1  <= 32'd0;
			clear_attr2  <= 32'h7FFF;  // the farthest: some games never set it
			fog_color    <= 32'd0;
			fog_offset   <= 15'd0;
			alpharef_val <= 5'd0;
		end else begin
			// the same registers as below, written from io_cr
			if (io_cr && io_we && rend_en)
				case (io_addr[4:2])
					3'd0: if (io_be[0]) alpharef_val <= io_wdata[4:0];
					3'd4: for (int b = 0; b < 4; b++) if (io_be[b]) clear_attr1[b*8+:8] <= io_wdata[b*8+:8];
					3'd5: for (int b = 0; b < 4; b++) if (io_be[b]) clear_attr2[b*8+:8] <= io_wdata[b*8+:8];
					3'd6: for (int b = 0; b < 4; b++) if (io_be[b]) fog_color[b*8+:8] <= io_wdata[b*8+:8];
					3'd7: begin
						if (io_be[0]) fog_offset[7:0] <= io_wdata[7:0];
						if (io_be[1]) fog_offset[14:8] <= io_wdata[14:8];
					end
					default: ;
				endcase
			if (io_req && own) begin
				io_ack   <= 1'b1;
				io_rdata <= io_addr[9:2] == 8'hC8 ? {26'd0, rdl} : 32'd0;  // 0x320 RDLINES_COUNT
				if (io_we && !IO_CR) begin
					case (io_addr[9:2])
						8'hD0: if (io_be[0]) alpharef_val <= io_wdata[4:0];  // 0x340
						8'hD4:
						for (int b = 0; b < 4; b++) if (io_be[b]) clear_attr1[b*8+:8] <= io_wdata[b*8+:8];
						8'hD5:
						for (int b = 0; b < 4; b++) if (io_be[b]) clear_attr2[b*8+:8] <= io_wdata[b*8+:8];
						8'hD6:
						for (int b = 0; b < 4; b++) if (io_be[b]) fog_color[b*8+:8] <= io_wdata[b*8+:8];
						8'hD7: begin
							if (io_be[0]) fog_offset[7:0] <= io_wdata[7:0];
							if (io_be[1]) fog_offset[14:8] <= io_wdata[14:8];
						end
						default: ;
					endcase
				end
			end else if (io_req || (dx_valid && !g_busy && !GX_SKID2)) begin
				g_busy <= 1'b1;
				g_req  <= 1'b1;
				g_rd   <= !io_we;
				g_dx   <= dx_valid;

			end
			if (g_busy) begin
				if (g_rd) begin
					g_req <= 1'b0;
					if (g_ack) begin
						g_busy   <= 1'b0;
						io_ack   <= 1'b1;
						io_rdata <= g_rdata;
					end
				end else if (!g_wait) begin
					g_req    <= 1'b0;
					g_busy   <= 1'b0;
					io_ack   <= !g_dx;
					io_rdata <= 32'd0;
				end
			end
			// take the next posted word in the clock this one completes
			if (ng_take && dx_valid) begin
				g_busy  <= 1'b1;
				g_req   <= 1'b1;
				g_rd    <= 1'b0;
				g_dx    <= 1'b1;

				g_we    <= io_we;
				g_be    <= io_be;
				g_addr  <= io_addr[9:2];
				g_wdata <= io_wdata;
				g_wpre  <= io_pre;

			end
			// the skid's word, or the fabric's straight, into g_*; else the fabric's into the skid
			if (s2_fromsk) begin
				g_busy <= 1'b1;
				g_req  <= 1'b1;
				g_rd   <= 1'b0;
				g_dx   <= 1'b1;

				sk_v   <= 1'b0;
			end else if (s2_fromfab) begin
				g_busy <= 1'b1;
				g_req  <= 1'b1;
				g_rd   <= 1'b0;
				g_dx   <= 1'b1;

			end
			// Data and address load whenever g_* is empty or empties, so the late signals form only one
			// enable. A load with no word behind it is not marked valid (g_req, g_busy).
			if ((!g_busy || ng_cond && fl_ok)) begin

				g_we    <= sk_v || io_we;
				g_be    <= sk_v ? sk_be : io_be;
				g_addr  <= sk_v ? sk_addr : io_addr[9:2];
				g_wdata <= sk_v ? sk_wdata : io_wdata;
				g_wpre  <= sk_v ? sk_pre : io_pre;

			end
			if (dx_valid && !s2_fromfab) sk_v <= 1'b1;
			// The skid loads in every clock it is empty: it is read only with sk_v, and the fabric hands a
			// word over only while it is empty (dx_ready). This keeps the engine's late g_wait out of its
			// enable (timing).

			if (!sk_v) begin
				sk_be    <= io_be;
				sk_addr  <= io_addr[9:2];
				sk_wdata <= io_wdata;
				sk_pre   <= io_pre;
			end

			if (g_pload) fl_t <= 4'd1;
			else if (fl_t != 4'd15) fl_t <= fl_t + 4'd1;
			if (g_cmpl) fl_n <= g_wents;
		end
	end

	// ------------------------------------------------------------- geometry
	logic po_valid, po_ready, po_type, so_we, so_done;
	logic s_draw;  // a swap's sort output must wait
	logic st_draw;  // the store is drawing a frame

	// Late swap: the window in which the engine's sort may replace the store's lists stays open from VBlank
	// until sw_close or the frame start. The frame start waits while the engine owes a swap or sorts, or
	// while the store still builds the swap's lists (a frame started then would draw its first lines empty),
	// until sw_lim at most.
	logic sw_busy;  // the engine owes a swap or sorts
	logic st_bld;  // the swap's lists are being built
	logic sw_open, sw_hok;  // the window is open; the frame start may still wait
	always_ff @(posedge clk) begin
		sw_open <= !rst && (vblank || (sw_open && !sw_close));
		sw_hok  <= !rst && (vblank || (sw_hok && !sw_lim));
	end
	logic fg_vb;  // a frame has started since VBlank
	logic fg_pend;  // line 215 has come, the frame start waits
	wire  fg_req = (line215 || fg_pend) && rend_en && geom_en;

	wire  fg_simhold = 1'b0;

	wire  fg_hold = ((sw_busy || st_bld) && sw_hok) || fg_simhold;
	wire  fg_now = fg_req && !fg_hold;  // the frame starts
	always_ff @(posedge clk) fg_pend <= !rst && fg_req && fg_hold;
	// Before the frame start, a sort may run while the window is open. After it, once the store has drawn
	// that frame, so a late engine does not stay a frame behind.
	assign s_draw = (fg_vb ? st_draw : !sw_open);

	logic [10:0] po_index, so_pos, so_idx;
	logic        po_wv;
	logic [ 1:0] po_wk;
	logic [31:0] po_wd;
	logic [11:0] so_count;

	// the polygon store's memory port

	logic q_wreq, q_wack, q_rreq, q_rack, q_rvalid;
	logic sm_req, sm_we, sm_ack, sm_rvalid, sm_urg, sm_n8, sm_w4, sm_wnext;
	logic [22:2] sm_addr;
	logic [31:0] sm_wdata, sm_rdata;

	assign p_req     = sm_req;
	assign p_we      = sm_we;
	assign p_addr    = sm_addr;
	assign p_wdata   = sm_wdata;
	assign p_urg     = sm_urg;
	assign p_n8      = sm_n8;
	assign p_w4      = sm_w4;
	assign sm_wnext  = p_wnext;
	assign sm_ack    = p_ack;
	assign sm_rvalid = p_rvalid;
	assign sm_rdata  = p_rdata;

	logic [23:0] q_waddr, q_raddr;
	logic [31:0] q_wdata;
	gpu3d_geom u_geom (
		.ss_gxpage,
		.clk,
		.clk_2x,
		.rst,
		.tick,
		.geom_en,
		.vblank,
		.io_req  (g_req),
		.io_we   (g_we),
		.io_be   (g_be),
		.io_addr (g_addr),
		.io_wdata(g_wdata),
		.io_wpre (g_wpre),
		.io_rdata(g_rdata),
		.io_ack  (g_ack),
		.io_wait (g_wait),
		.io_wngo (g_wngo),
		.io_wents(g_wents),
		.irq_gxfifo,
		.dma_gx_low,
		.ovf_set,
		.po_valid,
		.po_ready,
		.s_draw,
		.po_type,
		.po_index,
		.po_wv,
		.po_wk,
		.po_wd,
		.so_we,
		.so_pos,
		.so_idx,
		.so_done,
		.so_count,
		.sw_busy,
		.sw_take (ev_swtake),
		.dbg_idle()
	);

	logic ps_line_req, ps_valid, ps_ready;
	logic [7:0] ps_line_y;
	logic [1:0] ps_type;
	logic [127:0] ps_data, ps_vdata;
	// Line y may be streamed once it is at most 2^RB - 2 lines ahead of the line the 2D engine composes.

	wire  [8:0] y_lim_rg;
	wire  [8:0] y_lim = y_lim_rg;
	logic       frame_go;
	logic       r_busy;
	// a frame start that finds the raster busy restarts it, and the store drops the old frame
	wire        r_abort = fg_now && r_busy;

	// polygon store and per-line fetcher
	nds_g3d_store u_store (
		.clk,
		.rst,
		.po_valid,
		.po_ready,
		.po_type,
		.po_index,
		.po_wv,
		.po_wk,
		.po_wd,
		.so_we,
		.so_pos,
		.so_idx,
		.so_done,
		.so_count,
		.drawing  (st_draw),
		.lists_bld(st_bld),
		.frame_go,
		.abort    (r_abort),
		.ps_line_req,
		.ps_line_y,
		.y_lim,
		.ps_valid,
		.ps_ready,
		.ps_type,
		.ps_data,
		.ps_vdata,
		.p_req    (sm_req),
		.p_we     (sm_we),
		.p_addr   (sm_addr),
		.p_wdata  (sm_wdata),
		.p_n8     (sm_n8),
		.p_w4     (sm_w4),
		.p_wnext  (sm_wnext),
		.p_ack    (sm_ack),
		.p_rvalid (sm_rvalid),
		.p_rdata  (sm_rdata),
		.p_urg    (sm_urg)
	);

	// ---------------------------------------------- render state and tables
	logic [15:0] r_dispcnt;
	logic [ 4:0] r_alpharef;
	logic [31:0] r_clear_attr1;
	logic [14:0] r_clear_depth;
	logic [15:0] r_clear_off;
	logic [20:0] r_fog_color;
	logic [14:0] r_fog_offset;
	logic        tbl_we;
	logic [ 1:0] tbl_sel;
	logic [ 4:0] tbl_addr;
	logic [14:0] tbl_data;
	// table copy: words 12-15 (edge) and 24-47 (fog, toon), four steps a word
	logic cp_on, cp_v;
	logic [5:0] cp_w, cp_wq;
	logic [1:0] cp_k, cp_kq;
	assign tr_a = cp_w;
	always_ff @(posedge clk) begin
		tbl_we <= 1'b0;
		if (rst) begin
			cp_on         <= 1'b0;
			cp_v          <= 1'b0;
			r_dispcnt     <= 16'd0;
			r_alpharef    <= 5'd0;
			r_clear_attr1 <= 32'd0;
			r_clear_depth <= 15'd0;
			r_clear_off   <= 16'd0;
			r_fog_color   <= 21'd0;
			r_fog_offset  <= 15'd0;
		end else begin
			if (vblank && geom_en && rend_en) begin
				r_dispcnt     <= disp3dcnt;
				r_alpharef    <= disp3dcnt[2] ? alpharef_val : 5'd0;
				r_clear_attr1 <= clear_attr1;
				r_clear_depth <= clear_attr2[14:0];
				r_clear_off   <= clear_attr2[31:16];
				r_fog_color   <= fog_color[20:0];
				r_fog_offset  <= fog_offset;
				cp_on         <= 1'b1;
				cp_w          <= 6'd12;
				cp_k          <= 2'd0;
			end else if (cp_on) begin
				cp_k <= cp_k + 2'd1;
				if (cp_k == 2'd3) begin
					cp_w <= cp_w == 6'd15 ? 6'd24 : cp_w + 6'd1;
					if (cp_w == 6'd47) cp_on <= 1'b0;
				end
			end
			// the RAM answers a clock later
			cp_v  <= cp_on;
			cp_wq <= cp_w;
			cp_kq <= cp_k;
			if (cp_v) begin
				if (cp_wq < 6'd24) begin  // edge: two entries a word
					tbl_we   <= !cp_kq[1];
					tbl_sel  <= 2'd1;
					tbl_addr <= {2'd0, cp_wq[1:0], cp_kq[0]};
					tbl_data <= cp_kq[0] ? tr_q[30:16] : tr_q[14:0];
				end else if (cp_wq < 6'd32) begin  // fog density: four a word
					tbl_we   <= 1'b1;
					tbl_sel  <= 2'd2;
					tbl_addr <= {cp_wq[2:0], cp_kq};
					tbl_data <= {8'd0, tr_q[cp_kq*8+:7]};
				end else begin  // toon: two a word
					tbl_we   <= !cp_kq[1];
					tbl_sel  <= 2'd0;
					tbl_addr <= {cp_wq[3:0], cp_kq[0]};
					tbl_data <= cp_kq[0] ? tr_q[30:16] : tr_q[14:0];
				end
			end
		end
	end

	// ------------------------------------------------------------ rasterizer
	logic tex_req, tex_valid, pal_req, pal_valid;
	logic [18:0] tex_addr;
	logic [16:0] pal_addr;
	logic [15:0] tex_data, pal_data;
	logic px_valid;
	logic [7:0] px_x, px_y;
	logic [22:0] px_color;

	always_ff @(posedge clk) frame_go <= !rst && fg_now;
	assign ev_swdone = so_done;
	assign ev_frgo   = frame_go;
	always_ff @(posedge clk) fg_vb <= !rst && !vblank && (fg_vb || frame_go);
	logic tc_v, pc_v;

	// A raster restarted in the middle of a frame stays in reset, and its frame start waits, until the caches
	// have answered the requests of the frame it gave up (nds_g3d_tcp hold).
	logic r_hold, r_fs;
	wire r_start = (frame_go || r_fs) && !r_hold;
	always_ff @(posedge clk) r_fs <= !rst && r_hold && (frame_go || r_fs);
	assign tex_valid = tc_v;
	logic        tex_valid_r;
	logic [15:0] tex_data_r;

	assign tex_valid_r = tex_valid;
	assign tex_data_r  = tex_data;

	assign pal_valid   = pc_v;
	logic r_ps_valid, r_ps_ready;

	wire stall_en = 1'b1;

	assign r_ps_valid = ps_valid && stall_en;
	assign ps_ready   = r_ps_ready && stall_en;

	wire         fp_hold;
	logic [ 7:0] fp_line;
	logic        r_fp_act;

	logic [ 1:0] ll_slot;

	logic [22:0] ll_q;
	logic        ll_ack;
	gpu3d_raster u_raster (
		.clk,
		.rst        (rst || r_abort || r_hold),
		.dispcnt    (r_dispcnt),
		.alpharef   (r_alpharef),
		.clear_attr1(r_clear_attr1),
		.clear_depth(r_clear_depth),
		.clear_off  (r_clear_off),
		.fog_color  (r_fog_color),
		.fog_offset (r_fog_offset),
		.tbl_we,
		.tbl_sel,
		.tbl_addr,
		.tbl_data,
		.frame_start(r_start),
		.busy       (r_busy),
		.px_hold    (fp_hold),
		.fp_line,
		.fp_act     (r_fp_act),
		.ll_slot,
		.ll_ack,
		.ll_q,
		.ps_line_req,
		.ps_line_y,
		.ps_valid   (r_ps_valid),
		.ps_ready   (r_ps_ready),
		.ps_type,
		.ps_data,
		.ps_vdata,
		.tex_req,
		.tex_addr,
		.tex_valid  (tex_valid_r),
		.tex_data   (tex_data_r),
		.pal_req,
		.pal_addr,
		.pal_valid,
		.pal_data,
		.px_valid,
		.px_x,
		.px_y,
		.px_color
	);

	// ---------------------------------------------- texture/palette caches
	logic tc_req, pc_req;
	logic [13:0] tc_blk, pc_blk;
	logic [1:0] tc_word, pc_word;

	logic tp_req, tp_pal;  // a block asked for; tp_pal: a palette one
	logic [14:0] tp_blk;

	nds_g3d_tcp u_tcp (
		.clk,
		.rst,
		.flush   (vram_wr),
		.restart (r_abort),
		.hold    (r_hold),
		.t_req   (tex_req),
		.t_addr  (tex_addr),
		.t_valid (tc_v),
		.t_data  (tex_data),
		.p_req   (pal_req),
		.p_addr  (pal_addr),
		.p_valid (pc_v),
		.p_data  (pal_data),
		.b_req   (tp_req),
		.b_pal   (tp_pal),
		.b_blk   (tp_blk),
		.b_ack   (t_ack),
		.b_rvalid(t_rvalid),
		.b_rdata (t_rdata)
	);
	assign tc_req  = tp_req && !tp_pal;
	assign tc_blk  = tp_blk[14:1];
	assign tc_word = {tp_blk[0], 1'b0};
	assign pc_req  = tp_req && tp_pal;
	assign pc_blk  = tp_blk[14:1];
	assign pc_word = {tp_blk[0], 1'b0};

	// one block port for both caches; a request is held until its ack

	localparam bit THB = 1'b1, PHB = 1'b1;
	wire t_pick = tp_pal;

	assign t_req  = (tc_req || pc_req);

	assign t_blk  = t_pick ? {SP_TPAL, 1'b0, pc_blk} : {SP_TEX, 1'b0, tc_blk};
	assign t_word = t_pick ? pc_word : tc_word;
	assign t_half = t_pick ? PHB : THB;

	// ---------------------------------------------------------- 3D line ring
	logic [22:0] ring_q;
	logic [ 3:0] st_busy;

	// The final pass holds a line's pixels while the line's staging slot still has a line not yet in memory.
	assign fp_hold = st_busy[fp_line[1:0]];

	wire ring_have;

	nds_g3d_ring u_ringx (
		.rg_hurry,
		.clk,
		.rst,
		.frame_go,
		.l3d_go,
		.l3d_line,
		.l3d_raddr,
		.l3d_rdata(ring_q),
		.y_lim    (y_lim_rg),
		.px_valid,
		.px_x,
		.px_y,
		.px_color,
		.rg_wreq  (q_wreq),
		.rg_waddr (q_waddr),
		.rg_wdata (q_wdata),
		.rg_wack  (q_wack),
		.rg_rreq  (q_rreq),
		.rg_raddr (q_raddr),
		.rg_rack  (q_rack),
		.rg_rvalid(q_rvalid),
		.rg_rdata,
		.rg_wdrained,
		.rg_wfill,
		.rg_wpcnt,
		.l3d_have (ring_have),
		.st_busy,
		.fp_line,
		.fp_act   (r_fp_act),
		.ll_slot,
		.ll_ack,
		.ll_q
	);

	// the ring's memory port

	assign rg_wreq  = q_wreq;
	assign rg_waddr = q_waddr;
	assign rg_wdata = q_wdata;
	assign q_wack   = rg_wack;
	assign rg_rreq  = q_rreq;
	assign rg_raddr = q_raddr;
	assign q_rack   = rg_rack;
	assign q_rvalid = rg_rvalid;

	assign rg_wlast = 1'b0;

	// The raster's {a5, b6, g6, r6} becomes the 2D engine's {a[28:24], b[21:16], g[13:8], r[5:0]}. A late
	// line (composed before the raster finished it, or one the ring cannot deliver) shows the rear plane
	// (clear colour and alpha) for the whole line, never an older line. A real DS would show the polygons
	// drawn so far; here lines reach the ring only after the final pass.
	logic [8:0] lv_fin;  // lines of the current frame finished
	logic [8:0] lv_lo;  // lines below this show the rear plane
	logic       lv_skip;
	always_ff @(posedge clk) lv_skip <= !rst && fg_now && !(1'b1);
	logic lv_on, lv_go, l3d_rear;

	always_ff @(posedge clk) begin
		lv_go <= !rst && l3d_go;
		if (rst) begin
			lv_fin   <= 9'd0;
			lv_lo    <= 9'd0;
			lv_on    <= 1'b0;
			l3d_rear <= 1'b0;
		end else begin
			if (frame_go) begin
				lv_fin <= 9'd0;
				lv_lo  <= 9'd0;
				lv_on  <= 1'b1;
			end
			if (lv_skip) lv_lo <= 9'h1FF;
			if (px_valid && px_x == 8'hFF) lv_fin <= {1'b0, px_y} + 9'd1;
			if (lv_go) l3d_rear <= lv_on && ({1'b0, l3d_line} < lv_lo || (!ring_have));
		end

	end
	function automatic [5:0] cexp5(input [4:0] c);  // as gpu3d_raster's exp5
		cexp5 = (c != 0) ? {c, 1'b1} : 6'd0;
	endfunction
	wire [22:0] rear_q = {
		r_clear_attr1[20:16],
		cexp5(r_clear_attr1[14:10]),
		cexp5(r_clear_attr1[9:5]),
		cexp5(r_clear_attr1[4:0])
	};

	wire [22:0] l3d_q = l3d_rear ? rear_q : ring_q;

	assign l3d_rdata = {3'd0, l3d_q[22:18], 2'd0, l3d_q[17:12], 2'd0, l3d_q[11:6], 2'd0, l3d_q[5:0]};

	// ---- RDLINES_COUNT (0x320) and DISP3DCNT bit 12
	logic rd_le0;
	wire  lv_late = lv_go && lv_on && rd_le0 && !(px_valid && px_x == 8'hFF && px_y == l3d_line);
	wire  lv_under = lv_go && lv_on && !ring_have;

	g3d_rdlines u_rdl (
		.clk,
		.rst,
		.frame_go,
		.lv_go,
		.lv_on,
		.lv_fin  (10'(lv_fin)),
		.l3d_line(10'(l3d_line)),
		.lv_late,
		.lv_under,
		.rdl,
		.udf_set,
		.ld_le0  (rd_le0)
	);

endmodule

// RDLINES_COUNT and the underflow flag. rdl is the smallest lead of the last frame: the lines finished ahead
// of the one composed (0-46; GBATEK: minimum number of buffered lines during the last frame), latched at
// frame_go, 46 for a frame without composed 3D lines. udf_set pulses for a late or undelivered line.
// ld_le0: the composed line is not finished (l3d_line >= lv_fin).

module g3d_rdlines (
	input  logic  clk,
	rst,
	frame_go,
	lv_go,
	lv_on,
	input  logic [9:0] lv_fin,
	l3d_line,
	input  logic  lv_late,
	lv_under,
	output logic [5:0] rdl,
	output logic       udf_set,
	output logic       ld_le0
);
	logic [5:0] rd_min;
	wire  [9:0] rd_ld = lv_fin - l3d_line;

	assign ld_le0 = rd_ld[9] || rd_ld == 10'd0;

	wire [5:0] rd_ld6 = rd_ld[9] ? 6'd0 : rd_ld > 10'd46 ? 6'd46 : rd_ld[5:0];
	assign udf_set = lv_late || lv_under;
	always_ff @(posedge clk)
		if (rst) begin
			rdl    <= 6'd46;
			rd_min <= 6'd46;
		end else if (frame_go) begin
			rdl    <= rd_min;
			rd_min <= 6'd46;
		// With all lines finished the lead shrinks to the last line's 1: that says nothing about the load.
		end else if (lv_go && lv_on && lv_fin < 10'd192 && rd_ld6 < rd_min) rd_min <= rd_ld6;
endmodule

// The texture and palette caches, each request looked up once, as it comes (as in Igehy, Eldridge and
// Proudfoot, "Prefetching in a Texture Cache Architecture", 1998). 24 KiB in three ways for textures, 8 KiB
// in one data way for palettes; blocks of 16 bytes, two 64-bit beats in order.
//  - A miss takes its way at once, so later requests find the block there and no block is asked for twice.
//  - The request then waits its turn in u_rq (its place in the data RAM, and whether it missed), its block's
//    address in u_aq. Blocks of both caches are asked for one after the other, texture first, while one of
//    four places is free, and wait there (u_bb). The oldest goes into the data RAM once the request that
//    missed is the oldest left in its cache, after the requests before it have read what the way held.
//  - So a data RAM is written or read in a clock, never both.
//  - flush (VRAMCNT written) clears the tags, a set in each clock without a request. A request in the flush's
//    clock or later never gets a block asked for before it.
// Fewer than 2^QL - 1 requests may be on the way (the raster counts them). On restart, hold keeps the raster
// in reset until its requests are answered.
module nds_g3d_tcp #(
	parameter int SB = 9
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        flush,
	input  logic        restart,
	output logic        hold,
	input  logic        t_req,
	input  logic [18:0] t_addr,
	output logic        t_valid,
	output logic [15:0] t_data,
	input  logic        p_req,
	input  logic [16:0] p_addr,
	output logic        p_valid,
	output logic [15:0] p_data,
	output logic        b_req,
	output logic        b_pal,  // a palette block
	output logic [14:0] b_blk,  // 16-byte block
	input  logic        b_ack,
	input  logic        b_rvalid,
	input  logic [63:0] b_rdata
);
	// ---- clearing the tags (the sets in a shift register's order)
	logic          sw;
	logic [SB-1:0] sw_a;
	localparam int ST = 4;
	wire sweep = sw && !t_req && !p_req;
	wire sw_z = sw_a[SB-2:0] == '0;
	always_ff @(posedge clk)
		if (rst || flush) begin
			sw   <= 1'b1;
			sw_a <= '0;
		end else if (sweep) begin
			sw_a <= {sw_a[SB-2:0], sw_a[SB-1] ^ sw_a[ST] ^ sw_z};

			if (sw_z && sw_a[SB-1]) sw <= 1'b0;

		end
	// ---- the two caches' requests
	logic t_av, p_av, t_take, p_take, t_wait, p_wait, t_in, p_in, t_go, p_go, t_b, p_b, t_busy, p_busy;
	logic [14:0] t_blk;
	logic [12:0] p_blk;
	logic [1:0] t_way, t_h, p_h;
	logic [SB-1:0] t_s, p_s;
	nds_g3d_tcq #(
		.AW  (19),
		.SB  (SB),
		.WAYS(3)
	) u_t (
		.clk,
		.rst,
		.flush,
		.sw,
		.sweep,
		.sw_a,
		.req  (t_req),
		.addr (t_addr),
		.av   (t_av),
		.blk  (t_blk),
		.take (t_take),
		.waits(t_wait),
		.in   (t_in),
		.go   (t_go),
		.way  (t_way),
		.set  (t_s),
		.b    (t_b),
		.h    (t_h),
		.busy (t_busy)
	);

	logic [   1:0] w;
	logic [SB-2:0] s;
	nds_g3d_tcq #(
		.AW  (17),
		.SB  (SB - 1),
		.WAYS(2)
	) u_p (
		.clk,
		.rst,
		.flush,
		.sw,
		.sweep,
		.sw_a (sw_a[SB-2:0]),
		.req  (p_req),
		.addr (p_addr),
		.av   (p_av),
		.blk  (p_blk),
		.take (p_take),
		.waits(p_wait),
		.in   (p_in),
		.go   (p_go),
		.way  (w),
		.set  (s),
		.b    (p_b),
		.h    (p_h),
		.busy (p_busy)
	);

	assign p_s = {s, w[0]};

	// ---- a ring of four block places: asked for (n_a), here (n_w), in the data RAM (n_r); own: whose each
	// is.
	// A beat can go into the data RAM from the clock after it comes.
	logic [2:0] n_a, n_w, n_r;
	logic [3:0] own;
	logic beat, k;  // of the block coming in, of the one going into the data RAM
	logic [63:0] bb_q;

	wire         full = n_a == {!n_r[2], n_r[1:0]};

	wire         ld = (!b_req || b_ack) && (t_av || p_av) && !full;
	wire         pal = p_av;  // the next block asked for is the palette's
	assign t_take = ld && !pal;
	assign p_take = ld && pal;

	wire o = own[n_r[1:0]];

	wire here = {n_w, beat} != {n_r, k};
	wire t_wr = here && !o && t_wait;
	wire p_wr = here && o && p_wait;
	wire wr = t_wr || p_wr;
	always_ff @(posedge clk) begin
		if (ld) begin
			b_pal         <= pal;
			b_blk         <= pal ? {2'b00, p_blk} : t_blk;

			own[n_a[1:0]] <= pal;

		end
		if (rst) begin
			b_req <= 1'b0;
			n_a   <= '0;
			n_w   <= '0;
			n_r   <= '0;
			beat  <= 1'b0;
			k     <= 1'b0;
			t_in  <= 1'b0;
			p_in  <= 1'b0;
		end else begin
			b_req <= ld || (b_req && !b_ack);
			if (ld) n_a <= n_a + 3'd1;
			beat <= beat ^ b_rvalid;
			if (b_rvalid && beat) n_w <= n_w + 3'd1;
			k <= k ^ wr;
			if (wr && k) n_r <= n_r + 3'd1;
			t_in <= t_wr && k;
			p_in <= p_wr && k;
		end
	end
	gpu3d_lram #(
		.W (64),
		.AW(3)
	) u_bb (
		.clk,
		.we   (b_rvalid),
		.waddr({n_w[1:0], beat}),
		.wdata(b_rdata),
		.raddr({n_r[1:0], k}),
		.rdata(bb_q)
	);
	// ---- the data RAMs and the answers, the clock after their reads
	nds_g3d_tcd u_d (
		.clk,
		.d  (bb_q),
		.k,
		.t_wr,
		.t_way,
		.t_s,
		.t_b,
		.t_h,
		.t_q(t_data),
		.p_wr,
		.p_s,
		.p_b,
		.p_h,
		.p_q(p_data)
	);
	always_ff @(posedge clk) {p_valid, t_valid} <= rst ? 2'b00 : {p_go, t_go};

	always_ff @(posedge clk) hold <= !rst && (restart || (hold && (t_busy || p_busy || t_valid || p_valid)));

endmodule

// One cache's requests: looked up, their blocks to ask for, and the data RAM reads in order.
module nds_g3d_tcq #(
	parameter int AW   = 19,
	parameter int SB   = 9,
	parameter int WAYS = 3,
	parameter int QL   = 5
) (
	input  logic          clk,
	input  logic          rst,
	input  logic          flush,
	input  logic          sw,     // the tags are being cleared,
	input  logic          sweep,  // now those of set sw_a (no request comes in that clock)
	input  logic [SB-1:0] sw_a,
	input  logic          req,
	input  logic [AW-1:0] addr,
	output logic          av,     // a block to ask for
	output logic [AW-5:0] blk,
	input  logic          take,   // it is taken
	output logic          waits,  // the oldest request missed and its block is not in the data RAM yet
	input  logic          in,     // it is from this clock
	output logic          go,     // the oldest request reads the data RAM and is done
	output logic [   1:0] way,
	output logic [SB-1:0] set,
	output logic          b,
	output logic [   1:0] h,
	output logic          busy
);
	localparam int TW = AW - 4 - SB;
	// the queue pointers step as shift registers through all 2^QL values: cheaper than an adder
	localparam int QT = 2;
	function automatic logic [QL-1:0] step(input logic [QL-1:0] q);
		return {q[QL-2:0], q[QL-1] ^ q[QT] ^ (q[QL-2:0] == '0)};
	endfunction
	// ---- the lookup, the clock after the request
	logic v1, x1;  // a request; a set to clear
	logic          n1;  // the tags read may be older than the last flush
	logic [AW-1:1] a1;
	wire  [SB-1:0] s1 = a1[SB+3:4];
	wire  [TW-1:0] t1 = a1[AW-1:SB+4];
	// f_*: the request a clock before went to this set, had this tag, missed (its tag write came too late for
	// the word read here); pw its way
	logic f_set, f_tag, pm;
	logic [1:0] pw;
	logic       hit;
	logic [1:0] w1;
	wire        miss = v1 && !hit;
	always_ff @(posedge clk) begin
		v1 <= !rst && req;
		x1 <= sweep;

		n1 <= flush || sw || x1;

		a1 <= addr[AW-1:1];
		if (sweep) a1[SB+3:4] <= sw_a;

		f_set <= v1 && !flush && addr[SB+3:4] == s1;

		f_tag <= addr[AW-1:SB+4] == t1;
		pm    <= miss;
		pw    <= w1;
	end
	wire same = f_set && f_tag;
	generate
		if (WAYS == 3) begin : g_t3
			// A set's word is one M10K word: the way to replace next (nx) and the three tags. A new block's
			// way stays next to go until a request comes back to it. nx 3 is an empty set: its first block's
			// tag goes into all three, and the first way with a matching tag counts, so no valid bits are
			// needed. The word read lacks the write of the request a clock before. If that one missed
			// (stale), a miss here starts the set anew with this block alone; if it hit, at most its step to
			// the next way is lost.
			logic [1:0] nx, wn, ws;
			logic [2:0][TW-1:0] t, wt;
			logic [2:0] m;
			logic any, use1;

			wire stale = f_set && pm;

			wire fill = nx == 2'd3 || stale || n1;
			gpu3d_ram #(
				.W    (2 + 3 * TW),
				.AW   (SB),
				.STYLE("M10K")
			) u_tag (
				.clk,
				.we   (x1 || miss || use1),
				.waddr(s1),
				.wdata({wn, wt}),
				.raddr(addr[SB+3:4]),
				.rdata({nx, t})
			);
			always_comb begin
				for (int w = 0; w < 3; w++) m[w] = t[w] == t1;
				ws   = m[0] ? 2'd0 : m[1] ? 2'd1 : 2'd2;
				any  = (|m) && nx != 2'd3 && !n1 && !(stale && ws == pw);
				hit  = same || any;
				w1   = same ? pw : any ? ws : fill ? 2'd0 : nx;
				use1 = v1 && any && !f_set && ws == nx;
				for (int w = 0; w < 3; w++) wt[w] = !any && (fill || nx == 2'(w)) ? t1 : t[w];
				wn = x1 ? 2'd3 : any ? (nx == 2'd2 ? 2'd0 : nx + 2'd1) : fill ? 2'd1 : nx;
			end
		end else if (WAYS == 2) begin : g_t2
			// as with three ways: the way to replace next (3: an empty set) and the two tags
			logic [1:0] nx, wn;
			logic [1:0][TW-1:0] t, wt;
			logic [1:0] m;
			logic any, ws, use1;

			wire stale = f_set && pm;

			wire fill = nx[1] || stale || n1;
			gpu3d_ram #(
				.W    (2 + 2 * TW),
				.AW   (SB),
				.STYLE("M10K")
			) u_tag (
				.clk,
				.we   (x1 || miss || use1),
				.waddr(s1),
				.wdata({wn, wt}),
				.raddr(addr[SB+3:4]),
				.rdata({nx, t})
			);
			always_comb begin
				for (int w = 0; w < 2; w++) m[w] = t[w] == t1;
				ws   = !m[0];
				any  = (|m) && !nx[1] && !n1 && !(stale && ws == pw[0]);
				hit  = same || any;
				w1   = same ? pw : {1'b0, any ? ws : !fill && nx[0]};
				use1 = v1 && any && !f_set && ws == nx[0];
				for (int w = 0; w < 2; w++) wt[w] = !any && (fill || nx[0] == 1'(w)) ? t1 : t[w];
				wn = x1 ? 2'd3 : {1'b0, any ? !nx[0] : fill || nx[0]};
			end
		end
	endgenerate
	// ---- the blocks to ask for, and the requests on the way
	logic [QL-1:0] aw, ar, qw, qr;
	logic e_m;  // the oldest one missed
	wire  some = qw != qr;
	gpu3d_lram #(
		.W (AW - 4),
		.AW(QL)
	) u_aq (
		.clk,
		.we   (miss),
		.waddr(aw),
		.wdata(a1[AW-1:4]),
		.raddr(ar),
		.rdata(blk)
	);
	generate
		if (WAYS == 3) begin : g_q3
			gpu3d_lram #(
				.W (SB + 6),
				.AW(QL)
			) u_rq (
				.clk,
				.we   (v1),
				.waddr(qw),
				.wdata({!hit, w1, a1[SB+3:1]}),
				.raddr(qr),
				.rdata({e_m, way, set, b, h})
			);
		end else if (WAYS == 2) begin : g_q2
			gpu3d_lram #(
				.W (SB + 5),
				.AW(QL)
			) u_rq (
				.clk,
				.we   (v1),
				.waddr(qw),
				.wdata({!hit, w1[0], a1[SB+3:1]}),
				.raddr(qr),
				.rdata({e_m, way[0], set, b, h})
			);
			assign way[1] = 1'b0;
		end
	endgenerate
	assign av    = aw != ar;
	assign waits = some && e_m && !in;
	assign go    = some && (!e_m || in);
	assign busy  = v1 || some;
	always_ff @(posedge clk)
		if (rst) begin
			aw <= '0;
			ar <= '0;
			qw <= '0;
			qr <= '0;
		end else begin
			if (miss) aw <= step(aw);
			if (take) ar <= step(ar);
			if (v1) qw <= step(qw);
			if (go) qr <= step(qr);
		end

endmodule

// The data RAMs of nds_g3d_tcp: three ways of 2^SB blocks for textures, one for palettes. In a clock each
// cache writes a beat (d, beat k of block t_s) or reads a halfword (beat t_b, halfword t_h; data a clock
// later). The low 15 bits of each halfword are in six M10Ks a way, the top bits in two more: ways 0 and 1 in
// one, way 2 and the palettes in the other, a port each.
module nds_g3d_tcd #(
	parameter int SB = 9
) (
	input  logic          clk,
	input  logic [  63:0] d,
	input  logic          k,
	input  logic          t_wr,
	input  logic [   1:0] t_way,
	input  logic [SB-1:0] t_s,
	input  logic          t_b,
	input  logic [   1:0] t_h,
	output logic [  15:0] t_q,
	input  logic          p_wr,
	input  logic [SB-1:0] p_s,
	input  logic          p_b,
	input  logic [   1:0] p_h,
	output logic [  15:0] p_q
);
	logic [3:0][1:0][14:0] lo;  // {way (3: palettes), halfword 2 or 3}
	genvar w, p, l;
	generate
		for (w = 0; w < 4; w++) begin : g_w
			wire          we = w == 3 ? p_wr : t_wr && t_way == 2'(w);
			wire [  SB:0] wa = {w == 3 ? p_s : t_s, k};
			wire [SB+1:0] ra = w == 3 ? {p_s, p_b, p_h[0]} : {t_s, t_b, t_h[0]};
			for (p = 0; p < 2; p++) begin : g_p
				for (l = 0; l < 3; l++) begin : g_l
					wire [9:0] wd = {d[32*p+16+5*l+:5], d[32*p+5*l+:5]};
					nds_g3d_tcr #(
						.WW(10),
						.RW(5),
						.WA(SB + 1),
						.RA(SB + 2)
					) u_m (
						.clk,
						.we,
						.wa,
						.wd,
						.ra,
						.rd(lo[w][p][5*l+:5])
					);
				end
			end
		end
	endgenerate
	// the top bits
	wire  [3:0] dh = {d[63], d[47], d[31], d[15]};
	logic       h01;
	logic [3:0] h2, h3;
	nds_g3d_tcr #(
		.WW(4),
		.RW(1),
		.WA(SB + 2),
		.RA(SB + 4)
	) u_h01 (
		.clk,
		.we(t_wr && !t_way[1]),
		.wa({t_way[0], t_s, k}),
		.wd(dh),
		.ra({t_way[0], t_s, t_b, t_h}),
		.rd(h01)
	);
	nds_g3d_tch u_h23 (
		.clk,
		.d   (dh),
		.a_we(t_wr && t_way[1]),
		.a_a ({1'b0, t_s, t_wr ? k : t_b}),
		.a_q (h2),
		.b_we(p_wr),
		.b_a ({1'b1, p_s, p_wr ? k : p_b}),
		.b_q (h3)
	);
	// the halfword
	logic [1:0] tw_q, th_q, ph_q;
	always_ff @(posedge clk) begin
		tw_q <= t_way;
		th_q <= t_h;
		ph_q <= p_h;
	end
	always_comb begin
		case ({
			tw_q, th_q[1]
		})
			3'b000:  t_q[14:0] = lo[0][0];
			3'b001:  t_q[14:0] = lo[0][1];
			3'b010:  t_q[14:0] = lo[1][0];
			3'b011:  t_q[14:0] = lo[1][1];
			3'b100:  t_q[14:0] = lo[2][0];
			3'b101:  t_q[14:0] = lo[2][1];
			default: t_q[14:0] = 'x;
		endcase
		t_q[15]   = tw_q[1] ? h2[th_q] : h01;
		p_q[14:0] = ph_q[1] ? lo[3][1] : lo[3][0];
		p_q[15]   = h3[ph_q];
	end
endmodule

// one M10K, written WW bits wide and read RW bits wide (the lowest address reads the lowest bits)
module nds_g3d_tcr #(
	parameter int WW = 10,
	parameter int RW = 5,
	parameter int WA = 10,
	parameter int RA = 11
) (
	input  logic          clk,
	input  logic          we,
	input  logic [WA-1:0] wa,
	input  logic [WW-1:0] wd,
	input  logic [RA-1:0] ra,
	output logic [RW-1:0] rd
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (WW),
		.widthad_a                         (WA),
		.numwords_a                        (1 << WA),
		.width_b                           (RW),
		.widthad_b                         (RA),
		.numwords_b                        (1 << RA),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.wren_a   (we),
		.address_a(wa),
		.data_a   (wd),
		.address_b(ra),
		.q_b      (rd)
	);
`else
	logic [(1<<(RA-WA))-1:0][RW-1:0] mem[0:(1 << WA)-1];
	always_ff @(posedge clk) begin
		if (we) mem[wa] <= wd;
		// read during write is not relied on: the model returns the inverted old word
		rd <= we && wa == ra[RA-1:RA-WA] ? ~mem[wa][ra[RA-WA-1:0]] : mem[ra[RA-1:RA-WA]][ra[RA-WA-1:0]];
	end
`endif
endmodule

// one M10K of 2^AW words of 4 bits, two ports that each write or read
module nds_g3d_tch #(
	parameter int AW = 11
) (
	input  logic          clk,
	input  logic [   3:0] d,
	input  logic          a_we,
	input  logic [AW-1:0] a_a,
	output logic [   3:0] a_q,
	input  logic          b_we,
	input  logic [AW-1:0] b_a,
	output logic [   3:0] b_q
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("BIDIR_DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (4),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (4),
		.widthad_b                         (AW),
		.numwords_b                        (1 << AW),
		.outdata_reg_a                     ("UNREGISTERED"),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.indata_reg_b                      ("CLOCK0"),
		.wrcontrol_wraddress_reg_b         ("CLOCK0"),
		.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.wren_a   (a_we),
		.address_a(a_a),
		.data_a   (d),
		.q_a      (a_q),
		.wren_b   (b_we),
		.address_b(b_a),
		.data_b   (d),
		.q_b      (b_q)
	);
`else
	logic [3:0] mem[0:(1 << AW)-1];
	always_ff @(posedge clk) begin
		if (a_we) mem[a_a] <= d;
		if (b_we) mem[b_a] <= d;
		a_q <= a_we ? d : mem[a_a];
		b_q <= b_we ? d : mem[b_a];
	end
`endif
endmodule
