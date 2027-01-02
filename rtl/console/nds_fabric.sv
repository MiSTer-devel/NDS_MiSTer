// Bus fabric: everything the CPUs and DMA reach outside the ARM9's TCMs and caches and the ARM7's port
// caches, one access at a time.
// Masters, highest first: sound sample fetches and capture writes, the ARM7, DMA (both CPUs' channels),
// the ARM9. The ARM7 waits while its own DMA asks.
// Targets, by CPU map: main RAM (through line buffers), shared and ARM7 WRAM and the BIOSes (external
// SRAM), I/O, palette and OAM, VRAM, the GBA slot.
// A master holds its request until ack; read data comes with ack. DMA halfwords are in [15:0] both ways.
// DMA_B8: 32-byte DMA lines. DMA_PCR: most lateness a DMA unit's pace makes up, in clocks.
module nds_fabric #(
	parameter integer DMA_B8 = 1,
	parameter integer DMA_PCR = 24
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        dsi,       // a DSi's game: 16 MB of main RAM, extra work RAM, the ARM7's windows
	input  logic  [1:0] wramcnt,
	input  logic        dm_req,    // DMA (nds_sys)
	input  logic        dm_we,
	input  logic        dm_cpu,
	input  logic        dm_size32,
	input  logic [31:0] dm_addr,
	input  logic [31:0] dm_src,    // source register: equals dm_addr when !dm_we
	input  logic        dm_pair,   // a word that is two 16-bit units: paced as two
	input  logic        dm_new,    // the unit begins a burst in main RAM
	input  logic        dm_unit,   // read dm_addr, then write the word to dm_dst, in one request
	input  logic  [1:0] dm_ln,     // lines the run still reaches after this unit's
	input  logic [31:0] dm_dst,
	output logic        dx_valid,  // io_addr/io_wdata posted to the geometry engine
	input  logic        dx_ready,
	input  logic        dx_idle,   // no posted word waits in the engine's port
	input  logic [31:0] dm_wdata,
	output logic        dm_ack,
	output wire         dm_wr7,    // the ARM7's DMA has its answer, but the last write isn't done: hold the ARM7
	output logic [31:0] dm_rdata,
	// ARM9 bus (arm9_mem)
	input  logic        a9_req,
	input  logic        a9_we,
	input  logic [31:0] a9_addr,
	input  logic  [3:0] a9_be,
	input  logic        a9_gx,   // the request writes 0x04000400-0x040005FF
	input  logic  [5:0] a9_cost, // [5:1] system cycles a DS takes for the request, 0: not kept;
	                             // [0] it isn't a later word of the same instruction or line
	input  logic        a9_lock, // a SWP's read or write
	output logic        a9_lk,   // the ARM9 has main RAM to itself between the two
	input  logic [31:0] a9_wdata,
	output logic        a9_ack,
	output logic        a9_pre,  // a9_ack (a block's first a9_rvalid) comes next clock; an I/O write is done
	output logic [31:0] a9_rdata,
	// The 32-byte line of a9_addr. A read returns 8 words on a9_rvalid, the last with a9_ack. Lines outside
	// main RAM are read word by word. Block writes are not used: a9_wnext is 0.
	input  logic  a9_n8,
	output logic  a9_rvalid,
	output logic  a9_wnext,
	// ARM7, slow path (nds_arm7_port)
	input  logic        a7_req,
	input  logic        a7_we,
	input  logic [31:0] a7_addr,
	input  logic  [3:0] a7_be,
	input  logic [31:0] a7_wdata,
	input  logic        a7_lock,
	input  logic        a7_more,  // the next word of its STM to main RAM is about to follow: as on the DS the ARM9 waits
	input  logic        a7_n8,   // as a9_n8, for main RAM and VRAM: from a7_addr's word on
	output logic        a7_rvalid,
	output logic        a7_lk,
	output logic        a7_ack,
	output logic [31:0] a7_rdata,
	// sound (words, ARM7 map)
	input  logic        sn_req,
	input  logic        sn_we,
	input  logic [31:0] sn_addr,
	input  logic [31:0] sn_wdata,
	output logic        sn_ack,
	output logic [31:0] sn_rdata,
	// Main RAM: request held until ack. A read then returns the aligned 16 bytes on rvalid; with mr_n8 the
	// 32-byte line from mr_addr, wrapping.
	output logic        mr_req,
	output logic        mr_we,
	output logic [23:2] mr_addr,
	output logic  [3:0] mr_be,
	output logic [31:0] mr_wdata,
	input  logic        mr_ack,
	input  logic        mr_rvalid,
	input  logic [31:0] mr_rdata,
	output logic        mr_n16,  // with mr_n8: 64 bytes from a 64-byte boundary, in order
	output logic        mr_n8,   // 32 bytes; a block write takes a word per mr_wnext
	output logic        mr_w4,   // with mr_n8 and mr_we: a 4-word block from a 16-byte boundary
	input  logic        mr_wnext,
	// External SRAM (nds_fr_arb): shared WRAM, ARM7 WRAM, BIOS7, BIOS9, boot ROM. Request held until done.
	input  logic        ss_mode,
	input  logic        ss_win,  // the save state program's window takes writes
	input  logic        ch_win,  // the cheat program's does
	output logic        fx_req,
	output logic        fx_we,
	output logic [19:2] fx_addr,
	output logic  [3:0] fx_be,
	output logic [31:0] fx_wdata,
	input  logic        fx_done,
	input  logic [31:0] fx_rdata,
	input  logic [31:0] boot_q,  // not used
	// I/O: a one-clock request, ack with the data a clock or more later
	output logic        io_cart_hit,
	output logic  [2:0] io_cart_reg,
	output logic        io_req,
	output logic        io_cr,    // io_req on the ARM9's 0x04000340-35F (3D clear, fog and alpha registers)
	output logic        io_pre,   // io_req without the GX hold, for what only reads
	output logic        io_tmr,   // io_pre on a timer register (0x100-0x10F), as a flip-flop
	output logic        io_cpu,
	output logic        io_we,
	output logic  [3:0] io_be,
	output logic [23:2] io_addr,
	output logic [31:0] io_wdata,
	input  logic        io_ack,
	input  logic [31:0] io_rdata,
	output logic        gx_park,  // a 3D register read is parked: nds_io answers it on gxp_done, not io_ack
	input  logic        gxp_done,
	input  logic [31:0] gxp_rdata,
	// VRAM (nds_vram), request held until ack
	output logic        vr_req,
	output logic        vr_n8,     // block read to the end of the line: words on vr_rv, vr_ack with the last
	input  logic        vr_rv,
	input  logic        vr_wack,   // nds_vram takes the offered write this clock
	output logic        vr_wpost,  // a DMA write taken that way, without waiting for ack
	output logic        vr_cpu,
	output logic        vr_dma,
	output logic        vr_we,
	output logic [23:2] vr_addr,
	output logic  [3:0] vr_be,
	output logic [31:0] vr_wdata,
	input  logic        vr_ack,
	input  logic [31:0] vr_rdata,
	// GBA slot (nds_gbaslot), request held until ack; the other fields are vr_*'s
	input  logic        gb_own7,   // the ARM7 has the slot; the other CPU reads 0 and its writes do nothing
	output logic        gb_req,
	output logic [27:0] gb_addr,
	input  logic        gb_ack,
	input  logic [31:0] gb_rdata,
	input  logic        gx_on,
	input  logic [15:0] io_rdlo,
	// Palette and OAM writes go to the 2D engine, and reads come from its copies: the word at po_waddr, the
	// clock after
	input  logic [31:0] pal_cq,
	output logic        oam_cre,  // OAM read, held until oam_cgnt
	input  logic        oam_cgnt,
	input  logic [31:0] oam_cq,
	input  logic  [1:0] pow2d,    // engine {B, A} is on; else its palette and OAM read 0 and keep their words
	output logic        pal_we,
	output logic        oam_we,
	output logic  [8:0] po_waddr,
	output logic [31:0] po_wdata,
	output logic  [3:0] po_be,
	// write monitor for simulation traces
	output logic        mon_we,
	output logic [31:0] mon_addr
);
	// ---------------------------------------------------------------- request
	typedef enum logic [3:0] {
		T_NONE, T_MAIN, T_SWRAM, T_WRAM7, T_BIOS9, T_BIOS7, T_BOOT, T_IO,
		T_PAL, T_OAM, T_VRAM, T_GBA, T_XRAM
	} tgt_t;
	typedef enum logic [2:0] { S_IDLE, S_GO, S_RAM, S_MAIN, S_FILL, S_WAIT, S_DONE, S_FR } st_t;

	st_t         st;
	logic [1:0]  mst;
	logic        cpu, we;
	logic [31:0] addr, wdata, rdata;
	logic [3:0]  be;
	tgt_t        tgt;
	logic [12:0] sw_a;
	logic        sw_ok;

	// decode of the latched request
	always_comb begin
		tgt = T_NONE;
		sw_ok = 1'b1;
		sw_a = addr[14:2];
		// shared WRAM views (WRAMCNT)
		if (!cpu) case (wramcnt)
			2'd0: sw_a = addr[14:2];
			2'd1: sw_a = {1'b1, addr[13:2]};
			2'd2: sw_a = {1'b0, addr[13:2]};
			default: sw_ok = 1'b0;
		endcase else case (wramcnt)
			2'd0: sw_ok = 1'b0;
			2'd1: sw_a = {1'b0, addr[13:2]};
			2'd2: sw_a = {1'b1, addr[13:2]};
			default: sw_a = addr[14:2];
		endcase
		if (!cpu) begin
			// ARM9 high memory: the BIOS, or the boot ROM and save state program, picked by addr[15:14]
			if (addr[31]) tgt = addr[30:16] != '1 ? T_NONE : addr[15] || addr[14] ? T_BOOT : T_BIOS9;
			else case (addr[30:24])
				7'h02: tgt = T_MAIN;
				7'h03: tgt = ss_mode && addr[23] ? T_WRAM7 : xram ? T_XRAM : sw_ok ? T_SWRAM : T_NONE;
				7'h04: tgt = T_IO;
				7'h05: tgt = T_PAL;
				7'h06: tgt = T_VRAM;
				7'h07: tgt = T_OAM;
				7'h08, 7'h09, 7'h0A: tgt = T_GBA;
				default: tgt = T_NONE;
			endcase
		end else begin
			case (addr[31:24])
				8'h00: tgt = addr[23:16] != 8'd0 ? T_NONE : addr[15] ? T_BOOT : addr[14] ? T_NONE : T_BIOS7;
				8'h02: tgt = T_MAIN;
				8'h03: tgt = (addr[23] || !sw_ok) ? T_WRAM7 : T_SWRAM;
				8'h04: tgt = T_IO;
				8'h06: tgt = T_VRAM;
				8'h08, 8'h09, 8'h0A: tgt = T_GBA;
				8'h0B, 8'h0C, 8'h0D: tgt = dsi ? T_GBA : T_NONE;
				default: tgt = T_NONE;
			endcase
		end
	end
	// The DSi's work RAM for the ARM9, 512 KB at 0x03700000 and its second half again at 0x03780000. A DSi can
	// give these banks to the ARM7 or move them; the games leave them there
	wire xram = dsi && addr[23:20] == 4'h7 && addr[19:18] != 2'b11;

	// main RAM: 4 MB and their mirrors, or 16 MB
	function automatic logic [23:2] ram(input logic [23:2] a);
		ram = {a[23:22] & {2{dsi}}, a[21:2]};
	endfunction
	wire [23:2] ram_a = ram(addr[23:2]);
	wire [23:2] ram_d = ram(dm_src[23:2]);
	wire [23:2] ram_s = ram(sn_addr[23:2]);

	// The ARM9's byte writes to palette, VRAM and OAM are ignored. A DSi takes those to VRAM
	wire byte_w   = be == 4'b0001 || be == 4'b0010 || be == 4'b0100 || be == 4'b1000;
	wire drop_w9  = we && !cpu && mst != 2'd0 && byte_w && (tgt == T_PAL || tgt == T_OAM || (tgt == T_VRAM && !dsi));

	// ---------------------------------------------------------------- line buffers
	// A read of main RAM fills the line buffer of the requester's class, so a cache line fill or sequential
	// fetches cost fewer external reads. Any write to main RAM invalidates the buffers holding its line.
	// ARM9: 16 bytes, ARM7 and sound: 16 bytes, DMA: 32-byte lines in four slots picked by address bits 6:5,
	// so a unit's line and the read-ahead's next one never share a slot.
	logic [1:0]   cls;  // 0 ARM9, 1 ARM7 and sound, 2 and 3 DMA
	logic         dsl;  // the DMA's line is in class 3

	localparam bit B16 = 1'b1;
	localparam int NS = 6;
	// read-ahead: first line, one or two lines, which one is arriving
	logic [23:5]  raq;
	logic         ran16, ra_h;
	wire  [1:0]   ra_s = {raq[6], ran16 ? ra_h : raq[5]};
	wire  [2:0]   ci;
	assign ci = cls[1] ? 3'd2 + {1'b0, addr[6:5]} : {1'b0, cls};
	assign cls = mst == 2'd0 ? {1'b1, dsl} : mst == 2'd1 ? 2'd0 : 2'd1;
	logic [NS-1:0] lb_v;
	logic [23:4]  lb_tag [NS];
	// The sound side path's state (below); while it runs, the main RAM port and tag compares are its own
	typedef enum logic [1:0] { SD_IDLE, SD_MAIN, SD_FILL, SD_ACK } sd_t;
	sd_t         sd_st;

	wire [23:4] tag_compare_addr = sd_st == SD_MAIN ? ram_s[23:4] : ram_a[23:4];

	logic [NS-1:0] t_eq5, t_eq;
	always_comb for (int c = 0; c < NS; c++) begin
		t_eq5[c] = c >= 2 ? lb_tag[c][23:7] == tag_compare_addr[23:7] && tag_compare_addr[6:5] == 2'(c - 2)
								  : lb_tag[c][23:5] == tag_compare_addr[23:5];
		t_eq[c]  = t_eq5[c] && ((c >= 2) || lb_tag[c][4] == tag_compare_addr[4]);
	end
	wire          lb_hit = lb_v[ci] && t_eq[ci];
	logic [2:0]   fw;  // fill word
	logic         blk;  // the access is a CPU's block
	logic [2:0]   bk;
	logic         rv9;  // block read: a word to its CPU
	// The line words, read with the address as it is granted so a hit's word is there in S_GO
	logic [B16 ? 5 : DMA_B8 != 0 ? 4 : 3:0] lb_ra;
	logic [31:0]  lb_q;
	logic [1:0]   g_cls;
	logic [1:0]   g_w;
	logic         ra_fill;  // a read-ahead's words arriving

		gpu2d_mlab #(.W(32), .AW(6), .STYLE("M10K")) u_lb (.clk, .we((st == S_FILL && mr_rvalid && !blk) || (ra_fill && mr_rvalid)),
			.waddr(ra_fill ? {1'b1, ra_s, fw} : cls[1] ? {1'b1, addr[6:5], fw} : {3'd0, cls[0], fw[1:0]}), .wdata(mr_rdata),
			.raddr(lb_ra), .rdata(lb_q));

	// ---------------------------------------------------------------- CPU palette/OAM copies
	logic [31:0] pal_q, oam_q;
	wire po_w = (st == S_GO) && we && !drop_w9 && pow2d[addr[10]];
	logic po_on;  // for the word read the clock before
	always_ff @(posedge clk) po_on <= pow2d[addr[10]];
	assign pal_q = pal_cq;

		assign oam_q = oam_cq;

	assign pal_we   = po_w && tgt == T_PAL;
	assign oam_we   = po_w && tgt == T_OAM;
	assign po_waddr = addr[10:2];
	assign po_wdata = wdata;
	assign po_be    = be;

	// ---------------------------------------------------------------- RAM ports
	// Save states: most write-only registers can't be saved by reading them back, so each write to one is
	// also copied into the SRAM, after its answer, from the same held address and data: 0x000-0x3FF,
	// 0xC00-0xFFF, 0x1000-0x13FF, the ARM7's sound (0x400-0x5FF) and, of the 3D registers, DISP_1DOT_DEPTH
	// (0x610). Not while the save program runs.
	logic        sq_on;
	wire         fr_own;
	assign fx_req   = sq_on || fr_own;
	wire  ch_a = cpu && addr[14:13] == 2'b01;  // the ARM7's 0x0000A000, 4 KiB
	wire  bt_w = ch_a ? ch_win : ss_win && addr[14];
	tgt_t tgt_q;
	assign fx_we    = sq_on || we && tgt_q != T_BIOS7 && tgt_q != T_BIOS9 && (tgt_q != T_BOOT || bt_w);
	wire  ka = addr[23:13] == 11'd0 &&
			   (addr[11:10] == 2'd0 || addr[11:10] == 2'd3 || cpu && addr[11:9] == 3'd2 || !cpu && addr[11:2] == 10'h184);
	logic ka_q, qa_q;
	wire  ss_keep = tgt_q == T_IO && we && !ss_mode && ka_q;
	wire  [47:0] sq_q;
	wire [17:2] fx_ds = tgt_q == T_IO ? {4'b1000, cpu, addr[12:2]} :
					  tgt_q == T_WRAM7 ? {cpu ? 2'b00 : addr[17:16], addr[15:2]} : tgt_q == T_SWRAM ? {3'b010, sw_a} :
					  tgt_q == T_BIOS9 ? {6'b011100, addr[11:2]} :
					  tgt_q == T_BOOT ? (ch_a ? {6'b011101, addr[11:2]} : addr[14] ? {4'b1001, addr[13:2]} : {5'b01111, addr[12:2]}) : {4'b0110, addr[13:2]};
	assign fx_addr  = sq_on ? {6'b001000, sq_q[47:36]} : tgt_q == T_XRAM ? {1'b1, |addr[19:18], addr[17:2]} :
					  {tgt_q == T_WRAM7 && !cpu ? addr[19:18] : 2'b00, fx_ds};
	assign fx_be    = sq_on ? sq_q[35:32] : be;
	assign fx_wdata = sq_on ? sq_q[31:0] : wdata;
	// The copies queue: the last write waits in sq_t*, where a write to the same register merges; then a
	// 32-entry FIFO, whose head is on the SRAM while sq_on
	logic        sq_tv;
	logic [11:0] sq_ta;
	logic [3:0]  sq_tb;
	logic [31:0] sq_td;
	logic [5:0]  sq_w, sq_r;

	wire         sq_e  = sq_w == sq_r, sq_f = (sq_w ^ sq_r) == 6'd32;
	wire         sq_mv;

		(* ramstyle = "MLAB, no_rw_check" *) logic [47:0] sq_m [32];
		always_ff @(posedge clk) if (sq_mv) sq_m[sq_w[4:0]] <= {sq_ta, sq_tb, sq_td};
		assign sq_q = sq_m[sq_r[4:0]];

	wire         sq_eq = sq_tv && qa_q;

	wire         sq_ok = (!sq_tv || sq_eq || !sq_f);

	wire  iof_go;
	wire  iof_io;
	wire         sq_ev = ss_keep && (iof_go || iof_io || st == S_DONE || st == S_FR);

	assign       sq_mv = sq_tv && (sq_ev ? !sq_eq && !sq_f : sq_e && !sq_on);

	// no room in the queue: wait in S_FR
	wire         ss_fr = ss_keep && !sq_ok;

	logic        ssw_q;
	wire         ssw    = ssw_q;
	// The state machine's own SRAM access. The save program's accesses wait until the queue has drained.
	assign fr_own = st == S_FR && tgt_q != T_IO && !sq_on && !(ssw && (sq_tv || !sq_e));
	always_ff @(posedge clk) if (rst) ssw_q <= 1'b0; else if (st != S_FR) ssw_q <= ss_mode || ss_win;

	wire         fr_done = tgt_q == T_IO ? sq_ok : fx_done && fr_own;
	always_ff @(posedge clk) begin
		ka_q <= ka;

		qa_q <= sq_ta == {cpu, addr[12:2]};
	end
	always_ff @(posedge clk) begin
		if (rst) begin sq_tv <= 1'b0; sq_on <= 1'b0; sq_w <= 6'd0; sq_r <= 6'd0; end
		else begin
			if (sq_mv) sq_w <= sq_w + 6'd1;
			if (sq_ev && sq_ok) begin
				sq_tv <= 1'b1; sq_ta <= {cpu, addr[12:2]}; sq_tb <= sq_eq ? sq_tb | be : be;
				for (int b = 0; b < 4; b++) if (be[b]) sq_td[b*8 +: 8] <= wdata[b*8 +: 8];
			end else if (sq_mv) sq_tv <= 1'b0;
			if (sq_on) begin if (fx_done) begin sq_on <= 1'b0; sq_r <= sq_r + 6'd1; end end
			else if (!sq_e && !fr_own) sq_on <= 1'b1;
		end
	end

	// ---------------------------------------------------------------- state machine
	logic [3:0] grant;

	// The hit test uses dm_src, not dm_addr: they are equal on a read, and this keeps sys_dma's address mux
	// out of the path
	wire [23:4] dm_qs = {ram_d[23:5], 1'b0};

	wire d3 = dm_src[5];

	logic dhb;
	always_comb begin
		dhb = 1'b0;
		for (int c = 2; c < NS; c++) dhb |= lb_v[c] && lb_tag[c][23:7] == dm_qs[23:7] && dm_src[6:5] == 2'(c - 2);
	end
	// A read hit. Not for a unit that writes main RAM, whose request would meet the read-ahead on the port.
	wire dm_hit = !dm_we && dm_src[31:24] == 8'h02 && (dhb && dm_dst[31:24] != 8'h02);

	// A SWP in main RAM is one access: from its read to its write neither the other CPU nor a DMA is granted.
	// Sound is, because its samples can't wait and are no locks. The lock ends by itself after 255 clocks, so
	// a write that never comes (a reset, an interrupt before the core took the word) can't hold the bus.
	logic [7:0] lk_t;
	wire        lk_go = st == S_GO && tgt == T_MAIN && (mst == 2'd1 ? a9_lock : mst == 2'd2 && a7_lock);
	always_ff @(posedge clk) begin
		lk_t <= lk_go ? 8'd0 : lk_t + 8'd1;
		if (rst) {a7_lk, a9_lk} <= 2'b00;
		else if (lk_go) {a7_lk, a9_lk} <= we ? 2'b00 : {mst == 2'd2, mst == 2'd1};
		else if (lk_t == '1) {a7_lk, a9_lk} <= 2'b00;
	end
	wire dm_rq = dm_req && !a9_lk && !a7_lk;
	wire a7_rq = a7_req && !a9_lk;

	logic sd_busy;  // the sound side path has main RAM
	logic ra_busy;  // a read-ahead has main RAM
	// DMA pacing: pg counts clocks since the last unit started (saturating). The next one waits plim.
	localparam int PGW = 6;
	logic [PGW-1:0] pg;
	logic [4:0] plim;
	wire  pc_hold0 = pg < PGW'(plim);

	// The ARM7's copies from main RAM would keep the ARM9 waiting to their end, although on a DS they don't use its
	// bus: behind each of their requests a waiting ARM9 has its turn.
	logic a9_turn;
	wire  pc_hold = pc_hold0 || a9_turn;

	logic [31:0] sd_rdata;
	// While the pace holds a DMA unit, the DMA's own CPU stays out too
	wire pc_gap = dm_rq && pc_hold;
	logic h9;
	logic pk;
	logic a9_wok, a9_rok;  // the time of the ARM9's earlier stores is over; its read has waited long enough
	wire a9_wait = a9_cost[0] && !(a9_we ? a9_wok : a9_rok);
	// (a7_more can't stop the write of a SWP that has begun: the ARM7 waits for it)
	wire a9_g = a9_req && !a7_lk && !(a7_more && !a9_lk) && !(pc_gap && !dm_cpu) && !pk && !h9 && !a9_wait;

	always_comb begin
		// During a read-ahead only DMA hits go. Otherwise sound, then the ARM7 (unless its own DMA asks),
		// then DMA when its pace allows, then the ARM9. The pace's gap delays only the DMA and its own CPU,
		// which waits for the whole DMA on the DS. The ARM7 goes before the ARM9 as on the DS, where its
		// back-to-back loads keep the ARM9's line fills out.
		grant = 4'd0;
		if (!sd_busy) if (ra_busy) begin if (dm_rq && dm_hit) grant[0] = !pc_hold; end
		else if (sn_req) grant[3] = 1'b1;
		else if (a7_rq && !(dm_rq && dm_cpu)) grant[2] = 1'b1;
		else if (dm_rq && !pc_hold) grant[0] = 1'b1;
		else grant[1] = a9_g;
	end

	// gs picks the request to latch; with nobody granted its value does not matter
	wire  gs3 = !ra_busy && sn_req;
	wire  gs2 = !ra_busy && !gs3 && a7_rq && !(dm_rq && dm_cpu);

	wire  gs0 = ra_busy || (!gs3 && !gs2 && dm_rq && !pc_hold);

	wire [3:0] gs = {gs3, gs2, !gs0 && !gs2 && !gs3, gs0};

	logic ue;  // the write of a DMA unit from I/O (below): the next unit's address is there
	always_comb begin
		g_cls = grant[0] ? {1'b1, d3} : grant[1] ? 2'd0 : 2'd1;
		g_w   = grant[0] ? dm_addr[3:2] : grant[1] ? a9_addr[3:2] : grant[2] ? a7_addr[3:2] : sn_addr[3:2];
		lb_ra = st == S_IDLE ? (grant[0] ? {1'b1, dm_src[6:5], dm_addr[4:2]} : {3'd0, g_cls[0], g_w})
									  : ue ? {1'b1, dm_src[6:5], dm_addr[4:2]}  // (the unit that ue_go grants)
									  : (cls[1] ? {1'b1, addr[6:5], addr[4:2]} : {3'd0, cls[0], addr[3:2]});
	end

	logic done;  // pulse in S_DONE
	wire [31:0] hw  = addr[1] ? {16'd0, rdata[31:16]} : {16'd0, rdata[15:0]};
	wire [15:0] lb_h = addr[1] ? lb_q[31:16] : lb_q[15:0];
	logic        u;  // a DMA unit's read is in flight; its write to dm_dst follows
	// A unit from an I/O register takes 4 clocks, 2 of the DS's cycles: the engine gets its answer with the
	// read's data, so its next request is there when the write goes:
	//   S_GO, S_GO  the read        S_WAIT  its data; dm_ack        S_GO  the write; the next unit's grant
	wire         ue_rd = st == S_WAIT && tgt_q == T_IO && mst == 2'd0 && u && io_ack;
	wire         ue_done;  // the write is taken this clock
	wire         ue_go;    // and the next unit follows
	assign       dm_wr7 = ue && cpu;
	wire         ugx = dm_dst[27:24] == 4'h4 && dm_dst[12:9] == 4'd2;  // to the GX FIFO or a port
	logic        ugw;  // S_GO is a write posted to the geometry engine

	// The ARM9's GX writes are posted too: handed over in S_GO (dx_valid) and answered without the I/O
	// request and io_ack
	wire         a9gx = a9_gx;

	wire         d_line = mst == 2'd0;  // the access fills a 32-byte DMA line
	wire         f_this = d_line ? fw == addr[4:2] : fw[1:0] == addr[3:2];  // the fill word is the access's
	logic        io_go2;  // the clock before was S_GO too, with the same addr, be and wdata
	// A unit's main RAM read reloads S_GO with its write, so it doesn't count
	wire         u_rl = u && tgt == T_MAIN;
	always_ff @(posedge clk) io_go2 <= st == S_GO && !u_rl && !(ue && tgt != T_IO);
	// An ARM9 access to the 3D registers waits while a posted word does
	wire gx_hold = !dx_idle && !cpu && !addr[12] && (addr[11:10] != 2'd0 || addr[9:5] >= 5'h19);

	logic [23:5] ul;  // the unit's source line
	wire  [23:6] ul_1 = ul[23:6] + 18'd1;
	wire  [23:6] ul_p = {ul_1[23:22] & {2{dsi}}, ul_1[21:6]};

	// the line after the unit's
	wire  [23:4] uq = {ul[5] ? ul_p : ul[23:6], ~ul[5], 1'b0};

	typedef enum logic [1:0] { RA_IDLE, RA_MAIN, RA_FILL } ra_t;
	ra_t ra_st;

	// uln: how many lines the run still reaches. Read ahead the next line, or both of the next pair.
	logic [1:0]  uln;
	logic        ub0, ub1;
	logic [23:5] uq1;
	  assign uq1 = {ul_p, 1'b0};
	always_comb begin
		ub0 = 1'b0; ub1 = 1'b0;
		for (int c = 2; c < NS; c++) begin
			if (c[0]) ub0 |= !ul[5] && lb_v[c] && lb_tag[c][23:7] == ul[23:7] && ul[6] == (c > 3);
			else ub1 |= lb_v[c] && lb_tag[c][23:7] == ul_p[23:7] && ul_p[6] == (c > 3);
		end
		if (ul[5]) ub0 = ub1;
	end
	wire         rb_1 = uln != 2'd0 && !ub0;
	wire         rb_2 = uln[1] && ub0 && uq[5] && !ub1;
	wire  [23:5] rb_q = rb_1 ? uq[23:5] : uq1;
	wire         rb_n = rb_1 ? !uq[5] && uln[1] : uln == 2'd3;
	logic        pw_v;
	wire  wg_ra;
	wire  iof_dr;
	// A read-ahead starts while the unit waits, and no other use of the port is pending
	wire ra_start = ra_st == RA_IDLE && sd_st == SD_IDLE && !pw_v && !wg_ra && !(sn_req && sn_addr[31:24] == 8'h02)
				  && (st == S_WAIT || (st == S_GO && ugw && !dx_ready) || (st == S_IDLE && pc_gap && grant == 4'd0)

					  || (st == S_DONE && !u && tgt_q != T_MAIN)

					  || (st == S_GO && iof_dr)
					 ) && mst == 2'd0 && (rb_1 || rb_2);

	assign ra_busy = ra_st != RA_IDLE;
	assign ra_fill = ra_st == RA_FILL;

	// A DMA unit's I/O write is finished in S_WAIT with io_ack (or in S_GO on the GX port). One to the DMA's own
	// registers (0x080-0x0FF) in S_DONE: sys_dma takes a new channel's addresses in io_ack's clock.
	assign iof_io = st == S_WAIT && tgt_q == T_IO && io_ack && mst == 2'd0 && we && addr[11:7] != 5'd1;
	wire  iof_gx = 1'b0;

	assign iof_dr = tgt == T_IO && !ugw && mst == 2'd0 && we && !cpu && addr[11:7] == 5'd0;

	assign iof_go = st == S_GO && iof_dr && io_go2;

	// An ARM9 read of the 3D register file that waits on the geometry engine would hold the bus against the
	// others: it is parked, and answered when gxp_done comes. An ARM9 GX access that only waits returns to
	// S_IDLE and is granted again later.
	wire  g3_blk = addr[27:24] == 4'h4 && addr[23:12] == 12'h000 && addr[11:0] >= 12'h320;
	wire  g3_rf  = g3_blk && addr[11:0] >= 12'h620 && addr[11:0] < 12'h6A4;
	wire  rel_other = (dm_rq && !pc_hold) || a7_rq || sn_req;
	wire  gx_wait = st == S_GO && mst == 2'd1 && tgt == T_IO && (ugw ? !dx_ready : gx_hold);

	wire  pk_go = st == S_WAIT && tgt_q == T_IO && mst == 2'd1 && !we && g3_rf && !io_ack && rel_other;

	wire  gx_rel = gx_wait && rel_other;
	wire  pk_hold = pk && !cpu && g3_blk;
	assign gx_park = pk || pk_go;
	always_ff @(posedge clk) pk <= !rst && (pk ? !gxp_done : pk_go);
	// A DMA's VRAM write is offered in S_GO, and an ARM9 VRAM read asks there too, a clock early
	wire  vrp_go = st == S_GO && (mst == 2'd0) && we && tgt == T_VRAM && !drop_w9;

	wire  vrr_go = st == S_GO && (mst == 2'd1 || mst == 2'd2) && !we && tgt == T_VRAM;

	// A block read outside main RAM goes word by word through S_DONE, except VRAM, which streams
	wire  bs_vr   = blk && !we && tgt_q == T_VRAM;
	wire  bs_po   = blk && !we && (tgt_q == T_PAL || tgt_q == T_OAM);
	logic bs_l;
	wire  bl_word = blk && !we && tgt_q != T_MAIN && !bs_vr;
	wire  bl_more = bl_word && (bs_po ? !bs_l : addr[4:2] != 3'd7);
	wire  bs_oam  = bs_po && st == S_DONE && !bs_l && tgt_q == T_OAM;
	assign oam_cre = st == S_GO && tgt == T_OAM && !we || bs_oam;  // (bs_oam: the next word of an OAM block)

	wire  u_go;
	wire  wg_take;
	wire  wg_wait;
	wire  ua_wait;
	wire pw_take;
	always_ff @(posedge clk) begin
		if (rst) begin
			st <= S_IDLE;

			lb_v <= '0; uln <= 2'd0;

			u <= 1'b0;
			ugw <= 1'b0;
			ue <= 1'b0;
			dsl <= 1'b0;
		end else case (st)
			S_IDLE: begin ugw <= gs[1] && a9gx;
			  if (|grant) begin
				st <= S_GO;

				if (!grant[1] && !grant[2]) blk <= 1'b0;
				u <= grant[0] && dm_unit;
				if (grant[0]) begin dsl <= d3;  uln <= dm_unit ? dm_ln : 2'd0; end

				if (gs[0]) begin
					mst <= 2'd0; cpu <= dm_cpu; we <= dm_we;
					addr <= dm_size32 ? {dm_addr[31:2], 2'b00} : {dm_addr[31:1], 1'b0};
					be <= dm_size32 ? 4'hF : dm_addr[1] ? 4'b1100 : 4'b0011;
					wdata <= dm_size32 ? dm_wdata : {dm_wdata[15:0], dm_wdata[15:0]};
				end else if (gs[1]) begin
					mst <= 2'd1; cpu <= 1'b0; we <= a9_we; addr <= a9_addr; be <= a9_be; wdata <= a9_wdata;

					blk <= a9_n8;

					if (a9_n8) begin addr[4:0] <= {!a9_we ? a9_addr[4:2] : 3'd0, 2'b00}; be <= 4'hF; end
				end else if (gs[2]) begin
					mst <= 2'd2; cpu <= 1'b1; we <= a7_we; addr <= a7_addr; be <= a7_be; wdata <= a7_wdata;
					blk <= a7_n8;
				end else begin
					mst <= 2'd3; cpu <= 1'b1; we <= sn_we; addr <= {sn_addr[31:2], 2'b00}; be <= 4'hF; wdata <= sn_wdata;
				end
			  end
			end
			// tgt is decoded here; tgt_q holds it from the next state on
			S_GO: begin
				tgt_q <= tgt;
				if (u_go) addr <= dm_dst;
				if (u_go) begin
					 ul <= ram_a[23:5]; we <= 1'b1; ugw <= ugx; u <= 1'b0;

					be <= dm_size32 ? 4'hF : dm_dst[1] ? 4'b1100 : 4'b0011;

					wdata <= dm_size32 ? lb_q : {lb_h, lb_h};
				end
				if (gx_rel) st <= S_IDLE;
				else unique case (tgt)
					T_MAIN: if (wg_take) begin  // into the gather buffer
						for (int c = 0; c < NS; c++) if (t_eq[c]) lb_v[c] <= 1'b0;
						st <= S_DONE;
					end else if (!(pw_v || wg_wait || ua_wait)) if (pw_take) begin
						for (int c = 0; c < NS; c++) if (t_eq[c]) lb_v[c] <= 1'b0;
						st <= S_DONE;
					end else begin
						if (blk) begin
							st <= S_MAIN;
						end else if (we) begin
							for (int c = 0; c < NS; c++) if (t_eq[c]) lb_v[c] <= 1'b0;
							st <= S_MAIN;
						end else if (lb_hit) begin
							st <= S_DONE;
							if (u) st <= S_GO;
							else if (u) begin
								 ul <= ram_a[23:5];  we <= 1'b1; ugw <= ugx; u <= 1'b0; st <= S_GO;
								be <= dm_size32 ? 4'hF : dm_dst[1] ? 4'b1100 : 4'b0011;

								wdata <= dm_size32 ? lb_q : {lb_h, lb_h};
							end
						end else begin
							lb_v[ci] <= 1'b0;
							st <= S_MAIN;
						end
					end
					T_SWRAM, T_WRAM7, T_XRAM: st <= drop_w9 ? S_DONE : S_FR;
					T_BIOS7, T_BIOS9: st <= we ? S_DONE : S_FR;
					T_BOOT: st <= we && !bt_w ? S_DONE : S_FR;
					T_PAL: st <= we ? S_DONE : S_RAM;
					T_OAM: if (we || oam_cgnt) st <= we ? S_DONE : S_RAM;
					T_IO: if (ugw) begin if (dx_ready) st <= iof_gx ? S_IDLE : S_DONE; end
						  else if (iof_go) st <= ss_fr ? S_FR : S_IDLE;
						  else if (!gx_hold && !pk_hold && io_go2) st <= S_WAIT;

					T_VRAM: st <= drop_w9 ? S_DONE : (vrp_go && vr_wack) ? S_DONE : S_WAIT;

					T_GBA: st <= cpu == (gb_own7 || dsi) ? S_WAIT : S_DONE;
					default: st <= S_DONE;  // S_DONE
				endcase
			end
			S_RAM: begin
				st <= S_DONE;
				if (bs_po) begin bs_l <= addr[4:2] == 3'd7; addr[4:2] <= addr[4:2] + 3'd1; end
			end
			S_MAIN: begin
				if (mr_ack) begin
					if (we) st <= S_DONE;
					else st <= S_FILL;
				end
			end
			S_FILL: if (mr_rvalid && blk) begin
				if (fw == 3'd7) st <= S_DONE;
			end else if (mr_rvalid) begin
				if (d_line ? fw == 3'd7 : fw[1:0] == 2'd3) begin
					lb_v[ci] <= 1'b1; lb_tag[ci] <= {ram_a[23:5], !d_line && addr[4]};
					st <= S_DONE;
					if (u && dm_size32) begin
						 ul <= ram_a[23:5]; addr <= dm_dst; we <= 1'b1; be <= 4'hF; ugw <= ugx; u <= 1'b0; st <= S_GO;
						wdata <= f_this ? mr_rdata : rdata;
					end
				end
			end
			S_WAIT: begin
				if (tgt_q == T_IO) begin
					if (pk_go) st <= S_IDLE;
					else if (ue_rd) begin
						addr <= dm_dst; we <= 1'b1; ugw <= ugx; u <= 1'b0; ue <= 1'b1; st <= S_GO;
						be <= dm_size32 ? 4'hF : dm_dst[1] ? 4'b1100 : 4'b0011;
						wdata <= dm_size32 ? rd_n : addr[1] ? {2{rd_n[31:16]}} : {2{rd_n[15:0]}};
					end else if (io_ack) st <= !iof_io ? S_DONE : ss_fr ? S_FR : S_IDLE;
				end else if (tgt_q == T_GBA ? gb_ack : vr_ack) st <= S_DONE;
			end
			S_FR: if (fr_done) st <= tgt_q == T_IO ? S_IDLE : S_DONE;
			default:
				if (u) begin
					 ul <= ram_a[23:5]; we <= 1'b1; ugw <= ugx; u <= 1'b0; st <= S_GO;
					addr <= dm_dst;
					be <= dm_size32 ? 4'hF : dm_dst[1] ? 4'b1100 : 4'b0011;

					wdata <= dm_size32 ? rdata : {hw[15:0], hw[15:0]};
				end
				else if (bs_po && bl_more) st <= bs_oam && !oam_cgnt ? S_GO : S_RAM;
				else if (bl_more) begin addr[4:2] <= addr[4:2] + 3'd1; st <= S_GO; end
				else st <= ss_fr ? S_FR : S_IDLE;
		endcase
		if (st == S_IDLE || st == S_DONE || ue_done) ue <= 1'b0;
		if (ue_done) begin
			st <= ue_go ? S_GO : S_IDLE;
			if (ue_go) begin  // as S_IDLE's grant
				u <= dm_unit; dsl <= d3; uln <= dm_unit ? dm_ln : 2'd0; blk <= 1'b0; ugw <= 1'b0;
				cpu <= dm_cpu; we <= dm_we;
				addr <= dm_size32 ? {dm_addr[31:2], 2'b00} : {dm_addr[31:1], 1'b0};
				be <= dm_size32 ? 4'hF : dm_addr[1] ? 4'b1100 : 4'b0011;
				wdata <= dm_size32 ? dm_wdata : {dm_wdata[15:0], dm_wdata[15:0]};
			end
		end
		begin
			// The read-ahead's line is invalid while it fills
			if (ra_start) begin
				raq <= rb_q; ran16 <= rb_n; ra_h <= 1'b0;
				lb_v[3'd2 + {1'b0, rb_q[6:5]}] <= 1'b0;
				if (rb_n) lb_v[3'd2 + {1'b0, rb_q[6], 1'b1}] <= 1'b0;
			end
			if (ra_fill && mr_rvalid && fw == 3'd7) begin
				ra_h <= 1'b1;
				lb_v[3'd2 + {1'b0, ra_s}] <= 1'b1; lb_tag[3'd2 + {1'b0, ra_s}] <= {raq[23:7], ra_s, 1'b0};
			end
		end
		// A write by the sound side path drops the line buffers holding it
		if (sd_st == SD_MAIN && mr_ack && sn_we)
			for (int c = 0; c < NS; c++) if (t_eq[c]) lb_v[c] <= 1'b0;
	end

	// ---------------------------------------------------------------- the read data
	// One register, loaded on rd_ld from an OR of the sources, each gated to zero outside its own load
	wire  rd_go   = st == S_GO && !gx_rel;
	wire  rd_ld   = !rst && ((rd_go && tgt == T_MAIN && !pw_v && !pw_take && !wg_wait && !ua_wait && !blk && !we && lb_hit)
						  || (rd_go && tgt == T_GBA)
						  || (rd_go && tgt == T_NONE)
						  || st == S_RAM
						  || (st == S_FILL && mr_rvalid && (blk || f_this))
						  || (st == S_WAIT && tgt_q == T_IO && !pk_go && io_ack)
						  || (st == S_WAIT && tgt_q == T_VRAM && (vr_ack || (bs_vr && vr_rv)))
						  || (st == S_WAIT && tgt_q == T_GBA && gb_ack)
						  || (st == S_FR && fr_done));

	wire  rd_gmr  = st == S_FILL;

	wire  rd_gvr  = st == S_WAIT && tgt_q == T_VRAM;
	wire [31:0] rd_n;

		wire        g_gb  = st == S_WAIT && tgt_q == T_GBA;

		(* keep = 1 *) wire [31:0] k_ram, k_mem, k_vr;
		assign k_ram = (pal_q & {32{st == S_RAM && po_on && tgt_q == T_PAL}}) | (oam_q & {32{st == S_RAM && po_on && tgt_q != T_BOOT && tgt_q != T_PAL}})
					 | (boot_q & {32{1'b0}});
		assign k_mem = (lb_q & {32{st == S_GO && tgt == T_MAIN}}) | (mr_rdata & {32{rd_gmr}}) | (fx_rdata & {32{st == S_FR}});
		assign k_vr  = (vr_rdata & {32{rd_gvr}}) | (gb_rdata & {32{g_gb}}) | (gxp_rdata & {32{gx_on}});
		assign rd_n  = io_rdata | k_ram | k_mem | k_vr | {16'd0, io_rdlo};

	always_ff @(posedge clk) if (rd_ld) rdata <= rd_n;

	wire  wg_sn;
	// ---------------------------------------------------------------- sound side path
	// While the machine waits for an I/O or VRAM answer (or for the geometry engine to take a posted word),
	// a sound request to main RAM is served on the idle main RAM port. A VRAM write can wait hundreds of
	// microseconds behind the 2D engine, which makes sound steps late; and a CPU access to a sound register
	// waits for the engine while the engine may itself be waiting for memory, which would deadlock. Sound
	// requests to anywhere else still wait.
	wire sd_start = sd_st == SD_IDLE && !ra_busy && !pw_v && !wg_sn && (st == S_WAIT || (st == S_GO && ugw && !dx_ready))
				  && sn_req && sn_addr[31:24] == 8'h02;
	assign sd_busy = sd_st != SD_IDLE;
	always_ff @(posedge clk) begin
		if (rst) sd_st <= SD_IDLE;
		else case (sd_st)
			SD_IDLE: if (sd_start) sd_st <= SD_MAIN;
			SD_MAIN: if (mr_ack) begin
				if (sn_we) sd_st <= SD_ACK;
				else sd_st <= SD_FILL;
			end
			SD_FILL: if (mr_rvalid) begin
				if (fw[1:0] == 2'd3) sd_st <= SD_ACK;
			end
			default: sd_st <= SD_IDLE;
		endcase
	end
	wire sd_on = sd_st == SD_MAIN || sd_st == SD_FILL;
	always_ff @(posedge clk)

		// fw counts the fill's words for whichever of the machine, the side path and the read-ahead is
		// reading: never two at once
		if (mr_ack && (st == S_MAIN && !we || sd_st == SD_MAIN && !sn_we || ra_st == RA_MAIN)) fw <= 3'd0;
		else if (mr_rvalid && (st == S_FILL || sd_st == SD_FILL || ra_st == RA_FILL)) fw <= fw + 3'd1;

	always_ff @(posedge clk) begin
		// ---------------------------------------------------------------- DMA read-ahead
		// While a unit's write waits for its target (I/O, the GX FIFO, VRAM), the next source line is read
		// into a free DMA slot, so the next unit hits it. Grants wait while it runs, so no main RAM write can
		// pass it.
		if (rst) ra_st <= RA_IDLE;
		else case (ra_st)
			RA_IDLE: if (ra_start) begin
				ra_st <= RA_MAIN;
			end
			RA_MAIN: if (mr_ack) ra_st <= RA_FILL;
			default: if (mr_rvalid) begin
				if (fw == (3'd7) && !(ran16 && !ra_h)) ra_st <= RA_IDLE;
			end
		endcase
	end
	wire ra_on = ra_st == RA_MAIN || ra_st == RA_FILL;

	// ---------------------------------------------------------------- DMA posted main RAM write
	// A DMA write to main RAM is acked once its word is taken, and goes out on its own. Consecutive units are
	// gathered by halfword into a two-half buffer and go out as a 32-byte (or 16-byte) block; the other half
	// takes the next units meanwhile.
	logic [23:2] pw_a;
	logic [3:0]  pw_be;
	logic [31:0] pw_d;
	logic        gb, pw_b8, pw_g;  // half being gathered; going out as a block; going out from the buffer
	logic [4:0]  gn;  // halfwords gathered
	logic [23:5] gt;  // the line being gathered
	logic [3:0]  gi;  // clocks since the last unit gathered
	logic [2:0]  pw_n;  // last word to go out
	logic        pw_hl;  // the last word: only its low half

	logic        ghi;  // the gather began at the line's middle
	logic        pw_w4, pw_hf;  // the block has 4 words; its half of the line
	logic        pw_mo;  // single words follow the 4-word block

	// A unit whose read waited (VRAM, I/O) may find the side path or a read-ahead on main RAM by its write:
	// it waits, or it would take their ack for its own
	assign ua_wait = st == S_GO && tgt == T_MAIN && (sd_st != SD_IDLE || ra_st != RA_IDLE) && (we || !lb_hit);

	// A CPU's word write can be gathered too
	wire  gd9    = mst == 2'd1 && be == 4'hF;
	wire  gd7    = mst == 2'd2 && be == 4'hF;

	wire  gd     = st == S_GO && tgt == T_MAIN && we && !blk && !gx_rel && (mst == 2'd0 || gd9 || gd7);
	wire  g_nx   = gn != 5'd0 && {ram_a, addr[1]} == {gt, gn[3:0]} && !(gn[0] && be == 4'hF);
	wire  g_sa   = addr[3:1] == 3'd0;
	wire  g_st   = gn == 5'd0 && g_sa;
	wire  g_end  = addr[4:2] == 3'd7 && be[3];
	assign wg_take = gd && (g_nx || g_st) && sd_st == SD_IDLE && ra_st == RA_IDLE && !(g_end && pw_v);

	wire  g_hit  = ram_a[23:5] == gt;

	assign wg_wait = gn != 5'd0 && st == S_GO && tgt == T_MAIN && (gd && (mst == 2'd0 || g_sa) || g_hit);

	logic u_hit;
	always_comb begin
		u_hit = 1'b0;
		for (int c = 2; c < NS; c++)

			u_hit |= lb_v[c] && lb_tag[c][23:7] == ram_a[23:7] && addr[6:5] == 2'(c - 2);
	end

	assign u_go = u && !we && tgt == T_MAIN && !pw_v && !(gn != 5'd0 && g_hit) && u_hit;

	assign wg_ra = gn != 5'd0 && (rb_q[23:6] == gt[23:6]);

	assign wg_sn = gn != 5'd0;

	// The ARM9 is held off for the rest of 43 clocks after it began a whole line of word writes, to pace it
	logic [5:0] h9c;
	logic       h9l;

		always_ff @(posedge clk) begin
			if (rst) begin h9 <= 1'b0; h9l <= 1'b0; h9c <= '0; end
			else begin
				if (wg_take && gn == 5'd0) h9l <= gd9 && !addr[4];
				if (wg_take && gn == 5'd0 && gd9) h9c <= 6'd0;
				else if (h9c != 6'd63) h9c <= h9c + 6'd1;

				h9 <= (wg_take && g_end && gd9 && h9l || h9) && h9c < 6'd43;
			end
		end

	// A full line goes out at once; a part when another access needs it, or after 15 idle clocks
	wire  g_free = !pw_v && sd_st == SD_IDLE && ra_st == RA_IDLE;
	wire  g_part = g_free && gn != 5'd0 && (wg_wait && !wg_take || (st == S_IDLE || st == S_WAIT || st == S_GO && tgt != T_MAIN) && !ra_start && !sd_start
											&& (gi == 4'd15 || st != S_IDLE && sn_req));
	wire  g_full = wg_take && g_end;
	wire  g_lo   = !ghi && gn[3];  // a part of a low half: its first four words are there
	(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] wg_h [16];
	(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] wg_l [16];
	always_ff @(posedge clk) if (wg_take) begin
		if (be[3]) wg_h[{gb, addr[4:2]}] <= wdata[31:16];
		if (be[0]) wg_l[{gb, addr[4:2]}] <= wdata[15:0];
	end
	always_ff @(posedge clk) begin
		if (rst) begin gn <= 5'd0; gb <= 1'b0; gi <= 4'd0; gt <= '0; ghi <= 1'b0; end
		else begin
			if (wg_take) begin gt <= ram_a[23:5]; gn <= g_end ? 5'd0 : {1'b0, addr[4:2], 1'b0} + (be[3] ? 5'd2 : 5'd1); end
			else if (g_part) gn <= 5'd0;
			if (wg_take && gn == 5'd0) ghi <= addr[4];
			if (g_full || g_part) gb <= !gb;
			gi <= wg_take || gn == 5'd0 ? 4'd0 : gi == 4'd15 ? gi : gi + 4'd1;
		end
	end
	// A single word, not gathered
	assign pw_take = !wg_take && !wg_wait && st == S_GO && tgt == T_MAIN && mst == 2'd0 && we && !blk && !pw_v
				 && sd_st == SD_IDLE && ra_st == RA_IDLE;
	wire pw_on = pw_v && sd_st == SD_IDLE && ra_st == RA_IDLE;

	// (not to I/O: that has its own end.) The ARM7 waits for the row of units: on a DS it has a bus of its own and
	// can't come between them.
	assign ue_done = st == S_GO && ue && (tgt == T_PAL || tgt == T_OAM || (tgt == T_VRAM && (drop_w9 || vr_wack)) || wg_take || pw_take);
	assign ue_go = ue_done && dm_rq && !pc_hold && !sn_req && !sd_busy;
	always_ff @(posedge clk) begin
		if (rst) begin pw_v <= 1'b0; pw_g <= 1'b0; pw_b8 <= 1'b0; pw_mo <= 1'b0; end
		else if (pw_take) begin
			pw_v <= 1'b1; pw_b8 <= 1'b0;
		end
		else if ((g_full || g_part)) begin
			pw_v <= 1'b1; pw_b8 <= g_full || g_lo; pw_mo <= !g_full && g_lo && gn[2:0] != 3'd0;
		end
		else if (pw_g && pw_b8 && pw_on && mr_wnext) pw_a[4:2] <= pw_a[4:2] + 3'd1;
		else if (pw_on && mr_ack) begin
			if (pw_g && !pw_b8 && pw_a[4:2] != pw_n) pw_a[4:2] <= pw_a[4:2] + 3'd1;
			else pw_v <= 1'b0;
		end

		// Which words of the gathered line go. Loaded while nothing is posted, which keeps the late gather
		// condition off their enable.
		if (!pw_v) begin pw_a <= gn != 5'd0 ? {gt, ghi, 2'd0} : ram_a; pw_g <= gn != 5'd0; pw_be <= be;  end

		if (pw_b8 && pw_on && mr_ack) begin pw_v <= pw_mo; if (pw_mo) begin pw_b8 <= 1'b0; pw_mo <= 1'b0; end end
	end

	always_ff @(posedge clk) if (!pw_v) begin
		pw_w4 <= (ghi || !g_full); pw_hf <= ghi; pw_n <= gn[3:1] - 3'(!gn[0]); pw_hl <= gn[0];
	end

	wire [31:0] wg_q  = {wg_h[{!gb, pw_a[4:2]}], wg_l[{!gb, pw_a[4:2]}]};
	wire [31:0] pw_dm = pw_g ? wg_q : pw_d;

	wire [3:0]  pw_bm = pw_g ? (!pw_b8 && pw_hl && pw_a[4:2] == pw_n ? 4'b0011 : 4'hF) : pw_be;

		// One register for the posted word and the sound side path's read word: never both in use
		logic [31:0] w_q;
		wire         sd_ld = sd_st == SD_FILL && mr_rvalid && fw[1:0] == sn_addr[3:2];

		always_ff @(posedge clk) if (pw_take || sd_ld) w_q <= pw_take ? wdata : mr_rdata;

		assign sd_rdata = w_q, pw_d = w_q;

	// ---------------------------------------------------------------- ARM9 pacing
	// Our memories answer sooner than a DS's. The ARM9 waits before its grant for the difference (a9_cost),
	// so the bus is free for the others meanwhile. A read waits for its own time. A store goes at once, as
	// into a write buffer, and its time runs until the next access: str, str, ldr
	//   DS     |--- str ---|--- str ---|--- ldr ---|
	//   here   |str|.......|str|.......|.......|ldr|
	// The later words of one instruction don't wait. The save state program isn't held.
	// Clocks from the grant to the ARM9's next request, and 2: from the line buffer, from SDRAM, a line
	localparam logic [5:0] LAT_HIT = 6'd8, LAT_MISS = 6'd18, LAT_LINE = 6'd22;
	wire  [5:0] a9_clks = {a9_cost[5:1], 1'b0};
	wire  [6:0] a9_net  = {1'b0, a9_clks} - {3'd0, a9_late};  // negative: later than this one costs
	logic [5:0] a9_due;   // clocks a DS still needs for the stores
	logic [5:0] a9_left;  // and for the read that waits or runs
	logic [3:0] a9_late;  // clocks the last reads took too long: the next one waits less
	logic       a9_seen, a9_lb;
	wire        a9_on = st != S_IDLE && mst == 2'd1;
	always_ff @(posedge clk) begin
		a9_due  <= a9_due - 6'(a9_due != 6'd0) + (a9_on && st == S_GO && !io_go2 && we ? a9_clks : 6'd0);
		a9_wok  <= ss_mode || a9_due <= 6'd3;

		a9_lb   <= !a9_addr[25] || lb_v[0] && lb_tag[0] == {a9_addr[23:22] & {2{dsi}}, a9_addr[21:4]};  // (or palette: as soon)
		a9_seen <= a9_req && !a9_we && a9_wok && !a9_on;
		a9_left <= !a9_seen && !a9_on ? a9_net[5:0] & {6{!a9_net[6]}} : a9_left - 6'(a9_left != 6'd0);
		a9_rok  <= ss_mode || a9_seen && a9_left <= (a9_n8 ? LAT_LINE : a9_lb ? LAT_HIT : LAT_MISS);
		if (a9_seen) a9_late <= 4'd0;
		else if (a9_on && !we && a9_cost[0] && a9_left <= 6'd3 && a9_late != 4'd12) a9_late <= a9_late + 4'd1;
		if (rst) begin a9_due <= 6'd0; a9_seen <= 1'b0; a9_late <= 4'd0; end
	end

	// ---------------------------------------------------------------- DMA pacing
	// Clocks between two unit starts, from measurements on a DS, in system cycles a unit: 2; 3 for a word to VRAM,
	// the palette or main RAM; 4 for one from VRAM to main RAM; VRAM to VRAM 3 and 5. A pair of halfwords takes
	// twice a halfword's. Main RAM to main RAM 8, 9 for a word, for the read and for the write, which are requests
	// of their own.
	wire dm_rm = dm_src[31:24] == 8'h02, dm_wm = dm_dst[31:24] == 8'h02;
	wire dm_mm = dm_rm && dm_wm;
	wire dm_rv = dm_src[31:24] == 8'h06, dm_wv = dm_dst[31:24] == 8'h06;
	wire dm_w  = dm_size32 && !dm_pair;
	wire dm_3  = dm_w && (dm_wv || dm_dst[31:24] == 8'h05);
	wire dm_fl = dm_we && !dm_cpu && (dm_src[31:4] == 28'h040000E || dsi && dm_src[31:8] == 24'h040041);  // a fill: write after write
	wire [4:0] pace1 = dm_mm ? (dm_w ? 5'd18 : 5'd16) : dm_rv && dm_wv ? (dm_w ? 5'd10 : 5'd6)
					 : dm_w && dm_rv && dm_wm ? 5'd8 : dm_3 || (dm_w && dm_wm) ? 5'd6 : 5'd4;
	wire [4:0] pace  = dm_pair ? {pace1[3:0], 1'b0} : pace1;

	// Main RAM takes longer for the first unit of a burst (dm_new), and a burst ends by itself after 245 cycles.
	//   a write   2 cycles more, 6 if the RAM's last burst ends right before
	//   a read    4 (a word 5), or 7 (8); after the 245 cycles 9 (8, and 12 where the unit takes 3)
	logic [8:0] bt;     // clocks since the burst began, and 22: all ones when it ends
	logic       pm_l;   // the last unit used main RAM
	wire  [PGW-1:0] pg_late = pg - PGW'(plim);  // clocks the unit comes late
	wire        b_end = bt == '1;
	wire        b_new = (dm_rm || dm_wm) && !dm_mm && (dm_new || b_end);
	wire        b_bsy = pm_l && pg_late < PGW'(4);
	wire  [4:0] b_x = dm_wm ? (b_bsy || !dm_new ? 5'd12 : 5'd4)
					: !dm_new ? (!dm_w ? 5'd18 : dm_3 ? 5'd24 : 5'd16)
					: {4'd4, 1'b0} + (dm_w ? 5'd2 : 5'd0) + (b_bsy ? 5'd6 : 5'd0);

	// this unit's lateness is made up, up to DMA_PCR; none after a gap, for a burst's first or a read of I/O
	wire           pg_x = dm_new || dm_src[31:24] == 8'h04 || pg == '1;
	wire [PGW-1:0] pg_cr = pg_x ? '0 : pg_late > PGW'(DMA_PCR) ? PGW'(DMA_PCR) : pg_late;

	always_ff @(posedge clk)
		if (rst) begin pg <= '1; plim <= '0; bt <= '1; pm_l <= 1'b0; a9_turn <= 1'b0; end
		else begin
			if (!b_end) bt <= bt + 9'd1;
			if (pg != '1) pg <= pg + PGW'(1);
			if (st == S_IDLE) a9_turn <= grant[0] && dm_cpu && dm_rm && a9_req;
			if ((st == S_IDLE && grant[0] || ue_go) && (dm_unit || dm_pair || dm_fl || dm_mm)) begin
				pg   <= PGW'(1) + pg_cr;
				plim <= pace + (b_new ? b_x : 5'd0);
				pm_l <= dm_rm || dm_wm;
				if (b_new) bt <= 9'd22;
			end
		end

	// I/O: one request, in the second clock of S_GO, so addr, be and wdata have two clocks to the registers
	// (one clock more than the DS takes)
	assign io_pre   = st == S_GO && tgt == T_IO && !ugw && io_go2;
	always_ff @(posedge clk)
		// io_pre && a timer address, registered a clock early
		io_tmr <= !rst && st == S_GO && !u_rl && tgt == T_IO && !ugw && !(io_go2 && !gx_hold)
				  && addr[20:12] == 9'd0 && addr[11:4] == 8'h10;

	// The card's registers, decoded a clock before io_req
	wire [21:0] cart_word = addr[23:2];

	wire cart_data_word = cart_word == 22'h04_0004;

	wire cart_low_word = cart_word[21:3] == 19'h0000D && cart_word[2:0] != 3'd7;
	always_ff @(posedge clk) begin
		io_cart_hit <= !rst && (cart_data_word || cart_low_word);
		io_cart_reg <= cart_data_word ? 3'd4 : cart_word[2] ? 3'd5 : {1'b0, cart_word[1:0]};
	end
	// gx_hold's and pk_hold's address tests and io_cr's region, a clock after addr
	logic h_q, g3_q, cr_q;
	always_ff @(posedge clk) begin
		h_q  <= !cpu && !addr[12] && (addr[11:10] != 2'd0 || addr[9:5] >= 5'h19);
		g3_q <= !cpu && g3_blk;

		cr_q <= !cpu && (tgt == T_IO) && addr[23:12] == 12'd0 && addr[11:5] == 7'b0011010;
	end
	assign io_req   = io_pre && !(!dx_idle && h_q) && !(pk && g3_q);
	assign io_cr    = cr_q && (st == S_GO && !ugw && io_go2 && !(!dx_idle && h_q) && !(pk && g3_q));

	assign dx_valid = st == S_GO && ugw && dx_ready;
	assign io_cpu   = cpu;
	assign io_we    = we;
	assign io_be    = be;
	assign io_addr  = addr[23:2];
	assign io_wdata = wdata;

	assign vr_req   = (st == S_WAIT && tgt_q == T_VRAM) || vrp_go || vrr_go;

	assign vr_wpost = vrp_go && vr_wack;

	assign vr_cpu   = cpu;
	assign vr_dma   = mst == 2'd0;
	assign vr_we    = we;
	assign vr_n8    = bs_vr;
	assign vr_addr  = addr[23:2];
	assign vr_be    = be;
	assign vr_wdata = wdata;

	assign gb_req   = st == S_WAIT && tgt_q == T_GBA;
	assign gb_addr  = addr[27:0];

	// (no S_MAIN while a word is posted)
	wire pw_m = pw_on;

	wire pw_hb = pw_hf;

	assign mr_w4    = pw_m && pw_b8 && pw_w4;
	assign mr_req   = st == S_MAIN || sd_st == SD_MAIN || ra_st == RA_MAIN || pw_m;
	assign mr_we    = sd_on ? sn_we : pw_m || !ra_on && we;
	assign mr_addr  = sd_on ? ram_s : ra_on ? {{raq, 1'b0}, 2'b00} : pw_m ? (pw_b8 ? {pw_a[23:5], pw_hb, 2'd0} : pw_a) : (d_line && !we) ? {ram_a[23:5], 3'd0} : ram_a;
	assign mr_be    = sd_on || ra_on ? 4'hF : pw_m ? pw_bm : be;
	assign mr_wdata = sd_on ? sn_wdata : pw_m ? pw_dm : wdata;

	assign mr_n16   = !sd_on && ra_on && ran16;
	assign mr_n8    = pw_m && pw_b8 || !sd_on && !pw_m && (ra_on || !ra_on && (blk || d_line && !we));
	assign a9_wnext = 1'b0;
	always_ff @(posedge clk) rv9 <= (st == S_FILL && blk && mr_rvalid) || (st == S_WAIT && bs_vr && vr_rv);
	assign a9_rvalid = rv9 && mst == 2'd1 || ((st == S_DONE) && bl_word);
	assign a7_rvalid = rv9 && mst == 2'd2;

	// answers
	assign done     = st == S_DONE || iof_io || iof_go || (iof_gx && dx_ready);

	assign dm_ack   = done && mst == 2'd0 && !u && !ue || ue_rd;

	assign dm_rdata = be == 4'hF ? rdata : hw;

	wire   wg_pre   = wg_wait;  // the buffered 16 bytes can hit while the line's other half is gathered

	// (a parked read's answer is not foretold)
	assign a9_pre   = mst == 2'd1 && we && io_req || mst == 2'd1 && !we && (st == S_RAM || (st == S_FILL && mr_rvalid && (blk || fw[1:0] == 2'd3))
				   || (st == S_GO && !gx_rel && (tgt == T_NONE || (tgt == T_MAIN && !blk && lb_hit && !pw_v && !pw_take && !wg_pre)))
				   || (st == S_WAIT && (tgt_q == T_IO ? io_ack && !pk_go : tgt_q == T_GBA ? gb_ack : vr_ack || (bs_vr && vr_rv)))
				   || (st == S_FR && fr_done && tgt_q != T_IO));
	// a9_ack from short logic, for timing: the same as done for the ARM9. A block's address stands still
	// in the clock before S_DONE, so its last-word test is registered.
	logic bl_l;
	always_ff @(posedge clk) bl_l <= addr[4:2] == 3'd7;

	wire  a9_ackq = st == S_DONE && mst == 2'd1 && !(bl_word && (bs_po ? !bs_l : !bl_l));

	assign a9_ack   = a9_ackq || (pk && gxp_done);

	assign a9_rdata = pk && gxp_done ? gxp_rdata : rdata;
	assign a7_ack   = done && mst == 2'd2;
	assign a7_rdata = rdata;
	assign sn_ack   = (done && mst == 2'd3) || sd_st == SD_ACK;
	assign sn_rdata = sd_st == SD_ACK ? sd_rdata : rdata;

	wire   sd_mon     = sd_st == SD_ACK && sn_we;
	wire   bk_mon     = a9_wnext;
	assign mon_we     = (done && we) || (st == S_GO && ue) || sd_mon || bk_mon;

	assign mon_addr   = sd_mon ? {sn_addr[31:2], 2'b00} : bk_mon ? {addr[31:5], bk, 2'b00} : addr;

endmodule
