// VRAM bank controller. Banks A-I form one external physical space of 656 KiB:
//   A 0x00000  B 0x20000  C 0x40000  D 0x60000  (128 KiB each)
//   E 0x80000 (64 KiB)  F 0x90000  G 0x94000 (16 KiB)  H 0x98000 (32 KiB)  I 0xA0000 (16 KiB)
// VRAMCNT A-I map them into the views: engine A/B BG and OBJ, LCDC, ARM7, BG/OBJ extended
// palettes, 3D texture and texture palette. Where banks overlap, only the first in A-I order
// serves the access (a difference from the DS). Unmapped reads give 0, unmapped writes are
// dropped.
// Clients: the 2D engine's block reads (first priority), display capture, CPU/DMA words from
// the fabric, then the save and WiFi memory. The 3D texture and palette caches share the block
// port through nds_blk_arb. CPU/DMA writes are buffered and posted to an external write FIFO.
module nds_vram
	import gpu2d_pkg::*;
#(
	parameter integer PDW   = 9,
	parameter integer VR_BF = 4
) (
	input  logic        clk,
	input  logic        rst,
	input  logic [71:0] vramcnt,  // VRAMCNT_A in [7:0] ... VRAMCNT_I in [71:64]
	// CPU port (fabric): request held until ack
	input  logic        c_req,
	input  logic        c_cpu,    // 0 ARM9 map, 1 ARM7 map
	input  logic        c_dma,    // the request is a DMA's
	input  logic        c_we,
	input  logic [23:2] c_addr,   // offset in 0x06000000..0x06FFFFFF
	input  logic  [3:0] c_be,
	input  logic [31:0] c_wdata,
	input  logic        c_n8,     // the read is a block: words from c_addr to the end of its 32-byte line
	output logic        c_rv,     // a block's word is on c_rdata
	output logic        c_ack,
	output logic        c_wack,   // the write on c_* is taken this clock (c_ack follows a clock later)
	output logic [31:0] c_rdata,  // one register with sv_rdata: each is read at its own ack
	// 2D engine block port
	input  logic        g_req,
	input  blk_t        g_blk,
	input  logic        g_half,   // a 16-byte block
	input  logic  [1:0] g_word,   // the block's first 64-bit word
	input  logic        g_a,      // the 2D engine requests; g_blk is g_bblk with g_b, else g_ablk
	input  logic        g_b,      // the 3D side's request is the one on g_*
	input  blk_t        g_ablk,
	input  blk_t        g_bblk,
	output logic        g_ack,
	output logic        g_rvalid,
	output logic [63:0] g_rdata,  // {second word, first word} of a beat
	// display capture (bank << 16 | halfword index)
	input  logic           cap_we,
	input  logic    [17:0] cap_addr,
	input  logic    [15:0] cap_data,
	output logic           cap_ready,
	output logic           cw_valid,  // a word to write at VRAM word cw_addr, held until cw_ack
	output logic    [23:0] cw_addr,
	output logic    [31:0] cw_data,
	output logic     [1:0] cw_he,     // the word's halves to write {high, low}
	input  logic           cw_ack,
	input  logic [PDW-1:0] cw_fill,   // the write FIFO's words written and not popped (lags)
	input  logic [PDW-1:0] cw_pcnt,   // the write FIFO's words popped, mod 2^PDW (lags)
	// the cartridge's save memory (1 MiB at physical 0x100000) and the WiFi
	// block's memory (0x0F0000), lowest priority
	input  logic        sv_req,
	input  logic        sv_we,
	input  logic [20:2] sv_addr,  // full word address (nds_top adds the save's 0x100000)
	input  logic  [3:0] sv_be,
	input  logic [31:0] sv_wdata,
	output logic        sv_ack,
	output logic [31:0] sv_rdata,
	// external physical VRAM: request held until ack; reads return 1 or 8 words on rvalid
	output logic        vm_req,
	output logic        vm_we,
	output logic        vm_blk,
	output logic        vm_half,  // the block request is 4 words, not 8
	output logic        vm_tex,   // the block request is a 3D texture or texture-palette block
	output logic [20:2] vm_addr,
	output logic  [3:0] vm_be,
	output logic [31:0] vm_wdata,
	input  logic        vm_ack,
	input  logic        vm_rvalid,
	input  logic [31:0] vm_rdata,
	// ARM7 VRAMSTAT: bank C / D mapped to the ARM7
	output logic [1:0] vramstat,
	output logic       wb_busy  // acked writes are still buffered (nds_io holds a VRAMCNT write)
);
	localparam logic [3:0] V_ABG = 4'd0, V_BBG = 4'd1, V_AOBJ = 4'd2, V_BOBJ = 4'd3, V_LCDC = 4'd4, V_ARM7 =
		4'd5, V_ABGX = 4'd6, V_BBGX = 4'd7, V_AOBJX = 4'd8, V_BOBJX = 4'd9, V_TEX = 4'd10, V_TPAL = 4'd11;

	// physical base (bytes) and size (log2) per bank
	function automatic logic [19:0] bank_base(input int b);
		case (b)
			0:       return 20'h00000;
			1:       return 20'h20000;
			2:       return 20'h40000;
			3:       return 20'h60000;
			4:       return 20'h80000;
			5:       return 20'h90000;
			6:       return 20'h94000;
			7:       return 20'h98000;
			default: return 20'hA0000;
		endcase
	endfunction
	function automatic logic [19:0] bank_mask(input int b);
		case (b)
			0, 1, 2, 3: return 20'h1FFFF;
			4:          return 20'h0FFFF;
			7:          return 20'h07FFF;
			default:    return 20'h03FFF;
		endcase
	endfunction

	// does bank b serve view v at offset o?
	function automatic logic bank_hit(input int b, input logic [7:0] cnt, input logic [3:0] v,
									  input logic [19:0] o);
		logic [2:0] m;
		logic [1:0] f;
		m = cnt[2:0];
		f = cnt[4:3];
		if (!cnt[7]) return 1'b0;
		if (v == V_LCDC) begin
			// fixed LCDC layout, mapped while MST = 0
			if ((b == 0 || b == 1 || b == 7 || b == 8) ? m[1:0] != 2'd0 : m != 3'd0) return 1'b0;
			case (b)
				0:       return o[19:17] == 3'd0;
				1:       return o[19:17] == 3'd1;
				2:       return o[19:17] == 3'd2;
				3:       return o[19:17] == 3'd3;
				4:       return o[19:16] == 4'h8;
				5:       return o[19:14] == 6'h24;
				6:       return o[19:14] == 6'h25;
				7:       return o[19:15] == 5'h13;
				default: return o[19:14] == 6'h28;
			endcase
		end
		case (b)
			0, 1:
			case (m[1:0])  // A, B
				2'd1:    return v == V_ABG && o[18:17] == f;
				2'd2:    return v == V_AOBJ && o[17] == f[0];
				2'd3:    return v == V_TEX && o[18:17] == f;
				default: return 1'b0;
			endcase
			2, 3:
			case (m)  // C, D
				3'd1:    return v == V_ABG && o[18:17] == f;
				3'd2:    return v == V_ARM7 && o[17] == f[0];
				3'd3:    return v == V_TEX && o[18:17] == f;
				3'd4:    return v == (b == 2 ? V_BBG : V_BOBJ);
				default: return 1'b0;
			endcase
			4:
			case (m)  // E
				3'd1:    return v == V_ABG && o[18:16] == 3'd0;
				3'd2:    return v == V_AOBJ && o[17:16] == 2'd0;
				3'd3:    return v == V_TPAL && o[16] == 1'b0;
				3'd4:    return v == V_ABGX;
				default: return 1'b0;
			endcase
			5, 6:
			case (m)  // F, G
				3'd1:    return v == V_ABG && o[18:17] == 2'd0 && o[16] == f[1] && o[14] == f[0];
				3'd2:    return v == V_AOBJ && o[17] == 1'b0 && o[16] == f[1] && o[14] == f[0];
				3'd3:    return v == V_TPAL && o[16:14] == {f[1], 1'b0, f[0]};
				3'd4:    return v == V_ABGX && o[14] == f[0];
				3'd5:    return v == V_AOBJX;
				default: return 1'b0;
			endcase
			7:
			case (m[1:0])  // H
				2'd1:    return v == V_BBG && o[15] == 1'b0;
				2'd2:    return v == V_BBGX;
				default: return 1'b0;
			endcase
			default:
			case (m[1:0])  // I
				2'd1:    return v == V_BBG && o[15] == 1'b1;
				2'd2:    return v == V_BOBJ;
				2'd3:    return v == V_BOBJX;
				default: return 1'b0;
			endcase
		endcase
	endfunction

	// view offset -> physical byte address (first bank wins)
	function automatic logic [20:0] resolve(input logic [71:0] vc, input logic [3:0] v, input logic [19:0] o);
		// Each bank preserves the same low 14 bits. Select only the
		// bank-dependent part, then attach the offset once on a hit.
		logic [6:0] r;
		// when unmapped (r[6] 0) the low bits are not used, so they take bank I's value ungated

		r = {1'b0, 6'((bank_base(8) | (o & bank_mask(8))) >> 14)};

		for (int b = 8; b >= 0; b--)

		if (bank_hit(b, vc[b*8+:8], v, o)) r = {1'b1, 6'((bank_base(b) | (o & bank_mask(b))) >> 14)};
		return {r, o[13:0]};
	endfunction

	// ---- CPU view
	logic [ 3:0] c_view;
	logic [19:0] c_off;
	always_comb begin
		c_off = {c_addr[19:2], 2'b00};
		if (c_cpu) begin
			c_view = V_ARM7;
			c_off  = {2'b00, c_addr[17:2], 2'b00};
		end else
			case (c_addr[23:21])
				3'd0: begin
					c_view = V_ABG;
					c_off  = {1'b0, c_addr[18:2], 2'b00};
				end
				3'd1: begin
					c_view = V_BBG;
					c_off  = {3'b0, c_addr[16:2], 2'b00};
				end
				3'd2: begin
					c_view = V_AOBJ;
					c_off  = {2'b0, c_addr[17:2], 2'b00};
				end
				3'd3: begin
					c_view = V_BOBJ;
					c_off  = {3'b0, c_addr[16:2], 2'b00};
				end
				default: begin
					c_view = V_LCDC;
					c_off  = {c_addr[19:2], 2'b00};
				end
			endcase
	end

	// ---- 2D view
	// the 2D offset clears only the bits that a bank of its view would otherwise read: engine A
	// ext-BG's bit 15 (bank E's mask) and ext-OBJ's bit 13

	// ---- state machine
	typedef enum logic [3:0] {
		S_IDLE,
		S_GBLK,
		S_GZERO,
		S_CAP,
		S_CPU,
		S_CPUR,
		S_GRES,
		S_CRES,
		S_POST,
		S_RBLK,
		S_RFIL,
		S_WRES,
		S_PBLK,
		S_CBLK
	} st_t;
	st_t         st;

	wire         c_blk = c_n8 && !c_we;
	logic        fb_q;  // the fill is a block's (the next request may arrive before the fill ends)

	wire         fb = fb_q;

	logic [20:0] res_q;  // the resolver's answer for the request taken (S_GRES, S_CRES)
	// A block's words leave one a clock with no gap (a gap costs the ARM9's LDM more than a wait).
	// The first word waits in r_q (b1) until the rest can follow: in a fill, once cb_th words are
	// in, given that fill words come 2 clk_mem apart.
	logic [ 2:0] bc;  // the line's word being read (bc - 1 is in rb_q once bv)
	logic bv, b1;
	wire  [3:0] cb_th = res_q[4:2] == 3'd0 ? 4'd4 : res_q[4:2] == 3'd1 ? 4'd5 : 4'(res_q[4:2]) + 4'd3;

	logic [2:0] rb_w;
	wire        cb_go = (st == S_CBLK || (st == S_RFIL && fb && 4'(rb_w) >= cb_th && rb_w > bc));

	logic [2:0] beat;  // words received (block)
	logic [31:0] w0, w1;  // a beat's two words
	logic [31:0] r_q;  // the CPU's or the save port's read word
	assign c_rdata  = r_q;
	assign sv_rdata = r_q;
	assign g_rdata  = {w1, w0};
	logic wb_ack;
	assign c_wack = wb_ack;
	logic        cap_v;
	// the word's halfword: cap_pa is its word (a halfword index's bits 17:1)
	logic [15:0] cap_d;
	// Capture writes go out in pairs: an even halfword is held (cap_pd) and its odd partner's
	// arrival (cap_v) sends both as one 32-bit write. The 2D engine sends each captured line from
	// pixel 0 and an even number of them; an even half left by a line cut short is replaced.

	logic [15:0] cap_pd;
	logic [16:0] cap_pa;
	wire  [16:0] cap_wq = cap_pa;
	wire  [15:0] cap_lq = cap_pd;

	logic [20:2] va;
	logic vwe, vblk;
	logic vsv;  // the CPU states serve the save port

	// 2D blocks overlap: a block's request goes out while earlier words still arrive (in order).
	// CPU and save accesses and unmapped (zero) blocks wait until no block words are due.
	localparam int BWW = $clog2(8 * VR_BF + 1);

	logic [BWW-1:0] bw_left;  // block words still to come
	// the next block word is the second of a pair

	wire            bw_odd = bw_left[0];

	logic           bw_acc;  // a block request was accepted this cycle
	logic           post_p;  // a posted word may still be in the write FIFO
	// prefetch words are still to come, before any later block's; pf_w counts them from 0
	logic           pf_on;
	logic [    2:0] pf_w;

	// prefetch and block words are both due only with a whole block behind the prefetch
	// (VR_BF - 1 blocks may be due: of 4 words while there is a half one among them)
	logic           bw_h;
	wire            g_go = g_req && (pf_on ? bw_left == '0 : bw_left <= (bw_h ? BWW'(4 * (VR_BF - 1)) : BWW'(8 * (VR_BF - 1))));
	logic [19:5] pr_lo, pr_hi;  // the 8-word lines of the words posted while post_p is set
	// res_q's line against that range
	localparam int EPN = 1;

	wire r_blo = res_q[19:5] < pr_lo, r_ahi = res_q[19:5] > pr_hi;

	wire pr_hit = post_p && !r_blo && !r_ahi;

	logic [19:5] bt[VR_BF];  // lines of the last VR_BF blocks (in flight while bw_left != 0)
	logic bt_m;
	always_comb begin
		bt_m = 1'b0;

		for (int i = 0; i < VR_BF; i++) bt_m |= res_q[19:5] == bt[i];

	end
	wire         bt_hit = bw_left != '0 && bt_m;

	logic [31:0] rb_q;  // rb's registered read
	logic [31:0] rb_a, rb_h;  // rb_h: the word for a hit in S_IDLE (hit0 is tied 0)
	logic [19:5] lt                                      [2];  // the ways' lines
	logic        lv                                      [2];  // a way is valid
	logic        rb_inv;  // a write came during the fill

	logic fw, rd_dma;  // the way the last read used, the way a fill writes, the fill is a DMA's
	logic pf_req, pf_way, pf_inv;
	function automatic logic [3:0] rbi(input logic wy, input logic [2:0] w);
		return {wy, w};
	endfunction
	// the DMA's prefetch goes past posted words that are not in its line's range, or a VRAM to
	// VRAM copy would never prefetch
	wire  [19:5] pf_l = {lt[pf_way][19:6], pf_way};

	wire         pf_hit = post_p && pf_l >= pr_lo && pf_l <= pr_hi;

	// set 0 is compared with res_q + bit 5 (L+1's tag when L is odd), set 1 with res_q
	wire  [19:6] p_nt = res_q[19:6] + 14'(res_q[5]);
	wire         p_e0 = lt[0][19:6] == p_nt, p_e1 = lt[1][19:6] == res_q[19:6];
	logic        rb_col;  // the registered read was taken in the clock a write went to its word
	wire         p_h = !rb_col && (res_q[5] ? lv[1] && p_e1 : lv[0] && p_e0);
	wire  [ 1:0] lhit = {res_q[5] && p_h, !res_q[5] && p_h};
	wire         lh = res_q[5];

	// Prefetch line L+1 for a DMA read of L into the other way w, unless it is there or already
	// asked for. The request takes w's tag at once; none while prefetch words are due.
	function automatic logic pf_want(input logic w);
		return !pf_on && ((!(w ? p_e1 : p_e0)) || (!lv[w] && !pf_req));
	endfunction
	wire         any_w;

	// One resolver for all, registered: a request waits a clock in S_GRES or S_CRES for its answer,
	// so g_ack does not depend on the bank match (timing). A block is taken with g_ack, after which
	// its source may change.
	logic [20:0] res;
	logic wb_v, wb_p;  // the buffer holds a write; the post in S_POST is the buffer's

	logic [ 3:0] wbs_view;  // the buffer's view and offset, from q_meta at q_hd
	logic [19:2] wbs_off;

	wire         c_pbe = c_be == 4'hF || (c_be == 4'b0011 || c_be == 4'b1100);  // a write that can be posted
	wire         c_full = c_req && c_we && c_pbe;

	// words queued behind the buffer's (the buffer holds the oldest)

	logic wq_e, wq_f;  // the queue is empty / holds 16 words (valid with wb_v)

	// the queue's head word

	logic [39:0] q_rq;  // the head slot's word (read at q_hd)
	logic        q_we;  // a write into the tail slot this clock, and its lanes
	logic [ 3:0] q_ben;
	logic [ 4:0] q_wa;  // that slot, or the one behind it
	logic [55:0] push_d;
	wire         wb_pop;
	logic        wb_push;

	logic [4:0] q_hd, q_nx, q_tl;  // the buffer's slot, the one behind it (q_hd + 1), the next free one
	// q_meta: a posted word's view and offset in 20 bits (MLAB). CPU writes use views 0-5 and only LCDC's
	// offset has bit 19, so view code 6 is LCDC with bit 19 set
	(* ramstyle = "MLAB, no_rw_check" *)logic [19:0] q_meta                                              [32];
	wire         m_19 = push_d[55:52] == V_LCDC && push_d[51];
	wire  [19:0] m_wd = {m_19 ? 3'd6 : push_d[54:52], push_d[50:34]};

	// the buffer's word is q_meta[q_hd] whenever wb_v

	wire  [19:0] m_hd = q_meta[q_hd];

	assign {wbs_view, wbs_off} = m_hd[19:17] == 3'd6 ?
		{V_LCDC, 1'b1, m_hd[16:0]} : {1'b0, m_hd[19:17], 1'b0, m_hd[16:0]};

	// lanes {c_wdata[31:16], c_be[2], 000, c_wdata[15:0], c_be[0], 000}: a staged half's own enable is 1,
	// the other's 0; a pair's second half and a full word set theirs
	wire [39:0] q_wd = {c_wdata[31:16], c_be[2], 3'd0, c_wdata[15:0], c_be[0], 3'd0};
	always_ff @(posedge clk) begin
		if (wb_push) q_meta[q_tl] <= m_wd;
		if (rst) begin
			q_hd <= 5'd0;
			q_nx <= 5'd1;
			q_tl <= 5'd0;
		end else begin
			if (wb_push) q_tl <= q_tl + 5'd1;

			if (wb_pop) begin
				q_hd <= q_nx;
				q_nx <= q_nx + 5'd1;
			end

		end
	end


`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (40),
		.widthad_a                         (5),
		.numwords_a                        (32),
		.width_b                           (40),
		.widthad_b                         (5),
		.numwords_b                        (32),
		.width_byteena_a                   (4),
		.byte_size                         (10),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.address_aclr_b                    ("NONE"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_q (
		.clock0   (clk),
		.address_a(q_wa),
		.data_a   (q_wd),
		.wren_a   (q_we),
		.byteena_a(q_ben),
		.address_b(q_hd),
		.q_b      (q_rq)
	);
`else
	logic [39:0] q_mem[32];
	always_ff @(posedge clk) begin
		if (q_we) for (int k = 0; k < 4; k++) if (q_ben[k]) q_mem[q_wa][10*k+:10] <= q_wd[10*k+:10];
		// a read of the slot written at the same edge is undefined (mixed ports DONT_CARE): inverted here
		q_rq <= q_we && q_wa == q_hd ? ~q_mem[q_hd] : q_mem[q_hd];
	end
`endif
	// q_tl - q_nx is the queue's count while wb_v (at most 16 of 32 slots)
	assign wq_e = q_tl == q_nx;

	assign wq_f = q_tl[3:0] == q_nx[3:0] && q_tl[4] != q_nx[4];

	// wb_push may happen: the buffer is empty or the queue has room
	wire wb_room = !wb_v || (!wq_f);
	wire wb_take = c_full && !c_ack && wb_room;
	// a lone halfword write is staged; a write of the other half of its word merges with it
	logic hp_v;
	logic [3:0] hp_view;
	logic [19:2] hp_off;
	logic [15:0] hp_d;  // the staged half's 16 bits (posted alone in both halves, its enable picks one)
	// the staged half's enables {high, low}; it is always a halfword
	logic hp_hi;

	wire [1:0] hp_he = {hp_hi, !hp_hi};

	logic [2:0] hp_t;
	wire c_wr = c_full && !c_ack;  // a write waiting for its ack
	wire c_half = c_be == 4'b0011 || c_be == 4'b1100;
	wire
		hp_cmp = hp_v && c_half && {c_be[2], c_be[0]} == ~hp_he && c_view == hp_view && c_off[19:2] == hp_off;
	assign q_wa = q_tl + {4'd0, hp_v && !hp_cmp};
	wire
		hp_due = hp_v && (hp_t == 3'd7 || (c_req && !c_ack && !c_we));  // waited long enough, or a read waits
	// what enters the buffer / queue (wb_push) and whether the request is acked (wb_ack)
	logic hp_stage;

	always_comb begin
		wb_push  = wb_take;
		wb_ack   = wb_take;
		hp_stage = 1'b0;
		push_d   = {c_view, c_off[19:2], c_wdata, c_be[2], c_be[0]};
		q_we     = 1'b0;
		q_ben    = 4'hF;
		begin
			wb_push = 1'b0;
			wb_ack  = 1'b0;
			if (c_wr && hp_cmp) begin  // the pair: one full word
				wb_push = wb_room;
				wb_ack = wb_room;
				push_d = {
					hp_view, hp_off, hp_he[1] ? hp_d : c_wdata[31:16], hp_he[0] ? hp_d : c_wdata[15:0], 2'b11
				};
				q_we = wb_room;
				q_ben = {c_be[2], c_be[2], c_be[0], c_be[0]};  // (its own half's lanes)
			end else if (hp_v && c_wr && c_half) begin  // the staged half leaves alone, this one takes its place
				wb_push  = wb_room;
				push_d   = {hp_view, hp_off, hp_d, hp_d, hp_he};
				wb_ack   = wb_room;
				hp_stage = wb_room;
				q_we     = wb_room;  // (behind the slot that the other leaves in)
			end else if (hp_v &&
						 (c_wr || hp_due)) begin  // the staged half alone (a write waits a clock behind it)
				wb_push = wb_room;
				push_d  = {hp_view, hp_off, hp_d, hp_d, hp_he};
			end else if (c_wr && c_half) begin  // staged: acked now, no room needed
				wb_ack   = 1'b1;
				hp_stage = 1'b1;
				q_we     = 1'b1;  // (into the tail slot, which nothing else takes until its push)
			end else if (c_wr) begin
				wb_push = wb_room;
				wb_ack  = wb_room;
				q_we    = wb_room;
			end
		end
	end
	wire cw_post;
	// the buffer's word leaves: posted (S_POST's ack) or dropped unmapped (S_WRES)
	assign wb_pop  = wb_v && ((st == S_POST && wb_p && cw_post && cw_ack) || (st == S_WRES && !res_q[20]));
	// Buffered, queued and staged words are resolved to a bank when they leave, against VRAMCNT at
	// that time. A DS write lands under the VRAMCNT of its own time, so nds_io holds a VRAMCNT write
	// while any of them waits. Without that, a game that writes a palette through LCDC and remaps
	// the bank at once loses the write.

	assign wb_busy = (wb_v || hp_v);

	logic [ 3:0] a_view;
	logic [19:0] a_off;
	always_comb begin  // the 2D engine's view and offset
		a_off = {1'b0, g_ablk[13:0], 5'd0};
		case (g_ablk[17:15])
			SP_BG:   a_view = g_ablk[14] ? V_BBG : V_ABG;
			SP_OBJ:  a_view = g_ablk[14] ? V_BOBJ : V_AOBJ;
			SP_BGEXT: begin
				a_view    = g_ablk[14] ? V_BBGX : V_ABGX;
				a_off[15] = 1'b0;
			end
			SP_OBJEXT: begin
				a_view    = g_ablk[14] ? V_BOBJX : V_AOBJX;
				a_off[13] = 1'b0;
			end
			default: a_view = V_LCDC;
		endcase
	end

	wire [20:0] res_b = resolve(
		vramcnt, g_bblk[17:15] == SP_TPAL ? V_TPAL : V_TEX, {1'b0, g_bblk[13:0], 5'd0}
	);

	wire [20:0] res_a = resolve(vramcnt, a_view, a_off);
	wire [20:0] res_c = resolve(vramcnt, wb_v ? wbs_view : c_view, wb_v ? {wbs_off, 2'b00} : c_off);

	assign res = g_b ? res_b : g_a ? res_a : res_c;

	wire hit0 = 1'b0;

	assign g_ack = st == S_IDLE && g_go;
	// the block's space at its accept (g_blk may change after g_ack): a 3D texture / palette block
	logic g_tex;
	always_ff @(posedge clk) if (g_ack) g_tex <= g_blk[17:15] == SP_TEX || g_blk[17:15] == SP_TPAL;
	logic [1:0] g_wq;
	always_ff @(posedge clk) if (g_ack) g_wq <= g_word;
	logic g_hq;
	always_ff @(posedge clk) if (g_ack) g_hq <= g_half;
	assign vm_half = st == S_GBLK && g_hq;
	assign vm_tex  = st == S_GBLK && g_tex;
	assign bw_acc  = st == S_GBLK && vm_ack;
	wire cw_pair = cap_v;
	assign cw_post   = st == S_POST && !cw_pair;
	assign cw_valid  = cw_pair || cw_post;
	assign cw_addr   = cw_pair ? {7'd0, cap_wq} : {6'd0, res_q[19:2]};
	// every postable write waits in S_IDLE for the buffer, so S_POST only posts the buffer's word

	assign cw_data   = cw_pair ? {cap_d, cap_lq} : {q_rq[39:24], q_rq[19:4]};

	assign cw_he     = cw_pair ? 2'b11 : {q_rq[23], q_rq[3]};


	assign cap_ready = !cap_v;

	wire        w_all;
	logic [1:0] w_way;
	wire        up_ok;
	wire        w_fill;
	always_ff @(posedge clk) begin
		g_rvalid <= 1'b0;
		c_ack    <= 1'b0;
		c_rv     <= 1'b0;
		sv_ack   <= 1'b0;
		begin
			if (cap_we && cap_ready) begin

				if (!cap_addr[0]) cap_pd <= cap_data;

				cap_pa <= cap_addr[17:1];
				cap_d  <= cap_data;
				cap_v  <= cap_addr[0];
			end
		end
		if (cw_pair && cw_ack) cap_v <= 1'b0;
		// block words: pairs to the 2D engine
		bw_left <= bw_left + (bw_acc ? (g_hq ? BWW'(4) : BWW'(8)) : '0) -
			(vm_rvalid && bw_left != '0 && !pf_on ? BWW'(1) : '0);
		if (vm_rvalid && pf_on) begin  // the prefetch's words (before any later block's)
			pf_w <= pf_w + 3'd1;

			if (pf_w == 3'd7) begin
				pf_on      <= 1'b0;
				lv[pf_way] <= !pf_inv;
			end  // its last word

		end
		if (vm_rvalid && bw_left != 5'd0 && !pf_on) begin
			if (!bw_odd) w0 <= vm_rdata;
			else begin
				g_rvalid <= 1'b1;
				w1       <= vm_rdata;
			end
		end
		if (g_ack && g_half) bw_h <= 1'b1;
		else if (rst || (bw_left == '0 && st == S_IDLE)) bw_h <= 1'b0;
		if (st == S_IDLE) res_q <= res;
		if (bw_acc) begin
			bt[0] <= va[19:5];
			for (int i = 1; i < VR_BF; i++) bt[i] <= bt[i-1];
		end
		if (hit0) begin
			c_ack <= 1'b1;
			r_q   <= rb_h;
		end
		if (wb_ack) c_ack <= 1'b1;
		begin
			if (hp_stage) begin
				hp_v    <= 1'b1;
				hp_view <= c_view;
				hp_off  <= c_off[19:2];
				hp_d    <= c_be[2] ? c_wdata[31:16] : c_wdata[15:0];
				hp_hi   <= c_be[2];
				hp_t    <= 3'd0;
			end else if (hp_v && wb_push) hp_v <= 1'b0;  // merged or posted alone
			else if (hp_v && hp_t != 3'd7) hp_t <= hp_t + 3'd1;
		end
		// the buffer takes a write when empty or left with no queue, else the queue's head
		if (wb_push && (!wb_v || (wb_pop && wq_e))) begin
			wb_v <= 1'b1;
		end else if (!(wb_pop && !wq_e)) if (wb_pop) wb_v <= 1'b0;

		if (rst) begin
			st      <= S_IDLE;
			cap_v   <= 1'b0;
			bw_left <= '0;
			wb_v    <= 1'b0;
			wb_p    <= 1'b0;
			hp_v    <= 1'b0;
			pf_on   <= 1'b0;
			pf_req  <= 1'b0;
		end else
			case (st)
				S_IDLE: begin
					beat <= 3'd0;
					if (g_req) begin
						if (g_go) st <= S_GRES;
					end else if (wb_v) st <= S_WRES;  // the buffer first (posted: no port use)
					else if (!c_full)
						if (!hp_v)
							if (bw_left != 5'd0) begin
								if (c_req && !c_ack && !c_we && !hit0) st <= S_CRES;
							end else if (pf_on) begin
								if (c_req && !c_ack) st <= S_CRES;
							end  // (a hit, or it waits there)
							else if (c_req && !c_ack && !hit0) st <= S_CRES;
							else if (pf_req && (!pf_hit)) begin
								st     <= S_PBLK;
								va     <= {lt[pf_way][19:6], pf_way, 3'd0};
								vwe    <= 1'b0;
								vblk   <= 1'b1;
								vsv    <= 1'b0;
								pf_inv <= 1'b0;
							end else if (sv_req && !sv_ack) begin
								st   <= S_CPU;
								va   <= sv_addr;
								vwe  <= sv_we;
								vblk <= 1'b0;
								vsv  <= 1'b1;
							end
				end
				S_GRES:
				if (!(res_q[20] && pr_hit))
					if (res_q[20]) begin
						st   <= S_GBLK;
						va   <= {res_q[19:5], g_wq, 1'b0};
						vwe  <= 1'b0;
						vblk <= 1'b1;
					end else if (bw_left == 5'd0) st <= S_GZERO;  // (in order, after the blocks in flight)
				S_CRES:
				if (!res_q[20]) begin
					r_q  <= 32'd0;
					c_rv <= c_blk && res_q[4:2] == 3'd7;
					if (c_blk && res_q[4:2] != 3'd7) st <= S_CBLK;
					else begin
						c_ack <= 1'b1;
						st    <= S_IDLE;
					end
				end else if (!c_we && |lhit) begin
					r_q  <= rb_a;
					c_rv <= c_blk && res_q[4:2] == 3'd7;
					if (c_blk && res_q[4:2] != 3'd7) st <= S_CBLK;
					else begin
						c_ack <= 1'b1;
						st    <= S_IDLE;
					end

					if (c_dma && pf_want(!lh)) begin
						pf_req  <= 1'b1;
						lv[!lh] <= 1'b0;
						pf_way  <= !lh;
						if (lh) lt[0] <= {p_nt, 1'b0};
						else lt[1] <= {res_q[19:6], 1'b1};
					end
				end else if (pf_on) begin
					if (g_req) st <= S_IDLE;
				end  // the port's words are the prefetch's
				else if (bw_left != 5'd0) begin
					if (g_req) st <= S_IDLE;
				end  // a miss: after the block words

				else if (pr_hit) begin
					if (g_req) st <= S_IDLE;
				end else if (!c_we) begin
					st     <= S_RBLK;
					va     <= {res_q[19:5], 3'd0};
					vwe    <= 1'b0;
					vblk   <= 1'b1;
					vsv    <= 1'b0;
					rb_w   <= 3'd0;
					rb_inv <= 1'b0;
					fw     <= res_q[5];
					rd_dma <= c_dma;
					fb_q   <= c_blk;
					pf_req <= 1'b0;  // (asked again at the fill's end)
				end else begin
					st   <= S_CPU;
					va   <= res_q[19:2];
					vwe  <= c_we;
					vblk <= 1'b0;
					vsv  <= 1'b0;
				end
				S_POST:
				if (cw_post && cw_ack) begin
					wb_p <= 1'b0;  // (wb_pop: the buffer's word)
					st   <= S_IDLE;
				end else if (g_req) begin
					wb_p <= 1'b0;
					st   <= S_IDLE;
				end  // (wb_v stays: S_WRES again)
				S_WRES:  // the buffer's word
				if (!res_q[20]) st <= S_IDLE;  // unmapped: dropped (wb_pop)
				else if (!bt_hit) begin
					wb_p <= 1'b1;
					st   <= S_POST;
				end else if (g_req) st <= S_IDLE;
				S_RBLK: if (vm_ack) st <= S_RFIL;
				S_RFIL:
				if (vm_rvalid) begin
					rb_w <= rb_w + 3'd1;
					if (rb_w == res_q[4:2]) r_q <= vm_rdata;

					c_rv <= fb && rb_w == 3'd7 && res_q[4:2] == 3'd7;

					if (fb ? rb_w == 3'd7 && res_q[4:2] == 3'd7 : rb_w == res_q[4:2]) c_ack <= 1'b1;
					if (rb_w == 3'd7) begin
						lv[fw] <= !rb_inv;
						st     <= fb && res_q[4:2] != 3'd7 ? S_CBLK : S_IDLE;
						if (fw) lt[1] <= {res_q[19:6], 1'b1};
						else lt[0] <= {p_nt, 1'b0};

						if (rd_dma && pf_want(!fw)) begin
							pf_req  <= 1'b1;
							lv[!fw] <= 1'b0;
							pf_way  <= !fw;
							if (fw) lt[0] <= {p_nt, 1'b0};
							else lt[1] <= {res_q[19:6], 1'b1};
						end
					end
				end
				S_GBLK: if (vm_ack) st <= S_IDLE;  // the words follow (bw_left)
				S_PBLK:
				if (vm_ack) begin
					pf_on  <= 1'b1;
					pf_w   <= 3'd0;
					pf_req <= 1'b0;
					st     <= S_IDLE;
				end  // they follow (pf_on)
				S_GZERO: begin
					g_rvalid <= 1'b1;
					w0       <= 32'd0;
					w1       <= 32'd0;
					beat     <= beat + 3'd1;
					if (beat == 3'd3 || beat == 3'd1 && g_hq) st <= S_IDLE;
				end
				S_CAP:  ;
				S_CPU:
				if (vm_ack) begin
					if (vwe) begin
						if (vsv) sv_ack <= 1'b1;
						else c_ack <= 1'b1;
						st <= S_IDLE;
					end else st <= S_CPUR;
				end
				default:
				if (!(st == S_CBLK))
					if (vm_rvalid) begin
						r_q <= vm_rdata;
						if (vsv) sv_ack <= 1'b1;
						else c_ack <= 1'b1;
						st <= S_IDLE;
					end
			endcase
		// a block's words, from the line
		if (!rst) begin
			if (st == S_CRES) begin
				bc <= res_q[4:2] + 3'd1;
				b1 <= 1'b1;
				bv <= 1'b0;
			end else begin
				bv <= cb_go;
				if (cb_go) begin
					bc <= bc + 3'd1;
					b1 <= 1'b0;
					if (b1) c_rv <= 1'b1;
				end
				if (bv) begin
					r_q  <= res_q[20] ? rb_a : 32'd0;
					c_rv <= 1'b1;

					if (bc == 3'd0) begin
						c_ack <= 1'b1;
						st    <= S_IDLE;
						bv    <= 1'b0;
					end

				end
			end
		end
		// after the state machine, so a write wins over the line's end of fill
		if (rst) begin
			lv[0] <= 1'b0;
			lv[1] <= 1'b0;
		end else if (any_w) begin
			if (w_all || (w_way[0] && !up_ok) || (w_fill && fw == 1'b0)) lv[0] <= 1'b0;
			if (w_all || (w_way[1] && !up_ok) || (w_fill && fw == 1'b1)) lv[1] <= 1'b0;
			if (w_all || w_fill) rb_inv <= 1'b1;
			if (w_all || w_way[pf_way]) pf_inv <= 1'b1;
		end
	end

	wire any_cw = cw_valid && cw_ack, any_vw = vm_req && vm_ack && vwe;
	assign any_w = any_cw || any_vw;
	// the written 8-word line (the FIFO word's, else the port write's); two writers in one clock
	// empty everything

	// (the post's line from its first clock: the word goes into the line before the ack)

	wire [19:5] w_l = any_cw || cw_post ? cw_addr[17:3] : va[19:5];

	assign w_all = any_cw && any_vw;

	always_comb for (int w = 0; w < 2; w++) w_way[w] = (w_l[19:6] == lt[w][19:6] && w_l[5] == 1'(w));

	// the line being filled (S_RBLK/S_RFIL: res_q's; its tag is written only at the fill's end)
	assign w_fill = (st == S_RBLK || st == S_RFIL) && w_l == res_q[19:5];
	// the line RAM's one write port: a fill's word or the prefetch's (never both)
	wire       rb_pfw = vm_rvalid && pf_on;
	wire       rb_we = rb_pfw || (st == S_RFIL && vm_rvalid);
	wire [3:0] rb_wa = rb_pfw ? rbi(pf_way, pf_w) : rbi(fw, rb_w);
	// the posted word's way and its write into the line
	wire       up_go = cw_post && ((w_way[0] && lv[0]) || (w_way[1] && lv[1]));

	assign up_ok = up_go && !rb_we;


	// the line is read registered only, a clock ahead of S_CRES: a combinational read would keep
	// Quartus from using an M10K

	(* ramstyle = "M10K, no_rw_check" *) logic [3:0][7:0] rbu[16];
	wire [3:0] ra = rbi(
		(st == S_IDLE ? res[5] : res_q[5]),
		st == S_IDLE ? res[4:2] : (st == S_CBLK || (st == S_RFIL && fb)) ? bc : res_q[4:2]
	);
	wire [3:0] wa = rb_we ? rb_wa : rbi(w_way[1], res_q[4:2]);

	wire [1:0] uh = rb_we ? 2'b11 : cw_he;

	wire [31:0] wd = rb_we ? vm_rdata : cw_data;
	always_ff @(posedge clk) begin
		if (rb_we || up_go) begin
			if (uh[0]) begin
				rbu[wa][0] <= wd[7:0];
				rbu[wa][1] <= wd[15:8];
			end
			if (uh[1]) begin
				rbu[wa][2] <= wd[23:16];
				rbu[wa][3] <= wd[31:24];
			end
		end
		rb_q   <= rbu[ra];
		rb_col <= (rb_we && rb_wa == ra) || (up_go && wa == ra);
	end
	assign rb_a = rb_q;
	assign rb_h = 32'd0;

	logic [PDW-1:0] pd_tgt;  // the pop count at which the last posted word has left
	// pops still due: 1 up to the FIFO's words + 2 while the word waits; 0, or the top quarter of
	// the count once pops have overtaken the target
	wire  [PDW-1:0] pd_rem = pd_tgt - cw_pcnt;

	wire            pd_done = pd_rem == '0 || pd_rem[PDW-1-:2] == 2'b11;

	// tracks every word put into the FIFO, capture pairs too
	wire            pd_w = cw_valid && cw_ack;
	wire  [   19:5] pd_l = cw_addr[17:3];
	always_ff @(posedge clk) begin

		if (rst) post_p <= 1'b0;
		else if (pd_w) post_p <= 1'b1;
		else if (pd_done) post_p <= 1'b0;
		if (pd_w) pd_tgt <= cw_pcnt + cw_fill + PDW'(1);
		if (pd_w) begin
			if (!post_p || (pd_l < pr_lo)) pr_lo <= pd_l;
			if (!post_p || (pd_l > pr_hi)) pr_hi <= pd_l;
		end
	end


	genvar g;
	generate
		for (g = 0; g < EPN; g = g + 1) begin : g_ep

		end
	endgenerate


	assign vm_req   = st == S_GBLK || st == S_CPU || st == S_RBLK || st == S_PBLK;
	assign vm_we    = vwe;
	assign vm_blk   = vblk;
	assign vm_addr  = va;
	// write data and lanes come straight from their source (the save port or the CPU port), which
	// holds them until the write is taken
	assign vm_be    = vsv ? sv_be : c_be;
	assign vm_wdata = vsv ? sv_wdata : c_wdata;

	assign vramstat = {vramcnt[31] && vramcnt[26:24] == 3'd2, vramcnt[23] && vramcnt[18:16] == 3'd2};
endmodule
