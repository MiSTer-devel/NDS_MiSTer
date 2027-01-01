// The eight DS DMA channels (ARM9 0..3, ARM7 0..3; k = cpu*4 + channel) in one engine.
// SAD, DAD, CNT and the fill words live in nds_sys's register RAM, read here through a granted
// port (CPU reads first). Each channel's working state has a row in a work RAM and a small table
// beside it. CNT reads take bit 31 from the enable flop.
// As on a DS, no time passes between two channels: the first unit of the next one follows the last
// unit of the one before as closely as a unit of its own would. So a start is made ready beside the
// running channel, and the best channel that is ready waits at the work RAM's output:
//   start -> loader: count and reloaded addresses into the row -> ready -> pick -> engine
//                                                             the row <- broken off <-'
// The engine runs units on the memory port. At a unit's end it changes over if the channel is
// finished, has sent a chunk of 112 GX FIFO words, or a channel ahead of it is ready: a lower number
// on the same CPU, or the other CPU's by the main RAM priority (`first`). A unit is a read and a
// write, each held until m_ack, so the memory port sets a transfer's timing and wait states.
// The write that enables a channel also copies SAD/DAD into its row: they are read in the CNT
// write's clock and written in the next.
// An HBlank start waits (`due`) until the 2D engine no longer needs what it would change: registers for
// some clocks, palette and VRAM for most of a line. One to main RAM or WRAM doesn't wait. A
// DS has done the transfer by then, so if the ARM9 writes the CNT of a waiting channel, it halts until the
// transfer is over, which still goes by the old CNT (`old_*`). The same for either CPU's write that meets
// a start before the loader has read CNT.
// With `dsi` the ARM7's four channels are the ARM9's too: its new DMA channels (nds_dsi). They have the ARM9's
// range of counts, start at once, with the GX FIFO or with the camera (mode 5), and stall the ARM9.
// Addresses are 28 bits. CNT takes halfword and word writes only; byte writes are ignored, and
// nds_sys applies the same rule to its copy.
module sys_dma (
	input  logic        clk,
	input  logic        rst,
	input  logic        dsi,
	input  logic        cnt_we,  // a 16 or 32-bit CNT write
	input  logic        cpu,
	input  logic  [1:0] ch,
	input  logic  [3:0] be,
	input  logic [31:0] wdata,
	output logic  [7:0] en_q,    // enables, for CNT bit 31 on reads
	// nds_sys's register RAM: {cpu, 00, ch} = {DAD, SAD}, {cpu, 01, ch} = {FILL, CNT}
	input  logic        reg_gnt,  // the read port is free this cycle
	output logic  [4:0] reg_raddr,
	input  logic [63:0] reg_rd,   // the cycle after the read
	// start and stop events
	input  logic [7:1] trig9,   // pulses by ARM9 start mode: 1 VBlank, 2 HBlank, 3 display start, ...;
	                            // 4, main memory display, is a level
	input  logic       gx_low,  // level: GX FIFO under half full (mode 7)
	input  logic       cam_go,  // pulse: the DSi's camera has data for a chunk
	input  logic       hb_regs,  // levels: an HBlank DMA may write now, by its target
	input  logic       hb_mem,
	input  logic [7:1] stop9,   // pulses: clear the enables of channels in that mode (3, 4)
	input  logic [3:1] trig7,   // pulses: 1 VBlank, 2 DS card, 3 wifi/GBA slot
	input  logic       prio7,   // EXMEMCNT bit 15: the ARM7 goes first in main RAM
	// memory port: request held until ack; 16-bit data in [15:0]
	output logic        m_req,
	output logic        m_we,
	output logic        m_cpu,
	output logic        m_size32,
	output logic [31:0] m_addr,
	output              logic[31:0]
		m_src,  // the source address register (m_addr whenever !m_we), for nds_fabric's DMA hit test
	output logic        m_unit,  // m_addr is the source, m_dst the destination, one ack for both
	output logic [31:0] m_dst,
	output logic        m_pair,  // the request is two 16-bit units (m_size32 is set)
	output logic        m_new,  // the unit begins a burst in main RAM: the channel's first, or the address doesn't count up
	output logic  [1:0] m_ln,    // more 32-byte lines the run reaches (3: or more); main RAM going up only
	output logic [31:0] m_wdata,
	input  logic        m_ack,
	input  logic [31:0] m_rdata,
	output logic  [1:0] busy,    // a channel of that CPU is running: stall it
	output logic  [3:0] irq9,
	output logic  [3:0] irq7
);
	// ---- per-channel flops
	logic [7:0] en, run, inprog;
	logic [7:0] rdy;  // the row holds all a run needs (also while the engine has the channel)
	logic [7:0] um;   // an address in main RAM
	logic [2:0] mode                        [8];

	wire  [2:0] k = {cpu, ch};
	logic [2:0] ek;  // the engine's channel

	typedef enum logic [1:0] {
		E_OFF,
		E_MRD,
		E_MWR
	} est_t;
	est_t est;
	typedef enum logic [2:0] {
		L_IDLE,
		L_CNT,  // read CNT of the next channel to make ready
		L_CW,   // it is there: count and flags into the row
		L_ADR,  // read SAD/DAD, for the reload address modes
		L_AW
	} lst_t;
	lst_t lst;
	logic [2:0] lk;  // the loader's channel

	wire rise = cnt_we && be[3] && wdata[31] && !en[k];
	assign en_q = en;

	// ARM9 channels: a start waits; the target is palette, OAM, VRAM or VRAMCNT, or main RAM or WRAM
	logic [3:0] due, pic, ram;
	// a CPU's own: old_cnt is valid; the old CNT is being read; its channel
	logic [ 1:0] old_v, old_q;
	logic [ 1:0] old_ch[2];
	logic [31:0] old_cnt[2];
	logic [ 7:0] trg;  // the start event of each channel's mode
	always_comb
		for (int i = 0; i < 8; i++)
		trg[i] = i >= 4 && dsi ? mode[i] == 3'd7 && gx_low || mode[i] == 3'd5 && cam_go : i >= 4 ? mode[i][1:0] != 2'd0 && trig7[mode[i][1:0]] :
			mode[i] == 3'd7 ? gx_low : mode[i] != 3'd0 && trig9[mode[i]];
	wire  fresh = run[k] && !rdy[k] && (lk != k || lst == L_IDLE || lst == L_CNT);
	wire  hit = cnt_we && en[k] && !old_v[cpu] && !old_q[cpu] && ((!cpu && due[ch]) || trg[k] || fresh);
	// CNT, when the loader's read lands
	wire  [31:0] cnt_rd = old_v[lk[2]] && lk[1:0] == old_ch[lk[2]] ? old_cnt[lk[2]] : reg_rd[31:0];

	// ---- the work RAM: {remaining[19:0], DAD control, DAD, SAD control, SAD}, in eight 10-bit lanes,
	// and the table {32 bits, repeat, IRQ, remaining[20], chunk}
	logic [79:0] work_rd, work_wd;
	logic [ 7:0] work_le;
	logic [ 2:0] work_wa, pick, rd_k;  // rd_k: the row at the output
	logic        rd_v, rd_hi;  // it can run; it goes before the engine's channel
	(* ramstyle = "MLAB, no_rw_check" *) logic [10:0] side[0:7];
	wire  [10:0] side_q = side[rd_k];
	sys_ram_l10 u_work0 (
		.clk,
		.we   (1'b1),
		.be   (work_le[3:0]),
		.waddr(work_wa),
		.wdata(work_wd[39:0]),
		.raddr(pick),
		.rdata(work_rd[39:0])
	);
	sys_ram_l10 u_work1 (
		.clk,
		.we   (1'b1),
		.be   (work_le[7:4]),
		.waddr(work_wa),
		.wdata(work_wd[79:40]),
		.raddr(pick),
		.rdata(work_rd[79:40])
	);

	// The enable write's SAD/DAD read was issued last clock. nds_fabric still holds that request then, so k and
	// wdata stand, and no m_ack comes.
	logic       lr_v;

	// ---- engine
	logic [31:0] e_src, e_dst, e_data;
	logic [20:0] e_rem;
	logic [ 6:0] e_chunk;
	logic [ 1:0] e_dctl, e_sctl;
	logic e_s32, e_rep, e_irq;  // 32-bit units; repeat; IRQ at the end
	logic        e_fv;  // e_data holds the run's fill word
	logic        e_first;

	// ---- loader. The ARM7's first: when both CPUs' channels wait for one VBlank, a DS runs a unit of the
	// ARM7's before the ARM9's, whichever has the priority.
	wire  [7:0] need = run & ~rdy;
	logic [2:0] lpick;
	logic       l_rs, l_rd;  // SAD, DAD are reloaded
	always_comb begin
		lpick = '0;
		for (int i = 7; i >= 0; i--) if (need[3'(i)^3'd4]) lpick = 3'(i) ^ 3'd4;
	end
	wire l_go = reg_gnt && !rise && !hit;  // the register RAM's port is the loader's
	assign reg_raddr = rise || hit ? {cpu, 1'b0, hit, ch} : {lk[2], 1'b0, lst == L_CNT, lk[1:0]};
	wire [20:0] l_mask = !lk[2] || dsi ? 21'h1F_FFFF : lk[1:0] == 2'd3 ? 21'h00_FFFF : 21'h00_3FFF;
	wire [20:0] l_rem = cnt_rd[20:0] & l_mask;

	// ---- which channel is next. `first`: the ARM7's goes before the ARM9's, both in main RAM.
	wire [7:0] cand = run & rdy & ~(est == E_OFF ? 8'd0 : 8'd1 << ek);
	logic [1:0] p9, p7;
	always_comb begin
		p9 = '0;
		p7 = '0;
		for (int i = 3; i >= 0; i--) begin
			if (cand[i]) p9 = 2'(i);
			if (cand[4+i]) p7 = 2'(i);
		end
	end
	wire first = prio7 && um[{1'b0, p9}] && um[{1'b1, p7}];
	assign pick = |cand[3:0] && !(|cand[7:4] && first) ? {1'b0, p9} : {1'b1, p7};
	wire over = prio7 && um[pick] && um[ek];  // the same between the pick and the engine's channel

	wire e_cpu = ek[2] && !dsi;
	// a count of 0 means cmask + 1 units: the remaining count is kept masked
	// and the run ends when its masked decrement reaches 0, so 0 wraps there
	wire [20:0] cmask = !e_cpu ? 21'h1F_FFFF : ek[1:0] == 2'd3 ? 21'h00_FFFF : 21'h00_3FFF;

	wire gx = !e_cpu && (mode[ek] == 3'd7 || ek[2] && mode[ek] == 3'd5);  // in chunks (the camera's too)

	wire s32 = e_s32;  // the run's unit size
	wire pr;  // this request is two 16-bit units
	wire sz32 = s32 || pr;  // the request's size
	// The unit as one request: from main RAM, WRAM, I/O, palette, VRAM or OAM to I/O but the timers,
	// palette, VRAM, OAM, or main RAM (not from main RAM), nor I/O to I/O; the ARM7's from I/O to main RAM
	// and from both to WRAM.
	wire u_dst = e_dst[31:24] == 8'h05 || e_dst[31:24] == 8'h06 || e_dst[31:24] == 8'h07 ||
		(e_dst[31:24] == 8'h04 && !(e_dst[23:12] == 12'd0 && e_dst[11:4] == 8'h10));
	wire s_main = e_src[31:24] == 8'h02;
	wire s_fill = e_sctl == 2'd2 && (e_src[27:4] == 24'h40000E || dsi && e_src[27:8] == 20'h40041);  // (NDMAxFDATA)
	wire u_src = s_main || e_src[31:24] == 8'h03 || (e_src[31:24] == 8'h04 && !s_fill) ||
		e_src[31:24] == 8'h05 || e_src[31:24] == 8'h06 || e_src[31:24] == 8'h07;
	wire s_io = e_src[31:24] == 8'h04;
	wire unit = e_cpu ? (s_io || s_main) && (e_dst[31:24] == 8'h03 || (s_io && e_dst[31:24] == 8'h02))
		: u_src && ((u_dst && !(s_io && e_dst[31:24] == 8'h04)) || (e_dst[31:24] == 8'h02 && !s_main));
	// (rem_1: the odd unit at the end of a paired run)
	wire rem_1 = (e_rem & cmask) == 21'd1;
	wire r_dst = (e_dst[31:24] == 8'h02 && !s_main) || e_dst[31:24] == 8'h05 || e_dst[31:24] == 8'h06 ||
		e_dst[31:24] == 8'h07;
	wire r_src = s_main || e_src[31:24] == 8'h05 || e_src[31:24] == 8'h06 || e_src[31:24] == 8'h07;
	wire pr_src = est == E_MWR ? s_fill && e_fv : r_src && e_sctl == 2'd0 && !e_src[1];

	assign pr = !e_cpu && !s32 && !gx && pr_src && r_dst && e_dctl == 2'd0 && !e_dst[1] && !rem_1;

	// Each address steps by its own control: 4 or 2 bytes (sz32), down (control 1), not at all (2),
	// or up. The word address (bits 27:2) moves by at most one: always for a 32-bit request, and for
	// a 16-bit one when bit 1 wraps. The next values therefore come from the registers alone, and
	// the late request size only gates the enables (timing).
	wire s_dn = e_sctl == 2'd1, s_mv = e_sctl != 2'd2;
	wire d_dn = e_dctl == 2'd1, d_mv = e_dctl != 2'd2;

	wire s_go = s_mv && (sz32 || (e_src[1] ^ s_dn));

	wire d_go = d_mv && (sz32 || (e_dst[1] ^ d_dn));
	// their low 17 bits in one DSP block (nds_dsp_add2), the high 9 take the carry and the step's sign
	wire [17:0] sw_lo, dw_lo;
	nds_dsp_add2 #(
		.W1(17)
	) u_sd (
		.a0(e_src[18:2]),
		.b0({{16{s_dn}}, 1'b1}),
		.s0(sw_lo),
		.a1(e_dst[18:2]),
		.b1({{16{d_dn}}, 1'b1}),
		.s1(dw_lo)
	);

	wire [27:2] sword = {e_src[27:19] + {9{s_dn}} + {8'd0, sw_lo[17]}, sw_lo[16:0]};

	wire [27:2] dword = {e_dst[27:19] + {9{d_dn}} + {8'd0, dw_lo[17]}, dw_lo[16:0]};
	// The count less one. The low 18 bits are in a DSP block; the high 3 take the low part's borrow
	// (there is no carry out of e_rem[17:0] + 0x3FFFF exactly when e_rem[17:0] is 0).
	wire [20:0] rem_m1;

	assign rem_m1 = e_rem + {20'hFFFFF, !pr};  // (less 1; a pair: less 2)

	wire [20:0] rem_dec = rem_m1 & cmask;
	wire [ 6:0] chk_dec = e_chunk - 7'd1;
	// The last unit, and a chunk's last, come from the registers, not the decrements (timing):
	// (x - 1) & (2^k - 1) == 0 exactly when x & (2^k - 1) == 1.

	wire        rem_last = pr ? (e_rem & cmask) == 21'd2 : rem_1;

	wire        chk_last = e_chunk == 7'd1;

	assign m_unit = est == E_MRD && unit;
	assign m_new = e_first || (s_main && (e_sctl == 2'd1 || e_sctl == 2'd2)) ||
		(e_dst[31:24] == 8'h02 && (e_dctl == 2'd1 || e_dctl == 2'd2));
	assign m_dst  = e_dst;
	assign m_pair = pr;

	// the run's last byte, counted from the start of this unit's line (ln_big: a count of 0, or 128
	// units and more, is past three lines)
	wire ln_big = (e_rem & cmask) == 21'd0 || (e_rem[20:7] & cmask[20:7]) != 14'd0;
	wire [9:0]
		ln_end = {5'd0, e_src[4:0]} + (sz32 ? {1'b0, e_rem[6:0], 2'b00} : {2'b00, e_rem[6:0], 1'b0}) - 10'd1;
	assign m_ln     = !(s_main && e_sctl == 2'd0) ? 2'd0 : ln_big || ln_end[9:7] != 3'd0 ? 2'd3 : ln_end[6:5];
	assign m_req    = est == E_MRD || est == E_MWR;
	assign m_we     = est == E_MWR;
	assign m_cpu    = e_cpu;
	assign m_size32 = sz32;
	assign m_addr   = est == E_MWR ? e_dst : e_src;
	assign m_src    = e_src;
	assign m_wdata  = s32 ? e_data : {e_data[15:0], e_data[15:0]};

	// ---- the end of a unit: go on, or change over
	wire u_end = m_ack && (est == E_MWR || (est == E_MRD && unit));
	wire stop = rem_last || (gx && chk_last);  // the run ends here, or its chunk
	wire leave = u_end && (stop || (rd_v && rd_hi));
	wire load = rd_v && (est == E_OFF || leave);

	// the addresses behind this unit (after E_MWR the source has moved already)
	wire [27:0] s_nx = est == E_MWR ? e_src[27:0] : {s_go ? sword : e_src[27:2], e_src[1] ^ (s_mv && !sz32), e_src[0]};
	wire [27:0] d_nx = {d_go ? dword : e_dst[27:2], e_dst[1] ^ (d_mv && !sz32), e_dst[0]};

	// the row's writers: the engine's save, else the enable write's copy, else the loader, which tries again
	wire l_new = lst == L_CW && !lr_v && !inprog[lk];
	assign work_wa = leave ? ek : lr_v ? k : lk;
	assign work_le = leave ? 8'hFF : lr_v ? 8'h3F : {{2{l_new}}, {3{lst == L_AW && l_rd}}, {3{lst == L_AW && l_rs}}};
	assign work_wd = leave ? {rem_dec[19:0], e_dctl, d_nx, e_sctl, s_nx} :
		{l_rem[19:0], lr_v ? wdata[22:21] : 2'd3, reg_rd[59:32], lr_v ? wdata[24:23] : 2'd3, reg_rd[27:0]};
	// a start's units: 112 for the GX FIFO, for the camera 16, which a DSi moves before its ARM9 gets a turn
	function automatic logic [6:0] chunk(input logic [2:0] m);
		return m == 3'd5 ? 7'd16 : 7'd112;
	endfunction
	always_ff @(posedge clk)
		if (leave || l_new)
			side[leave?ek : lk] <= leave ? {e_s32, e_rep, e_irq, rem_dec[20], stop ? chunk(mode[ek]) : chk_dec}
				: {cnt_rd[26], cnt_rd[25], cnt_rd[30], l_rem[20], chunk(mode[lk])};

	logic [7:0] fin;  // the finish IRQs
	always_ff @(posedge clk) begin
		fin   <= 8'd0;
		rd_k  <= pick;
		rd_v  <= |cand && !load && !(rise && pick == k);
		rd_hi <= pick[2] == ek[2] ? pick[1:0] < ek[1:0] : pick[2] == over;
		if (rst) begin
			en     <= '0;
			run    <= '0;
			inprog <= '0;
			rdy    <= '0;
			due    <= '0;
			old_v  <= '0;
			old_q  <= '0;
			for (int i = 0; i < 8; i++) begin
				mode[i] <= '0;
			end
			est  <= E_OFF;
			lst  <= L_IDLE;
			lr_v <= 1'b0;
			rd_v <= 1'b0;
		end else begin
			lr_v <= rise;

			// starts (a running channel ignores them); the engine's updates below override them in the clock
			// it ends a run
			for (int i = 0; i < 8; i++) begin
				if (en[i] && trg[i] && (i >= 4 || mode[i] != 3'd2 || ram[i[1:0]])) run[i] <= 1'b1;
				if (i < 4 && mode[i] != 3'd0 && stop9[mode[i]]) en[i] <= 1'b0;
			end
			for (int i = 0; i < 4; i++) begin
				if (due[i] && (trig9[2] || (pic[i] ? hb_mem : hb_regs))) begin
					due[i] <= 1'b0;
					// (not after a one-shot's end, when the start of the next line waited too)
					if (en[i] || ((old_v[0] || old_q[0]) && old_ch[0] == 2'(i))) run[i] <= 1'b1;
				end
				if (en[i] && mode[i] == 3'd2 && trig9[2] && !ram[i]) due[i] <= 1'b1;
			end
			if (lr_v && !cpu) begin
				pic[ch] <= reg_rd[59:56] == 4'd5 || reg_rd[59:56] == 4'd6 || reg_rd[59:36] == 24'h400024;
				ram[ch] <= reg_rd[59:57] == 3'd1;
			end
			if (lr_v) um[k] <= reg_rd[59:56] == 4'd2 || reg_rd[27:24] == 4'd2;
			for (int c = 0; c < 2; c++) begin
				old_q[c] <= hit && cpu == 1'(c);
				if (hit && cpu == 1'(c)) old_ch[c] <= ch;
				if (old_q[c]) begin
					old_v[c]   <= 1'b1;
					old_cnt[c] <= reg_rd[31:0];
				end else if (!run[{1'(c), old_ch[c]}] && !(c == 0 && due[old_ch[0]])) old_v[c] <= 1'b0;
			end


			unique case (lst)
				L_CNT: if (l_go) lst <= L_CW;
				L_CW: begin
					l_rs <= cnt_rd[24:23] == 2'd3;
					l_rd <= cnt_rd[22:21] == 2'd3;
					if (leave || lr_v) lst <= L_CNT;
					else begin
						inprog[lk] <= 1'b1;
						if (cnt_rd[24:23] == 2'd3 || cnt_rd[22:21] == 2'd3) lst <= L_ADR;
						else begin
							rdy[lk] <= 1'b1;
							lst     <= L_IDLE;
						end
					end
				end
				L_ADR: if (l_go) lst <= L_AW;
				L_AW:
				if (leave || lr_v) lst <= L_ADR;
				else begin
					rdy[lk] <= 1'b1;
					lst     <= L_IDLE;
				end
				default: begin
					lk <= lpick;
					if (|need) lst <= L_CNT;
				end
			endcase

			// a word's read (E_MRD), or a unit's end: its write (E_MWR), or with `unit` both (E_MRD)
			if (m_ack && est == E_MRD) begin
				if (s_go) e_src[27:2] <= sword;
				if (s_mv && !sz32) e_src[1] <= !e_src[1];
				if (!unit) begin
					e_data <= m_rdata;
					est    <= E_MWR;
					e_fv   <= s_fill;
				end
			end
			if (u_end) begin
				if (d_go) e_dst[27:2] <= dword;
				if (d_mv && !sz32) e_dst[1] <= !e_dst[1];
				e_rem   <= rem_dec;
				e_chunk <= chk_dec;
				e_first <= 1'b0;
				if (!(est == E_MWR && e_fv)) est <= E_MRD;
			end
			if (leave) begin
				rdy[ek] <= !stop;
				est     <= E_OFF;
				if (stop) run[ek] <= 1'b0;
				if (rem_last) begin
					inprog[ek] <= 1'b0;
					if (!e_rep) en[ek] <= 1'b0;
					fin[ek] <= e_irq;
				end
			end
			if (load) begin
				ek                            <= rd_k;
				est                           <= E_MRD;
				{e_dctl, e_dst, e_sctl, e_src} <= {work_rd[59:58], 4'd0, work_rd[57:28], 4'd0, work_rd[27:0]};
				e_rem                         <= {side_q[7], work_rd[79:60]};
				{e_s32, e_rep, e_irq}         <= side_q[10:8];
				e_chunk                       <= side_q[6:0];
				e_first                       <= 1'b1;
				e_fv                          <= 1'b0;
			end

			// CPU CNT writes
			if (cnt_we && be[3]) en[k] <= wdata[31];
			if (rise) begin
				inprog[k] <= 1'b0;  // the count starts anew, also after a stop halfway
				rdy[k]    <= 1'b0;
				if (!cpu) due[ch] <= 1'b0;  // (only another DMA gets here with it set)
				mode[k] <= cpu && !dsi ? {1'b0, wdata[29:28]} : wdata[29:27];
			end
			if (rise && (cpu && !dsi ? wdata[29:28] == 2'd0 : wdata[29:27] == 3'd0)) run[k] <= 1'b1;
		end
	end

	wire [1:0] cpus = {|run[7:4], |run[3:0]} | old_v | old_q;
	assign busy = dsi ? {1'b0, |cpus} : cpus;

	assign irq9 = fin[3:0];
	assign irq7 = fin[7:4];
endmodule
