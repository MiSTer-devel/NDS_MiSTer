// The eight DS DMA channels (ARM9 0..3, ARM7 0..3; k = cpu*4 + channel) in one engine.
// SAD, DAD, CNT and the fill words live in nds_sys's register RAM, read here through a granted
// port (CPU reads first). The working state {chunk, remaining, DAD[27:3], SAD[27:3]} is in a
// work RAM, with the address bits 2-0 and the latched address controls in a small table beside
// it. CNT reads take bit 31 from the enable flop.
// The engine loads a channel (CNT with the work row, then SAD/DAD), runs units on the memory
// port, and saves the row when the channel finishes, ends a 112-word GX FIFO chunk, or is
// preempted at a unit boundary by a higher-priority channel (lower number on the same CPU; any
// ARM9 channel before any ARM7 one). A unit is a read and a write, each held until m_ack, so the
// memory port sets a transfer's timing and wait states.
// The write that enables a channel also copies SAD/DAD into the work RAM: they are read in the
// CNT write's clock and written in the next, ahead of any engine save.
// An HBlank start waits (`due`) until the 2D engine no longer needs what it would change: registers for
// some hundred clocks, palette, OAM and VRAM for most of a line. A DS has done the transfer by then, so
// if the ARM9 writes the CNT of a waiting channel, it halts until the transfer is over, which still goes
// by the old CNT (`old_*`). The same for either CPU's write that meets a start before the engine has read
// CNT.
// Addresses are 28 bits. CNT takes halfword and word writes only; byte writes are ignored, and
// nds_sys applies the same rule to its copy.
module sys_dma (
	input  logic        clk,
	input  logic        rst,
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
	input  logic       hb_regs,  // levels: an HBlank DMA may write now, by its target
	input  logic       hb_mem,
	input  logic [7:1] stop9,   // pulses: clear the enables of channels in that mode (3, 4)
	input  logic [3:1] trig7,   // pulses: 1 VBlank, 2 DS card, 3 wifi/GBA slot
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
	output logic  [1:0] m_ln,    // more 32-byte lines the run reaches (3: or more); main RAM going up only
	output logic [31:0] m_wdata,
	input  logic        m_ack,
	input  logic [31:0] m_rdata,
	output logic  [1:0] busy,    // a channel of that CPU is running: stall it
	output logic  [3:0] irq9,
	output logic  [3:0] irq7
);
	// ---- per-channel flops
	logic [7:0] en, run, inprog, resume;
	logic [2:0] mode                        [8];

	wire  [2:0] k = {cpu, ch};
	logic [2:0] ek;  // the engine's channel

	// ---- the work RAM
	logic [2:0] work_wa;
	logic [79:0] work_rd, work_wd;
	logic       work_we;
	// Work row, in eight 10-bit lanes: {2'b0, chunk[6:0], remaining[20:0], DAD[27:3], SAD[27:3]}.
	// The enable copy writes lanes 0-4 only, so the channel's progress stays as last saved.
	// The side table {DAD control, SAD control, DAD[2:0], SAD[2:0]} is an MLAB written with the row
	// and read a clock after its address.
	logic [9:0] side    [0:7]  /* synthesis ramstyle = "MLAB, no_rw_check" */;
	logic [9:0] side_q;
	logic [1:0] e_dctl, e_sctl;  // the loaded channel's controls

	typedef enum logic [2:0] {
		E_IDLE,
		E_RCNT,
		E_RSD,
		E_SETUP,
		E_MRD,
		E_MWR,
		E_SAVE
	} est_t;
	(* syn_encoding = "compact" *) est_t est;

	wire rise = cnt_we && be[3] && wdata[31] && !en[k];
	assign en_q = en;

	logic [3:0] due, pic;  // ARM9 channels: a start waits; the target is palette, OAM, VRAM or VRAMCNT
	// a CPU's own: old_cnt is valid; the old CNT is being read; its channel
	logic [ 1:0] old_v, old_q;
	logic [ 1:0] old_ch[2];
	logic [31:0] old_cnt[2];
	logic [ 7:0] trg;  // the start event of each channel's mode
	always_comb
		for (int i = 0; i < 8; i++)
		trg[i] = i >= 4 ? mode[i][1:0] != 2'd0 && trig7[mode[i][1:0]] :
			mode[i] == 3'd7 ? gx_low : mode[i] != 3'd0 && trig9[mode[i]];
	wire  fresh = run[k] && !resume[k] && (ek != k || est == E_IDLE || est == E_RCNT);
	wire  hit = cnt_we && en[k] && !old_v[cpu] && !old_q[cpu] && ((!cpu && due[ch]) || trg[k] || fresh);
	// CNT, when an {01,ch} read lands
	wire  [31:0] cnt_rd = old_v[ek[2]] && ek[1:0] == old_ch[ek[2]] ? old_cnt[ek[2]] : reg_rd[31:0];

	// (read at ek always: nothing takes the data read in an enable write's clock)
	logic [ 7:0] work_le;  // the write's lanes (0-3 always)
	sys_ram #(
		.AW(3),
		.W (40)
	) u_work0 (
		.clk,
		.we   (work_we),
		.waddr(work_wa),
		.wdata(work_wd[39:0]),
		.raddr(ek),
		.rdata(work_rd[39:0])
	);
	sys_ram_l10 u_work1 (
		.clk,
		.we   (work_we),
		.be   (work_le[7:4]),
		.waddr(work_wa),
		.wdata(work_wd[79:40]),
		.raddr(ek),
		.rdata(work_rd[79:40])
	);

	// the enable write's SAD/DAD read was issued last clock
	logic       lr_v;
	// The copy's row: k in the clock after the CNT write, where nds_fabric still holds the
	// request's cpu and address.

	wire  [2:0] lr_k = k;


	// ---- engine
	logic [31:0] e_cnt, e_src, e_dst, e_data;
	logic [20:0] e_rem;
	logic [ 6:0] e_chunk;
	logic        e_res;  // the loaded channel resumes a preempted run
	logic [ 1:0] e_why;  // save reason: 0 preempt, 1 GX chunk end, 2 finished
	logic        e_fv;  // e_data holds the run's fill word
	// CNT and the work word land in E_RSD, SAD/DAD in E_SETUP
	logic        rtag;

	// priority pick: ARM9 0..3, then ARM7 0..3
	logic [ 2:0] pick;
	logic        any;
	always_comb begin
		pick = '0;
		any  = 1'b0;
		for (int i = 7; i >= 0; i--)
		if (run[i]) begin
			pick = 3'(i);
			any  = 1'b1;
		end
	end
	// a channel ahead of ek is running
	logic higher;
	always_comb begin
		higher = 1'b0;
		for (int i = 0; i < 8; i++) if (run[i] && 3'(i) < ek) higher = 1'b1;
	end

	// register RAM reads: the enable edge's SAD/DAD read, then the engine
	// (CNT with the work word, then SAD/DAD); nds_sys grants the port when
	// the CPU is not reading it
	wire eng_rgo = (est == E_RCNT || est == E_RSD) && reg_gnt && !rise && !hit;
	assign reg_raddr = rise || hit ? {cpu, 1'b0, hit, ch} : {ek[2], est == E_RCNT ? 2'b01 : 2'b00, ek[1:0]};

	// work RAM write port: the edge copy, then the engine's save
	wire save_go = est == E_SAVE && !lr_v;
	assign work_we = lr_v || save_go;
	assign work_wa = lr_v ? lr_k : ek;

	assign work_le = lr_v ? 8'h1F : 8'hFF;  // the copy: the addresses' lanes only

	wire [9:0] side_wd;
	always_ff @(posedge clk) begin
		if (work_we) side[work_wa] <= side_wd;
		side_q <= side[ek];
	end
	// the copy's {DAD, SAD} controls come from the CNT write's data, which nds_fabric still holds in
	// the clock after io_req (lr_v)

	wire [3:0] wctl = wdata[24:21];

	assign side_wd = {
		lr_v ? {wctl[1:0], wctl[3:2]} : {e_dctl, e_sctl},
		lr_v ? {reg_rd[34:32], reg_rd[2:0]} : {e_dst[2:0], e_src[2:0]}
	};
	assign work_wd = {
		2'b0, e_chunk, e_rem, lr_v ? {reg_rd[59:35], reg_rd[27:3]} : {e_dst[27:3], e_src[27:3]}
	};


	// setup values (from the CNT RAM as it is read)
	wire e_cpu = ek[2];
	wire [20:0] cmask = !e_cpu ? 21'h1F_FFFF : ek[1:0] == 2'd3 ? 21'h00_FFFF : 21'h00_3FFF;
	// a count of 0 means cmask + 1 units: the remaining count is kept masked
	// and the run ends when its masked decrement reaches 0, so 0 wraps there
	wire [20:0] count = cnt_rd[20:0] & cmask;
	// (an ARM7 channel's mode is {0, CNT 29:28})

	wire gx = !e_cpu && mode[{1'b0, ek[1:0]}] == 3'd7;

	wire s32 = e_cnt[26];  // the run's unit size
	wire pr;  // this request is two 16-bit units
	wire sz32 = s32 || pr;  // the request's size
	// The unit as one request: ARM9 only, from main RAM, WRAM, I/O, palette, VRAM or OAM to I/O but
	// the timers, palette, VRAM, OAM, or main RAM (not from main RAM).
	wire u_dst = e_dst[31:24] == 8'h05 || e_dst[31:24] == 8'h06 || e_dst[31:24] == 8'h07 ||
		(e_dst[31:24] == 8'h04 && !(e_dst[23:12] == 12'd0 && e_dst[11:4] == 8'h10));
	wire s_main = e_src[31:24] == 8'h02;
	wire s_fill = e_sctl == 2'd2 && e_src[27:4] == 24'h40000E;
	wire u_src = s_main || e_src[31:24] == 8'h03 || (e_src[31:24] == 8'h04 && !s_fill) ||
		e_src[31:24] == 8'h05 || e_src[31:24] == 8'h06 || e_src[31:24] == 8'h07;
	wire unit = !e_cpu && u_src && (u_dst || (e_dst[31:24] == 8'h02 && !s_main));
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

	// the finish IRQ: one pulse flag for the engine's channel ek. E_SAVE's
	// finish goes to E_IDLE, which picks a new channel a clock later at the
	// earliest, so ek still names the finished channel while the pulse is out
	logic fin_v;
	always_ff @(posedge clk) begin
		fin_v <= 1'b0;
		if (rst) begin
			en     <= '0;
			run    <= '0;
			inprog <= '0;
			resume <= '0;
			due    <= '0;
			old_v  <= '0;
			old_q  <= '0;
			for (int i = 0; i < 8; i++) begin
				mode[i] <= '0;
			end
			est  <= E_IDLE;
			lr_v <= 1'b0;
			rtag <= 1'b0;
		end else begin
			// engine reads land the cycle after they are issued: first CNT and the work word (which set the
			// count), then SAD/DAD for the reload address modes
			rtag <= eng_rgo;

			case ({
				rtag, est == E_SETUP
			})  // (a state test, so est stays a state machine: one-hot)

				2'b10: begin
					e_cnt            <= cnt_rd;
					{e_dctl, e_sctl} <= side_q[9:6];
					e_src            <= {4'd0, work_rd[24:0], side_q[2:0]};
					e_dst            <= {4'd0, work_rd[49:25], side_q[5:3]};
					if (e_res) begin
						e_rem   <= work_rd[70:50];
						e_chunk <= work_rd[77:71];
					end else begin
						logic [20:0] r;
						r = inprog[ek] ? work_rd[70:50] : count;
						e_rem      <= r;
						e_chunk    <= (gx && (r > 21'd112 || r == 21'd0)) ? 7'd112 : r[6:0];
						inprog[ek] <= 1'b1;
					end
				end
				2'b11: begin
					if (!e_res && e_cnt[24:23] == 2'd3) e_src <= {4'd0, reg_rd[27:0]};
					if (!e_res && e_cnt[22:21] == 2'd3) e_dst <= {4'd0, reg_rd[59:32]};
				end
				default: ;
			endcase

			lr_v <= rise;

			// starts (a running channel ignores them); the engine's updates below override them in the clock
			// it ends a run
			for (int i = 0; i < 8; i++) begin
				if (en[i] && trg[i] && (i >= 4 || mode[i] != 3'd2)) run[i] <= 1'b1;
				if (i < 4 && mode[i] != 3'd0 && stop9[mode[i]]) en[i] <= 1'b0;
			end
			for (int i = 0; i < 4; i++) begin
				if (due[i] && (trig9[2] || (pic[i] ? hb_mem : hb_regs))) begin
					due[i] <= 1'b0;
					// (not after a one-shot's end, when the start of the next line waited too)
					if (en[i] || ((old_v[0] || old_q[0]) && old_ch[0] == 2'(i))) run[i] <= 1'b1;
				end
				if (en[i] && mode[i] == 3'd2 && trig9[2]) due[i] <= 1'b1;
			end
			if (lr_v && !lr_k[2])
				pic[lr_k[1:0]] <= reg_rd[59:56] == 4'd5 || reg_rd[59:57] == 3'd3 || reg_rd[59:36] == 24'h400024;
			for (int c = 0; c < 2; c++) begin
				old_q[c] <= hit && cpu == 1'(c);
				if (hit && cpu == 1'(c)) old_ch[c] <= ch;
				if (old_q[c]) begin
					old_v[c]   <= 1'b1;
					old_cnt[c] <= reg_rd[31:0];
				end else if (!run[{1'(c), old_ch[c]}] && !(c == 0 && due[old_ch[0]])) old_v[c] <= 1'b0;
			end


			unique case (est)
				E_IDLE:
				if (any && !lr_v && !rise) begin
					ek    <= pick;
					e_res <= resume[pick];
					est   <= E_RCNT;
				end
				E_RCNT:  if (eng_rgo) est <= E_RSD;
				E_RSD:   if (eng_rgo) est <= E_SETUP;
				E_SETUP:
				if (!rtag) begin
					resume[ek] <= 1'b0;
					e_fv       <= 1'b0;
					est        <= E_MRD;
				end
				// a word's read (E_MRD), or a unit's end: its write (E_MWR), or with `unit` both (E_MRD)
				E_MRD, E_MWR:
				if (m_ack) begin
					if (est == E_MRD) begin  // (a word's read, or a unit's)
						e_src[31:28] <= 4'd0;  // (always 0)
						if (s_go) e_src[27:2] <= sword;
						if (s_mv && !sz32) e_src[1] <= !e_src[1];
					end

					if (est == E_MRD && !unit) begin

						e_data <= m_rdata;
						est    <= E_MWR;
						e_fv   <= e_sctl == 2'd2 && e_src[27:4] == 24'h40000E;
					end else begin
						// (E_MRD with unit: the read and write are both done)
						e_dst[31:28] <= 4'd0;
						if (d_go) e_dst[27:2] <= dword;
						if (d_mv && !sz32) e_dst[1] <= !e_dst[1];
						e_rem   <= rem_dec;
						e_chunk <= chk_dec;
						if (rem_last) begin
							e_why <= 2'd2;
							est   <= E_SAVE;
						end else if (gx && chk_last) begin
							e_why <= 2'd1;
							est   <= E_SAVE;
						end else if (higher) begin
							e_why <= 2'd0;
							est   <= E_SAVE;
						end else est <= est == E_MWR && e_fv ? E_MWR : E_MRD;
					end
				end
				E_SAVE:
				if (save_go) begin
					case (e_why)
						2'd0: resume[ek] <= 1'b1;
						2'd1: run[ek] <= 1'b0;
						default: begin
							run[ek]    <= 1'b0;
							inprog[ek] <= 1'b0;
							if (!e_cnt[25]) en[ek] <= 1'b0;
							fin_v <= e_cnt[30];
						end
					endcase
					est <= E_IDLE;
				end
				default: est <= E_IDLE;
			endcase

			// CPU CNT writes
			if (cnt_we && be[3]) en[k] <= wdata[31];
			if (rise) begin
				inprog[k] <= 1'b0;  // the count starts anew, also after a stop halfway
				resume[k] <= 1'b0;
				if (!cpu) due[ch] <= 1'b0;  // (only another DMA gets here with it set)
				mode[k] <= cpu ? {1'b0, wdata[29:28]} : wdata[29:27];

				if (k == ek) {e_sctl, e_dctl} <= wdata[24:21];  // the loaded channel enabled again in its run

			end
			if (rise && (cpu ? wdata[29:28] == 2'd0 : wdata[29:27] == 3'd0)) run[k] <= 1'b1;
		end
	end

	assign busy = {|run[7:4], |run[3:0]} | old_v | old_q;

	wire [7:0] fin_irq = {8{fin_v}} & (8'd1 << ek);

	assign irq9 = fin_irq[3:0];

	assign irq7 = fin_irq[7:4];
endmodule
