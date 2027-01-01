// DS system blocks behind one register port: DMA, timers, both interrupt controllers, IPC and the
// ARM9 divider and square root. Runs at 67.03 MHz; `tick` is high in every second clock, the one
// that ends a 33.51 MHz system clock.
// One access a clock from either CPU (io_addr is the word address in 0x04000000..0x041FFFFF);
// read data comes the next clock. Side effects of a read (IPCFIFORECV) happen on the request.
// DMA accesses to these registers come through the same port, and a CPU stalls while its
// dma_busy bit is set.
//   0x0B0..0x0DF DMA0-3 SAD/DAD/CNT   0x0E0..0x0EF DMA fill (ARM9)
//   0x100..0x10F timers               0x180/0x184/0x188 IPCSYNC/FIFOCNT/SEND
//   0x208/0x210/0x214 IME/IE/IF       0x280..0x2BF DIV/SQRT (ARM9)
//   0x4100000 IPCFIFORECV
module nds_sys #(
	parameter logic [31:0] IF_PUT9 = 32'hF32F1F7F,
	parameter logic [31:0] IF_PUT7 = 32'h1CF1FFF,
	parameter bit          RG1     = 1'b1
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        tick,
	input  logic        dsi,     // the ARM7's DMA channels are the ARM9's new ones, IRQ 28-31
	output logic [ 3:0] ndma_en, // these run
	// register port from here
	input  logic        io_req,
	input  logic        sys_rd,  // a read of a word answered here (nds_io)
	input  logic        io_tmr,  // io_pre && d_tmr, registered in the fabric (timing)
	input  logic        io_cpu,  // 0 ARM9, 1 ARM7
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [20:2] io_addr,
	input  logic [31:0] io_wdata,
	output logic [31:0] io_rdata,
	// an access to one of nds_io's own registers, whose mirror word is in this block's RAM (a read
	// answers on io_rdata, 0 where there is no mirror word)
	input  logic        mx_sel,  // such an address (held from the clock before the request, as io_addr)
	input  logic        mx_req,  // its request
	input  logic [ 3:0] mx_i,    // the word; 15: none, never written, reads 0
	input  logic [ 3:0] mx_be,   // a write's bytes
	input  logic [31:0] mx_mk,   // and the bits it keeps (all ones for this block's own words)
	input  logic [31:0] mx_or,   // a read's live bits, at the request
	// DMA events
	input  logic [ 7:1] dma_trig9,
	input  logic        dma_gx_low,
	input  logic        dma_cam_go,
	input  logic        hb_regs,  // an HBlank DMA may write registers, memory in use for the picture
	input  logic        hb_mem,
	input  logic [ 7:1] dma_stop9,
	input  logic [ 3:1] dma_trig7,
	input  logic        prio7,  // EXMEMCNT bit 15: the ARM7 goes first in main RAM
	// DMA memory port (sys_dma)
	output logic        m_req,
	output logic        m_we,
	output logic        m_cpu,
	output logic        m_size32,
	output logic [31:0] m_addr,
	output logic [31:0] m_src,
	output logic        m_unit,
	output logic [31:0] m_dst,
	output logic        m_pair,  // the request is two 16-bit units
	output logic        m_new,   // it begins a burst in main RAM
	output logic [ 1:0] m_ln,    // see sys_dma
	output logic [31:0] m_wdata,
	input  logic        m_ack,
	input  logic [31:0] m_rdata,
	output logic [ 1:0] dma_busy,
	// interrupts: external sources as pulses (VBlank, HBlank, VCount, RTC,
	// keypad, card, GX FIFO, SPI, ...), the CPUs' IRQ lines out
	input  logic [31:0] irq_ext9,
	input  logic [31:0] irq_ext7,
	input  logic        if_put,  // a save state restores IF (sys_irq put)
	input  logic        asleep,  // the timers stand still
	output logic        f1024,   // the timers' F/1024 tick (sound's output step)
	output logic        irq9,
	output logic        irq7,
	output logic        wake7    // IE & IF of the ARM7, not gated by IME (a HALTCNT halt ends)
);
	// ---- decode
	wire [9:0] w = io_addr[11:2];
	// io_req only comes for nds_io's D_SYS words: IPCFIFORECV (bit 20), or else 0x0B0-0x0EF,
	// 0x100-0x10F, 0x180-0x18B, 0x208/0x210/0x214 and the ARM9's 0x280-0x2BF. So there bits 21:12
	// and w[9:8] are 0, and w[7:5] tells the classes apart.
	wire       low = !io_addr[20];
	wire       a9 = !io_cpu;

	logic d_dma, d_tmr, d_sync, d_cnt, d_send, d_recv, d_irq, d_math;
	logic [1:0] dch, dsel, isel;
	always_comb begin
		d_dma = 1'b0;
		dch   = '0;
		dsel  = '0;
		if (low && w[7:5] == 3'd1 && !(w[4] && w[3])) begin
			d_dma = 1'b1;
			unique case (w[3:0])  // (w - 0x2C) / 3 and % 3
				4'hC: begin
					dch  = 2'd0;
					dsel = 2'd0;
				end
				4'hD: begin
					dch  = 2'd0;
					dsel = 2'd1;
				end
				4'hE: begin
					dch  = 2'd0;
					dsel = 2'd2;
				end
				4'hF: begin
					dch  = 2'd1;
					dsel = 2'd0;
				end
				4'h0: begin
					dch  = 2'd1;
					dsel = 2'd1;
				end
				4'h1: begin
					dch  = 2'd1;
					dsel = 2'd2;
				end
				4'h2: begin
					dch  = 2'd2;
					dsel = 2'd0;
				end
				4'h3: begin
					dch  = 2'd2;
					dsel = 2'd1;
				end
				4'h4: begin
					dch  = 2'd2;
					dsel = 2'd2;
				end
				4'h5: begin
					dch  = 2'd3;
					dsel = 2'd0;
				end
				4'h6: begin
					dch  = 2'd3;
					dsel = 2'd1;
				end
				default: begin
					dch  = 2'd3;
					dsel = 2'd2;
				end
			endcase
		end else if (low && a9 && w[7:5] == 3'd1) begin  // (w[4:3] 11: the fill words)
			d_dma = 1'b1;
			dch   = w[1:0];
			dsel  = 2'd3;
		end
		d_tmr  = low && w[7:5] == 3'd2;
		d_sync = low && w[7:5] == 3'd3 && w[1:0] == 2'd0;
		d_cnt  = low && w[7:5] == 3'd3 && w[1:0] == 2'd1;

		d_send = low && w[7:5] == 3'd3 && w[1:0] == 2'd2;

		d_recv = io_addr[20];
		d_irq  = low && w[7:5] == 3'd4;
		isel   = !w[2] ? 2'd0 : !w[0] ? 2'd1 : 2'd2;
		d_math = low && w[7:5] == 3'd5;
	end
	wire rd = io_req && !io_we;
	wire wr = io_req && io_we;

	// ---- the register RAM: a write-through copy of everything the CPU writes and the hardware does
	// not change, so that only timer counts, IF, IPC status, DIV/SQRT status and results come from
	// flip-flops or other RAMs. The DMA engine reads CNT and SAD/DAD from it. Word {cpu, idx}, two
	// 32-bit lanes:
	//   0-3 {DAD, SAD} ch   4-7 {FILL, CNT} ch   8 {IE, IME}
	//   9 {TM1, TM0}  10 {TM3, TM2} (control halves)
	//   11 {NUMER_H, _L}  12 {DENOM_H, _L}  13 {PARAM_H, _L}  14 {SQRTCNT, DIVCNT}
	// Write sizes: DMA CNT, DIVCNT and SQRTCNT take 16 or 32 bits, the DIV/SQRT operands 32 only,
	// TMCNT_H is below; the rest merge bytes.
	wire cnt_ok = io_be == 4'b0011 || io_be == 4'b1100 || io_be == 4'b1111;
	logic rg_hit, rg_lane;
	logic [3:0] rg_idx, rg_be;
	logic [2:0] rg_kind;  // read: 1 lane, 3 IME, 4 timer, 5 DIVCNT, 6 SQRTCNT, 7 DMA CNT
	always_comb begin
		rg_hit  = 1'b1;
		rg_lane = 1'b0;
		rg_idx  = '0;
		rg_be   = io_be;
		rg_kind = 3'd1;
		if (d_dma) begin
			rg_idx  = {1'b0, dsel[1], dch};
			rg_lane = dsel[0];
			if (dsel == 2'd2) begin
				rg_be   = cnt_ok ? io_be : 4'h0;
				rg_kind = 3'd7;
			end
		end else if (d_irq && isel != 2'd2) begin
			rg_idx  = 4'd8;
			rg_lane = isel[0];
			rg_kind = isel[0] ? 3'd1 : 3'd3;
		end else if (d_tmr) begin
			// TMCNT_H: a write that reaches its low byte takes effect; bits 3-5 and 8-15 read 0.
			rg_idx  = 4'd9 + 4'(w[1]);
			rg_lane = w[0];
			rg_kind = 3'd4;
			// Only that byte (byte 2) is stored; byte 3 is never written and stays 0.

			rg_be   = io_be[2] ? 4'b0100 : 4'h0;

		end else if (d_math && (w[3:2] == 2'b01 || w[3:1] == 3'b111)) begin
			rg_idx  = w[3] ? 4'd13 : 4'd11 + 4'(w[1]);
			rg_lane = w[0];
			rg_be   = io_be == 4'hF ? 4'hF : 4'h0;
		end else if (d_math && (w[3:0] == 4'd0 || w[3:0] == 4'd12)) begin
			rg_idx  = 4'd14;
			rg_lane = w[3];
			rg_kind = w[3] ? 3'd6 : 3'd5;
			rg_be   = io_be[1:0] == 2'b11 ? 4'b0011 : 4'h0;
		end else rg_hit = 1'b0;
	end
	logic [ 4:0] dma_raddr;
	logic [63:0] reg_rd;
	logic        ipc_we;  // a FIFO push, and the access's FIFO word
	logic [ 4:0] ipc_a;
	wire         ms = mx_sel;
	wire         ip = !mx_sel && (d_send || d_recv);
	wire         cpu_rg = mx_req && !io_we || rd && (rg_hit || d_recv);
	// (one clock: the DMA reads both halves at once, and the CPU's lane goes straight into the read
	// mux, too late for a double-clocked RAM)
	// Rows: 0-31 the registers, 32-47 the FIFOs {sender, index[3:1]}, 48-55 nds_io's 16 mirror words.
	logic [ 5:0] ca;  // the CPU's word (or the DMA engine's I/O access)
	logic        ch;  // its half
	always_comb begin
		ca = {1'b0, io_cpu, rg_idx};
		ch = rg_lane;
		if (ms) begin
			ca = {3'b110, mx_i[3:1]};
			ch = mx_i[0];
		end else if (ip) begin
			ca = {2'b10, ipc_a[4:1]};
			ch = ipc_a[0];
		end
	end
	wire [3:0] c_be = ms ? mx_be : ip ? 4'hF : rg_be;
	wire c_we = wr && rg_hit || ipc_we || mx_req && io_we;

	wire [31:0] c_mk = mx_mk;

	// A halfword SEND is doubled. (nds_io's words whose address looks like it write no byte.)
	wire [31:0] c_wd = {d_send && io_be == 4'b0011 ? io_wdata[15:0] : io_wdata[31:16], io_wdata[15:0]} &
		c_mk & (d_tmr && !ms ? 32'hFFC7_FFFF : 32'hFFFF_FFFF);
	sys_ram64be u_regs (
		.clk,
		.we   (c_we),
		.waddr(ca[4+32'(RG1):0]),
		.be   (ch ? {c_be, 4'h0} : {4'h0, c_be}),
		.wdata({2{c_wd}}),
		.raddr(cpu_rg ? ca[4+32'(RG1):0] : (5 + 32'(RG1))'(dma_raddr)),
		.rdata(reg_rd)
	);

	// ---- blocks
	logic [7:0] dma_en;
	logic [3:0] dirq9, dirq7;
	sys_dma u_dma (
		.clk,
		.rst,
		.dsi,
		.cnt_we   (wr && d_dma && dsel == 2'd2 && cnt_ok),
		.cpu      (io_cpu),
		.ch       (dch),
		.be       (io_be),
		.wdata    (io_wdata),
		.en_q     (dma_en),
		.reg_gnt  (!cpu_rg),
		.reg_raddr(dma_raddr),
		.reg_rd,
		.trig9    (dma_trig9),
		.gx_low   (dma_gx_low),
		.cam_go   (dma_cam_go),
		.hb_regs,
		.hb_mem,
		.stop9    (dma_stop9),
		.trig7    (dma_trig7),
		.prio7,
		.m_req,
		.m_we,
		.m_cpu,
		.m_size32,
		.m_addr,
		.m_src,
		.m_unit,
		.m_dst,
		.m_pair,
		.m_new,
		.m_ln,
		.m_wdata,
		.m_ack,
		.m_rdata,
		.busy     (dma_busy),
		.irq9     (dirq9),
		.irq7     (dirq7)
	);

	assign ndma_en = dma_en[7:4];

	logic [31:0] t9_rd, t7_rd;
	logic [3:0] tirq9, tirq7;
	// the timers' free-running prescaler; reset leaves it alone
	logic [9:0] tmr_dv = '0;
	wire        tmr_tick = tick && !asleep;
	always_ff @(posedge clk) if (tmr_tick) tmr_dv <= tmr_dv + 10'd1;
	wire [3:0] tmr_tap = {&tmr_dv[9:0], &tmr_dv[7:0], &tmr_dv[5:0], 1'b1} & {4{tmr_tick}};
	assign f1024 = tmr_tap[3];
	logic [31:0] t_rd;
	logic [ 7:0] tirq  /*verilator public_flat_rd*/;
	sys_timers u_tmr (
		.clk,
		.rst,
		.tick (tmr_tick),
		.dv   (tmr_dv),
		.acc  (io_tmr),
		.acc_i({!a9, w[1:0]}),
		.we   (wr),
		.be   (io_be),
		.wdata(io_wdata),
		.rdata(t_rd),
		.irq  (tirq)
	);
	assign t9_rd = t_rd;
	assign t7_rd = t_rd;
	assign tirq9 = tirq[3:0];
	assign tirq7 = tirq[7:4];

	logic [15:0] sync_rd, cnt_rd;
	logic [31:0] recv_rd;
	logic [2:0] pirq9, pirq7;
	sys_ipc u_ipc (
		.a_we   (io_we),
		.xwe    (ipc_we),
		.xa     (ipc_a),
		.clk,
		.rst,
		.cpu    (io_cpu),
		.sync_we(wr && d_sync),
		.cnt_we (wr && d_cnt),
		.send_we(wr && d_send),
		.recv_re(rd && d_recv),
		.be     (io_be),
		.wdata  (io_wdata),
		.rd_sync(sync_rd),
		.rd_cnt (cnt_rd),
		.rd_recv(recv_rd),
		.irq9   (pirq9),
		.irq7   (pirq7)
	);

	logic [31:0] math_rd, math_res;
	wire d_res = d_math && (w[3:2] == 2'b10 || w[3:0] == 4'd13);  // results, from sys_math's RAM

	// (re follows io_pre: in the first of a request's two clocks the address is still on its way, and
	// no RAM address register may catch it then)
	sys_math1 u_math (
		.clk,
		.rst,
		.we   (wr && d_math),
		.be   (io_be),
		.wa   (w[3:0]),
		.wdata(io_wdata),
		.ra   (w[3:0]),
		.re   (sys_rd && d_res && !ms),
		.rdata(math_rd),
		.res_q(math_res)
	);

	logic [31:0] i9_if, i7_ie, i7_if;
	sys_irq #(
		.PUT(IF_PUT9)
	) u_irq9 (
		.clk,
		.rst,
		.we   (wr && d_irq && a9),
		.be   (io_be),
		.sel  (isel),
		.wdata(io_wdata),
		.src  (irq_ext9 | {dirq7 & {4{dsi}}, 9'd0, pirq9, 4'd0, dirq9, 1'b0, tirq9, 3'd0}),
		.put  (if_put),
		.rd_ie(),
		.rd_if(i9_if),
		.irq  (irq9)
	);
	sys_irq #(
		.PUT(IF_PUT7)
	) u_irq7 (
		.clk,
		.rst,
		.we   (wr && d_irq && !a9),
		.be   (io_be),
		.sel  (isel),
		.wdata(io_wdata),
		.src  (irq_ext7 | {13'd0, pirq7, 4'd0, dirq7 & {4{!dsi}}, 1'b0, tirq7, 3'd0}),
		.put  (if_put),
		.rd_ie(i7_ie),
		.rd_if(i7_if),
		.irq  (irq7)
	);
	assign wake7 = |(i7_ie & i7_if);

	// ---- read data: flip-flops are muxed in the request clock, RAM words come the next.
	// Every source is 0 outside the bits it supplies, so the read is an OR: ff_or holds only its own
	// fields (IF but not IME/IE, a DMA CNT's enable at bit 31), and rw_g, decoded at the request,
	// masks the register copy by rg_kind.
	logic [31:0] ff_or;
	logic [ 5:0] rw_g;  // register-copy bit groups read: 31; 30:16; 15; 14 and 1; 13:2; 0
	logic lane_q, recv_q;
	wire [2:0] k = rg_hit ? rg_kind : 3'd0;
	always_ff @(posedge clk) begin

		ff_or <= ms ? mx_or : d_tmr ? {16'd0, a9 ? t9_rd[15:0] : t7_rd[15:0]} :
			d_sync ? {16'd0, sync_rd} : d_cnt ? {16'd0, cnt_rd} : d_irq && w[0] ? (a9 ? i9_if : i7_if) :
			d_math ? math_rd : d_dma && dsel == 2'd2 ? {dma_en[{io_cpu, dch}], 31'd0} : 32'd0;
		rw_g <= {
			k == 3'd1 || k == 3'd4,
			k == 3'd1 || k == 3'd4 || k == 3'd7,
			k == 3'd1 || k == 3'd7,
			k == 3'd1 || k == 3'd6 || k == 3'd7,
			k == 3'd1 || k == 3'd5 || k == 3'd6 || k == 3'd7,
			k == 3'd1 || k == 3'd3 || k == 3'd7
		};
		if (ms || d_recv) rw_g <= 6'h3F;  // (whole words)
		recv_q <= 1'b0;

		if (!sys_rd) begin  // no read of a word from here: 0 in the next clock

			ff_or  <= 32'd0;
			rw_g   <= 6'd0;
			recv_q <= 1'b0;
		end
		lane_q <= ch;

	end
	wire [31:0] rw = lane_q ? reg_rd[63:32] : reg_rd[31:0];

	wire [31:0] rw_m = {rw_g[5], {15{rw_g[4]}}, rw_g[3], rw_g[2], {12{rw_g[1]}}, rw_g[2], rw_g[0]};

	wire [31:0] rd_w = (rw & rw_m) | ff_or | (recv_rd & {32{recv_q}}) | (math_res & {32{1'b1}});
	// keep: one LUT a bit on the read bus

	(* keep = 1 *)wire [31:0] rd_k;
	assign rd_k     = rd_w;
	assign io_rdata = rd_k;

endmodule
