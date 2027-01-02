// SPDX-License-Identifier: MIT
// Save states: the hardware behind the two CPUs' save program. A save or load request from the host
// (clk_74a) raises trap at each VBlank, the CPUs' FIQ, which DS software does not use. The program then
// answers "not yet" (running written 1, then 0) or runs until the request is done.
//
// Register 0x04000F1C, written by bytes:
//   [0] running (trap falls)  [1] done  [2] error
//   [3] save mode: the ARM9 sees the SRAM at 0x03800000, the program's window takes writes, register
//       writes are not copied
//   [7:4] 512 KiB page on the VRAM port (0: VRAM, 8-15 then 1-7: the state buffer)
//   [14:8] page of the 3D register window  [15] hold the lid closed
//   [27:16] with done: state size in 2 KiB pages
//   [28] ctrap is taken
// Read (rd_bits): [0] save asked  [1] load asked  [2] the DS sleeps  [3] trap  [4] running  [5] ctrap
// [6] cheats on. ctrap is the FIQ of the ARM7 alone, for the cheats' program (sw/cheats): at each VBlank while
// there is a list and the DS is awake.
//
// No load is trapped while the card is in its KEY1 start-up. A load asked while the host holds the core in
// reset, or while the DS is still starting, is answered OK at once and stays asked until the DS takes it or is reset.
//
// The host side shares one ring buffer between the state and the save file: no new save flush while a
// request runs (blk), and a flush whose data the state or a slot read overwrote is run again (rerun).
`default_nettype none
module nds_ss (
	input  wire        clk,
	input  wire        rst,
	input  wire        io_req,
	input  wire        io_we,
	input  wire        io_cpu,
	input  wire [ 3:0] io_be,
	input  wire [23:2] io_addr,
	input  wire [31:0] io_wdata,
	output wire [ 6:0] rd_bits,
	input  wire        vbl,    // pulse at the start of VBlank
	input  wire        wake7,
	input  wire        off,    // switched off, a restart follows: no new trap
	input  wire        svw,    // the save is not on storage yet: no trap for a save
	input  wire        k1,     // the card has not reached data mode (KEY1)
	input  wire        st,     // the DS is starting
	input  wire        ch_on,  // cheats: a list is there
	output reg         lid = 1'b0,
	output reg         trap = 1'b0,
	output reg         ctrap = 1'b0,
	output reg         mode = 1'b0,
	output reg  [ 3:0] page = 4'd0,
	output reg  [ 6:0] gxpage = 7'd0,
	input  wire  clk_74a,
	input  wire  start,
	input  wire  load,
	input  wire  rn,     // low: the host holds the core in reset
	input  wire  other,  // the host has gone on to another command
	input  wire  tsv,    // a save flush command is in flight
	input  wire  tack,   // ... and has been acknowledged
	input  wire  fls,    // the flush's run starts
	input  wire  prq,    // the host's own slot read takes the ring
	input  wire  gone,   // load not taken in time
	output reg         blk = 1'b0,
	output wire  rerun,
	output reg         ack = 1'b0,
	output reg         busy = 1'b0,
	output reg         ok = 1'b0,
	output reg         err = 1'b0,
	output wire [11:0] pages,  // held from one answer to the next
	output reg         prog = 1'b0,
	output wire  rd_run  // a save is done: the host's read starts at the buffer
);
	// clob: the state's read, or the host's slot read, took the ring from a flush the host had not taken up.
	// The flush runs again when the host does ("tack")
	reg clob = 1'b0, tack_d = 1'b0;

	assign rerun = clob && tack && !tack_d;

	wire sel = io_req && io_we && io_addr[23:2] == 22'h0003C7;
	reg slp = 1'b0, run = 1'b0, fin = 1'b0, bad = 1'b0;
	reg [11:0] size = 12'h800;
	assign pages = size;

	always @(posedge clk) prog <= run || fin;

	reg isl = 1'b0;
	reg held = 1'b0;
	wire ask, asl;
	nds_sync #(
		.W(2)
	) s_ask (
		.clk(clk),
		.d  ({isl, busy || held}),
		.q  ({asl, ask})
	);
	wire ch = sel && io_be[3] && io_wdata[28];
	assign rd_bits = {ch_on, ctrap, run, trap, slp, ask && asl, ask && !asl};
	wire
		hc0 = io_req && io_we && io_cpu && io_addr[23:2] == 22'h0000C0 && io_be[1] && io_wdata[15:8] == 8'hC0;
	always @(posedge clk) begin
		slp  <= hc0 || slp && !wake7;

		trap <= ask && !run && !fin && !bad && !(asl && k1) && (trap || vbl && !off && (asl || !svw));

		if (sel) begin
			if (io_be[0]) begin
				run  <= io_wdata[0];
				fin  <= io_wdata[1];
				bad  <= io_wdata[2];
				mode <= io_wdata[3];
				page <= io_wdata[7:4];
			end
			if (io_be[1]) {lid, gxpage} <= io_wdata[15:8];
			if (io_be[3] && !ch) size <= io_wdata[27:16];
		end
		ctrap <= (ctrap || ch_on && vbl && !slp && !off) && !ch && !rst;
		// The host has taken the answer
		if (!ask) begin
			fin <= 1'b0;
			bad <= 1'b0;

			// The request ended (gone) between two traps: the program will not open the lid any more
			if (!run) lid <= 1'b0;
		end

		if (rst) begin
			run  <= 1'b0;
			fin  <= 1'b0;
			bad  <= 1'b0;
			mode <= 1'b0;
			lid  <= 1'b0;
			slp  <= 1'b0;
			trap <= 1'b0;
			page <= 4'd0;
		end
	end
	wire [1:0] fb;
	nds_sync #(
		.W(2)
	) s_fb (
		.clk(clk_74a),
		.d  ({bad, fin}),
		.q  (fb)
	);
	reg go_d = 1'b0, seen = 1'b0;
	wire go = start || load;

	wire take = seen && |fb;

	assign rd_run = busy && !isl && take && fb[0];
	// The DS starts before the host lets the core out of reset, and needs the host to serve its card. A host
	// that asks a load after that serves no card read before the answer, so the DS could never take the load.
	// Such a load is answered at once and kept until the game runs.
	reg st_q = 1'b0;
	always @(posedge clk) st_q <= st;
	wire st74;
	nds_sync #(
		.W(1)
	) s_st (
		.clk(clk_74a),
		.d  (st_q),
		.q  (st74)
	);

	wire early = load && (!rn || st74);

	always @(posedge clk_74a) begin
		blk    <= go || blk && !other;

		tack_d <= tack;

		clob   <= (tsv || fls) && (rd_run || prq || clob && !rerun);

		go_d   <= go;
		ack    <= go && !go_d;
		seen   <= (seen || fb == 2'd0) && (busy || held);  // the last request's answer has gone
		if (take) begin
			ok   <= fb[0];
			err  <= fb[1];
			busy <= 1'b0;
			held <= 1'b0;
		end
		if (gone) begin
			ok   <= 1'b0;
			err  <= 1'b1;
			busy <= 1'b0;
		end
		if (go && !go_d) begin
			ok   <= early;
			err  <= 1'b0;
			busy <= !early;
			held <= early;
			isl  <= load;
		end
		if (rst) begin
			busy <= 1'b0;
			held <= 1'b0;
		end
	end
endmodule
`default_nettype wire
