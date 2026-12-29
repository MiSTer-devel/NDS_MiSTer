// The DS's external SRAM (nds_top's fr_*), 256 KiB. The lower half is block RAM:
//
//   byte 0x00000  shared work RAM, 32 KiB       0x18000  ARM7 BIOS, 16 KiB
//        0x08000  ARM7 work RAM, 64 KiB         0x1C000  ARM9 BIOS, 4 KiB
//                                               0x1E000  boot program, 8 KiB (in the bitstream)
//
// nds_top copies the BIOSes and the boot program from its boot image port (sr_*) to these places at every
// start. Here that port reads the same places, so the copy changes nothing.
//
// The upper half serves save states: 0x20000 a copy of every register write, 0x24000 the window of the save
// state program, 16 KiB each. It is slower and lies in SDRAM (hi_*), in video memory the DS does not have:
//
//   0xA8000  the 32 KiB from 0x20000 on         0xB0000  the program, for the copy at every start
//
// The program comes in the bitstream as the first contents of the work RAM, and moves to 0xB0000 once, before
// the DS runs for the first time.
module nds_wram (
	input  logic        clk,
	input  logic        rst,
	input  logic        fr_req,
	input  logic        fr_we,
	input  logic [17:2] fr_addr,
	input  logic [ 3:0] fr_be,
	input  logic [31:0] fr_wdata,
	input  logic        fr_burst,
	output logic        fr_done,
	output logic        fr_last,
	output logic [31:0] fr_rdata,
	// the boot image: nds_top's sr_* without the firmware
	input  logic        sr_req,
	input  logic [ 1:0] sr_sel,     // 0 ARM9 BIOS, 1 ARM7 BIOS, 3 boot program, save state program from 0x8000
	input  logic [19:2] sr_addr,
	output logic        sr_ack,
	output logic [31:0] sr_rdata,
	// a BIOS file's words, while the DS is in reset
	input  logic        ld_we,
	input  logic [16:2] ld_addr,
	input  logic [31:0] ld_data,
	// SDRAM: a word, held until ack; a read's word with it
	input  logic        hi_ready,   // it answers
	output logic        moved = 1'b0,  // the save state program is in place: the DS may run
	output logic        hi_req = 1'b0,
	output logic        hi_we,
	output logic [20:2] hi_addr,
	output logic [ 3:0] hi_be,
	output logic [31:0] hi_wdata,
	input  logic        hi_ack,
	input  logic [31:0] hi_rdata
);
	logic [ 1:0] left;  // words of a burst still to come
	logic [ 1:0] w;  // word of the 16 bytes read now
	logic        high;  // the access is in the upper half
	wire         start = fr_req && !fr_done && !high;
	wire  [17:2] at = start ? fr_addr : {fr_addr[17:4], w};
	logic [31:0] a_q, b_q;

	// ---- the lower half
	wire         sr_ss = sr_sel == 2'd3 && sr_addr[15];  // the save state program
	logic [12:0] mv = 13'd0;  // words moved, and one more step to end
	logic [ 1:0] mv_s = 2'd0;
	logic [16:2] b_at;
	always_comb
		case (sr_sel)
			2'd0:    b_at = {5'b11100, sr_addr[11:2]};
			2'd1:    b_at = {3'b110, sr_addr[13:2]};
			default: b_at = {4'b1111, sr_addr[12:2]};
		endcase

	nds_tdp_ram #(
		.AW  (15),
		.INIT("rtl/mister/wram.mif")
	) u_ram (
		.clk,
		.a_addr  (ld_we ? ld_addr : at[16:2]),
		.a_we    (ld_we ? 4'hF : start && fr_we && !fr_addr[17] ? fr_be : 4'd0),
		.a_d     (ld_we ? ld_data : fr_wdata),
		.a_q,
		.b_addr  (moved ? b_at : {3'd0, mv[11:0]}),
		.b_astall(1'b0),
		.b_q
	);

	// ---- the upper half, a word at a time: the DS, its start-up copy, or the one move at power-up
	typedef enum logic [1:0] {
		H_IDLE,
		H_FR,
		H_SR,
		H_MOVE
	} hi_t;
	hi_t         h;
	logic [31:0] hi_q;
	logic        hi_f, hi_l;  // a word of the upper half is there, the last one
	logic        hi_s;
	assign fr_rdata = high ? hi_q : a_q;
	assign sr_rdata = hi_s ? hi_q : b_q;
	logic sr_low;
	always_ff @(posedge clk) begin
		fr_done <= (start && !fr_addr[17]) || (!high && left != 2'd0);
		fr_last <= start ? !(fr_burst && !fr_we) : left == 2'd1;
		if (start) begin
			left <= fr_burst && !fr_we ? 2'd3 : 2'd0;
			w    <= fr_addr[3:2] + 2'd1;
			high <= fr_addr[17];
		end else if (!high && left != 2'd0) begin
			left <= left - 2'd1;
			w    <= w + 2'd1;
		end
		sr_ack <= sr_req && !sr_ss && !sr_ack && moved;
		hi_s   <= 1'b0;

		if (hi_ack) hi_req <= 1'b0;
		case (h)
			H_IDLE:
			if (!moved) begin
				if (hi_ready) h <= H_MOVE;
			end else if (high && !fr_done) begin
				hi_req   <= 1'b1;
				hi_we    <= fr_we;
				hi_addr  <= {6'b010101, fr_addr[14:4], fr_addr[3:2]};
				hi_be    <= fr_be;
				hi_wdata <= fr_wdata;
				h        <= H_FR;
			end else if (sr_req && sr_ss && !sr_ack) begin
				hi_req  <= 1'b1;
				hi_we   <= 1'b0;
				hi_addr <= {7'b0101100, sr_addr[13:2]};
				h       <= H_SR;
			end
			H_FR:
			if (hi_ack) begin
				hi_q    <= hi_rdata;
				fr_done <= 1'b1;
				fr_last <= left == 2'd0;
				if (left == 2'd0) h <= H_IDLE;
				else begin
					left         <= left - 2'd1;
					w            <= w + 2'd1;
					hi_addr[3:2] <= w;
				end
			end else if (!hi_req) hi_req <= 1'b1;
			H_SR:
			if (hi_ack) begin
				hi_q   <= hi_rdata;
				hi_s   <= 1'b1;
				sr_ack <= 1'b1;
				h      <= H_IDLE;
			end
			H_MOVE: begin
				// read, wait for the word, write it
				if (mv_s != 2'd2) mv_s <= mv_s + 2'd1;
				else if (!hi_req && !hi_ack && !mv[12]) begin
					hi_req   <= 1'b1;
					hi_we    <= 1'b1;
					hi_be    <= 4'hF;
					hi_addr  <= {7'b0101100, mv[11:0]};
					hi_wdata <= b_q;
				end
				if (hi_ack) begin
					mv   <= mv + 13'd1;
					mv_s <= 2'd0;
				end
				if (mv[12]) begin
					moved <= 1'b1;
					h     <= H_IDLE;
				end
			end
		endcase
		if (high && h == H_IDLE && fr_done) high <= 1'b0;
		if (rst && moved) begin
			fr_done <= 1'b0;
			left    <= 2'd0;
			sr_ack  <= 1'b0;
			high    <= 1'b0;
			if (h != H_IDLE && !(hi_req && !hi_ack)) h <= H_IDLE;
		end
	end
endmodule
