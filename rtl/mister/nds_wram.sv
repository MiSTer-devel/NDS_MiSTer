// The DS's external SRAM (nds_top's fr_*), 256 KiB. The lower half is block RAM:
//
//   byte 0x00000  shared work RAM, 32 KiB       0x18000  ARM7 BIOS, 16 KiB
//        0x08000  ARM7 work RAM, 64 KiB         0x1C000  ARM9 BIOS, 4 KiB
//                                               0x1D000  cheats: program (in the bitstream) and list, 4 KiB
//                                               0x1E000  boot program, 8 KiB (in the bitstream)
//
// nds_top copies the BIOSes and the boot program from its boot image port (sr_*) to these places at every
// start. For the boot program that port reads the same place, so its copy changes nothing. The BIOSes come from
// SDRAM, where the built-in ones and those from files lie side by side:
//
//   ARM7  0xB4000 built-in, 0xB8000 file        ARM9  0xBC000 built-in, 0xBD000 file
//
// The upper half serves save states: 0x20000 a copy of every register write, 0x24000 the window of the save
// state program, 16 KiB each. It is slower and lies in SDRAM (hi_*), in video memory the DS does not have:
//
//   0xA8000  the 32 KiB from 0x20000 on         0xB0000  the program, for the copy at every start
//
// Two more parts are for DSi games, in the 2 MiB behind that memory (hi_addr[21]):
//
//   0x40000  their start-up program, ARM7 program and BIOSes     0x80000  512 KiB of extra work RAM
//
// All these programs come in the bitstream as first contents of the block RAM: the save state program in the first
// 16 KiB, the DSi games' at the same places of their part, up to 0x17FFF, the built-in BIOSes in theirs. They move
// to SDRAM once, before the DS runs for the first time.
module nds_wram (
	input  logic        clk,
	input  logic        rst,
	input  logic        fr_req,
	input  logic        fr_we,
	input  logic [19:2] fr_addr,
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
	// a BIOS file's words, while the DS is in reset; no new one while ld_busy
	input  logic        ld_we,
	input  logic        ld_7,       // the ARM7's
	input  logic [13:2] ld_addr,
	input  logic [31:0] ld_data,
	output logic        ld_busy = 1'b0,
	input  logic        use_7,      // the DS starts with the file's BIOS
	input  logic        use_9,
	// the cheat list, a halfword for the lanes in ch_we, at any time
	input  logic [ 3:0] ch_we,
	input  logic [11:2] ch_addr,
	input  logic [15:0] ch_d,
	// SDRAM: a word, held until ack; a read's word with it
	input  logic        hi_ready,   // it answers
	output logic        moved = 1'b0,  // the save state program is in place: the DS may run
	output logic        hi_req = 1'b0,
	output logic        hi_we,
	output logic [21:2] hi_addr,
	output logic [ 3:0] hi_be,
	output logic [31:0] hi_wdata,
	input  logic        hi_ack,
	input  logic [31:0] hi_rdata
);
	logic [ 1:0] left;  // words of a burst still to come
	logic [ 1:0] w;  // word of the 16 bytes read now
	logic        high;  // the access is not in the lower half
	wire         fr_hi = fr_addr[19:17] != 3'd0;
	wire         start = fr_req && !fr_done && !high;
	wire  [16:2] at = start ? fr_addr[16:2] : {fr_addr[16:4], w};
	logic [31:0] a_q, b_q;

	// ---- the lower half
	wire         sr_ss = sr_sel == 2'd3 && sr_addr[15];  // the save state program
	wire         sr_bios = !sr_sel[1];
	logic [16:2] mv = 15'd0;  // the word that moves, up to the ARM9 BIOS's end
	logic [ 1:0] mv_s = 2'd0;
	wire         ch_go = |ch_we && moved;
	localparam logic [16:2] MV_END = 15'(32'h1D000 >> 2);
	function automatic logic [20:2] bios_at(input logic is_7, input logic file, input logic [13:2] a);
		bios_at = is_7 ? {5'b01011, file, !file, a} : {8'b01011110, file, a[11:2]};
	endfunction

	nds_tdp_ram #(
		.AW  (15),
		.INIT("rtl/mister/wram.mif")
	) u_ram (
		.clk,
		.a_addr  (at),
		.a_we    (start && fr_we && !fr_hi ? fr_be : 4'd0),
		.a_d     (fr_wdata),
		.a_q,
		.b_addr  (ch_go ? {5'b11101, ch_addr} : moved ? {4'b1111, sr_addr[12:2]} : mv),
		.b_astall(1'b0),
		.b_we    (ch_go ? ch_we : 4'd0),
		.b_d     ({2{ch_d}}),
		.b_q
	);

	// ---- SDRAM, a word at a time: the DS, its start-up copy, a BIOS file, or the one move at power-up
	typedef enum logic [2:0] {
		H_IDLE,
		H_FR,
		H_SR,
		H_LD,
		H_MOVE
	} hi_t;
	logic        l_7;
	logic [13:2] l_addr;
	logic [31:0] l_data;
	hi_t         h;
	logic [31:0] hi_q;
	logic        hi_f, hi_l;  // a word of the upper half is there, the last one
	logic        hi_s;
	assign fr_rdata = high ? hi_q : a_q;
	assign sr_rdata = hi_s ? hi_q : b_q;
	logic sr_low;
	always_ff @(posedge clk) begin
		fr_done <= (start && !fr_hi) || (!high && left != 2'd0);
		fr_last <= start ? !(fr_burst && !fr_we) : left == 2'd1;
		if (start) begin
			left <= fr_burst && !fr_we ? 2'd3 : 2'd0;
			w    <= fr_addr[3:2] + 2'd1;
			high <= fr_hi;
		end else if (!high && left != 2'd0) begin
			left <= left - 2'd1;
			w    <= w + 2'd1;
		end
		sr_ack <= sr_req && !sr_ss && !sr_bios && !sr_ack && moved && !ch_go;
		hi_s   <= 1'b0;

		if (hi_ack) hi_req <= 1'b0;
		case (h)
			H_IDLE:
			if (!moved) begin
				if (hi_ready) h <= H_MOVE;
			end else if (high && !fr_done) begin
				hi_req   <= 1'b1;
				hi_we    <= fr_we;
				hi_addr  <= fr_addr[19] ? {3'b100, fr_addr[18:2]} : fr_addr[18] ? {4'b1010, fr_addr[17:2]} : {7'b0010101, fr_addr[14:2]};
				hi_be    <= fr_be;
				hi_wdata <= fr_wdata;
				h        <= H_FR;
			end else if (sr_req && (sr_ss || sr_bios) && !sr_ack) begin
				hi_req  <= 1'b1;
				hi_we   <= 1'b0;
				hi_addr <= sr_ss ? {8'b0010_1100, sr_addr[13:2]} : bios_at(sr_sel[0], sr_sel[0] ? use_7 : use_9, sr_addr[13:2]);
				h       <= H_SR;
			end else if (ld_busy) begin
				hi_req   <= 1'b1;
				hi_we    <= 1'b1;
				hi_be    <= 4'hF;
				hi_addr  <= bios_at(l_7, 1'b1, l_addr);
				hi_wdata <= l_data;
				h        <= H_LD;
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
			H_LD:
			if (hi_ack) begin
				ld_busy <= 1'b0;
				h       <= H_IDLE;
			end
			H_MOVE: begin
				// read, wait for the word, write it
				if (mv_s != 2'd2) mv_s <= mv_s + 2'd1;
				else if (!hi_req && !hi_ack && mv != MV_END) begin
					hi_req   <= 1'b1;
					hi_we    <= 1'b1;
					hi_be    <= 4'hF;
					hi_addr  <= mv < 15'h1000 ? {8'b0010_1100, mv[13:2]} : mv < 15'h6000 ? {5'b10100, mv} :
						bios_at(!mv[14], 1'b0, mv[13:2]);
					hi_wdata <= b_q;
				end
				if (hi_ack) begin
					mv   <= mv + 15'd1;
					mv_s <= 2'd0;
				end
				if (mv == MV_END) begin
					moved <= 1'b1;
					h     <= H_IDLE;
				end
			end
			default: h <= H_IDLE;
		endcase
		if (ld_we) begin
			ld_busy <= 1'b1;
			l_7     <= ld_7;
			l_addr  <= ld_addr;
			l_data  <= ld_data;
		end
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
