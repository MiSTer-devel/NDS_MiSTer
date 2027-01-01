// What a DSi's game finds at 0x04004300-0x0400433F: not the DSP, only enough for games that start it to go on.
// Most of them scale and convert pictures with it. Here each command is done at once and changes nothing.
//
//   ARM9 writes CFG bit 0 = 0   the "program" runs: replies 0, 1 and 2 are 1
//   it reads reply 2            reply 2 becomes the address of the pipes' table, with semaphore 15
//   it writes command 0         reply 1 becomes 1, "done"
//   it writes 0x8000 to cmd 2   reply 2 becomes 0x8000, "stopped"
//
// The table has 16 pipes of five words: buffer, length, read pointer, write pointer, number. The ARM9 reaches it with an
// address and a data register. What it puts in a pipe is taken at once and nothing ever comes out, so both pointers
// of a pipe are always the same: one register each. The buffers themselves don't exist.
module nds_dsp_stub (
	input  logic        clk,
	input  logic        rst,
	input  logic        req,    // one clock
	input  logic        we,
	input  logic [ 5:2] addr,   // the registers are the lower halves of their words
	input  logic [15:0] wdata,
	output logic [15:0] rdata,  // from the clock after req on
	output logic        irq
);
	localparam logic [15:0] TABLE = 16'h0800;
	typedef enum logic [3:0] { PDATA, PADR, PCFG, PSTS, PSEM, PMASK, PCLEAR, SEM, CMD0, REP0, CMD1, REP1, CMD2, REP2 } reg_t;
	reg_t r;
	assign r = reg_t'(addr);

	logic [15:0] adr, cfg, mask;
	logic        sem;           // semaphore 15
	logic [ 2:0] full;          // replies not read yet
	logic [15:0] rep2;          // (0 and 1 are only ever 1)
	logic        first;         // reply 2 is still the one of the start
	logic        running;
	logic [ 4:0] left;          // words the data register still has for the ARM9; 31: no end

	// the table's word at adr: pipe and field
	wire  [15:0] at = adr - TABLE;
	wire         in_table = at < 16'd80 && cfg[15:12] == 4'd0;
	logic [ 3:0] pipe;
	logic [ 2:0] field;
	always_comb begin
		pipe  = 4'd0;
		field = 3'd0;
		for (int n = 0; n < 80; n++) if (at[6:0] == 7'(n)) begin
			pipe  = 4'(n / 5);
			field = 3'(n % 5);
		end
	end
	(* ramstyle = "MLAB, no_rw_check" *) logic [15:0] pointer[16];
	wire  put = req && we && r == PDATA && in_table && (field == 3'd2 || field == 3'd3);
	always_ff @(posedge clk) if (put) pointer[pipe] <= wdata;

	logic [2:0] said;  // replies made in this clock
	wire start = req && we && r == PCFG && !wdata[0] && !running;
	wire told = req && !we && r == REP2 && full[2] && first;
	always_comb begin
		said    = {3{start}};
		said[1] |= req && we && r == CMD0;
		said[2] |= told || req && we && r == CMD2 && wdata == 16'h8000;
	end
	wire [15:0] cfg_n = start ? wdata : cfg;

	always_ff @(posedge clk) begin
		irq <= |(said & cfg_n[11:9]) || told && !mask[15];
		if (req && !we) begin
			case (r)
				PDATA:   rdata <= !in_table ? 16'd0 : field == 3'd0 ? {4'h1, pipe, 8'd0} : field == 3'd1 ? 16'h0200 :
					field == 3'd4 ? {12'd0, pipe} : pointer[pipe];
				PCFG:    rdata <= cfg;
				PSTS:    rdata <= {3'd0, full, sem && !mask[15], 1'b1, 1'b0, left != 5'd0, 6'd0};
				PMASK:   rdata <= mask;
				SEM:     rdata <= {sem, 15'd0};
				REP0:    rdata <= 16'd1;
				REP1:    rdata <= 16'd1;
				REP2:    rdata <= rep2;
				default: rdata <= 16'd0;
			endcase
			if (r == REP0) full[0] <= 1'b0;
			if (r == REP1) full[1] <= 1'b0;
			if (r == REP2) full[2] <= 1'b0;
			if (told) begin
				rep2  <= TABLE;
				sem   <= 1'b1;
				first <= 1'b0;
			end
		end
		if (req && r == PDATA && cfg[1]) adr <= adr + 16'd1;
		if (req && !we && r == PDATA && left != 5'd0 && left != 5'd31) left <= left - 5'd1;
		if (req && we) case (r)
			PADR: adr <= wdata;
			PCFG: begin
				cfg     <= wdata;
				left    <= !wdata[4] ? 5'd0 : wdata[3] ? (wdata[2] ? 5'd31 : 5'd16) : wdata[2] ? 5'd8 : 5'd1;
				running <= !wdata[0];
			end
			PMASK: mask <= wdata;
			PCLEAR: if (wdata[15]) sem <= 1'b0;
			CMD2: if (wdata == 16'h8000) rep2 <= 16'h8000;
			default: ;
		endcase
		if (start) begin
			rep2  <= 16'd1;
			first <= 1'b1;
			sem   <= 1'b0;
		end
		for (int i = 0; i < 3; i++) if (said[i]) full[i] <= 1'b1;
		if (rst) begin
			running <= 1'b0;
			full    <= 3'd0;
			sem     <= 1'b0;
			left    <= 5'd0;
			first   <= 1'b0;
			cfg     <= 16'd1;
			mask    <= 16'd0;
			irq     <= 1'b0;
		end
	end
endmodule
