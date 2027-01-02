// Cheat codes from Main's cheats menu (index 255) into the 4 KiB of nds_wram that the ARM7's cheat program works
// in; sw/cheats/cheat.s has the layout and runs them. Main sends all chosen codes anew after each change: words of
// 4 bytes, lowest first, two for a code, 256 codes at most. "None" comes as 2 bytes.
//
// The program runs only while there are codes (run), and never while new ones arrive: Main waits for a run in
// progress, though no longer than two pictures, in case a list never ends.
module nds_cheats (
	input  logic        clk,
	input  logic        rst,
	input  logic        ds_rst,    // the DS is in reset
	input  logic        restored,  // a save state was loaded: the game runs
	input  logic        frame,     // one clock in each picture
	input  logic        busy,      // the program runs, or is about to
	// Main's files
	input  logic        download,
	input  logic [ 7:0] index,
	input  logic        wr,
	input  logic [26:0] addr,
	input  logic [15:0] d,
	output logic        mine,      // this file is ours
	output logic        hold,      // Main waits
	output logic        run,
	// nds_wram: a halfword for the lanes in we; 0x800 is the first code
	output logic [ 3:0] we,
	output logic [11:2] a,
	output logic [15:0] q
);
	localparam logic [11:2] COUNT = 10'h1FD, STARTED = 10'h1FE;  // 0x7F4, 0x7F8

	logic       dl_q;
	logic       arrives;    // codes, until their count is written
	logic [8:0] n;
	logic [1:0] sq;         // our own words: 1 the count, 2 the frames the game has run
	logic       count_due, start_due, start_val;
	logic [1:0] held;       // pictures Main has waited
	logic       ds_q;

	assign mine = index == 8'hFF;
	wire is_dl = download && mine;
	wire fits  = addr[26:11] == 16'd0;
	assign hold = is_dl && busy && !held[1];

	always_comb begin
		we = is_dl && wr && fits ? {{2{addr[1]}}, {2{!addr[1]}}} : 4'd0;
		a  = {1'b1, addr[10:2]};
		q  = d;
		case (sq)
			2'd1: begin
				we = 4'b0011;
				a  = COUNT;
				q  = {7'd0, n};
			end
			2'd2: begin
				we = 4'b0011;
				a  = STARTED;
				q  = {12'd0, start_val, 3'd0};
			end
			default: ;
		endcase
	end

	always_ff @(posedge clk) begin
		dl_q <= is_dl;
		ds_q <= ds_rst;
		run  <= n != 9'd0 && !arrives;
		if (!is_dl || !busy) held <= 2'd0;
		else if (frame && !held[1]) held <= held + 2'd1;

		if (is_dl && wr && fits && addr[2:1] == 2'd3) n <= {1'b0, addr[10:3]} + 9'd1;
		if (is_dl && !dl_q) begin
			n         <= 9'd0;
			arrives   <= 1'b1;
			count_due <= 1'b1;
		end
		if (ds_q && !ds_rst || restored) begin
			start_due <= 1'b1;
			start_val <= restored;
		end

		sq <= 2'd0;
		if (sq == 2'd1) arrives <= 1'b0;
		if (sq == 2'd0 && !is_dl && !dl_q) begin
			if (count_due) begin
				sq        <= 2'd1;
				count_due <= 1'b0;
			end else if (start_due) begin
				sq        <= 2'd2;
				start_due <= 1'b0;
			end
		end
		if (rst) begin
			n                               <= 9'd0;
			sq                              <= 2'd0;
			{arrives, count_due, start_due} <= 3'd0;
		end
	end
endmodule
