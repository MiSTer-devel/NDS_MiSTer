// Microcode store of the geometry engine.
//
// The microcode is 1,024 words of 108 bits with few distinct values, so it is kept in two steps:
// a table with the index of every word, and tables with the words themselves.
//
//   s_addr --> index table --> s_dx --> (gpu3d_gxeng picks the next dx) --> word tables --> a_q, b_q
//
// The index table answers with the index of the word at s_addr + 1. gpu3d_gxeng chooses the index
// of the next word from s_dx, the jump target (a_tdx), a command's entry point (h_dx) or a fixed
// entry point (k_*). a_q and b_p belong to that word a clock later, b_q another clock later.
//
// The tables are generated. gpu3d_gxu_pkg describes the fields of a word.
module gpu3d_ucode (
	input  logic        clk,
	input  logic [ 9:0] s_addr,
	output logic [19:0] s_dx,
	input  logic [19:0] dx,
	input  logic        dre,    // read the word at dx; 0 keeps the current word
	output logic [69:0] a_q,
	output logic [19:0] a_tdx,  // index of the word a_q jumps to
	output logic [37:0] b_q,
	output logic [37:0] b_p,
	input  logic [ 5:0] h,      // command handler
	output logic [19:0] h_dx,   // index of its first word
	output logic [19:0] k_reset,
	output logic [19:0] k_dparam,
	output logic [19:0] k_subpr,
	output logic [19:0] k_subpc
);
	(* romstyle = "M10K", rom_style = "block" *)logic [19:0] rs [0:1023];
	(* romstyle = "M10K", rom_style = "block" *)logic [49:0] rd0[ 0:511];
	(* romstyle = "M10K", rom_style = "block" *)logic [63:0] rd1[ 0:255];
	initial begin
		$readmemh("gpu3d_ucode_index.mem", rs);
		$readmemh("gpu3d_ucode_words0.mem", rd0);
		$readmemh("gpu3d_ucode_words1.mem", rd1);
	end

	// an index is three: word table 0 in bits 8:0, word table 1 in 16:9, three bits of the word itself in 19:17
	logic [49:0] q0;
	logic [63:0] q1;
	logic [ 2:0] q2;
	logic [37:0] b_q1;
	always_ff @(posedge clk) begin
		s_dx <= rs[s_addr[9:0]];
		if (dre) q0 <= rd0[dx[8:0]];
		if (dre) q1 <= rd1[dx[16:9]];
		if (dre) q2 <= dx[19:17];
	end

	assign a_q = {
		2'h0,
		q1[25:20],
		q1[28:26],
		q2[0],
		q2[2:1],
		1'h0,
		q1[39:34],
		q0[19:16],
		q1[9:8],
		1'h0,
		q1[33],
		1'h0,
		q1[32:29],
		q0[15:10],
		1'h0,
		q0[9:0],
		q1[4:0],
		1'h0,
		q1[19:10],
		q1[7:5]
	};
	assign b_q1 = {q1[47:44], q0[49:47], q1[43:40], q0[46:20]};
	assign a_tdx = {q1[63:61], 1'd0, q1[60:54], 3'd0, q1[53:48]};

	always_ff @(posedge clk) b_q <= b_q1;

	assign b_p = b_q1;
	always_comb
		case (h)
			6'd1:    h_dx = 20'h264c9;
			6'd2:    h_dx = 20'h0f63d;
			6'd3:    h_dx = 20'h0e639;
			6'd4:    h_dx = 20'h0c421;
			6'd5:    h_dx = 20'h0ea21;
			6'd6:    h_dx = 20'h13304;
			6'd7:    h_dx = 20'h13105;
			6'd8:    h_dx = 20'h0de21;
			6'd9:    h_dx = 20'h0fa21;
			6'd10:   h_dx = 20'h0fa21;
			6'd11:   h_dx = 20'h0d221;
			6'd12:   h_dx = 20'h0e021;
			6'd13:   h_dx = 20'h0d421;
			6'd23:   h_dx = 20'h264bd;
			6'd25:   h_dx = 20'h264f6;
			6'd30:   h_dx = 20'h04e21;
			6'd31:   h_dx = 20'h262ca;
			6'd33:   h_dx = 20'h2628a;
			6'd34:   h_dx = 20'h25e13;
			6'd35:   h_dx = 20'h00021;
			6'd36:   h_dx = 20'h354be;
			6'd37:   h_dx = 20'h25e13;
			6'd39:   h_dx = 20'h00021;
			default: h_dx = {20{1'bx}};
		endcase
	assign k_reset  = 20'h04e2e;  // pc 0x130
	assign k_dparam = 20'h01613;  // pc 0x170
	assign k_subpr  = 20'h01613;  // pc 0x171
	assign k_subpc  = 20'h00021;  // pc 0x172
endmodule
