// An adder in a Cyclone V DSP block ("sum of two 18x18" mode): s = a*one + b*one.
// `one` powers up 1 and is never written; `preserve` keeps it a register, so Quartus cannot
// fold the multiplies away and the add takes a DSP block instead of a carry chain.
// Simulation honours the power-up value, so s = a + b there too.
// For unsigned operands of up to 18 bits on paths with slack (about 3.5 ns through the block).
module nds_dsp_add #(
	parameter int W = 17
) (
	input  logic         clk,
	input  logic [W-1:0] a,
	input  logic [W-1:0] b,
	output logic [  W:0] s  // a + b, one bit wider
);
	(* preserve *) logic [1:0] one = 2'b01;
	always_ff @(posedge clk) one <= one;

	(* multstyle = "dsp" *) logic [W+2:0] pa, pb;
	assign pa = {2'b00, a} * {1'b0, one};
	assign pb = {2'b00, b} * {1'b0, one};
	wire [W+2:0] sum = pa + pb;
	assign s = sum[W:0];

endmodule
