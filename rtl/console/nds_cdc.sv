// SPDX-License-Identifier: MIT
// Clock-domain crossing.
`default_nettype none

// Two-flop synchroniser for bits that each may be sampled on their own
module nds_sync #(
	parameter integer W = 1
) (
	input  wire         clk,
	input  wire [W-1:0] d,
	output wire [W-1:0] q
);
	(* async_reg = "true" *) reg [W-1:0] s0 = 0, s1 = 0;
	always @(posedge clk) begin
		s0 <= d;
		s1 <= s0;
	end
	assign q = s1;
endmodule

`default_nettype wire
