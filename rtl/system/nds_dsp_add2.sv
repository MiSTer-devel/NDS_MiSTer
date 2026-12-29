// Two independent adders in one Cyclone V DSP block ("m18x18_full"), each a pre-adder into a
// multiplier that multiplies by 1: s0 = a0 + b0, s1 = a1 + b1. Combinational, about 4-5 ns
// through the block, so only for paths with slack. Operands are unsigned, at most 17 bits (the
// width of the pre-adder inputs in this mode). Tools other than Quartus take the plain sums.
module nds_dsp_add2 #(
	parameter int W0 = 17,
	parameter int W1 = 17
) (
	input  logic [W0-1:0] a0,
	b0,
	input  logic [W1-1:0] a1,
	b1,
	output logic [  W0:0] s0,  // a0 + b0, one bit wider
	output logic [  W1:0] s1
);
`ifdef ALTERA_RESERVED_QIS
	wire [36:0] r0, r1;
	cyclonev_mac #(
		.operation_mode     ("m18x18_full"),
		.ax_width           (1),
		.ay_scan_in_width   (17),
		.az_width           (17),
		.result_a_width     (37),
		.bx_width           (1),
		.by_width           (17),
		.bz_width           (17),
		.result_b_width     (37),
		.operand_source_may ("preadder"),
		.preadder_subtract_a("false"),
		.operand_source_mby ("preadder"),
		.preadder_subtract_b("false"),
		.signed_max         ("false"),
		.signed_may         ("false"),
		.signed_mbx         ("false"),
		.signed_mby         ("false")
	) u_mac (
		.ax     (1'b1),
		.ay     (17'(a0)),
		.az     (17'(b0)),
		.bx     (1'b1),
		.by     (17'(a1)),
		.bz     (17'(b1)),
		.resulta(r0),
		.resultb(r1)
	);
	assign s0 = r0[W0:0];
	assign s1 = r1[W1:0];
`else
	assign s0 = {1'b0, a0} + {1'b0, b0};
	assign s1 = {1'b0, a1} + {1'b0, b1};
`endif
endmodule
