// RAMs of the DS system blocks: one write port, one registered read port, one clock. A read of a
// word written at the same edge gives the old data. The byte-enable forms use Quartus's template
// (unrolled lane writes), since a loop does not infer M10K.

// Plain words.
module sys_ram #(
	parameter int W     = 32,
	parameter int AW    = 5,
	parameter     STYLE = "M10K"
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	(* ramstyle = STYLE *) logic [W-1:0] mem[0:(1<<AW)-1];
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		rdata <= mem[raddr];

	end
endmodule


// 64-bit words with byte enables (nds_sys's register RAM).
module sys_ram64be #(
	parameter int AW = 6
) (
	input  logic          clk,
	input  logic          we,
	input  logic [   7:0] be,
	input  logic [AW-1:0] waddr,
	input  logic [  63:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [  63:0] rdata
);
	(* ramstyle = "M10K" *) logic [7:0][7:0] mem[0:(1<<AW)-1];
	// zero at power-up, as the M10K is: nds_sys relies on byte 3 of TMCNT_H, which is never written
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) begin
			if (be[0]) mem[waddr][0] <= wdata[7:0];
			if (be[1]) mem[waddr][1] <= wdata[15:8];
			if (be[2]) mem[waddr][2] <= wdata[23:16];
			if (be[3]) mem[waddr][3] <= wdata[31:24];
			if (be[4]) mem[waddr][4] <= wdata[39:32];
			if (be[5]) mem[waddr][5] <= wdata[47:40];
			if (be[6]) mem[waddr][6] <= wdata[55:48];
			if (be[7]) mem[waddr][7] <= wdata[63:56];
		end
		rdata <= mem[raddr];
	end
endmodule

// Written 32 bits wide, read 4 bits wide: nibble raddr[2:0] of word raddr[AW+2:3], little-endian.
// It holds SQRT_PARAM for sys_math1, whose root reads one nibble a clock. Quartus gets
// altsyncram directly (a mixed-width RAM).
module sys_ram_w32r4 #(
	parameter int AW = 1
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [  31:0] wdata,
	input  logic [AW+2:0] raddr,
	output logic [   3:0] rdata
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (32),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (4),
		.widthad_b                         (AW + 3),
		.numwords_b                        (1 << (AW + 3)),
		.width_byteena_a                   (1),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.address_aclr_b                    ("NONE"),
		.outdata_aclr_b                    ("NONE"),
		.clock_enable_input_a              ("BYPASS"),
		.clock_enable_input_b              ("BYPASS"),
		.clock_enable_output_b             ("BYPASS"),
		.read_during_write_mode_mixed_ports("OLD_DATA"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.address_a(waddr),
		.data_a   (wdata),
		.wren_a   (we),
		.address_b(raddr),
		.q_b      (rdata)
	);
`else
	logic [7:0][3:0] mem[0:(1<<AW)-1];
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		rdata <= mem[raddr[AW+2:3]][raddr[2:0]];
	end
`endif
endmodule

// 40 bits in four 10-bit lanes with their own write enables, in one x40 M10K with byte enables
// (a wider row with 10-bit lanes does not infer).
module sys_ram_l10 #(
	parameter int AW = 3
) (
	input  logic          clk,
	input  logic          we,
	input  logic [   3:0] be,
	input  logic [AW-1:0] waddr,
	input  logic [  39:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [  39:0] rdata
);
	(* ramstyle = "M10K" *) logic [3:0][9:0] mem[0:(1<<AW)-1];
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) begin
			if (be[0]) mem[waddr][0] <= wdata[9:0];
			if (be[1]) mem[waddr][1] <= wdata[19:10];
			if (be[2]) mem[waddr][2] <= wdata[29:20];
			if (be[3]) mem[waddr][3] <= wdata[39:30];
		end
		rdata <= mem[raddr];
	end
endmodule

// Written WW bits wide, read WR bits wide, bits counted from bit 0 of word 0 (little-endian):
// sys_math1's dividend (32 in, 1 out) and quotient (1 in, 32 out).
module sys_ram_mix #(
	parameter int WW = 32,
	parameter int WR = 1,
	parameter int AB = 6
) (
	input  logic                     clk,
	input  logic                     we,
	input  logic [AB-$clog2(WW)-1:0] waddr,
	input  logic [           WW-1:0] wdata,
	input  logic [AB-$clog2(WR)-1:0] raddr,
	output logic [           WR-1:0] rdata
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (WW),
		.widthad_a                         (AB - $clog2(WW)),
		.numwords_a                        ((1 << AB) / WW),
		.width_b                           (WR),
		.widthad_b                         (AB - $clog2(WR)),
		.numwords_b                        ((1 << AB) / WR),
		.width_byteena_a                   (1),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.address_aclr_b                    ("NONE"),
		.outdata_aclr_b                    ("NONE"),
		.clock_enable_input_a              ("BYPASS"),
		.clock_enable_input_b              ("BYPASS"),
		.clock_enable_output_b             ("BYPASS"),
		.read_during_write_mode_mixed_ports("OLD_DATA"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.address_a(waddr),
		.data_a   (wdata),
		.wren_a   (we),
		.address_b(raddr),
		.q_b      (rdata)
	);
`else
	logic [(1<<AB)-1:0] mem = '0;
	always_ff @(posedge clk) begin
		if (we) mem[AB'(waddr)*WW+:WW] <= wdata;
		rdata <= mem[AB'(raddr)*WR+:WR];
	end
`endif
endmodule

// Four 32-bit words with initial contents; writes go to word 1 only (sys_math1's divisor halves
// and constants).
module sys_ram4i #(
	parameter logic [31:0] I0 = 32'd0,
	parameter logic [31:0] I1 = 0,
	parameter logic [31:0] I2 = 0,
	parameter logic [31:0] I3 = 32'hFFFFFFFF
) (
	input  logic        clk,
	input  logic        we,
	input  logic [31:0] wdata,
	input  logic [ 1:0] raddr,
	output logic [31:0] rdata
);
	localparam logic [1:0] waddr = 2'd1;
	(* ramstyle = "M10K" *) logic [31:0] mem[0:3];
	initial begin
		mem[0] = I0;
		mem[1] = I1;
		mem[2] = I2;
		mem[3] = I3;
	end
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		rdata <= mem[raddr];
	end
endmodule
