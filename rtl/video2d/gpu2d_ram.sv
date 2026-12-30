// RAMs of the 2D engine. gpu2d_ram: one write port and one registered read port that reads its
// address every clock. A read of the word written at the same edge gives the old data.
module gpu2d_ram #(
	parameter int W     = 8,
	parameter int AW    = 8,
	parameter     STYLE = "AUTO"
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	logic [AW-1:0] wa;
	mlab_waddr #(
		.AW(AW),
		.ON(STYLE == "MLAB")
	) u_wa (
		.a(waddr),
		.q(wa)
	);
	(* ramstyle = STYLE *) logic [W-1:0] mem[0:(1<<AW)-1];
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) mem[wa] <= wdata;
		rdata <= mem[raddr];
	end
endmodule

// Small register files, kept in MLAB (M10K is scarce).
module gpu2d_mlab #(
	parameter int W     = 32,
	parameter int AW    = 6,
	parameter     STYLE = "MLAB, no_rw_check"
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	logic [AW-1:0] wa;
	mlab_waddr #(
		.AW(AW),
		.ON(1'b1)
	) u_wa (
		.a(waddr),
		.q(wa)
	);
	(* ramstyle = STYLE *) logic [W-1:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (we) mem[wa] <= wdata;
		rdata <= mem[raddr];
	end
endmodule


// M10K, for a small table that Quartus would otherwise put in MLAB
module gpu2d_m10k #(
	parameter int W  = 32,
	parameter int AW = 6
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	(* ramstyle = "M10K" *) logic [W-1:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		rdata <= mem[raddr];
	end
endmodule

// Written 32 bits wide, read 8 bits wide: byte raddr[1:0] of word raddr[AW+1:2], little-endian.
// One M10K per 256 words. Quartus gets altsyncram directly (a mixed-width RAM).
module gpu2d_ram_w32r8 #(
	parameter int AW = 8
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [  31:0] wdata,
	input  logic          astall,  // holds the read address (the M10K's address clock enable)
	input  logic [AW+1:0] raddr,
	output logic [   7:0] rdata
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (32),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (8),
		.widthad_b                         (AW + 2),
		.numwords_b                        (1 << (AW + 2)),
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
		.clock0        (clk),
		.address_a     (waddr),
		.data_a        (wdata),
		.wren_a        (we),
		.address_b     (raddr),
		.addressstall_b(astall),
		.q_b           (rdata)
	);
`else
	logic [   3:0][7:0] mem                        [0:(1<<AW)-1];
	logic [AW+1:0]      ra_h = '0;

	wire  [AW+1:0]      ra = astall ? ra_h : raddr;

	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		rdata <= mem[ra[AW+1:2]][ra[1:0]];
		if (!astall) ra_h <= raddr;
	end
`endif
endmodule

// gpu2d_ram with the M10K's read-address clock enable: while astall is high the block keeps its
// registered address and reads that word again every clock, so a later write to it still shows.
// Instantiated directly because Quartus infers no address stall from HDL (an inferred
// `if (!astall) rdata <= ...` freezes the output instead of re-reading).
module gpu2d_ram_as #(
	parameter int W  = 8,
	parameter int AW = 8
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic          astall,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (W),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (W),
		.widthad_b                         (AW),
		.numwords_b                        (1 << AW),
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
		.clock0        (clk),
		.address_a     (waddr),
		.data_a        (wdata),
		.wren_a        (we),
		.address_b     (raddr),
		.addressstall_b(astall),
		.q_b           (rdata)
	);
`else
	logic [ W-1:0] mem                                             [0:(1<<AW)-1];
	logic [AW-1:0] ra_h = '0;  // the block's read-address register
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;

		rdata <= mem[astall ? ra_h : raddr];

		if (!astall) ra_h <= raddr;
	end
`endif
endmodule

// gpu2d_ram_as in two 10-bit lanes with a write enable each (at AW 9 one M10K, 512 x 20)
module gpu2d_ram_l10_as #(
	parameter int AW = 9
) (
	input  logic          clk,
	input  logic          we,
	input  logic [   1:0] be,
	input  logic [AW-1:0] waddr,
	input  logic [  19:0] wdata,
	input  logic          astall,
	input  logic [AW-1:0] raddr,
	output logic [  19:0] rdata
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (20),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (20),
		.widthad_b                         (AW),
		.numwords_b                        (1 << AW),
		.width_byteena_a                   (2),
		.byte_size                         (10),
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
		.clock0        (clk),
		.address_a     (waddr),
		.data_a        (wdata),
		.wren_a        (we),
		.byteena_a     (be),
		.address_b     (raddr),
		.addressstall_b(astall),
		.q_b           (rdata)
	);
`else
	logic [   1:0][9:0] mem       [0:(1<<AW)-1];
	logic [AW-1:0]      ra_h = '0;
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk) begin
		if (we && be[0]) mem[waddr][0] <= wdata[9:0];
		if (we && be[1]) mem[waddr][1] <= wdata[19:10];
		rdata <= mem[astall ? ra_h : raddr];
		if (!astall) ra_h <= raddr;
	end
`endif
endmodule

// 32-bit words with byte enables and gpu2d_ram_as's address clock enable (OBJ palette, OAM)
module gpu2d_ram_be_as #(
	parameter int AW = 8
) (
	input  logic          clk,
	input  logic          we,
	input  logic [   3:0] be,
	input  logic [AW-1:0] waddr,
	input  logic [  31:0] wdata,
	input  logic          astall,
	input  logic [AW-1:0] raddr,
	output logic [  31:0] rdata
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (32),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (32),
		.widthad_b                         (AW),
		.numwords_b                        (1 << AW),
		.width_byteena_a                   (4),
		.byte_size                         (8),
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
		.clock0        (clk),
		.address_a     (waddr),
		.data_a        (wdata),
		.wren_a        (we),
		.byteena_a     (be),
		.address_b     (raddr),
		.addressstall_b(astall),
		.q_b           (rdata)
	);
`else
	logic [   3:0][7:0] mem       [0:(1<<AW)-1];
	logic [AW-1:0]      ra_h = '0;
	always_ff @(posedge clk) begin
		if (we) begin
			if (be[0]) mem[waddr][0] <= wdata[7:0];
			if (be[1]) mem[waddr][1] <= wdata[15:8];
			if (be[2]) mem[waddr][2] <= wdata[23:16];
			if (be[3]) mem[waddr][3] <= wdata[31:24];
		end

		rdata <= mem[astall ? ra_h : raddr];

		if (!astall) ra_h <= raddr;
	end
`endif
endmodule
