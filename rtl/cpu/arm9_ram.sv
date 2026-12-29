// Two-port RAM for the ARM9 memory system (TCMs, cache data and tags).
// Port A reads and writes (WB-stage writes, the fill and maintenance state
// machine, ITCM fetches). Port B only reads, at the address the pipeline
// computes this cycle (E3 data address, F fetch address), so that path has no
// address mux. Both ports read synchronously; port A returns the new data on
// its own write. LANE_W bits per write enable, one RAM per lane.
//
// Synthesis instantiates altsyncram (BIDIR_DUAL_PORT), since Quartus does not
// infer a true dual-port M10K from the behavioural model below.
//
// Two lanes of 10 bits (PACK) are one 20-bit RAM with byte enables. There a
// partial write makes port A read the unwritten lane as undefined. A port B
// read of the address port A writes in the same cycle is also undefined. The
// simulation model returns inverted data in both cases, so that a design which
// used it fails its tests.
//
// FOLD with FOLD_CNT_W > 0: lane 0 and the last lane (a small counter) share
// one 20-bit word.
module arm9_ram #(
	parameter int AW         = 8,
	parameter int LANES      = 4,
	parameter int LANE_W     = 8,
	parameter bit FOLD       = 1'b0,
	parameter int FOLD_CNT_W = 0,
	parameter bit BCLK       = 1'b0
) (
	input  logic                    clk,
	input  logic                    clk_b,  // port B's clock, used if BCLK
	input  logic [          AW-1:0] a_addr,
	input  logic [       LANES-1:0] a_we,
	input  logic [LANES*LANE_W-1:0] a_d,
	output logic [LANES*LANE_W-1:0] a_q,
	input  logic [          AW-1:0] b_addr,
	output logic [LANES*LANE_W-1:0] b_q
);
	localparam bit PACK       = (LANES == 2 && LANE_W == 10);
	localparam int CL         = LANES - 1;                     // the counter lane
	localparam bit WHOLE_FOLD = FOLD && FOLD_CNT_W > 0;

	generate
		if (WHOLE_FOLD) begin : g_full_fold
			localparam int W = 20;
			localparam int CNT_BIT = LANE_W;
			logic [W-1:0] fq_a, fq_b;
			wire wr = a_we[0] || a_we[CL];
			wire [FOLD_CNT_W-1:0] counter = a_we[CL] ? a_d[CL*LANE_W+:FOLD_CNT_W] : fq_a[CNT_BIT+:FOLD_CNT_W];

			wire [LANE_W-1:0] tag = a_we[0] ? a_d[0+:LANE_W] : fq_a[LANE_W-1:0];

			// lane 0 is written only with the tag, so it needs no read-back mux
			wire [W-1:0] shared = W'({counter, CNT_BIT'(tag)});
			wire [W-1:0] wd = {shared[19:10], 10'(a_d[0+:LANE_W])};
`ifdef ALTERA_RESERVED_QIS
			altsyncram #(
				.operation_mode                    ("BIDIR_DUAL_PORT"),
				.ram_block_type                    ("M10K"),
				.intended_device_family            ("Cyclone V"),
				.width_a                           (W),
				.widthad_a                         (AW),
				.numwords_a                        (1 << AW),
				.width_b                           (W),
				.widthad_b                         (AW),
				.numwords_b                        (1 << AW),
				.width_byteena_a                   (2),
				.byte_size                         (10),
				.width_byteena_b                   (1),
				.outdata_reg_a                     ("UNREGISTERED"),
				.outdata_reg_b                     ("UNREGISTERED"),
				.address_reg_b                     ("CLOCK0"),
				.indata_reg_b                      ("CLOCK0"),
				.wrcontrol_wraddress_reg_b         ("CLOCK0"),
				.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
				.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
				.read_during_write_mode_mixed_ports("DONT_CARE"),
				.power_up_uninitialized            ("FALSE"),
				.lpm_type                          ("altsyncram")
			) u_ram (
				.clock0   (clk),
				.address_a(a_addr),
				.data_a   (wd),
				.wren_a   (wr),
				.byteena_a({wr, a_we[0]}),
				.q_a      (fq_a),
				.address_b(b_addr),
				.data_b   ({W{1'b0}}),
				.wren_b   (1'b0),
				.q_b      (fq_b)
			);
`else
			logic [W-1:0] mem[0:(1<<AW)-1];
			initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
			always_ff @(posedge clk) begin
				if (wr) begin
					mem[a_addr][19:10] <= wd[19:10];
					if (a_we[0]) mem[a_addr][9:0] <= wd[9:0];
					fq_a <= {wd[19:10], a_we[0] ? wd[9:0] : ~mem[a_addr][9:0]};
				end else fq_a <= mem[a_addr];
				fq_b <= wr && a_addr == b_addr ? ~mem[b_addr] : mem[b_addr];
			end
`endif
			assign a_q[0+:LANE_W]         = fq_a[LANE_W-1:0];
			assign b_q[0+:LANE_W]         = fq_b[LANE_W-1:0];
			assign a_q[CL*LANE_W+:LANE_W] = LANE_W'(fq_a[CNT_BIT+:FOLD_CNT_W]);
			assign b_q[CL*LANE_W+:LANE_W] = LANE_W'(fq_b[CNT_BIT+:FOLD_CNT_W]);

		end
	endgenerate
`ifdef ALTERA_RESERVED_QIS
	generate
		if (PACK) begin : g_pack
			altsyncram #(
				.operation_mode                    ("BIDIR_DUAL_PORT"),
				.ram_block_type                    ("M10K"),
				.intended_device_family            ("Cyclone V"),
				.width_a                           (LANES * LANE_W),
				.widthad_a                         (AW),
				.numwords_a                        (1 << AW),
				.width_b                           (LANES * LANE_W),
				.widthad_b                         (AW),
				.numwords_b                        (1 << AW),
				.width_byteena_a                   (LANES),
				.byte_size                         (LANE_W),
				.width_byteena_b                   (1),
				.outdata_reg_a                     ("UNREGISTERED"),
				.outdata_reg_b                     ("UNREGISTERED"),
				.address_reg_b                     (BCLK ? "CLOCK1" : "CLOCK0"),
				.indata_reg_b                      (BCLK ? "CLOCK1" : "CLOCK0"),
				.wrcontrol_wraddress_reg_b         (BCLK ? "CLOCK1" : "CLOCK0"),
				.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
				.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
				.read_during_write_mode_mixed_ports("DONT_CARE"),
				.power_up_uninitialized            ("FALSE"),
				.lpm_type                          ("altsyncram")
			) u_ram (
				.clock0   (clk),
				.clock1   (clk_b),
				.address_a(a_addr),
				.data_a   (a_d),
				.wren_a   (|a_we),
				.byteena_a(a_we),
				.q_a      (a_q),
				.address_b(b_addr),
				.data_b   ({LANES * LANE_W{1'b0}}),
				.wren_b   (1'b0),
				.q_b      (b_q)
			);
		end
	endgenerate
`endif
`ifdef ALTERA_RESERVED_QIS

`endif
	// (explicit genvar and generate: Quartus Standard rejects inline genvars)
	genvar l;
	generate
		for (l = 0; l < LANES; l = l + 1) begin : lane
`ifdef ALTERA_RESERVED_QIS
			if (!PACK && !(FOLD && (l == 0 || l == CL))) begin : one
				altsyncram #(
					.operation_mode                    ("BIDIR_DUAL_PORT"),
					.ram_block_type                    ("M10K"),
					.intended_device_family            ("Cyclone V"),
					.width_a                           (LANE_W),
					.widthad_a                         (AW),
					.numwords_a                        (1 << AW),
					.width_b                           (LANE_W),
					.widthad_b                         (AW),
					.numwords_b                        (1 << AW),
					.width_byteena_a                   (1),
					.width_byteena_b                   (1),
					.outdata_reg_a                     ("UNREGISTERED"),
					.outdata_reg_b                     ("UNREGISTERED"),
					.address_reg_b                     ("CLOCK0"),
					.indata_reg_b                      ("CLOCK0"),
					.wrcontrol_wraddress_reg_b         ("CLOCK0"),
					.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
					.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
					.read_during_write_mode_mixed_ports("DONT_CARE"),
					.power_up_uninitialized            ("FALSE"),
					.lpm_type                          ("altsyncram")
				) u_ram (
					.clock0   (clk),
					.address_a(a_addr),
					.data_a   (a_d[l*LANE_W+:LANE_W]),
					.wren_a   (a_we[l]),
					.q_a      (a_q[l*LANE_W+:LANE_W]),
					.address_b(b_addr),
					.data_b   ({LANE_W{1'b0}}),
					.wren_b   (1'b0),
					.q_b      (b_q[l*LANE_W+:LANE_W])
				);
			end
`else
			logic [LANE_W-1:0] mem[0:(1<<AW)-1];
			// simulation only: the M10K blocks power up as zero, and Quartus limits loop length
			always_ff @(posedge clk)
				if (!(WHOLE_FOLD && (l == 0 || l == CL))) begin
					if (a_we[l]) begin
						mem[a_addr]           <= a_d[l*LANE_W+:LANE_W];
						a_q[l*LANE_W+:LANE_W] <= a_d[l*LANE_W+:LANE_W];
					end else if ((PACK && |a_we) || (FOLD && l == 0 && a_we[CL]) ||
								 (FOLD && l == CL && a_we[0])) begin
						a_q[l*LANE_W+:LANE_W] <= ~mem[a_addr];  // unwritten lane of a packed write: undefined
					end else begin
						a_q[l*LANE_W+:LANE_W] <= mem[a_addr];
					end
				end

			wire bclk = BCLK ? clk_b : clk;

			always_ff @(posedge bclk)
				if (!(WHOLE_FOLD && (l == 0 || l == CL))) begin
					if ((a_we[l] || (PACK && |a_we) ||
						 (FOLD && (l == 0 || l == CL) && (a_we[0] || a_we[CL]))) && a_addr == b_addr)
						b_q[l*LANE_W+:LANE_W] <= ~mem[b_addr];
					else b_q[l*LANE_W+:LANE_W] <= mem[b_addr];
				end
`endif
		end
	endgenerate
endmodule

// The ARM9 I-cache tags: four 13-bit tags (a_d[51:0]) and a 2-bit round-robin
// counter (a_d[53:52], a_we[4]) in three 20-bit words; a_d[64:54] is unused.
// A partial write must follow a read of the same row.
module arm9_itag3 #(
	parameter int AW   = 7,
	parameter bit ECLK = 1'b1
) (
	input  logic          clk,
	input  logic          clk_b,  // port B (the fetch lookup) is on this clock if ECLK
	input  logic [AW-1:0] a_addr,
	input  logic [   4:0] a_we,
	input  logic [  64:0] a_d,
	output logic [  64:0] a_q,
	input  logic [AW-1:0] b_addr,
	output logic [  64:0] b_q
);
	logic [19:0] upper_d, upper_a, upper_b;
	wire [1:0] upper_we = {|a_we[4:2], |a_we[1:0]};
	assign upper_d[9:6]   = '0;
	assign upper_d[19:18] = '0;
	assign upper_d[17:16] = a_we[4] ? a_d[53:52] : upper_a[17:16];
	assign a_q[64:52]     = {11'b0, upper_a[17:16]};
	assign b_q[64:52]     = {11'b0, upper_b[17:16]};

	genvar pair;
	generate
		for (pair = 0; pair < 2; pair = pair + 1) begin : low
			wire [19:0] low_d = {a_d[(2*pair+1)*13+:10], a_d[2*pair*13+:10]};
			logic [19:0] low_a, low_b;
			arm9_ram #(
				.AW    (AW),
				.LANES (2),
				.LANE_W(10),
				.BCLK  (ECLK)
			) u_ram (
				.clk   (clk),
				.clk_b (clk_b),
				.a_addr(a_addr),
				.a_we  (a_we[2*pair+:2]),
				.a_d   (low_d),
				.a_q   (low_a),
				.b_addr(b_addr),
				.b_q   (low_b)
			);
			assign {a_q[(2*pair+1)*13+:10], a_q[2*pair*13+:10]} = low_a;
			assign {b_q[(2*pair+1)*13+:10], b_q[2*pair*13+:10]} = low_b;
		end
	endgenerate

	genvar way;
	generate
		for (way = 0; way < 4; way = way + 1) begin : high
			localparam int U = (way / 2) * 10 + (way % 2) * 3;

			wire [2:0] saved = upper_a[U+:3];

			assign upper_d[U+:3]     = a_we[way] ? a_d[13*way+10+:3] : saved;
			assign a_q[13*way+10+:3] = upper_a[U+:3];
			assign b_q[13*way+10+:3] = upper_b[U+:3];
		end
	endgenerate

	arm9_ram #(
		.AW    (AW),
		.LANES (2),
		.LANE_W(10),
		.BCLK  (ECLK)
	) u_upper (
		.clk   (clk),
		.clk_b (clk_b),
		.a_addr(a_addr),
		.a_we  (upper_we),
		.a_d   (upper_d),
		.a_q   (upper_a),
		.b_addr(b_addr),
		.b_q   (upper_b)
	);

endmodule
