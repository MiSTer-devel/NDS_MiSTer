// RAM and DSP primitives of the 3D engines.

// A small memory's write address. A pointer register right beside the MLAB would change too soon after the clock
// for it (hold), and the router can't lengthen so short a wire; a logic cell in between does.
module mlab_waddr #(
	parameter int AW = 2,
	parameter bit ON = 1'b1
) (
	input  logic [AW-1:0] a,
	output logic [AW-1:0] q
);
	genvar i;
	generate
		for (i = 0; i < AW; i++) begin : g_bit
`ifdef ALTERA_RESERVED_QIS
			if (ON) begin : g_on
				(* keep *) wire k;  // or synthesis takes the cell for redundant
				lcell u_l (
					.in (a[i]),
					.out(k)
				);
				assign q[i] = k;
			end else begin : g_off
				assign q[i] = a[i];
			end
`else
			assign q[i] = a[i];
`endif
		end
	endgenerate
endmodule

// gpu3d_ram: simple dual-port RAM, one write port and one registered read port (old data on a same-address
// read and write). Maps to M10K or MLAB; STYLE is the ramstyle.
module gpu3d_ram #(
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
	always_ff @(posedge clk) begin
		if (we) mem[wa] <= wdata;
		rdata <= mem[raddr];

	end
endmodule

// gpu3d_ram with a read enable: rdata holds while re is low (the M10K's read clock enable).
module gpu3d_ram_re #(
	parameter int W  = 8,
	parameter int AW = 8
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic          re,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	logic [W-1:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (we) mem[waddr] <= wdata;
		if (re) rdata <= mem[raddr];
	end
endmodule

// Small table with one write port and, by default, a combinational read in MLAB (the read sees the entry as
// written by the last clock edge). FE = 1: M10K with the read address taken on the falling edge, so the word
// is out in the second half of the clock. raddr must settle in the first half and rdata be used within the
// second. SY = 1: M10K with a plain synchronous read: rdata is the word at the raddr of the clock before,
// without that clock's write. For a reader that holds its address and takes the data a clock or more later.
module gpu3d_lram #(
	parameter int W  = 8,
	parameter int AW = 2,
	parameter bit FE = 1'b0,
	parameter bit SY = 1'b0,
	parameter bit Z  = 1'b0
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata
);
	generate
		if (SY) begin : g_sy
			(* ramstyle = "M10K, no_rw_check" *) logic [W-1:0] mem[0:(1<<AW)-1];
			always_ff @(posedge clk) if (we) mem[waddr] <= wdata;

			always_ff @(posedge clk) rdata <= mem[raddr];

		end else if (FE) begin : g_fe
			(* ramstyle = "M10K, no_rw_check" *) logic [W-1:0] mem[0:(1<<AW)-1];
			initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
			always_ff @(posedge clk) if (we) mem[waddr] <= wdata;
			always_ff @(negedge clk) rdata <= mem[raddr];
		end else begin : g_ml
			logic [AW-1:0] wa;
			mlab_waddr #(.AW(AW)) u_wa (
				.a(waddr),
				.q(wa)
			);
			(* ramstyle = "MLAB, no_rw_check" *) logic [W-1:0] mem[0:(1<<AW)-1];
			always_ff @(posedge clk) if (we) mem[wa] <= wdata;
			assign rdata = mem[raddr];
		end
	endgenerate
endmodule

// True dual-port RAM with one write port, for two readers of one table in one M10K set: port A writes or
// reads (a write returns the new word on a_q), port B only reads. A port B read of the word port A writes in
// the same clock returns the old word. altsyncram in synthesis (true dual-port inference is unreliable).
module gpu3d_tdp #(
	parameter int W  = 8,
	parameter int AW = 8
) (
	input  logic          clk,
	input  logic [AW-1:0] a_addr,
	input  logic          a_we,
	input  logic [ W-1:0] a_d,
	output logic [ W-1:0] a_q,
	input  logic [AW-1:0] b_addr,
	output logic [ W-1:0] b_q
);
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
		.outdata_reg_a                     ("UNREGISTERED"),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.indata_reg_b                      ("CLOCK0"),
		.wrcontrol_wraddress_reg_b         ("CLOCK0"),
		.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_mixed_ports("OLD_DATA"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.address_a(a_addr),
		.data_a   (a_d),
		.wren_a   (a_we),
		.q_a      (a_q),
		.address_b(b_addr),
		.data_b   ({W{1'b0}}),
		.wren_b   (1'b0),
		.q_b      (b_q)
	);
`else
	logic [W-1:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (a_we) begin
			mem[a_addr] <= a_d;
			a_q         <= a_d;
		end else a_q <= mem[a_addr];
		b_q <= mem[b_addr];
	end
`endif
endmodule

// gpu3d_tdp with a write on port B too. The two ports must not write one address in the same clock.
module gpu3d_tdpw #(
	parameter int W  = 19,
	parameter int AW = 9
) (
	input  logic          clk,
	input  logic [AW-1:0] a_addr,
	input  logic          a_we,
	input  logic [ W-1:0] a_d,
	output logic [ W-1:0] a_q,
	input  logic [AW-1:0] b_addr,
	input  logic          b_we,
	input  logic [ W-1:0] b_d,
	output logic [ W-1:0] b_q
);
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
		.outdata_reg_a                     ("UNREGISTERED"),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.indata_reg_b                      ("CLOCK0"),
		.wrcontrol_wraddress_reg_b         ("CLOCK0"),
		.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_mixed_ports("OLD_DATA"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.address_a(a_addr),
		.data_a   (a_d),
		.wren_a   (a_we),
		.q_a      (a_q),
		.address_b(b_addr),
		.data_b   (b_d),
		.wren_b   (b_we),
		.q_b      (b_q)
	);
`else
	logic [W-1:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (a_we) begin
			mem[a_addr] <= a_d;
			a_q         <= a_d;
		end else a_q <= mem[a_addr];
		if (b_we) begin
			mem[b_addr] <= b_d;
			b_q         <= b_d;
		end else b_q <= mem[b_addr];
		if (a_we && b_we && a_addr == b_addr) $error("gpu3d_tdpw: both ports write %h", a_addr);
	end
`endif
endmodule

// A span-constant word (gpu3d_raster), written when the walker loads a span. It is a plain register rather
// than an M10K (Quartus built two words of M10K as flip-flops anyway), so q changes at the write, while the
// pipeline stages that read it are still empty.
module gpu3d_dword #(
	parameter int W = 80
) (
	input  logic         clk,
	input  logic         we,
	input  logic [W-1:0] wd,
	output logic [W-1:0] q
);
	always_ff @(posedge clk) if (we) q <= wd;
endmodule
// A delay line's ring with its stage register folded into the read: rdata is the register
// "if (en) rdata <= mem[raddr]", so it fits an M10K. A same-address read and write returns the old data.
module gpu3d_sram_en #(
	parameter int W     = 8,
	parameter int AW    = 5,
	parameter     STYLE = "M10K"
) (
	input  logic          clk,
	input  logic          we,
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic          en,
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
	always_ff @(posedge clk) begin
		if (we) mem[wa] <= wdata;
		if (en) rdata <= mem[raddr];
	end
endmodule
// A delay ring on an M10K: rdata shows the entry written D advances ago, from a registered read. The ring
// and wp move only on an advance (en), so the entry for the next step (wp - D + 1) is read on that advance.
// D > 1 keeps the read off the write. Only K = 1 is supported.
module gpu3d_dring #(
	parameter int W     = 10,
	parameter int AW    = 5,
	parameter int D     = 10,
	parameter int K     = 1,
	parameter     STYLE = "MLAB"
) (
	input  logic          clk,
	input  logic          we,  // write wdata at wp
	input  logic          en,  // wp moves on this clock
	input  logic [AW-1:0] wp,
	input  logic [ W-1:0] wdata,
	output logic [ W-1:0] rdata
);

	logic [W-1:0] q;
	gpu3d_sram_en #(
		.W    (W),
		.AW   (AW),
		.STYLE(STYLE)
	) u_r (
		.clk,
		.we,
		.waddr(wp),
		.wdata,
		.en,
		.raddr(AW'(wp - AW'(D - K))),
		.rdata(q)
	);

	assign rdata = q;

endmodule

// Two W-bit tables (W <= 20) written at one address by separate enables and read together at one address, in
// one M10K: the halves of a 40-bit word with 10-bit byte enables. rdata comes one clock after raddr, or two
// with K = 2 (the block's output register). A same-address read and write returns undefined data.
module gpu3d_ram_be2 #(
	parameter int W  = 17,
	parameter int AW = 5,
	parameter int K  = 2
) (
	input  logic          clk,
	input  logic          we0,  // write wdata into table 0 at waddr
	input  logic          we1,  // ... table 1
	input  logic [AW-1:0] waddr,
	input  logic [ W-1:0] wdata,
	input  logic [AW-1:0] raddr,
	output logic [ W-1:0] rdata0,
	output logic [ W-1:0] rdata1
);
	logic [39:0] q;
	assign rdata0 = q[W-1:0];
	assign rdata1 = q[20+:W];
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (40),
		.widthad_a                         (AW),
		.numwords_a                        (1 << AW),
		.width_b                           (40),
		.widthad_b                         (AW),
		.numwords_b                        (1 << AW),
		.width_byteena_a                   (4),
		.byte_size                         (10),
		.outdata_reg_b                     (K == 2 ? "CLOCK0" : "UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.rdcontrol_reg_b                   ("CLOCK0"),
		.address_aclr_b                    ("NONE"),
		.outdata_aclr_b                    ("NONE"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.wren_a   (we0 || we1),
		.address_a(waddr),
		.data_a   ({{(20 - W) {1'b0}}, wdata, {(20 - W) {1'b0}}, wdata}),
		.byteena_a({we1, we1, we0, we0}),
		.address_b(raddr),
		.q_b      (q)
	);
`else
	logic [W-1:0] m0[0:(1<<AW)-1];
	logic [W-1:0] m1[0:(1<<AW)-1];
	logic [ 39:0] r;
	always_ff @(posedge clk) begin
		if (we0) m0[waddr] <= wdata;
		if (we1) m1[waddr] <= wdata;
		r <= {{(20 - W) {1'b0}}, m1[raddr], {(20 - W) {1'b0}}, m0[raddr]};

	end
	generate
		if (K == 2) begin : g_k2
			always_ff @(posedge clk) q <= r;
		end else begin : g_k1
			assign q = r;
		end
	endgenerate

	initial if (W > 20 || (K != 1 && K != 2)) $error("gpu3d_ram_be2: W <= 20, K 1 or 2");

`endif
endmodule

// True dual-port RAM on two clocks (a double-pumped block): port A only reads, on clk_a; port B reads or
// writes, on clk_b (2 x clk_a, phase 0, in its users). Registered reads, unregistered outputs, power-up 0.
// Read-during-write across the two clocks is undefined: users never write on B at an edge where A reads.
// altsyncram in synthesis.
module gpu3d_tdp2c #(
	parameter int W  = 17,
	parameter int AW = 7
) (
	input  logic          clk_a,
	input  logic [AW-1:0] a_addr,
	output logic [ W-1:0] a_q,
	input  logic          clk_b,
	input  logic [AW-1:0] b_addr,
	input  logic          b_we,
	input  logic [ W-1:0] b_d,
	output logic [ W-1:0] b_q
);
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
		.outdata_reg_a                     ("UNREGISTERED"),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK1"),
		.indata_reg_b                      ("CLOCK1"),
		.wrcontrol_wraddress_reg_b         ("CLOCK1"),
		.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk_a),
		.clock1   (clk_b),
		.address_a(a_addr),
		.data_a   ({W{1'b0}}),
		.wren_a   (1'b0),
		.q_a      (a_q),
		.address_b(b_addr),
		.data_b   (b_d),
		.wren_b   (b_we),
		.q_b      (b_q)
	);
`else
	logic [W-1:0] mem[0:(1<<AW)-1];
	initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
	always_ff @(posedge clk_a) a_q <= mem[a_addr];
	always_ff @(posedge clk_b) begin
		if (b_we) begin
			mem[b_addr] <= b_d;
			b_q         <= b_d;
		end else b_q <= mem[b_addr];
	end

`endif
endmodule

// A 27 x 27 multiply-accumulate in one DSP block with operands that arrive separately: a is taken while ea,
// b while eb. While en, q becomes (ld ? 0 : q) + a_r * b_r, or minus a_r * b_r with neg.
module gpu3d_lmacn (
	input  logic               clk,
	input  logic signed [26:0] a,
	b,
	input  logic  ea,
	eb,
	input  logic  en,
	ld,
	neg,
	output logic [63:0] q
);
`ifdef ALTERA_RESERVED_QIS
	cyclonev_mac #(
		.operation_mode  ("m27x27"),
		.ax_width        (27),
		.ay_scan_in_width(27),
		.result_a_width  (64),
		.signed_max      ("true"),
		.signed_may      ("true"),
		.ax_clock        ("0"),
		.ay_scan_in_clock("1"),
		.output_clock    ("2"),
		.accumulate_clock("none"),
		.negate_clock    ("none"),
		.load_const_clock("none")
	) u_mac (
		.clk       ({3{clk}}),
		.ena       ({en, eb, ea}),
		.aclr      (2'b00),
		.ax        (a),
		.ay        (b),
		.accumulate(!ld),
		.negate    (neg),
		.loadconst (1'b0),
		.resulta   (q)
	);
`else
	logic signed [26:0] a_r, b_r;
	wire signed [63:0] p = a_r * b_r;
	always_ff @(posedge clk) begin
		if (ea) a_r <= a;
		if (eb) b_r <= b;
		if (en) q <= (ld ? 64'd0 : q) + (neg ? -p : p);
	end
`endif
endmodule

// d (32 bits, signed) times g (32 bits, unsigned) from their halves, in two DSP blocks. The operands are
// taken while en, and a clock later the parts of the product are in the blocks' output registers:
// hh = dh * gh, ll = dl * gl, x = dh * gl + dl * gh.
module gpu3d_mul32 (
	input  logic  clk,
	en,  // d is taken
	eg,  // g is taken
	input  logic [31:0] d,
	g,
	output logic [31:0] hh,
	ll,
	output logic [33:0] x
);
`ifdef ALTERA_RESERVED_QIS
	wire [63:0] r0, r2;
	wire [36:0] r1;
	wire [17:0] dh = {
		{2{d[31]}}, d[31:16]
	}, dl = {
		2'b00, d[15:0]
	}, gh = {
		2'b00, g[31:16]
	}, gl = {
		2'b00, g[15:0]
	};
	cyclonev_mac #(
		.operation_mode  ("m18x18_full"),
		.ax_width        (18),
		.ay_scan_in_width(18),
		.result_a_width  (64),
		.bx_width        (18),
		.by_width        (18),
		.result_b_width  (37),
		.signed_max      ("true"),
		.signed_may      ("true"),
		.signed_mbx      ("true"),
		.signed_mby      ("true"),
		.ax_clock        ("0"),
		.ay_scan_in_clock("2"),
		.bx_clock        ("0"),
		.by_clock        ("2"),
		.output_clock    ("1")
	) u_o (
		.clk    ({3{clk}}),
		.ena    ({eg, 1'b1, en}),
		.aclr   (2'b00),
		.ax     (dh),
		.ay     (gh),
		.bx     (dl),
		.by     (gl),
		.resulta(r0),
		.resultb(r1)
	);
	cyclonev_mac #(
		.operation_mode  ("m18x18_sumof2"),
		.ax_width        (18),
		.ay_scan_in_width(18),
		.bx_width        (18),
		.by_width        (18),
		.result_a_width  (64),
		.signed_max      ("true"),
		.signed_may      ("true"),
		.signed_mbx      ("true"),
		.signed_mby      ("true"),
		.ax_clock        ("0"),
		.ay_scan_in_clock("2"),
		.bx_clock        ("0"),
		.by_clock        ("2"),
		.output_clock    ("1"),
		.accumulate_clock("none"),
		.negate_clock    ("none"),
		.load_const_clock("none")
	) u_x (
		.clk       ({3{clk}}),
		.ena       ({eg, 1'b1, en}),
		.aclr      (2'b00),
		.ax        (dh),
		.ay        (gl),
		.bx        (dl),
		.by        (gh),
		.accumulate(1'b0),
		.negate    (1'b0),
		.loadconst (1'b0),
		.resulta   (r2)
	);
	assign hh = r0[31:0];
	assign ll = r1[31:0];
	assign x  = r2[33:0];
`else
	logic signed [31:0] d_r;
	logic        [31:0] g_r;
	always_ff @(posedge clk) begin
		if (en) d_r <= d;
		if (eg) g_r <= g;
		hh <= 32'($signed(d_r[31:16]) * $signed({1'b0, g_r[31:16]}));
		ll <= d_r[15:0] * g_r[15:0];
		x <= 34'($signed(
			d_r[31:16]
		) * $signed(
			{1'b0, g_r[15:0]}
		)) + 34'($signed(
			{1'b0, d_r[15:0]}
		) * $signed(
			{1'b0, g_r[31:16]}
		));
	end
`endif
endmodule

// Sum of four products of 32-bit words modulo 2^44, returned as m + (x << 27), on two chains of four DSP
// blocks. With v = vh * 2^27 + vl and w = wh * 2^27 + wl (vl, wl unsigned), m sums vl * wl in 27x27 blocks
// and x sums vh * wl + vl * wh modulo 2^17 in sum-of-two 18x18 blocks (only 17 bits of wl and vl matter).
// Block k takes v[k] every clock and w while ew[k]. A clock later its product plus block k - 1's sum goes
// into its output register: blocks 0 to 2 every clock, block 3 while en, and with ac block 3 adds its own
// value as well.
module gpu3d_lchain (
	input  logic             clk,
	input  logic [3:0][31:0] v,
	input  logic      [31:0] w,
	input  logic      [ 3:0] ew,
	input  logic             en,
	ac,
	output logic [43:0] m,
	output logic [16:0] x
);
`ifdef ALTERA_RESERVED_QIS
	wire [17:0] wh = {{13{w[31]}}, w[31:27]};
	wire [63:0] cm[4], cx[4], qm[4], qx[4];
	genvar k;
	generate
		for (k = 0; k < 4; k++) begin : g_k
			wire [17:0] vh = {{13{v[k][31]}}, v[k][31:27]};
			wire [ 2:0] e = {k != 3 || en, ew[k], 1'b1};
			if (k == 0) begin : g_f
				cyclonev_mac #(
					.operation_mode  ("m27x27"),
					.ax_width        (27),
					.ay_scan_in_width(27),
					.result_a_width  (64),
					.signed_max      ("false"),
					.signed_may      ("false"),
					.ax_clock        ("0"),
					.ay_scan_in_clock("1"),
					.output_clock    ("2"),
					.accumulate_clock("none"),
					.negate_clock    ("none"),
					.load_const_clock("none")
				) u_m (
					.clk       ({3{clk}}),
					.ena       (e),
					.aclr      (2'b00),
					.ax        (v[k][26:0]),
					.ay        (w[26:0]),
					.accumulate(1'b0),
					.negate    (1'b0),
					.loadconst (1'b0),
					.chainout  (cm[k]),
					.resulta   (qm[k])
				);
				cyclonev_mac #(
					.operation_mode  ("m18x18_sumof2"),
					.ax_width        (18),
					.ay_scan_in_width(18),
					.bx_width        (18),
					.by_width        (18),
					.result_a_width  (64),
					.signed_max      ("true"),
					.signed_may      ("true"),
					.signed_mbx      ("true"),
					.signed_mby      ("true"),
					.ax_clock        ("0"),
					.ay_scan_in_clock("1"),
					.bx_clock        ("0"),
					.by_clock        ("1"),
					.output_clock    ("2"),
					.accumulate_clock("none"),
					.negate_clock    ("none"),
					.load_const_clock("none")
				) u_x (
					.clk       ({3{clk}}),
					.ena       (e),
					.aclr      (2'b00),
					.ax        (vh),
					.ay        ({1'b0, w[16:0]}),
					.bx        ({1'b0, v[k][16:0]}),
					.by        (wh),
					.accumulate(1'b0),
					.negate    (1'b0),
					.loadconst (1'b0),
					.chainout  (cx[k]),
					.resulta   (qx[k])
				);
			end else begin : g_c
				cyclonev_mac #(
					.operation_mode  ("m27x27"),
					.ax_width        (27),
					.ay_scan_in_width(27),
					.result_a_width  (64),
					.use_chainadder  ("true"),
					.signed_max      ("false"),
					.signed_may      ("false"),
					.ax_clock        ("0"),
					.ay_scan_in_clock("1"),
					.output_clock    ("2"),
					.accumulate_clock("none"),
					.negate_clock    ("none"),
					.load_const_clock("none")
				) u_m (
					.clk       ({3{clk}}),
					.ena       (e),
					.aclr      (2'b00),
					.ax        (v[k][26:0]),
					.ay        (w[26:0]),
					.chainin   (cm[k-1]),
					.accumulate(k == 3 && ac),
					.negate    (1'b0),
					.loadconst (1'b0),
					.chainout  (cm[k]),
					.resulta   (qm[k])
				);
				cyclonev_mac #(
					.operation_mode  ("m18x18_sumof2"),
					.ax_width        (18),
					.ay_scan_in_width(18),
					.bx_width        (18),
					.by_width        (18),
					.result_a_width  (64),
					.use_chainadder  ("true"),
					.signed_max      ("true"),
					.signed_may      ("true"),
					.signed_mbx      ("true"),
					.signed_mby      ("true"),
					.ax_clock        ("0"),
					.ay_scan_in_clock("1"),
					.bx_clock        ("0"),
					.by_clock        ("1"),
					.output_clock    ("2"),
					.accumulate_clock("none"),
					.negate_clock    ("none"),
					.load_const_clock("none")
				) u_x (
					.clk       ({3{clk}}),
					.ena       (e),
					.aclr      (2'b00),
					.ax        (vh),
					.ay        ({1'b0, w[16:0]}),
					.bx        ({1'b0, v[k][16:0]}),
					.by        (wh),
					.chainin   (cx[k-1]),
					.accumulate(k == 3 && ac),
					.negate    (1'b0),
					.loadconst (1'b0),
					.chainout  (cx[k]),
					.resulta   (qx[k])
				);
			end
		end
	endgenerate
	assign m = qm[3][43:0];
	assign x = qx[3][16:0];
`else
	logic [31:0] v_r[4], w_r[4];
	logic [43:0] sm[4];
	logic [16:0] sx[4];
	always_ff @(posedge clk)
		for (int k = 0; k < 4; k++) begin
			v_r[k] <= v[k];
			if (ew[k]) w_r[k] <= w;
			if (k != 3 || en) begin
				sm[k] <= {17'd0, v_r[k][26:0]} * {17'd0, w_r[k][26:0]} + (k == 0 ? 44'd0 : sm[(k+3)%4]) +
					(k == 3 && ac ? sm[3] : 44'd0);
				sx[k] <= {{12{v_r[k][31]}}, v_r[k][31:27]} * w_r[k][16:0] +
					v_r[k][16:0] * {{12{w_r[k][31]}}, w_r[k][31:27]} + (k == 0 ? 17'd0 : sx[(k+3)%4]) +
					(k == 3 && ac ? sx[3] : 17'd0);
			end
		end
	assign m = sm[3];
	assign x = sx[3];
`endif
endmodule

// The geometry engine's register file, 2048 words, in M10K double-pumped on clk_2x (two clk_2x cycles per
// clk). Reads of ra / rb are taken at the clk edge. Writes are registered on clk and done at the middle
// edge of the next cycle, port B for we/wa/wd and port A for we2/wa2/wd2; the read enables are off then, so
// qa and qb keep the read for the whole cycle. W2 = 0 removes the second write from the simulation model
// only.
module gpu3d_gxrf #(
	parameter bit W2 = 1'b1
) (
	input  logic  clk,
	clk_2x,
	input  logic [10:0] ra,
	input  logic [10:0] rb,
	input  logic        we,
	input  logic [10:0] wa,
	input  logic [31:0] wd,
	input  logic        we2,
	input  logic [10:0] wa2,
	input  logic [31:0] wd2,
	output logic [31:0] qa,
	qb
);
	// Phase tracking: clk_2x also feeds pumped caches, and these registers are kept separate so that their
	// half-cycle paths stay local to this table.
	(* preserve, dont_merge *)logic        sys_phase = 1'b0;
	(* preserve, dont_merge *)logic        phase_q = 1'b0;
	(* preserve, dont_merge *)logic        phase_n = 1'b0;
	logic        we_q = 1'b0;
	logic [10:0] wa_q;
	logic [31:0] wd_q;

	logic        we2_q = 1'b0;
	logic [10:0] wa2_q;
	logic [31:0] wd2_q;
	always_ff @(posedge clk) begin
		sys_phase <= ~sys_phase;
		we_q      <= we;
		wa_q      <= wa;
		wd_q      <= wd;
		begin
			we2_q <= we2;
			wa2_q <= wa2;
			wd2_q <= wd2;
		end
	end

	always_ff @(negedge clk_2x) phase_n <= sys_phase;

	wire phase_d = phase_n;
	always_ff @(posedge clk_2x) phase_q <= phase_d;
	// Port A's write-half select is a register of its own, so that phase_q does not drive both ports'
	// address, enable and data selects (timing). It equals mid after the first clk edge.
	(* preserve, dont_merge *) logic mid_a = 1'b0;
	always_ff @(posedge clk_2x) mid_a <= phase_d == phase_q;

	wire        mid = sys_phase != phase_q;
	wire [10:0] b_addr = mid ? wa_q : rb;
	wire        b_write = mid && we_q;

	wire        b_read = !mid;

	// port A: read, or the second write at the middle edge
	wire [10:0] a_addr = mid_a ? wa2_q : ra;
	wire        a_write = mid_a && we2_q;

	wire        a_read = !mid_a;

	wire [10:0] a_addr2;
	wire a_write2, a_read2;
	// a second copy of mid_a for the upper lanes
	(* preserve, dont_merge *)logic q = 1'b0;

	wire  q_n = phase_d == phase_q;

	always_ff @(posedge clk_2x) q <= q_n;
	assign a_addr2  = q ? wa2_q : ra;
	assign a_write2 = q && we2_q;
	assign a_read2  = !q;

`ifdef ALTERA_RESERVED_QIS
	wire [34:0] a_result, b_result;
	wire [34:0] write_data = {3'd0, wd_q};
	wire [34:0] write_data2 = {3'd0, wd2_q};
	assign qa = a_result[31:0];
	assign qb = b_result[31:0];

	genvar lane;
	generate
		for (lane = 0; lane < 7; lane = lane + 1) begin : g_lane
			altsyncram #(
				.operation_mode                    ("BIDIR_DUAL_PORT"),
				.ram_block_type                    ("M10K"),
				.intended_device_family            ("Cyclone V"),
				.width_a                           (5),
				.widthad_a                         (11),
				.numwords_a                        (2048),
				.width_b                           (5),
				.widthad_b                         (11),
				.numwords_b                        (2048),
				.outdata_reg_a                     ("UNREGISTERED"),
				.outdata_reg_b                     ("UNREGISTERED"),
				.address_reg_b                     ("CLOCK1"),
				.indata_reg_b                      ("CLOCK1"),
				.wrcontrol_wraddress_reg_b         ("CLOCK1"),
				.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
				.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
				.read_during_write_mode_mixed_ports("DONT_CARE"),
				.power_up_uninitialized            ("FALSE"),
				.lpm_type                          ("altsyncram")
			) u_ram (
				.clock0   (clk_2x),
				.clock1   (clk_2x),
				.rden_a   (lane < 4 ? a_read : a_read2),
				.rden_b   (b_read),
				.address_a(lane < 4 ? a_addr : a_addr2),
				.data_a   (write_data2[5*lane+:5]),
				.wren_a   (lane < 4 ? a_write : a_write2),
				.q_a      (a_result[5*lane+:5]),
				.address_b(b_addr),
				.data_b   (write_data[5*lane+:5]),
				.wren_b   (b_write),
				.q_b      (b_result[5*lane+:5])
			);
		end
	endgenerate
`else
	logic [31:0] mem[0:2047];
	initial for (int k = 0; k < 2048; k++) mem[k] = '0;
	generate
		if (W2) begin : g_a2
			always_ff @(posedge clk_2x) begin
				if (a_write) mem[a_addr][19:0] <= wd2_q[19:0];
				if (a_write2) mem[a_addr2][31:20] <= wd2_q[31:20];
				if (b_write) mem[b_addr] <= wd_q;
				if (a_read) qa[19:0] <= a_write ? wd2_q[19:0] : mem[a_addr][19:0];
				if (a_read2) qa[31:20] <= a_write2 ? wd2_q[31:20] : mem[a_addr2][31:20];
				if (b_read) qb <= b_write ? wd_q : mem[b_addr];
			end
		end else begin : g_a1
			always_ff @(posedge clk) qa <= mem[ra];
			always_ff @(posedge clk_2x) begin
				if (b_write) mem[b_addr] <= wd_q;
				if (b_read) qb <= b_write ? wd_q : mem[b_addr];
			end
		end
	endgenerate
`endif
endmodule
