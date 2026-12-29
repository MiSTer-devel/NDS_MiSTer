// X scroll of the 3D layer: engine A's BG0HOFS shifts the rendered 3D line, and pixels shifted
// in from outside it are transparent. Sits on the 2D engine's 3D-line read port, so the BG0 3D
// pass and capture source A both see the scrolled line. It snoops the ARM9's register writes.
// The scroll is taken once per line, as engine A's BG job starts (`go`): a write from an HBlank
// handler counts from the next line.
module nds_l3d_xscroll (
	input  logic  clk,
	input  logic  rst,
	input  logic  rend_en,  // POWCNT1 bit 2
	input  logic  go,       // a line's BG job starts; its scroll is used from the next clock
	// ARM9 I/O writes (snooped)
	input  logic        io_req,
	input  logic        io_cpu,
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [23:2] io_addr,
	input  logic [31:0] io_wdata,
	// the 2D engine's side
	input  logic [ 7:0] raddr,
	output logic [31:0] rdata,
	// the 3D line buffer's side
	output logic [ 7:0] l3d_raddr,
	input  logic [31:0] l3d_rdata
);
	wire        wr9 = io_req && io_we && !io_cpu && io_addr[23:14] == 10'd0;
	logic [8:0] xpos;  // BG0HOFS of engine A
	always_ff @(posedge clk)
		if (rst) xpos <= 9'd0;
		else if (wr9 && rend_en && io_addr[13:2] == 12'h004) begin
			if (io_be[0]) xpos[7:0] <= io_wdata[7:0];
			if (io_be[1]) xpos[8] <= io_wdata[8];
		end

	logic [8:0] xl;  // this line's

	always_ff @(posedge clk)
		if (rst) xl <= 9'd0;

		else if (go) xl <= xpos;

	// screen x -> line x; inside when 0 <= x + xpos (signed) < 256
	logic [9:0] sx;
	logic       in_q;
	assign sx        = {2'd0, raddr} + {1'b0, xl};
	assign l3d_raddr = sx[7:0];
	always_ff @(posedge clk) in_q <= xl[8] ? sx[9] : !sx[8];
	assign rdata = in_q ? l3d_rdata : 32'd0;
endmodule
