// Interrupt controller of one DS CPU: IME (0x208), IE (0x210), IF (0x214).
// `src` pulses set IF bits and writing 1 clears them; a pulse in the same clock as a clear wins.
// A level source (the GX FIFO IRQ) holds its `src` bit for as long as the condition holds, so it
// comes back after an acknowledge.
// PUT: while `put` is high an IF write stores these bits as written, 1 or 0, so that loading a
// save state restores the pending IRQs. Only bits with a source belong in PUT.
module sys_irq #(
	parameter logic [31:0] PUT = 32'd0
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        we,
	input  logic [ 3:0] be,
	input  logic [ 1:0] sel,  // 0 IME, 1 IE, 2 IF
	input  logic [31:0] wdata,
	input  logic [31:0] src,  // set pulses, bit = IRQ number
	input  logic        put,  // the save states' program runs
	output logic [31:0] rd_ie,
	output logic [31:0] rd_if,
	output logic        irq
);
	logic ime;
	logic [31:0] ie, iflag, bm;
	always_comb for (int i = 0; i < 4; i++) bm[i*8+:8] = {8{be[i]}};

	logic [31:0] ifw, pm;  // an IF write's bits; those it puts
	assign ifw = we && sel == 2'd2 ? bm : 32'd0;

	assign pm  = put ? PUT : 32'd0;

	always_ff @(posedge clk) begin
		if (rst) begin
			ime   <= 1'b0;
			ie    <= '0;
			iflag <= '0;
		end else begin
			if (we && sel == 2'd0 && be[0]) ime <= wdata[0];
			if (we && sel == 2'd1) ie <= (ie & ~bm) | (wdata & bm);
			iflag <= (iflag & ~(ifw & (wdata | pm))) | (ifw & wdata & pm) | src;
		end
	end

	assign rd_ie = ie;
	assign rd_if = iflag;
	assign irq   = ime && |(ie & iflag);
endmodule
