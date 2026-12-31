// Two clients on the main-RAM port: a, the bus fabric (CPUs, DMA, sound), and b, the 3D polygon store at
// mr_addr bit 22 on. a goes first; when both wait after a turn of a's, b goes, unless b wants to write and is
// not urgent. A client holds its request until ack. A write ends there; a read then returns its words on
// rvalid, and the port stays with its client until the last one.
module nds_mr_arb (
	input  logic        clk,
	input  logic        rst,
	input  logic        a_req,
	input  logic        a_we,
	input  logic [23:2] a_addr,
	input  logic [ 3:0] a_be,
	input  logic [31:0] a_wdata,
	output logic        a_ack,
	output logic        a_rvalid,
	input  logic        a_n8,   // 32-byte block: 8 read words, or a block write (words taken on a_wnext)
	input  logic        a_w4,   // with a_n8 and a_we: the block write is 4 words
	input  logic        a_n16,  // with a_n8: 64 bytes; held until the last word
	output logic        a_wnext,
	input  logic        b_req,
	input  logic        b_we,
	input  logic [22:2] b_addr,
	input  logic [31:0] b_wdata,
	input  logic        b_urg,  // the store's write queue is nearly full: its writes take turns too
	input  logic        b_n8,   // as a_n8
	input  logic        b_w4,   // as a_w4
	output logic        b_ack,
	output logic        b_rvalid,
	output logic        b_wnext,
	output logic        mr_req,
	output logic        mr_we,
	output logic [24:2] mr_addr,  // {a's bits 23:22, the store, 21:2}
	output logic [ 3:0] mr_be,
	output logic [31:0] mr_wdata,
	input  logic        mr_ack,
	input  logic        mr_rvalid,
	output logic        mr_n8,
	output logic        mr_n16,
	output logic        mr_w4,
	input  logic        mr_wnext
);
	typedef enum logic [1:0] {
		O_NONE,
		O_A,
		O_B
	} own_t;
	own_t       own;
	logic [3:0] beat;
	logic       rd;
	logic       last_a;
	// granted at this edge
	wire        g_a = own == O_NONE && a_req && !(b_req && last_a && (!b_we || b_urg));
	wire        g_b = own == O_NONE && !g_a && b_req;
	wire        on_a = own == O_A || g_a, on_b = own == O_B || g_b;
	// b's kind of request is taken at the grant: the store may change it after its ack, while a read's words
	// still come
	logic b_n8_l, b_w4_l;

	wire sel_n8 = on_a && a_n8 || own == O_B && b_n8_l || g_b && b_n8;

	wire sel_n16 = on_a && a_n8 && a_n16;
	always_ff @(posedge clk) begin
		if (rst) begin
			own    <= O_NONE;
			rd     <= 1'b0;
			beat   <= 4'd0;
			last_a <= 1'b0;
			b_n8_l <= 1'b0;
			b_w4_l <= 1'b0;
		end else if (own == O_NONE) begin
			if (g_a) begin
				own    <= O_A;
				last_a <= 1'b1;
			end else if (g_b) begin
				own    <= O_B;
				last_a <= 1'b0;
				b_n8_l <= b_n8;
				b_w4_l <= b_w4;
			end
		end else if (!rd) begin
			if (mr_ack) begin
				if (mr_we) own <= O_NONE;
				else begin
					rd   <= 1'b1;
					beat <= 4'd0;
				end
			end
		end else if (mr_rvalid) begin
			beat <= {(beat[3] ^ (&beat[2:0])), beat[2:0] + 3'd1};
			if (beat == (sel_n16 ? 4'd15 : sel_n8 ? 4'd7 : 4'd3)) begin
				rd  <= 1'b0;
				own <= O_NONE;
			end
		end
	end
	wire sel_b = on_b;
	assign mr_n16   = sel_n16;
	assign mr_n8    = sel_n8;
	assign mr_w4    = sel_b ? (g_b ? b_w4 : b_w4_l) : a_w4;
	assign a_wnext  = own == O_A && !rd && mr_wnext;
	assign b_wnext  = sel_b && !rd && mr_wnext;
	assign mr_req   = (on_a || on_b) && !rd;
	assign mr_we    = sel_b ? b_we : a_we;
	assign mr_addr  = sel_b ? {2'b00, b_addr} : {a_addr[23:22], 1'b0, a_addr[21:2]};
	assign mr_be    = sel_b ? 4'hF : a_be;
	assign mr_wdata = sel_b ? b_wdata : a_wdata;
	assign a_ack    = own == O_A && !rd && mr_ack;
	assign b_ack    = sel_b && !rd && mr_ack;
	assign a_rvalid = own == O_A && rd && mr_rvalid;
	assign b_rvalid = sel_b && rd && mr_rvalid;
endmodule
