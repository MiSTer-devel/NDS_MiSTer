// Shares nds_vram's 32-byte block port between the 2D engine (a) and the 3D texture and palette
// caches (b). Both hold a request until its ack, which comes in the clock the port takes it, so
// the choice is combinational. b wins unless a is urgent (a_hurry). Blocks of both may be in
// flight; their 64-bit beats (four, or two for a half block) come back in ack order and an owner
// queue routes them.
module nds_blk_arb
	import gpu2d_pkg::*;
(
	input  logic       clk,
	input  logic       rst,
	input  logic       a_req,
	input  logic       a_hurry,  // the 2D engine's block is urgent (hurry2d)
	input  blk_t       a_blk,
	input  logic [1:0] a_word,   // a's first 64-bit word
	input  logic       b_half,   // b's block is 16 bytes: two beats
	input  logic [1:0] b_word,   // b's first 64-bit word
	output logic       a_ack,
	output logic       a_rvalid,
	input  logic       b_req,
	input  blk_t       b_blk,
	output logic       b_ack,
	output logic       b_rvalid,
	output logic       g_req,
	output blk_t       g_blk,
	output logic       g_half,
	output logic [1:0] g_word,
	output logic       b_sel,    // the request on g_* is b's
	input  logic       g_ack,
	input  logic       g_rvalid
);
	wire pick_b = b_req && !(a_req && a_hurry);
	assign g_req  = a_req || b_req;
	assign b_sel  = b_req && pick_b;
	assign g_blk  = pick_b ? b_blk : a_blk;
	assign g_word = pick_b ? b_word : a_word;
	assign g_half = pick_b && b_half;
	assign a_ack  = g_ack && !pick_b;
	assign b_ack  = g_ack && pick_b;
	// owners of the blocks acknowledged and not yet delivered
	logic [3:0] own, hlf;
	logic [1:0] rp, wp, beat;
	wire head = own[rp];
	assign a_rvalid = g_rvalid && !head;
	assign b_rvalid = g_rvalid && head;
	always_ff @(posedge clk) begin
		if (rst) begin
			rp   <= 2'd0;
			wp   <= 2'd0;
			beat <= 2'd0;
		end else begin
			if (g_ack) begin
				own[wp] <= pick_b;
				hlf[wp] <= g_half;
				wp      <= wp + 2'd1;
			end
			if (g_rvalid) begin
				beat <= beat + 2'd1;
				if (beat == 2'd3 || beat == 2'd1 && hlf[rp]) begin
					rp   <= rp + 2'd1;
					beat <= 2'd0;
				end
			end
		end
	end
endmodule
