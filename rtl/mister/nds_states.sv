// Save states. The DS's two CPUs do the work (nds_ss and the program in its window); this unit asks for it and
// keeps the four slots in DDR3 as Main expects them:
//
//   word 0  a number that changes with every save: Main then writes the slot to a file
//   word 1  the state's size in words
//   word 2  the state
//
// The program reaches the state through the DS's video memory port: 512 KiB pages 8 to 15 (vm_*, page), with
// posted writes on their own path (cw_*).
module nds_states (
	input  logic        clk,
	input  logic        rst,
	input  logic        run,        // a game runs
	// the player
	input  logic        save,       // one clock
	input  logic        load,
	input  logic [ 1:0] slot,
	output logic [ 2:0] notice,     // one clock: 1 saved, 2 restored, 3 slot empty, 4 not now
	// nds_top's handshake
	output logic        ss_start,
	output logic        ss_load,
	output logic        ss_gone,
	input  logic        sst_ack,
	input  logic        sst_busy,
	input  logic        sst_ok,
	input  logic [11:0] pages,      // of 2 KiB
	// the state's words: the DS's requests for pages 8 to 15, with this unit's own for the first two words
	input  logic        vm_req,
	input  logic        vm_we,
	input  logic        vm_blk,
	input  logic        vm_half,
	input  logic [ 2:0] page,
	input  logic [18:2] vm_addr,
	input  logic [ 3:0] vm_be,
	input  logic [31:0] vm_wdata,
	output logic        vm_ack,
	output logic        vm_rvalid,
	input  logic        cw_req,
	input  logic [18:2] cw_addr,
	input  logic [31:0] cw_data,
	input  logic [ 1:0] cw_he,
	output logic        cw_ack,
	output logic [ 8:0] cw_n = 9'd0,  // words taken
	output logic        dd_req,
	output logic        dd_we,
	output logic [ 2:0] dd_n,       // words less one: 0, 3 or 7
	output logic [28:0] dd_base,    // 64-bit words
	output logic [21:2] dd_addr,
	output logic [ 3:0] dd_be,
	output logic [31:0] dd_wdata,
	input  logic        dd_ack,
	input  logic        dd_rvalid,
	input  logic [31:0] dd_rdata
);
	localparam logic [28:0] SLOTS = 29'(32'h20F0_0000 >> 3);  // 0x410000 bytes each

	typedef enum logic [2:0] {
		S_IDLE,
		S_COUNT,  // read the slot's number
		S_SIZE,   // read its size
		S_ASK,
		S_WAIT,
		S_PUT_SIZE,
		S_PUT_COUNT
	} state_t;
	state_t      s;
	logic        is_load, own;  // own: this unit uses the port
	logic [ 1:0] at;  // the slot asked for
	logic [31:0] count;
	logic [28:0] t;  // 8 s for the DS to get to it
	assign own      = s == S_COUNT || s == S_SIZE || s == S_PUT_SIZE || s == S_PUT_COUNT;
	logic        rq, w;  // our request; which word
	logic        cw_on;  // the port is the posted writes'; it changes hands only between two accesses
	assign dd_req   = own ? rq : cw_on ? cw_req : vm_req;
	assign dd_we    = own ? s == S_PUT_SIZE || s == S_PUT_COUNT : cw_on || vm_we;
	assign dd_n     = own || cw_on || !vm_blk ? 3'd0 : vm_half ? 3'd3 : 3'd7;
	assign dd_addr  = own ? {19'd0, w} : cw_on ? {page, cw_addr} : {page, vm_addr & {14'h3FFF, vm_blk ? {vm_half, 2'b00} : 3'b111}};
	assign dd_be    = own ? 4'hF : cw_on ? {{2{cw_he[1]}}, {2{cw_he[0]}}} : vm_be;
	assign dd_wdata = own ? (w ? {11'd0, pages, 9'd0} : count) : cw_on ? cw_data : vm_wdata;
	assign vm_ack   = !own && !cw_on && dd_ack;
	assign cw_ack   = !own && cw_on && dd_ack;
	assign vm_rvalid = !own && dd_rvalid;
	assign w        = s == S_SIZE || s == S_PUT_SIZE;
	// one access of ours: the address settles, the request goes out, it is taken, a read's word comes
	logic [ 1:0] ph;
	wire         got = ph == 2'd3 && dd_rvalid, put = ph == 2'd2 && dd_ack && dd_we;
	always_ff @(posedge clk) begin
		notice  <= 3'd0;
		ss_gone <= 1'b0;
		if (dd_ack || !dd_req) cw_on <= cw_req;
		if (cw_ack) cw_n <= cw_n + 9'd1;
		dd_base <= SLOTS + {8'd0, at, 19'd0} + {14'd0, at, 13'd0} + {28'd0, !own};
		t       <= s == S_WAIT ? t + 29'd1 : 29'd0;
		if (!own || got || put) ph <= 2'd0;
		else if (ph < 2'd2 || (ph == 2'd2 && dd_ack)) ph <= ph + 2'd1;
		if (dd_ack) rq <= 1'b0;
		else if (own && ph == 2'd1) rq <= 1'b1;
		case (s)
			S_IDLE:
			if (save || load) begin
				is_load <= !save;
				at      <= slot;
				if (run) s <= S_COUNT;
				else notice <= 3'd4;
			end
			S_COUNT:
			if (got) begin
				count <= dd_rdata + 32'd1;
				s     <= S_SIZE;
			end
			S_SIZE:
			if (got) begin
				s <= S_ASK;
				if (is_load && dd_rdata == 32'd0) begin
					notice <= 3'd3;
					s      <= S_IDLE;
				end
			end
			S_ASK: begin
				ss_start <= !is_load;
				ss_load  <= is_load;
				if (sst_ack) begin
					{ss_start, ss_load} <= 2'b00;
					s                   <= S_WAIT;
				end
			end
			S_WAIT:
			if (!sst_busy) begin
				s <= S_IDLE;
				if (!sst_ok) notice <= 3'd4;
				else if (is_load) notice <= 3'd2;
				else s <= S_PUT_SIZE;
			end else ss_gone <= &t;
			S_PUT_SIZE: if (put) s <= S_PUT_COUNT;
			S_PUT_COUNT:
			if (put) begin
				notice <= 3'd1;
				s      <= S_IDLE;
			end
			default: s <= S_IDLE;
		endcase
		if (rst) begin
			s                   <= S_IDLE;
			rq                  <= 1'b0;
			ph                  <= 2'd0;
			{ss_start, ss_load} <= 2'b00;
		end
	end
endmodule
