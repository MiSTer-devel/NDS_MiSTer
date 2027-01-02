// What MiSTer's Main brings along for the DS besides WiFi: a microphone, a controller's gyro and the place of a finger
// on its touchpad. They lie in the same page of DDR3 as the WiFi mailbox, whose port passes through here:
//
//   0x0010 <-  bits 7:0 a count that moves at least every 50 ms, 8 a finger is on the touchpad, 9 it is pressed down,
//              10 the microphone runs
//   0x0014 <-  the finger: across 15:0, down 31:16
//   0x0018 <-  the gyro: running sums, across 15:0 and down 31:16, in 1/16 pixel
//   0x001C <-  15:0 samples written so far
//   0x0020 ->  4E44h in 31:16, 0 a game listens, 3:1 set_gyro, 5:4 set_pad, 6 set_tilt. Written anew every 1/8 s
//   0x1000 <-  the last 2,048 samples, signed 16 bits, 48 kHz
//
// A Main without this never moves the count. Then there is silence, no finger and no gyro.
module nds_main (
	input  logic               clk,
	input  logic               rst,
	input  logic               frame,      // one clock per frame
	input  logic        [ 1:0] set_gyro,   // menu: off, slow, normal, fast
	input  logic               set_tilt,   // menu: across by tilting, not by turning
	input  logic        [ 1:0] set_pad,    // menu: the touchpad is a mouse, a pointer, or the touch screen
	input  logic               mic_use,    // one clock: a game took a sample
	output logic        [11:0] mic,        // 800h is silence
	output logic signed [12:0] gyro_x,     // since the last frame, in 1/16 pixel
	output logic signed [12:0] gyro_y,
	output logic               pad_on,
	output logic               pad_down,
	output logic        [11:0] pad_x,      // 0 to 4095: left to right and top to bottom
	output logic        [11:0] pad_y,
	// the WiFi mailbox's port
	input  logic               wf_req,
	input  logic               wf_we,
	input  logic        [15:2] wf_addr,
	input  logic        [ 3:0] wf_be,
	input  logic        [31:0] wf_wdata,
	output logic               wf_ack,
	// and the memory's: a word, held until ack, which both read from
	output logic               wl_req,
	output logic               wl_we,
	output logic        [15:2] wl_addr,
	output logic        [ 3:0] wl_be,
	output logic        [31:0] wl_wdata,
	input  logic               wl_ack,
	input  logic        [31:0] wl_rdata
);
	// ---------------------------------------------------------------- who has the port
	logic        busy, own, req;
	logic [15:2] addr;
	wire         we = addr == 14'd8;
	logic [31:0] ask;
	always_ff @(posedge clk) begin
		if (wl_ack || rst) busy <= 1'b0;
		else if (!busy) begin
			busy <= wf_req || req;
			own  <= !wf_req;
		end
	end
	assign wl_req   = busy && (own ? req : wf_req);
	assign wl_we    = own ? we : wf_we;
	assign wl_addr  = own ? addr : wf_addr;
	assign wl_be    = own ? 4'hF : wf_be;
	assign wl_wdata = own ? ask : wf_wdata;
	assign wf_ack   = wl_ack && !own;
	wire         ack = wl_ack && own;

	// ---------------------------------------------------------------- once a millisecond
	typedef enum logic [2:0] { M_WAIT, M_ASK, M_STATE, M_PAD, M_GYRO, M_COUNT, M_RING } st_t;
	st_t         st;
	logic [15:0] ms;
	logic [ 6:0] round;
	logic [ 7:0] count, alive;
	logic [11:0] listen;      // ms until the microphone isn't wanted any more
	logic        mic_on;
	logic [ 1:0] pad_st;      // a finger, until its place is here too
	logic        gyro_ok;     // base has been set
	logic [15:0] sum_x, sum_y, base_x, base_y;
	logic [15:0] wr, rd;      // samples written there, and played here
	logic        want;        // the next two samples
	logic [31:0] two, two_n;
	wire         here = alive != 8'd0;
	assign ask = {16'h4E44, 9'd0, set_tilt, set_pad, 1'b0, set_gyro, listen != 12'd0};
	always_comb
		case (st)
			M_ASK:   addr = 14'd8;
			M_STATE: addr = 14'd4;
			M_PAD:   addr = 14'd5;
			M_GYRO:  addr = 14'd6;
			M_COUNT: addr = 14'd7;
			default: addr = {4'd1, rd[10:1] + 10'd1};
		endcase

	// ---- the microphone plays a little behind, as Main brings several milliseconds at a time. Its clock isn't ours:
	// go a little faster or slower to stay near the same distance.
	localparam logic [15:0] BEHIND = 16'd720;
	logic [23:0] phase;
	logic [15:0] fill;
	wire  [13:0] step = fill > BEHIND + 16'd240 ? 14'd12063 : fill < BEHIND - 16'd240 ? 14'd11967 : 14'd12015;  // 48 kHz
	wire  [24:0] phase_n = {1'b0, phase} + {11'd0, step};

	function automatic logic signed [12:0] sat(input logic signed [15:0] d);
		sat = d > 16'sd3839 ? 13'sd3839 : d < -16'sd3839 ? -13'sd3839 : 13'(d);  // room for the stick
	endfunction

	always_ff @(posedge clk) begin
		ms <= ms + 16'd1;
		if (mic_use) listen <= '1;

		// one access after the other
		if (ack) req <= 1'b0;
		case (st)
			M_WAIT:
			if (ms == 16'd0) begin
				round  <= round + 7'd1;
				if (alive != 8'd0) alive <= alive - 8'd1;
				if (listen != 12'd0 && !mic_use) listen <= listen - 12'd1;
				st     <= round == 7'd0 ? M_ASK : M_STATE;
				req    <= 1'b1;
			end else if (want) begin
				st  <= M_RING;
				req <= 1'b1;
			end
			M_ASK:
			if (ack) st <= M_STATE;
			M_STATE:
			if (!req) req <= 1'b1;
			else if (ack) begin
				count <= wl_rdata[7:0];
				if (count != wl_rdata[7:0]) alive <= '1;
				pad_st <= here && set_pad != 2'd0 ? wl_rdata[9:8] : 2'd0;
				mic_on <= here && wl_rdata[10];
				st     <= M_PAD;
			end
			M_PAD:
			if (!req) req <= 1'b1;
			else if (ack) begin
				{pad_down, pad_on} <= pad_st;
				pad_x              <= wl_rdata[15:4];
				pad_y              <= wl_rdata[31:20];
				st                 <= M_GYRO;
			end
			M_GYRO:
			if (!req) req <= 1'b1;
			else if (ack) begin
				{sum_y, sum_x} <= wl_rdata;
				gyro_ok        <= here && set_gyro != 2'd0;
				st             <= M_COUNT;
			end
			M_COUNT:
			if (!req) req <= 1'b1;
			else if (ack) begin
				wr <= wl_rdata[15:0];
				st <= M_WAIT;
			end
			default:
			if (ack) begin
				two_n <= wl_rdata;
				want  <= 1'b0;
				st    <= M_WAIT;
			end
		endcase

		// ---- gyro: what came since the last frame
		gyro_x <= sat($signed(sum_x - base_x));
		gyro_y <= sat($signed(sum_y - base_y));
		if (!gyro_ok) begin
			{base_x, base_y} <= {sum_x, sum_y};
			{gyro_x, gyro_y} <= 26'd0;
		end else if (frame) begin
			base_x <= base_x + 16'(gyro_x);
			base_y <= base_y + 16'(gyro_y);
			{gyro_x, gyro_y} <= 26'd0;
		end

		// ---- microphone
		fill  <= wr - rd;
		phase <= phase_n[23:0];
		if (phase_n[24]) begin
			if (fill > 16'd1536) rd <= wr - BEHIND;
			else if (fill > 16'd64) begin
				rd <= rd + 16'd1;
				if (rd[0]) begin
					two  <= two_n;
					want <= 1'b1;
				end
			end
		end
		mic <= mic_on ? {!(rd[0] ? two[31] : two[15]), rd[0] ? two[30:20] : two[14:4]} : 12'h800;

		if (rst) begin
			st       <= M_WAIT;
			req      <= 1'b0;
			want     <= 1'b0;
			round    <= '0;
			alive    <= '0;
			listen   <= '0;
			{pad_on, pad_down, mic_on, gyro_ok} <= 4'd0;
		end
	end
endmodule
