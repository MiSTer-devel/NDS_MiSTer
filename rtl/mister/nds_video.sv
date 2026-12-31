// The picture for MiSTer: 263 lines of 4,260 clocks (15.7 kHz, 59.8 Hz) with 192 lines of 512 pixels, the
// same from power-up on, in every mode, so that no display has to find the signal again.
//
//   side by side   512 different pixels, 6 clocks each: the primary screen left, the other right
//   toggle         256 pixels sent twice, 5 and 6 clocks: square pixels on a CRT. For the framework's line doubler
//                  all 6 clocks: it works out the length of a pixel and needs it even
//
// The DS keeps the same time: its reset ends when ds_go comes, so that its line 0 begins three lines before
// ours. It draws line y between its HBlank (3/4 into line y) and, in a heavy scene, that of line y + 2; line
// y + 4 then takes the same place in our buffer. Between the two we show it:
//
//   line     | 261       | 262       | 0         | 1         |
//   DS is at | 1         | 2         | 3         | 4         |
//   we show  |           |           | 0         | 1         |
module nds_video (
	input  logic        clk,
	// the DS's pixels
	input  logic        px_valid,
	input  logic        px_eng,
	input  logic [ 7:0] px_line,
	input  logic [ 7:0] px_x,
	input  logic [17:0] px_rgb,     // {B, G, R}
	input  logic        disp_swap,  // engine A is the upper screen
	input  logic        dark,       // black, for a DS in reset
	output logic        ds_go,      // one clock: a DS reset may end
	output logic        frame,      // one clock per frame, below the picture
	// what to show
	input  logic        toggle,     // toggle mode, else side by side
	input  logic        even,       // the line doubler is on
	input  logic        lower,      // side by side: the lower screen is left; toggle: it is the one shown
	input  logic        cur_on,     // cursor on the lower screen
	input  logic        cur_down,   // it touches
	input  logic        cur_red,    // Touch Lock holds it down
	input  logic [ 7:0] cur_x,
	input  logic [ 7:0] cur_y,
	output logic        ce_pixel,
	output logic [ 7:0] r,
	output logic [ 7:0] g,
	output logic [ 7:0] b,
	output logic        hs,
	output logic        vs,
	output logic        hb,
	output logic        vb
);
	localparam int LINE = 4260, LINES = 263, WIDE = 3072, NARROW = 2816;
	localparam int LEFT = 860;  // clocks from the line's start to the picture, side by side
	localparam int HS_LEN = 315;  // 4.7 us
	localparam int VS_AT = 192 + 27;  // with 3 lines of sync the picture is in the middle of 240 lines

	logic [12:0] h = 13'd0;
	logic [ 8:0] v = 9'd0;
	logic        tog, low, slim;  // the modes of this frame; pixels of 5 and 6 clocks
	always_ff @(posedge clk) begin
		h     <= h + 13'd1;
		frame <= 1'b0;
		if (h == 13'(LINE - 1)) begin
			h <= 13'd0;
			v <= v == 9'(LINES - 1) ? 9'd0 : v + 9'd1;
			if (v == 9'd200) begin
				frame <= 1'b1;
				tog   <= toggle;
				slim  <= toggle && !even;
				low   <= lower;
			end
		end
		// (a DS starts with its line 1)
		ds_go <= v == 9'd261 && h == 13'd0;
	end

	// ---- four lines of both screens
	logic [10:0] rd_a;
	logic [17:0] rd_q;
	gpu3d_ram #(
		.W (18),
		.AW(11)
	) u_lines (
		.clk,
		.we   (px_valid),
		.waddr({px_eng == disp_swap, px_line[1:0], px_x}),
		.wdata(px_rgb),
		.raddr(rd_a),
		.rdata(rd_q)
	);

	// ---- pixels
	logic [ 2:0] n = 3'd0;  // clocks left of this pixel
	logic [ 9:0] x = 10'd512;  // pixel of the 512, 512 and up: outside
	wire  [12:0] start = slim ? 13'(LEFT + (WIDE - NARROW) / 2) : 13'(LEFT);
	wire         right = !tog && x[8];
	wire         scr = low ^ right;  // the screen at x: 1 lower
	wire  [ 7:0] px = tog ? x[8:1] : x[7:0];
	assign rd_a = {scr, v[1:0], px};
	logic [2:0] ce_d;
	logic [1:0] in_d;
	logic       on_cur, scr_q;
	logic [8:0] dx, dy;  // from the cursor's upper left corner
	always_ff @(posedge clk) begin
		ce_d <= {ce_d[1:0], 1'b0};
		in_d <= {in_d[0], !x[9]};
		if (h == start) begin
			x       <= 10'd0;
			n       <= slim ? 3'd4 : 3'd5;
			ce_d[0] <= 1'b1;
		end else if (n != 3'd0) n <= n - 3'd1;
		else begin
			if (!x[9]) x <= x + 10'd1;
			n       <= slim && x[0] ? 3'd4 : 3'd5;
			ce_d[0] <= 1'b1;
		end
		// the cursor: a cross of 9 pixels with an open centre, filled while it touches
		dx     <= {1'b0, px} - {1'b0, cur_x} + 9'd4;
		dy     <= {1'b0, v[7:0]} - {1'b0, cur_y} + 9'd4;
		scr_q  <= scr;
		on_cur <= cur_on && scr_q && ((dx == 9'd4 && dy < 9'd9) || (dy == 9'd4 && dx < 9'd9) ||
			(cur_down && dx > 9'd1 && dx < 9'd7 && dy > 9'd1 && dy < 9'd7)) && (cur_down || dx != 9'd4 || dy != 9'd4);
		ce_pixel <= ce_d[2];
		if (ce_d[2]) begin
			hb <= !in_d[1];
			vb <= v >= 9'd192;
			r  <= dark ? 8'd0 : on_cur && cur_red ? 8'hFF : {rd_q[5:0], rd_q[5:4]} ^ {8{on_cur}};
			g  <= dark || (on_cur && cur_red) ? 8'd0 : {rd_q[11:6], rd_q[11:10]} ^ {8{on_cur}};
			b  <= dark || (on_cur && cur_red) ? 8'd0 : {rd_q[17:12], rd_q[17:16]} ^ {8{on_cur}};
		end
		hs <= h < 13'(HS_LEN);
		if (h == 13'd0) vs <= v >= 9'(VS_AT) && v < 9'(VS_AT + 3);
	end
endmodule
