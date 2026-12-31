// The picture for HDMI when the screens are stacked, differ in size, are turned, or have a gap. It lies in
// DDR3, 4 bytes a pixel, and the framework's scaler shows it.
//
//   side by side            stacked           turned left, like a book     An unturned screen is 256 x 192. With
//   +--------+ +----+       +--------+        +------+ +------+            two sizes the primary screen is the
//   | large  | |    |       |  top   |        | top  | |bottom|            large one, 512 x 384; the small one
//   |        | +----+       +--------+        |      | |      |            is centred beside or below it.
//   +--------+               +------+         |      | |      |
//             gap            |bottom|         +------+ +------+
//                            +------+
//
// Stacked or turned like a book, the screens start in DS order. A swap trades equal screens or changes which is large.
//
// Each DS line is drawn when both screens' pixels are in. Unturned screens go to memory in bursts of 32 pixels.
// Turned ones make a column of every line, so each pair of pixels is a write of its own.
// Three pictures take turns, so the scaler always finds a finished one. One that was last drawn with another
// arrangement is first cleared, instead of drawing one frame.
module nds_layout (
	input  logic        clk,
	input  logic        on,
	input  logic        hold,       // wait for the output to go black before starting another picture
	input  logic        one,        // one screen
	input  logic        stacked,    // two: stacked, else side by side
	input  logic        sizes,      // two: a large and a small one
	input  logic        reverse,    // with two sizes: put the large one on the other side
	input  logic        lower,      // the lower screen is the primary one: shown, left, or large
	input  logic [ 1:0] turn,       // 1 left, 2 right
	input  logic [ 6:0] gap,        // pixels between the screens, even
	// the DS's pixels
	input  logic        px_valid,
	input  logic        px_eng,
	input  logic [ 7:0] px_line,
	input  logic [ 7:0] px_x,
	input  logic [17:0] px_rgb,     // {B, G, R}
	input  logic        disp_swap,
	// cursor on the lower screen
	input  logic        cur_on,
	input  logic        cur_down,
	input  logic [ 7:0] cur_x,
	input  logic [ 7:0] cur_y,
	// DDR3: 8 bytes, or 16 times 8 bytes in a row
	output logic        wr_req,
	output logic        wr_burst,
	output logic [28:0] wr_addr,    // in 64-bit words
	output logic [63:0] wr_data,
	input  logic        wr_next,    // 8 bytes are taken
	// the finished picture
	output logic        fb_ready,
	output logic        fb_sizes,
	output logic [31:0] fb_base,
	output logic [11:0] fb_w,
	output logic [11:0] fb_h,
	output logic [13:0] fb_stride
);
	localparam logic [8:0] BASE = 9'(32'h2080_0000 >> 23);  // three pictures of 2 MiB

	// ---------------------------------------------------------------- four lines of both screens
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
	logic [1:0] in;  // the engines whose line is complete
	logic       want, taken;  // line y waits to be drawn
	logic [7:0] y;
	always_ff @(posedge clk) begin
		if (taken) want <= 1'b0;
		if (px_valid && px_x == 8'd255) begin
			if ((in | (2'd1 << px_eng)) == 2'b11) begin
				in   <= 2'd0;
				want <= px_line < 8'd192;
				y    <= px_line;
			end else in <= in | (2'd1 << px_eng);
		end
		if (!on) want <= 1'b0;
	end

	// ---------------------------------------------------------------- the arrangement
	typedef struct packed {
		logic       one;
		logic       stacked;
		logic       sizes;
		logic       reverse;
		logic       lower;
		logic [1:0] turn;
		logic [6:0] gap;
	} set_t;
	set_t        now, set;  // the settings; those of the picture being drawn
	assign now = '{one, stacked && !one, sizes && !one, reverse && sizes && !one, lower, turn, one ? 7'd0 : gap};
	// where a screen's corner is, and the picture's size
	logic        second;  // the lower screen is the second one (right, or below)
	logic        big1, big2;  // the first and the second screen are large
	logic [ 9:0] w0, h0, w1, h1, w2, h2;
	logic [ 9:0] x_1, y_1, x_2, y_2, pic_w, pic_h;
	logic        turned;
	always_ff @(posedge clk) begin
		turned <= set.turn != 2'd0;
		if (set.one || (!set.stacked && set.turn == 2'd0)) second <= !set.lower ^ set.reverse;
		else second <= (set.stacked || set.turn[0]) ^ (set.sizes ? set.reverse : set.lower);
		w0     <= turned ? 10'd192 : 10'd256;
		h0     <= turned ? 10'd256 : 10'd192;
		big1   <= set.sizes && set.lower != second;
		big2   <= set.sizes && set.lower == second;
		{w1, h1} <= big1 ? {w0[8:0], 1'b0, h0[8:0], 1'b0} : {w0, h0};
		{w2, h2} <= set.one ? 20'd0 : big2 ? {w0[8:0], 1'b0, h0[8:0], 1'b0} : {w0, h0};
		pic_w  <= set.stacked ? (big2 ? w2 : w1) : w1 + w2 + {3'd0, set.gap};
		pic_h  <= set.stacked ? h1 + h2 + {3'd0, set.gap} : big2 ? h2 : h1;
		x_1    <= set.stacked ? (pic_w - w1) >> 1 : 10'd0;
		y_1    <= set.stacked ? 10'd0 : (pic_h - h1) >> 1;
		x_2    <= set.stacked ? (pic_w - w2) >> 1 : w1 + {3'd0, set.gap};
		y_2    <= set.stacked ? h1 + {3'd0, set.gap} : (pic_h - h2) >> 1;
	end

	// ---------------------------------------------------------------- drawing
	typedef enum logic [1:0] {
		S_WAIT,
		S_NEW,    // a new picture: the arrangement above settles
		S_CLEAR,
		S_LINE
	} state_t;
	state_t      s;
	logic [ 1:0] pic;
	// Swapping screens needs no clear unless it moves the large one. The gap is even.
	wire  [10:0] shape = {set.one, set.stacked, turned, set.sizes, big2, set.gap[6:1]};
	logic [10:0] last[3];  // the arrangement each picture was drawn with
	logic [ 2:0] clean = 3'd0;  // ... and that it was
	logic        going;  // this picture has its first line
	logic [ 3:0] settle;
	logic [17:0] c;  // clearing: 8 bytes
	logic        scr;  // which screen
	logic        rep;  // a large screen's second line
	logic [ 7:0] n;  // step along the line
	logic        h;  // second read of a pair of pixels
	logic [ 7:0] ly;
	logic [ 5:0] f_wp, f_rp;
	wire  [ 5:0] f_n = f_wp - f_rp;
	wire         room = f_n < 6'd26;

	wire         big = scr == second ? big2 : big1;
	wire  [ 9:0] ox = scr == second ? x_2 : x_1, oy = scr == second ? y_2 : y_1;
	wire         left = set.turn[0];
	wire         pair = !big;  // two different pixels make 8 bytes
	wire         n_end = &n[6:0] && (n[7] || (!turned && !big));
	// turned small screens draw two lines at once
	wire         skip = (set.one && scr != set.lower) || (turned && !big && !ly[0]);
	wire  [ 7:0] across = left ? ly : 8'd191 - ly, down = left ? ~n : n;
	wire  [ 9:0] row = oy + (turned ? (big ? {1'b0, down, rep} : {2'd0, down}) : big ? {1'b0, ly, rep} : {2'd0, ly});
	wire  [ 8:0] col = ox[9:1] + (turned ? (big ? {1'b0, across} : {2'd0, across[7:1]}) : {1'b0, n});
	assign rd_a = {scr, turned && !big ? {ly[1], h ^ !left} : ly[1:0], !turned && !big ? {n[6:0], h} : n};
	// a line in memory is 2048 bytes when the screens are stacked, else 4096
	wire  [17:0] at = set.stacked ? {row, col[7:0]} : {row[8:0], col};

	typedef struct packed {
		logic        v;
		logic        first;  // of a pair
		logic        pair;
		logic        burst;
		logic        black;
		logic [17:0] at;
	} step_t;
	step_t       p;
	logic        p_cur;
	logic [ 8:0] dx, dy;  // from the cursor's upper left corner
	logic [ 7:0] rd_y;
	assign rd_y = turned && !big ? {ly[7:1], rd_a[8]} : ly;
	always_ff @(posedge clk) begin
		taken <= 1'b0;
		p     <= '0;
		p_cur <= cur_on && scr;
		dx    <= {1'b0, rd_a[7:0]} - {1'b0, cur_x} + 9'd4;
		dy    <= {1'b0, rd_y} - {1'b0, cur_y} + 9'd4;
		case (s)
			S_WAIT:
			if (want && !taken) begin
				taken <= 1'b1;
				ly    <= y;
				{scr, rep, n, h} <= '0;
				if (y == 8'd0 && !hold) begin
					set    <= now;
					settle <= 4'd0;
					s      <= S_NEW;
				end else if (going) s <= S_LINE;
			end
			S_NEW: begin
				settle <= settle + 4'd1;
				c      <= 18'd0;
				if (&settle && f_n == 6'd0) begin
					going <= clean[pic] && last[pic] == shape;
					s     <= clean[pic] && last[pic] == shape ? S_LINE : S_CLEAR;
				end
			end
			S_CLEAR:
			if (room) begin
				p <= {1'b1, 1'b0, 1'b0, 1'b1, 1'b1, c};
				c <= c + 18'd1;
				if (&c) begin
					clean[pic] <= 1'b1;
					last[pic]  <= shape;
					s          <= S_WAIT;
				end
			end
			S_LINE:
			if (skip || room) begin
				p <= {!skip, pair && !h, pair, !turned, 1'b0, at};
				if (!skip) h <= pair && !h;
				if (skip || !pair || h) begin
					n <= n + 8'd1;
					if (skip || n_end) begin
						n   <= 8'd0;
						rep <= big && !rep && !skip;
						if (skip || !big || rep) begin
							scr <= 1'b1;
							if (scr) begin
								s <= S_WAIT;
								if (ly == 8'd191) begin
									going     <= 1'b0;
									fb_ready  <= 1'b1;
									fb_sizes  <= set.sizes;
									fb_base   <= {BASE, pic, 21'd0};
									fb_w      <= {2'd0, pic_w};
									fb_h      <= {2'd0, pic_h};
									fb_stride <= set.stacked ? 14'd2048 : 14'd4096;
									pic       <= pic == 2'd2 ? 2'd0 : pic + 2'd1;
								end
							end
						end
					end
				end
			end
		endcase
		if (hold) begin
			going    <= 1'b0;
			fb_ready <= 1'b0;
		end
		if (!on) begin
			s        <= S_WAIT;
			pic      <= 2'd0;
			clean    <= 3'd0;
			going    <= 1'b0;
			fb_ready <= 1'b0;
			fb_sizes <= 1'b0;
			fb_w     <= 12'd512;
			fb_h     <= 12'd384;
		end
	end

	// ---------------------------------------------------------------- pixels to 8 bytes
	wire         on_cur = p_cur && ((dx == 9'd4 && dy < 9'd9) || (dy == 9'd4 && dx < 9'd9) ||
		(cur_down && dx > 9'd1 && dx < 9'd7 && dy > 9'd1 && dy < 9'd7)) && (cur_down || dx != 9'd4 || dy != 9'd4);
	wire  [23:0] rgb = p.black ? 24'd0 :
		{rd_q[17:12], rd_q[17:16], rd_q[11:6], rd_q[11:10], rd_q[5:0], rd_q[5:4]} ^ {24{on_cur}};
	logic [23:0] first;
	logic        f_we;
	logic [83:0] f_d, f_q;
	always_ff @(posedge clk) begin
		if (p.v && p.first) first <= rgb;
		f_we <= p.v && !p.first;
		f_d  <= {p.burst, 1'b0, p.at, 8'd0, rgb, 8'd0, p.pair ? first : rgb};
		if (f_we) f_wp <= f_wp + 6'd1;
		if (wr_next) f_rp <= f_rp + 6'd1;
		if (!on) {f_wp, f_rp} <= 12'd0;
	end
	gpu3d_lram #(
		.W (84),
		.AW(5)
	) u_out (
		.clk,
		.we   (f_we),
		.waddr(f_wp[4:0]),
		.wdata(f_d),
		.raddr(f_rp[4:0]),
		.rdata(f_q)
	);
	assign wr_req   = f_n >= 6'd16 || (f_n != 6'd0 && !wr_burst);
	assign wr_burst = f_q[83];
	assign wr_data  = f_q[63:0];
	// (whatever the state of this unit, it cannot write outside its 8 MiB: not over Linux's memory)
	logic [ 1:0] q_pic;  // the picture the queue belongs to
	assign wr_addr  = {BASE, q_pic, f_q[81:64]};
	always_ff @(posedge clk) if (s == S_NEW && &settle && f_n == 6'd0) q_pic <= pic;
endmodule
