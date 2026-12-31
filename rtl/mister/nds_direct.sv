// Direct Video for an external scaler. Two lines of 2,130 clocks in the time of one DS line.
// Stay at 31 kHz in every layout. Two screens and the full 96-pixel gap fit in 480 lines.
module nds_direct (
	input  logic        clk,
	input  logic        rst,
	input  logic        on,
	input  logic        ready,
	input  logic [31:0] fb_base,
	input  logic [11:0] fb_w,
	input  logic [11:0] fb_h,
	input  logic [13:0] fb_stride,
	// eight pixels at a time from a finished picture
	output logic        dv_req,
	output logic [28:0] dv_addr,
	input  logic        dv_ack,
	input  logic        dv_valid,
	input  logic [31:0] dv_data,
	// the native picture uses the same memory
	input  logic        line_we,
	input  logic [10:0] line_wa,
	input  logic [17:0] line_wd,
	input  logic [10:0] line_ra,
	output logic [17:0] line_rd,
	output logic        ce_pixel,
	output logic [ 7:0] r, g, b,
	output logic        hs, vs, hb, vb
);
	// Line 480 starts with nds_video's line 201, when the controls change the view.
	// The OSD needs at least a quarter of the line active. Give narrow pictures
	// six clocks per pixel instead of two. Both divide the line exactly.
	logic        narrow = 1'b0;
	logic [ 2:0] phase = 3'd1;
	logic [10:0] x = 11'd0;
	logic [ 9:0] y = 10'd78;
	wire         pixel = phase == 3'd0;
	wire         last = x == (narrow ? 11'd354 : 11'd1064);
	always_ff @(posedge clk) begin
		phase <= phase - 3'd1;
		if (pixel) begin
			phase <= narrow ? 3'd5 : 3'd1;
			x <= x + 11'd1;
			if (last) begin
				x <= 11'd0;
				y <= y == 10'd525 ? 10'd0 : y + 10'd1;
			end
		end
	end

	// Hold the page for a frame. Only a tall picture needs reducing, by two both ways.
	logic        show, half = 1'b0, wide;
	logic [10:0] page;
	logic [ 9:0] width = 10'd864, height = 10'd480, left, top;
	always_ff @(posedge clk) begin
		if (pixel && last && y == 10'd499) begin
			show <= on && ready;
			if (on && ready) begin
				narrow <= (fb_w <= (fb_h > 12'd480 ? 12'd512 : 12'd256));
				half   <= fb_h > 12'd480;
				wide   <= fb_stride[12];
				page   <= fb_base[31:21];
				width  <= fb_w[9:0];
				height <= fb_h[9:0];
			end
		end
		left <= (narrow ? 10'd144 : 10'd432) - (half ? width >> 2 : width >> 1);
		top  <= 10'd240 - (half ? height >> 2 : height >> 1);
		if (rst || !on) show <= 1'b0;
	end

	// Read the next line into the other half of the RAM. If DDR3 was too busy, leave
	// that line black and let the outstanding reads finish before asking for another.
	wire  [ 9:0] next_y = y == 10'd525 ? 10'd0 : y + 10'd1;
	wire  [ 9:0] row = next_y - top;
	logic        fetch, good;
	logic [ 9:0] sy, got;
	logic [ 6:0] sent;
	assign dv_addr = {page, wide ? {sy[8:0], sent, 2'd0} : {sy, sent[5:0], 2'd0}};
	assign dv_req  = fetch && sent != width[9:3];
	always_ff @(posedge clk) begin
		if (dv_ack) sent <= sent + 7'd1;
		if (dv_valid) got <= got + 10'd1;
		if (pixel && x == 11'd0 && show && row < (half ? height >> 1 : height) && got == {sent, 3'd0}) begin
			fetch <= 1'b1;
			sy    <= half ? row << 1 : row;
			sent  <= 7'd0;
			got   <= 10'd0;
		end
		if (pixel && last) begin
			good  <= fetch && got == width;
			fetch <= 1'b0;
		end
		if (!on) {fetch, good} <= '0;
		if (rst) {fetch, good, sent, got} <= '0;
	end

	wire  [ 9:0] col = x[9:0] - left;
	wire  [ 9:0] sx = half ? col << 1 : col;
	wire  [17:0] rgb = {dv_data[23:18], dv_data[15:10], dv_data[7:2]};
	gpu3d_ram #(
		.W (18),
		.AW(11)
	) u_lines (
		.clk,
		.we   (on ? fetch && dv_valid : line_we),
		.waddr(on ? {!y[0], got} : line_wa),
		.wdata(on ? rgb : line_wd),
		.raddr(on ? {y[0], sx} : line_ra),
		.rdata(line_rd)
	);

	// Keep sync in the same place and report just the picture to the scaler.
	wire picture = !x[10] && col < (half ? width >> 1 : width);
	always_ff @(posedge clk) begin
		ce_pixel <= pixel;
		if (pixel) begin
			hs <= narrow ? x >= 11'd294 && x < 11'd320 : x >= 11'd882 && x < 11'd960;
			vs <= y >= 10'd490 && y < 10'd496;
			hb <= !picture;
			vb <= y < top || y >= 10'd480 - top;
			{r, g, b} <= '0;
			if (good && picture) begin
				r <= {line_rd[5:0], line_rd[5:4]};
				g <= {line_rd[11:6], line_rd[11:10]};
				b <= {line_rd[17:12], line_rd[17:16]};
			end
		end
	end
endmodule
