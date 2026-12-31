// The picture's size on HDMI in whole multiples of the DS's pixels. The framework's own integer scaling counts
// the 512 pixels of our lines, which in toggle mode are 256 pixels sent twice.
module nds_scale (
	input  logic        clk,
	input  logic        frame,    // start again: once per frame
	input  logic [ 9:0] one_w,    // the picture in the DS's pixels (the large screen's)
	input  logic [ 9:0] one_h,
	input  logic [11:0] hdmi_w,
	input  logic [11:0] hdmi_h,
	output logic [11:0] w,        // 0 while the display is smaller than the picture
	output logic [11:0] h
);
	// Keep the size of this picture until both multiples are ready.
	logic        finding;
	logic [ 9:0] dx, dy;
	logic [11:0] sum_w, sum_h;
	wire  [12:0] next_w = {1'b0, sum_w} + {3'd0, dx};
	wire  [12:0] next_h = {1'b0, sum_h} + {3'd0, dy};
	always_ff @(posedge clk)
		if (frame) begin
			finding <= 1'b1;
			dx      <= one_w;
			dy      <= one_h;
			sum_w   <= 12'd0;
			sum_h   <= 12'd0;
		end else if (finding) begin
			if (next_w <= {1'b0, hdmi_w} && next_h <= {1'b0, hdmi_h}) begin
				sum_w <= next_w[11:0];
				sum_h <= next_h[11:0];
			end else begin
				finding <= 1'b0;
				w       <= sum_w;
				h       <= sum_h;
			end
		end
endmodule
