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
	logic [12:0] sum_w, sum_h;
	always_ff @(posedge clk)
		if (frame) begin
			w     <= sum_w[11:0] - {2'd0, one_w};
			h     <= sum_h[11:0] - {2'd0, one_h};
			sum_w <= {3'd0, one_w};
			sum_h <= {3'd0, one_h};
		end else if (sum_w <= {1'b0, hdmi_w} && sum_h <= {1'b0, hdmi_h}) begin
			sum_w <= sum_w + {3'd0, one_w};
			sum_h <= sum_h + {3'd0, one_h};
		end
endmodule
