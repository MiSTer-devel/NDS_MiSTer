// The DS's sound for MiSTer's audio output, with 8 samples for each of the DS's.
//
// The framework takes 48,000 or 96,000 samples a second out of what it is given. From the DS's 32,728 held samples
// it gets false tones: 10 kHz also sounds as 5.3 kHz. This filter fills in the samples between, so what is above the
// DS's own tones is gone before. The high tones fall a little, as held samples do on a DS.
//
// `step` comes every 2,048 clocks. The sound engine is done some hundred clocks after it, sooner or later as its work
// goes, so a sample counts from the next step on. Each of the 8 new samples is a sum over the last 32:
//
//   step   |  0        256       512            1792     | step
//          |  sum 0    sum 1     sum 2   ...    sum 7    |          64 clocks each, 32 left then 32 right
//
// From one of them to the next the output goes in 16 even steps: the framework looks only every 142 ns, and coarse
// steps would beat with that. It also wants each value to stand for three of its clocks, so 16 clocks are short enough.
module nds_audio (
	input  logic        clk,
	input  logic        rst,   // for 32 clocks or more
	input  logic        step,
	input  logic [15:0] in_l,
	input  logic [15:0] in_r,
	output logic [15:0] out_l,
	output logic [15:0] out_r
);
	// The first half of the filter's 256 steps, the second is its mirror image; 65536 is 1
	localparam logic signed [17:0] H[0:127] = '{
		     0,      1,      2,      4,      5,      7,      8,      9,
		     9,      7,      4,      0,     -6,    -12,    -18,    -23,
		   -25,    -24,    -19,    -10,      2,     17,     32,     45,
		    53,     55,     49,     34,     11,    -17,    -47,    -76,
		   -96,   -106,   -100,    -78,    -41,      8,     63,    116,
		   159,    182,    181,    152,     95,     16,    -75,   -166,
		  -243,   -292,   -302,   -266,   -185,    -67,     76,    223,
		   353,    442,    474,    435,    326,    155,    -58,   -284,
		  -490,   -642,   -710,   -677,   -535,   -297,      9,    345,
		   660,    903,   1032,   1013,    838,    516,     86,   -399,
		  -867,  -1245,  -1466,  -1483,  -1272,   -845,   -249,    441,
		  1127,   1702,   2069,   2149,   1905,   1342,    516,   -469,
		 -1478,  -2356,  -2955,  -3153,  -2877,  -2121,   -950,    499,
		  2034,   3424,   4435,   4861,   4559,   3478,   1679,   -662,
		 -3259,  -5743,  -7693,  -8690,  -8361,  -6434,  -2772,   2590,
		  9442,  17403,  25952,  34473,  42308,  48837,  53525,  55968
	};
	logic        [10:0] t;  // clocks since the step; it stays at the end when the DS sleeps
	logic        [ 4:0] wp;  // the newest sample
	wire         [ 4:0] tap = t[4:0];
	wire         [ 7:0] n = {tap, t[10:8]};
	logic        [31:0] pair;
	logic               go, go_1, first, first_1, last, last_1, last_2, ch, ch_1, ch_2;
	logic signed [17:0] h;
	logic signed [15:0] x;
	logic signed [33:0] p;
	logic signed [32:0] sum;  // at most 120804 in absolute weights per phase, times 32768 and rounded
	logic signed [15:0] next[0:1], to[0:1], from[0:1];
	logic signed [19:0] at[0:1];  // on the way from `from` to `to`, in sixteenths
	wire                move = &t[3:0] && (step || !(&t));

	gpu3d_lram #(
		.W (32),
		.AW(5)
	) u_last (
		.clk,
		.we   (rst || step),
		.waddr(wp + 5'd1),
		.wdata(rst ? 32'd0 : {in_r, in_l}),
		.raddr(wp - tap),
		.rdata(pair)
	);

	always_ff @(posedge clk) begin
		if (rst || step) wp <= wp + 5'd1;
		if (rst) t <= '1;
		else if (step) t <= '0;
		else if (!(&t)) t <= t + 11'd1;

		{go, first, last, ch} <= {t[7:6] == 2'd0, tap == 5'd0, tap == 5'd31, t[5]};
		h                     <= H[n[7] ? ~n[6:0] : n[6:0]];
		x                     <= t[5] ? pair[31:16] : pair[15:0];

		{go_1, first_1, last_1, ch_1} <= {go, first, last && go, ch};
		p                             <= x * h;

		{last_2, ch_2} <= {last_1, ch_1};
		if (go_1) sum <= (first_1 ? 33'sd32768 : sum) + 33'(p);

		if (last_2) next[ch_2] <= clamp(sum);
		for (int c = 0; c < 2; c++) begin
			if (move) at[c] <= at[c] + 20'(to[c]) - 20'(from[c]);
			if (move && &t[7:4]) {from[c], to[c]} <= {to[c], next[c]};
			if (rst) {at[c], from[c], to[c], next[c]} <= '0;
		end
	end
	assign {out_l, out_r} = {at[0][19:4], at[1][19:4]};

	function automatic logic [15:0] clamp(input logic signed [32:0] s);
		clamp = s[32] == s[31] ? s[31:16] : {s[32], {15{!s[32]}}};
	endfunction
endmodule
