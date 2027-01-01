// What a DSi's game finds at 0x04004000-0x0400433F: the switches of the DSi's own parts, the banks of its extra
// work RAM, four DMA channels (NDMA), a camera that sees only black and a stand-in for the DSP (nds_dsp_stub). Switches
// and banks only keep what is written; the boot program sets their first values.
// The channels run in sys_dma as those of the ARM7, whose program for these games has no use for DMA. Setting a
// channel's enable bit writes it there in the DS's form, over nds_sys's register port (s_*):
//
//   req   NDMAxCNT is written
//   1-3   SAD, DAD and count come from the RAM, each goes to nds_sys a clock later
//   5     ack; the CNT write's address and data stand until then, as sys_dma needs them
//
// Of the start modes there are "now", "3D command FIFO under half full" and "camera". All blocks of a transfer run as
// one, of at most 2^21 words.
//
// The camera takes a picture every 2^22 clocks, 63 ms. Games fetch each with one DMA start, and some start the next
// as soon as one is done, so there is no more data until the next picture:
//
//   cam_t      0          2^20                                2^22
//   cam_irq    |                                              |
//   cam_go     ___________|_|_|_|_|_|_|__(DMA done)___________
//
// It is spread over the time, as a real camera's: a game must be able to work meanwhile.
module nds_dsi (
	input  logic        clk,
	input  logic        rst,
	input  logic        boot,    // the boot program runs: it may write all
	input  logic        req,     // one clock; the rest stands until the clock after ack
	input  logic        we,
	input  logic [ 3:0] be,
	input  logic [ 9:2] addr,
	input  logic [31:0] wdata,
	output logic        ack,
	output logic [31:0] rdata,   // in the clock after ack, else 0
	output logic        s_on,    // the port is this block's
	output logic        s_req,
	output logic [11:2] s_addr,
	output logic [31:0] s_wdata,
	input  logic [ 3:0] en,      // the channels run
	output logic        cam_go,  // the DMA may fetch 16 words from the camera
	output logic        cam_irq,
	output logic        dsp_irq
);
	// a channel's words: SAD, DAD, TCNT, WCNT, BCNT, FDATA, CNT
	localparam logic [6:0] NDMA = 7'h41;
	// the camera's registers are the RAM's last eight words: module and camera control, data, -, -, trimming
	localparam logic [6:0] CAM = 7'h78;
	wire [6:0] a = addr[9] ? {CAM[6:3], addr[4:2]} : addr[8:2];
	wire       dsp = addr[9:8] == 2'b11;
	logic [1:0] ch;
	logic       cnt;
	always_comb begin
		ch  = 2'd0;
		cnt = 1'b0;
		for (int c = 0; c < 4; c++) if (a == NDMA + 7'(7 * c) + 7'd6) begin
			ch  = 2'(c);
			cnt = 1'b1;
		end
	end
	wire fixed = a == 7'h00 || (a >= 7'h15 && a <= 7'h18) || a == CAM + 7'd1;  // (data: black in both formats)
	wire start = req && we && cnt && be == 4'hF;
	wire now = wdata[28];
	wire fill = wdata[14:13] == 2'd3;
	wire [2:0] mode = now ? 3'd0 : wdata[27:24] == 4'hA ? 3'd7 : wdata[27:24] == 4'hB ? 3'd5 : 3'd6;  // for sys_dma

	logic [ 2:0] s;  // clocks since the request
	logic [ 6:0] ra;
	logic [31:0] q;
	always_comb begin
		ra = a;
		if (start) ra = a - 7'd6;
		else if (s == 3'd1) ra = a - 7'd5;
		else if (s == 3'd2) ra = a - (now ? 7'd3 : 7'd4);
	end
	logic [31:0] w;
	always_comb begin
		w = wdata;
		if (a == 7'h02) w[31:19] = 13'h1060;  // SCFG_EXT: bits 0-18 can change
		if (a == CAM) {w[21:20], w[7]} = 3'b001;  // no error, nothing to flush; the module is there
	end
	nds_sdp_ram #(
		.AW(7)
	) u_ram (
		.clk,
		.we   (req && we && !dsp && (!fixed || boot) ? be : 4'd0),
		.waddr(a),
		.wdata(w),
		.raddr(ra),
		.rdata(q)
	);

	logic [15:0] dsp_q;
	nds_dsp_stub u_dsp (
		.clk,
		.rst,
		.req  (req && dsp && (!we || &be[1:0])),
		.we,
		.addr (addr[5:2]),
		.wdata(wdata[15:0]),
		.rdata(dsp_q),
		.irq  (dsp_irq)
	);

	assign s_on = s >= 3'd2;
	always_ff @(posedge clk) begin
		s     <= start ? 3'd1 : s != 3'd0 && s != 3'd5 ? s + 3'd1 : 3'd0;
		ack   <= req && !start || s == 3'd4;
		rdata <= !ack || we ? 32'd0 : dsp ? {16'd0, dsp_q} : {cnt ? en[ch] : q[31], q[30:0]};
		s_req <= s >= 3'd1 && s <= 3'd3;
		case (s)
			3'd1: begin
				s_addr  <= 10'h02C + 10'(3 * ch);
				s_wdata <= fill ? {23'h020020, NDMA + 7'(7 * ch) + 7'd5, 2'b00} : q;
			end
			3'd2: begin
				s_addr  <= s_addr + 10'd1;
				s_wdata <= q;
			end
			3'd3: begin
				s_addr  <= s_addr + 10'd1;
				s_wdata <= {wdata[31:30], mode, 2'b10,
							fill ? 2'd2 : wdata[14:13], wdata[11:10], q[27:21] != 7'd0 ? 21'd0 : q[20:0]};  // (0: all of them)
			end
			default: ;
		endcase
		if (rst) begin
			s     <= 3'd0;
			ack   <= 1'b0;
			s_req <= 1'b0;
		end
	end

	logic [21:0] cam_t;
	logic        cam_on, cam_ie;  // the camera control's transfer and interrupt enable
	logic        cam_send;
	logic [ 1:0] cam_ch;          // the channel that fetches the pictures
	logic        cam_en;
	logic        cam_vga;         // a picture of more than 49,152 words: four times as fast, to be done in time
	always_ff @(posedge clk) begin
		cam_t   <= cam_t + 22'd1;
		cam_irq <= cam_t == 22'd0 && cam_ie;
		cam_go  <= cam_t[7:0] == 8'd0 && (cam_vga || cam_t[9:8] == 2'd0) && cam_send;
		if (s == 3'd3 && mode == 3'd5) cam_vga <= q[27:16] != 12'd0 || &q[15:14];
		cam_en  <= en[cam_ch];
		if (cam_t[19:0] == 20'd0 && cam_t[21:20] <= 2'd1) cam_send <= cam_t[20] && cam_on;
		else if (cam_en && !en[cam_ch]) cam_send <= 1'b0;
		if (req && we && !dsp && a == CAM && be[3]) {cam_on, cam_ie} <= {wdata[31], wdata[27]};
		if (start && wdata[31] && mode == 3'd5) cam_ch <= ch;
		if (rst) begin
			cam_t    <= 22'd0;
			cam_on   <= 1'b0;
			cam_ie   <= 1'b0;
			cam_send <= 1'b0;
			cam_ch   <= 2'd0;
		end
	end
endmodule
