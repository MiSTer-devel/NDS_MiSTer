// What a DSi's game finds at 0x04004000-0x040041FF: the switches of the DSi's own parts, the banks of its extra
// work RAM and four DMA channels (NDMA). Switches and banks only keep what is written; the boot program sets
// their first values.
// The channels run in sys_dma as those of the ARM7, whose program for these games has no use for DMA. Setting a
// channel's enable bit writes it there in the DS's form, over nds_sys's register port (s_*):
//
//   req   NDMAxCNT is written
//   1-3   SAD, DAD and count come from the RAM, each goes to nds_sys a clock later
//   5     ack; the CNT write's address and data stand until then, as sys_dma needs them
//
// Of the start modes there are "now" and "3D command FIFO under half full". All blocks of a transfer run as one, of
// at most 2^21 words.
module nds_dsi (
	input  logic        clk,
	input  logic        rst,
	input  logic        boot,    // the boot program runs: it may write all
	input  logic        req,     // one clock; the rest stands until the clock after ack
	input  logic        we,
	input  logic [ 3:0] be,
	input  logic [ 8:2] addr,
	input  logic [31:0] wdata,
	output logic        ack,
	output logic [31:0] rdata,   // in the clock after ack, else 0
	output logic        s_on,    // the port is this block's
	output logic        s_req,
	output logic [11:2] s_addr,
	output logic [31:0] s_wdata,
	input  logic [ 3:0] en       // the channels run
);
	// a channel's words: SAD, DAD, TCNT, WCNT, BCNT, FDATA, CNT
	localparam logic [6:0] NDMA = 7'h41;
	logic [1:0] ch;
	logic       cnt;
	always_comb begin
		ch  = 2'd0;
		cnt = 1'b0;
		for (int c = 0; c < 4; c++) if (addr == NDMA + 7'(7 * c) + 7'd6) begin
			ch  = 2'(c);
			cnt = 1'b1;
		end
	end
	wire fixed = addr == 7'h00 || (addr >= 7'h15 && addr <= 7'h18);
	wire start = req && we && cnt && be == 4'hF;
	wire now = wdata[28];
	wire fill = wdata[14:13] == 2'd3;

	logic [ 2:0] s;  // clocks since the request
	logic [ 6:0] ra;
	logic [31:0] q;
	always_comb begin
		ra = addr;
		if (start) ra = addr - 7'd6;
		else if (s == 3'd1) ra = addr - 7'd5;
		else if (s == 3'd2) ra = addr - (now ? 7'd3 : 7'd4);
	end
	nds_sdp_ram #(
		.AW(7)
	) u_ram (
		.clk,
		.we   (req && we && (!fixed || boot) ? be : 4'd0),
		.waddr(addr),
		.wdata({addr == 7'h02 ? 13'h1060 : wdata[31:19], wdata[18:0]}),  // (SCFG_EXT: bits 0-18 can change)
		.raddr(ra),
		.rdata(q)
	);

	assign s_on = s >= 3'd2;
	always_ff @(posedge clk) begin
		s     <= start ? 3'd1 : s != 3'd0 && s != 3'd5 ? s + 3'd1 : 3'd0;
		ack   <= req && !start || s == 3'd4;
		rdata <= !ack || we ? 32'd0 : {cnt ? en[ch] : q[31], q[30:0]};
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
				s_wdata <= {wdata[31:30], now ? 3'd0 : wdata[27:24] == 4'hA ? 3'd7 : 3'd6, 2'b10,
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
endmodule
