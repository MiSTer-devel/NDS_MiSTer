// The save of a game card with NAND flash: game and save share one 128 MiB chip, and both go over the ROM bus.
//
//   0        base            79E0000    7A00000
//   | game   | save          | chip ID  | reserved, reads FFh
//
// The card starts on the game's side. In data mode it takes these commands beside the usual ones:
//   B2 aaaaaaaa  go to the save's side: the 128 KiB block that B7 and 81 reach from now on
//   8B           back to the game's side
//   85, 87       write enable, write disable
//   81 aaaaaaaa  512 bytes into the write buffer; a page takes four, all with the page's address
//   82           write the buffer to its page
//   84           empty the buffer
//   94           ID of the flash
//   D6           status: bit 5 ready, bit 4 write enable
// The last 128 KiB before the reserved area can only be read: FFh and, in the last page, the chip's own number.
// Games compare it with the ID. A command 82 ends when the page is in memory, so the status is always ready.
module nds_nand (
	input  logic         clk,
	input  logic         rst,
	input  logic [ 26:17] base,    // where the save starts; 0: no NAND in this card
	// A command in data mode: its transfer starts
	input  logic         start,
	input  logic [  7:0] op,
	input  logic [ 28:0] addr,
	output logic [  1:0] kind,     // with start: 0 not from here, 1 data from save memory, 2 from rdata, 3 takes data
	input  logic [ 16:2] raddr,    // word being read
	output logic [ 31:0] rdata,    // a clock after it
	input  logic         we,       // a word of command 81
	input  logic [ 31:0] wdata,
	output logic         busy,     // the last command has not ended
	output logic         save_side,
	// Save memory, at the low 24 bits of the card's address: a word is held until ack
	output logic         m_req,
	output logic [ 23:2] m_addr,
	output logic [ 31:0] m_wdata,
	input  logic         m_ack
);
	localparam logic [28:17] LAST = 12'h3CF;  // the block with the chip's number

	typedef enum logic [1:0] {
		D_FF,
		D_STATUS,
		D_ID,
		D_LAST
	} data_t;
	data_t        src, src_n;
	wire  [28:17] block = addr[28:17];
	logic [28:17] window;
	wire          in_block = save_side && block == window;
	logic         wen;    // write enable
	logic [ 9:0]  n;      // words in the buffer; while it is written, the word at work
	logic [ 9:0]  n_end;
	logic [23:11] page;
	logic         page_ok;
	logic         word_ok;  // the buffer's output is word n

	always_comb begin
		kind  = 2'd0;
		src_n = D_FF;
		if (base != '0)
			case (op)
				8'h81: kind = 2'd3;
				8'h94: {kind, src_n} = {2'd2, D_ID};
				8'hD6: {kind, src_n} = {2'd2, D_STATUS};
				8'hB7:
				if (in_block && block < LAST) kind = 2'd1;
				else if (save_side || block >= {2'd0, base}) {kind, src_n} = {2'd2, in_block && block == LAST ? D_LAST : D_FF};
				default: ;
			endcase
	end

	gpu3d_lram #(
		.W (32),
		.AW(9),
		.SY(1'b1)
	) u_page (
		.clk,
		.we   (we && !n[9]),
		.waddr(n[8:0]),
		.wdata,
		.raddr(n[8:0]),
		.rdata(m_wdata)
	);
	assign m_addr = {page, n[8:0]};

	always_ff @(posedge clk) begin
		if (we && !n[9]) n <= n + 10'd1;
		if (start && base != '0) begin
			src <= src_n;
			case (op)
				8'h81:
				if (n == 10'd0) begin
					page    <= addr[23:11];
					page_ok <= wen && in_block && block < LAST;
				end
				8'h82: begin
					wen   <= 1'b0;
					n     <= 10'd0;
					n_end <= n;
					busy  <= page_ok && n != 10'd0;
				end
				8'h84: n <= 10'd0;
				8'h85: wen <= save_side;
				8'h87: wen <= 1'b0;
				8'h8B: save_side <= 1'b0;
				8'hB2: if (block >= {2'd0, base}) {save_side, window} <= {1'b1, block};
				default: ;
			endcase
		end
		word_ok <= busy && !m_req;
		if (busy && word_ok) m_req <= 1'b1;
		if (m_req && m_ack) begin
			m_req   <= 1'b0;
			word_ok <= 1'b0;
			n       <= n + 10'd1;
			if (n + 10'd1 == n_end) begin
				busy <= 1'b0;
				n    <= 10'd0;
			end
		end
		if (rst) begin
			save_side <= 1'b0;
			wen       <= 1'b0;
			busy      <= 1'b0;
			m_req     <= 1'b0;
			n         <= 10'd0;
		end
	end

	// ---- what the chip says about itself; the number is one real card's
	function automatic logic [31:0] about(input logic last, input logic [5:2] a);
		case ({last, a})
			5'h00: about = 32'h9500_F1EC;
			5'h01: about = 32'h0000_0040;
			5'h06, 5'h10: about = 32'h5A3B_00EC;
			5'h07, 5'h11: about = 32'h3032_9B32;
			5'h08, 5'h12: about = 32'h3030_3535;
			5'h09, 5'h13: about = 32'h0A02_1919;
			5'h15: about = 32'h0784_58DD;
			5'h16: about = 32'h0419_72F9;
			5'h17: about = 32'h67FF_8C96;
			5'h18: about = 32'hE5B9_667F;
			5'h19: about = 32'h1A3F_F7FD;
			5'h1A: about = 32'h0060_60AE;
			5'h1B, 5'h1C, 5'h1D, 5'h1E, 5'h1F: about = 32'hFFFF_FFFF;
			default: about = 32'd0;
		endcase
	endfunction
	always_ff @(posedge clk)
		case (src)
			D_STATUS: rdata <= {4{3'b001, wen, 4'd0}};
			D_ID:     rdata <= raddr[8:6] == 3'd0 ? about(1'b0, raddr[5:2]) : 32'd0;
			D_LAST:   rdata <= &raddr[16:11] && raddr[10:6] == 5'd0 ? about(1'b1, raddr[5:2]) : 32'hFFFF_FFFF;
			default:  rdata <= 32'hFFFF_FFFF;
		endcase
endmodule
