// The image files the DS writes back: the game's save, the firmware with the DS's settings, and the save of
// the GBA game in the second slot.
//
//   file             kept in                       at most
//   0  save          SDRAM, save memory            1 MiB
//      or, NAND      DDR3, from 0x3D000000         16 MiB; what the file does not fill is blank. An 8 MiB save
//                                                  chip too, as a card with nand_base 390h, and a DSi game's save
//                                                  of more than 1 MiB, with 350h
//   1  firmware      DDR3                          256 KiB
//   2  GBA save      SDRAM, below save memory      128 KiB; what the file does not fill is blank
//
// A file is read when it is mounted. Afterwards every write of the DS marks its 512-byte block, and marked
// blocks go back to the file once the DS has been quiet for half a second, or when the menu opens. A new save file
// first gets the blank chip the card fills in, but only when the game has saved something: starting a game
// leaves no file behind. A GBA save mounted during a game is not read until the DS starts again.
//
// A NAND card's save goes in pieces of eight blocks with a mark each. Its file is only as long as the game has
// used: Main takes no write past the end, so the pieces before a new one go first.
module nds_images #(
	parameter int QUIET = 26  // bits of the wait after the last write: half of 2^26 clocks, half a second
) (
	input  logic        clk,
	input  logic        rst,
	// framework
	input  logic [ 2:0] mounted,    // one clock per file; size and readonly belong to it
	input  logic [63:0] size,
	input  logic        readonly,
	input  logic        osd,        // the menu is open
	input  logic        running,    // the DS runs
	output logic [31:0] sd_lba,
	output logic [ 2:0] sd_rd,
	output logic [ 2:0] sd_wr,
	output logic [ 5:0] sd_blk_cnt, // of file 0: blocks at once, less one
	input  logic [ 2:0] sd_ack,
	input  logic [10:0] sd_buff_addr,  // 16 bits each, the first byte below
	input  logic [15:0] sd_buff_dout,
	output logic [15:0] sd_buff_din,
	input  logic        sd_buff_wr,
	// the DS wrote a byte or word of a file: its block. save_fill: the card filling a blank chip
	input  logic        save_mark,
	input  logic        save_fill,
	input  logic [10:0] save_block,
	input  logic        gba_mark,   // never together with save_mark; its block is in save_block too
	input  logic        fw_mark,
	input  logic [ 8:0] fw_block,
	// a game card with NAND: its save starts at 128 KiB block `nand_base` of the card and ends before 0x3D0; 0: none
	input  logic [ 9:0] nand_base,
	input  logic        nand_wait,  // not known yet: the save is not read
	input  logic        nand_mark,
	input  logic [11:0] nand_piece, // in DDR3, 4 KiB each
	// memory: one word at a time, held until ack; a read's word comes with it
	output logic        m_req,
	output logic        m_fw,       // firmware in DDR3, else SDRAM
	output logic        m_nand,     // NAND save in DDR3
	output logic        m_we,
	output logic [23:2] m_addr,
	output logic [31:0] m_wdata,
	input  logic        m_ack,
	input  logic [31:0] m_rdata,
	// state
	output logic        loading,    // a file is being read: the DS waits
	output logic        pending,    // the game's save has not reached its file yet
	output logic        save_new,   // one clock: another save file
	output logic [20:0] save_size,  // bytes read from it, not for NAND
	output logic        fw_have,    // there is a firmware file with settings
	output logic        fw_menu,    // and with the DS's own menu
	output logic        fw_half
);
	typedef enum logic [3:0] {
		S_IDLE,
		S_CLEAN,  // forget a file's marks
		S_READ,   // the framework fills the buffer
		S_STORE,  // buffer to memory
		S_BLANK,  // the rest of a short GBA or NAND save
		S_SCAN,   // look for a marked block
		S_FETCH,  // memory to buffer
		S_WRITE   // the framework takes the buffer
	} state_t;
	state_t       s;
	logic [ 1:0]  f;  // the file at work
	logic [ 2:0]  todo;  // files to read
	logic [ 2:0]  can;  // files that take writes
	logic [ 2:0]  rw;  // ... once they are read
	logic [11:0]  blocks[3];  // of the file, when mounted
	logic [11:0]  at;  // block at work, or piece
	logic [12:0]  n;  // byte in the buffer
	wire          big = f == 2'd0 && nand_base != '0;
	wire          n_done = big ? n[12] : n[9];
	wire          last_word = &n[8:2] && (&n[11:9] || !big);
	wire  [11:0]  piece = {at[11:5] + nand_base[6:0], at[4:0]};  // in DDR3
	logic [24:0]  nd_size;  // bytes in the NAND file when it was mounted
	logic [12:0]  nd_len;  // whole pieces in it now
	logic [ 2:0]  ack_q;
	wire          ack_end = ack_q[f] && !sd_ack[f];

	// ---- the block buffer
	logic         b_we;
	logic [15:0]  b_d, b_q;
	logic [10:0]  b_wa, b_ra;
	gpu3d_lram #(
		.W (16),
		.AW(11),
		.SY(1'b1)
	) u_buf (
		.clk,
		.we   (b_we),
		.waddr(b_wa),
		.wdata(b_d),
		.raddr(b_ra),
		.rdata(b_q)
	);
	logic         hold;  // a word is on its way to or from memory
	logic         fw_blank, fw_code;  // of the firmware file being read
	assign b_we        = s == S_READ ? sd_buff_wr && sd_ack[f] : s == S_FETCH && hold && !m_req;
	assign b_wa        = s == S_READ ? sd_buff_addr : n[11:1];
	assign b_d         = s == S_READ ? sd_buff_dout : m_wdata[15:0];
	assign b_ra        = s == S_WRITE ? sd_buff_addr : n[11:1];
	assign sd_buff_din = b_q;

	// ---- marks: a bit for each block of all files, and for each piece
	logic         mk_we, mk_d, mk_q;
	logic [12:0]  mk_wa;
	logic         sm_q, fm_q, nm_q;  // marks waiting for the write port
	logic [11:0]  sm_a, nm_a;
	logic [ 8:0]  fm_a;
	logic         mk_clr;  // the state machine clears the one of block `at`
	wire  [12:0]  mk_at = big ? {1'b1, piece} : f == 2'd0 ? {2'b00, at[10:0]} : {2'b01, f[1], 1'b0, at[8:0]};
	wire          at_end = big ? piece == 12'h9FF : f == 2'd0 ? &at[10:0] : &at[8:0];
	gpu3d_lram #(
		.W (1),
		.AW(13),
		.SY(1'b1)
	) u_marks (
		.clk,
		.we   (mk_we),
		.waddr(mk_wa),
		.wdata(mk_d),
		.raddr(mk_at),
		.rdata(mk_q)
	);
	assign mk_we = sm_q || fm_q || nm_q || mk_clr;
	assign mk_d  = sm_q || fm_q || nm_q;
	assign mk_wa = sm_q ? {1'b0, sm_a} : fm_q ? {4'b0100, fm_a} : nm_q ? {1'b1, nm_a} : mk_at;
	wire          mk_done = mk_clr && !mk_d;

	logic [ 2:0]  dirty;  // the file has marks worth writing
	logic [QUIET-1:0] quiet;  // since the last write
	logic         osd_q;
	logic         v_q;  // mk_q belongs to `at`
	logic         busy;  // a file is being read
	wire  [ 1:0]  d_f = dirty[0] ? 2'd0 : dirty[1] ? 2'd1 : 2'd2;
	wire  [ 2:0]  do_now = todo & {!running, 1'b1, !nand_wait};
	assign loading = busy || do_now[2] || todo[0];
	always_ff @(posedge clk) begin
		ack_q <= sd_ack;
		osd_q <= osd;
		// a mark waits at most a clock; the DS cannot write two blocks that fast
		if (save_mark || gba_mark) {sm_q, sm_a} <= {1'b1, gba_mark ? {4'b1100, save_block[7:0]} : {1'b0, save_block}};
		else sm_q <= 1'b0;
		if (fw_mark) {fm_q, fm_a} <= {1'b1, fw_block};
		else if (!sm_q) fm_q <= 1'b0;
		if (nand_mark) {nm_q, nm_a} <= {1'b1, nand_piece};
		else if (!sm_q && !fm_q) nm_q <= 1'b0;
		if (nand_base != '0 ? nand_mark : save_mark && !save_fill) dirty[0] <= can[0];
		if (fw_mark) dirty[1] <= can[1];
		if (gba_mark) dirty[2] <= can[2];
		if (save_mark || gba_mark || fw_mark || nand_mark) quiet <= '0;
		else if (!quiet[QUIET-1]) quiet <= quiet + 1'd1;
		if (osd && !osd_q) quiet[QUIET-1] <= 1'b1;

		save_new <= 1'b0;
		mk_clr   <= 1'b0;
		v_q      <= 1'b0;
		if (|sd_ack) {sd_rd, sd_wr} <= 6'd0;
		case (s)
			S_IDLE: begin
				at <= 12'd0;
				if (|sd_ack) begin
				end else if (do_now != 3'd0) begin
					f      <= do_now[0] ? 2'd0 : do_now[1] ? 2'd1 : 2'd2;
					busy   <= 1'b1;
					mk_clr <= 1'b1;
					s      <= S_CLEAN;
				end else begin
					busy <= 1'b0;
					if (dirty != 3'd0 && quiet[QUIET-1]) begin
						f          <= d_f;
						dirty[d_f] <= 1'b0;
						s          <= S_SCAN;
					end
				end
			end
			S_CLEAN: begin
				mk_clr <= 1'b1;
				if (mk_done) begin
					at <= at + 12'd1;
					if (at_end) begin
						mk_clr   <= 1'b0;
						at       <= 12'd0;
						n        <= 13'd0;
						todo[f]  <= 1'b0;
						dirty[f] <= 1'b0;
						can[f]   <= rw[f];
						if (f == 2'd0) save_new <= 1'b1;
						if (big ? nd_size == 25'd0 : blocks[f] == 12'd0) s <= big || f[1] ? S_BLANK : S_IDLE;
						else begin
							sd_rd[f] <= 1'b1;
							s        <= S_READ;
						end
					end
				end
			end
			S_READ: begin
				n    <= 13'd0;
				hold <= 1'b0;
				if (ack_end) s <= S_STORE;
			end
			S_STORE:
			// b_q follows n by a clock: two of them make a word
			if (hold) begin
				if (m_ack) {hold, m_req} <= 2'b00;
				// the header says where the settings are, and names the firmware "MAC"
				if (f[0] && at == 12'd0 && m_addr[8:2] == 7'd8) fw_blank <= m_wdata[15:0] == '0 || m_wdata[15:0] == '1;
				if (f[0] && at == 12'd0 && m_addr[8:2] == 7'd2) fw_code <= m_wdata[23:0] == 24'h43414D;
				// settings of an older core, without the WiFi part
				if (f[0] && at == 12'd0 && m_addr[8:2] == 7'd11 && &m_wdata && !fw_code) fw_blank <= 1'b1;
			end else if (n_done) begin
				at <= at + 12'd1;
				if (big ? at_end || {{1'b0, at} + 13'd1, 12'd0} >= nd_size : at + 12'd1 == blocks[f]) begin
					if (f[0]) {fw_have, fw_menu} <= {!fw_blank, fw_code};
					n <= 13'd0;
					s <= (big ? !at_end : f[1] && at[7:0] != 8'hFF) ? S_BLANK : S_IDLE;
				end else begin
					sd_rd[f] <= 1'b1;
					s        <= S_READ;
				end
			end else begin
				v_q <= !v_q;
				if (v_q) begin
					// (what Main sends past the end of a file means nothing)
					m_wdata[31:24] <= big && {1'b0, at, n[11:1], 1'b1} >= nd_size ? 8'hFF : b_q[15:8];
					m_wdata[23:16] <= big && {1'b0, at, n[11:1], 1'b0} >= nd_size ? 8'hFF : b_q[7:0];
					m_wdata[15:0]  <= m_wdata[31:16];
					n              <= n + 13'd2;
					if (n[1]) {hold, m_req} <= 2'b11;
				end
			end
			S_BLANK: begin
				m_req   <= !m_ack;
				m_wdata <= '1;
				if (m_ack) begin
					n <= last_word ? 13'd0 : n + 13'd4;
					if (last_word) begin
						at <= at + 12'd1;
						if (big ? at_end : at[7:0] == 8'hFF) s <= S_IDLE;
					end
				end
			end
			S_SCAN: begin
				// the mark is cleared before the block is read, so a write in between marks it again
				v_q <= !v_q && !mk_clr;
				if (v_q) begin
					if (mk_q && big && {1'b0, at} > nd_len) begin
						at    <= nd_len[11:0];
						n     <= 13'd0;
						hold  <= 1'b0;
						m_req <= 1'b1;
						s     <= S_FETCH;
					end else if (mk_q) begin
						mk_clr <= 1'b1;
						if (mk_done) begin
							mk_clr <= 1'b0;
							n      <= 13'd0;
							hold   <= 1'b0;
							m_req  <= 1'b1;
							s      <= S_FETCH;
						end else v_q <= 1'b1;
					end else begin
						at <= at + 12'd1;
						if (at_end) s <= S_IDLE;
					end
				end
			end
			S_FETCH:
			if (m_req) begin
				if (m_ack) begin
					m_req   <= 1'b0;
					hold    <= 1'b1;
					m_wdata <= m_rdata;
				end
			end else begin
				m_wdata <= {16'd0, m_wdata[31:16]};
				n       <= n + 13'd2;
				if (n[1]) begin
					hold <= 1'b0;
					if (last_word) begin
						sd_wr[f] <= 1'b1;
						s        <= S_WRITE;
					end else m_req <= 1'b1;
				end
			end
			S_WRITE:
			if (ack_end) begin
				if (big && {1'b0, at} == nd_len) nd_len <= nd_len + 13'd1;
				at <= at + 12'd1;
				s  <= at_end ? S_IDLE : S_SCAN;
			end
			default: s <= S_IDLE;
		endcase
		// ---- a file is mounted: whatever is going on with it ends
		for (int i = 0; i < 3; i++)
			if (mounted[i]) begin
				todo[i]  <= 1'b1;
				can[i]   <= 1'b0;
				rw[i]    <= !readonly;
				dirty[i] <= 1'b0;
				if (i != 2) busy <= 1'b1;
			end
		if (mounted[0]) begin
			blocks[0] <= size[63:20] != '0 ? 12'd2048 : {1'b0, size[19:9]} + 12'(|size[8:0]);
			save_size <= size[63:20] != '0 ? 21'h100000 : {1'b0, size[19:0]};
			nd_size   <= size[63:24] != '0 ? 25'h1000000 : {1'b0, size[23:0]};
			nd_len    <= size[63:24] != '0 ? 13'd4096 : {1'b0, size[23:12]};
		end
		if (mounted[1]) begin
			{fw_have, fw_menu} <= 2'd0;
			fw_half   <= size == 64'h20000;
			blocks[1] <= size == 64'h20000 ? 12'd256 : size == 64'h40000 ? 12'd512 : 12'd0;
			if (size != 64'h20000 && size != 64'h40000) rw[1] <= 1'b0;
		end
		if (mounted[2]) blocks[2] <= size[63:17] != '0 ? 12'd256 : {4'd0, size[16:9]} + 12'(|size[8:0]);
		// (never may an old block reach the new file)
		if (todo[f] && s != S_IDLE && s != S_CLEAN && !(m_req && !m_ack)) begin
			{sd_rd, sd_wr} <= 6'd0;
			m_req          <= 1'b0;
			s              <= S_IDLE;
		end
		if (rst) begin
			s              <= S_IDLE;
			todo           <= 3'b100;  // the slot's memory starts blank
			can            <= 3'd0;
			rw             <= 3'd0;
			dirty          <= 3'd0;
			blocks[2]      <= 12'd0;
			busy           <= 1'b0;
			{sd_rd, sd_wr} <= 6'd0;
			m_req          <= 1'b0;
			fw_have        <= 1'b0;
			fw_menu        <= 1'b0;
			fw_half        <= 1'b0;
			save_size      <= '0;
			nd_len         <= '0;
			quiet          <= '0;
		end
	end
	assign pending = dirty[0] || (f == 2'd0 && s != S_IDLE);
	assign sd_lba = big ? {17'd0, at, 3'd0} : {20'd0, at};
	assign sd_blk_cnt = nand_base != '0 ? 6'd7 : 6'd0;
	assign m_fw   = f[0];
	assign m_nand = big;
	assign m_we   = s == S_STORE || s == S_BLANK;
	wire  [ 9:0]  word = s == S_STORE ? n[11:2] - 10'd1 : n[11:2];
	assign m_addr = big ? {piece, word} : {3'd0, f == 2'd0 ? {1'b1, at[10:0]} : f[0] ? {3'd0, at[8:0]} : {4'b0110, at[7:0]}, word[6:0]};
endmodule
