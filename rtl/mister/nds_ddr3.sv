// The DS memories in MiSTer's DDR3: the game card, the ring of finished 3D lines, and the firmware flash.
// DDR3 is shared with Linux, so an answer may take long; these clients can wait.
//
//   0x1FF00000  WiFi mailbox, 64 KiB (wl_*), shared with Main; layout in nds_wifi. Linux's memory ends below it
//   0x20600000  3D line ring, 256 KiB (nds_top's rg_*)
//   0x20640000  firmware, 256 KiB (sr_*, sr_sel 2)
//   0x20680000  the font of DSi games, up to 1 MiB (cr_* with bits 30 and 29)
//   0x20800000  save states, 4 slots (nds_states)
//   0x22000000  not ours: Linux draws its screen there, 8 MiB
//   0x22800000  three pictures for HDMI and Direct Video (nds_layout)
//   0x22E00000  game card (cr_*), written there by Main itself; or by nds_system, if the file is too long for that
//   0x3D000000  the save of a card with NAND, 16 MiB (cr_* with bit 30, im_* with im_nand), or of an 8 MiB chip (fs_*)
//   0x3E000000  the GBA slot's game, up to 32 MiB (cr_* from 0x20000000 up), written like the card
//
// Reads are asked for one after another and come back in that order; a queue remembers whose they are.
// Ring writes wait in a queue until 8 words (one block) are together. The port keeps the order of reads and
// writes, so a word counts as written once the port took it.
module nds_ddr3 (
	input  logic        clk,
	input  logic        rst,        // the DS's clients start over
	input  logic        rst_im,     // the image client too
	// 3D line ring
	input  logic        rg_wreq,
	input  logic [15:0] rg_waddr,
	input  logic [31:0] rg_wdata,
	output logic        rg_wack,
	output logic [ 8:0] rg_wfill,
	output logic [ 8:0] rg_wpcnt,
	output logic        rg_wdrained,
	input  logic        rg_rreq,
	input  logic [15:0] rg_raddr,
	input  logic        rg_hurry,
	output logic        rg_rack,
	output logic        rg_rvalid,
	output logic [31:0] rg_rdata,
	// game card: four words read, or one written
	input  logic        cr_req,
	input  logic        cr_we,
	input  logic [30:4] cr_addr,
	input  logic [ 3:2] cr_word,
	input  logic [31:0] cr_wdata,
	output logic        cr_ack,
	output logic        cr_rvalid,
	output logic [31:0] cr_rdata,
	// firmware: a word read, a byte written
	input  logic        fw_req,
	input  logic        fw_we,
	input  logic [17:2] fw_addr,
	input  logic [ 7:0] fw_wd,
	input  logic [ 3:0] fw_be,
	output logic        fw_ack,
	output logic [31:0] fw_rdata,
	// the image files of the firmware and the NAND save, beside the DS's own accesses: a word, held until ack; a
	// read's word with it
	input  logic        im_req,
	input  logic        im_we,
	input  logic        im_nand,
	input  logic [23:2] im_addr,
	input  logic [31:0] im_wdata,
	output logic        im_ack,
	output logic [31:0] im_rdata,
	// save states: 1, 4 or 8 words from an aligned address, or one word written
	input  logic        ss_req,
	input  logic        ss_we,
	input  logic [ 2:0] ss_n,       // words less one
	input  logic [28:0] ss_base,    // 64-bit words
	input  logic [22:2] ss_addr,
	input  logic [ 3:0] ss_be,
	input  logic [31:0] ss_wdata,
	output logic        ss_ack,
	output logic        ss_rvalid,
	output logic [31:0] ss_rdata,
	// WiFi mailbox: a word, held until ack; a read's word with it
	input  logic        wl_req,
	input  logic        wl_we,
	input  logic [15:2] wl_addr,
	input  logic [ 3:0] wl_be,
	input  logic [31:0] wl_wdata,
	output logic        wl_ack,
	output logic [31:0] wl_rdata,
	// the save chip of 8 MiB, at the place of a NAND save: as the mailbox
	input  logic        fs_req,
	input  logic        fs_we,
	input  logic [23:2] fs_addr,
	input  logic [ 3:0] fs_be,
	input  logic [31:0] fs_wdata,
	output logic        fs_ack,
	output logic [31:0] fs_rdata,
	// pictures: 8 bytes, or 16 times 8 in a row
	input  logic        fb_req,
	input  logic        fb_burst,
	input  logic [28:0] fb_addr,    // 64-bit words
	input  logic [63:0] fb_data,
	output logic        fb_next,    // 8 bytes are taken
	// direct video: read eight pixels from a finished picture
	input  logic        dv_req,
	input  logic [28:0] dv_addr,    // 64-bit words
	output logic        dv_ack,     // the address is taken this clock
	output logic        dv_valid,
	output logic [31:0] dv_data,
	// MiSTer's port, on clk
	input  logic        DDRAM_BUSY,
	output logic [ 7:0] DDRAM_BURSTCNT,
	output logic [28:0] DDRAM_ADDR,
	input  logic [63:0] DDRAM_DOUT,
	input  logic        DDRAM_DOUT_READY,
	output logic        DDRAM_RD,
	output logic [63:0] DDRAM_DIN,
	output logic [ 7:0] DDRAM_BE,
	output logic        DDRAM_WE
);
	localparam logic [28:0] OURS = 29'(32'h2060_0000 >> 3), CARD = 29'(32'h22E0_0000 >> 3),
		GBA = 29'(32'h3E00_0000 >> 3), NAND = 29'(32'h3D00_0000 >> 3), FONT = 29'(32'h2068_0000 >> 3);

	typedef enum logic [2:0] {
		T_RING,
		T_CARD,
		T_FW,
		T_IMG,
		T_SS,
		T_WIFI,
		T_SAVE,
		T_DV
	} client_t;

	// ---------------------------------------------------------------- ring writes: even and odd words apart
	logic [6:0] q_wp, q_rp;  // words
	wire  [6:0] q_n = q_wp - q_rp;
	wire        q_push = rg_wreq && !q_n[6];
	logic       q_pop;
	logic [15:1] q_a;
	logic [63:0] q_d;
	assign rg_wack  = q_push;
	assign rg_wfill = {2'd0, q_n};
	genvar g;
	generate
		for (g = 0; g < 2; g = g + 1) begin : g_half
			gpu3d_lram #(
				.W (32),
				.AW(5)
			) u_d (
				.clk,
				.we   (q_push && rg_waddr[0] == g[0]),
				.waddr(q_wp[5:1]),
				.wdata(rg_wdata),
				.raddr(q_rp[5:1]),
				.rdata(q_d[g*32+:32])
			);
		end
	endgenerate
	gpu3d_lram #(
		.W (15),
		.AW(5)
	) u_qa (
		.clk,
		.we   (q_push),
		.waddr(q_wp[5:1]),
		.wdata(rg_waddr[15:1]),
		.raddr(q_rp[5:1]),
		.rdata(q_a)
	);

	// ---------------------------------------------------------------- commands
	logic [3:0] w_left;  // beats of the write burst still to send
	enum logic [1:0] {W_RING, W_PIC, W_NONE} w_who;  // whose; W_NONE: the ring was reset, the burst must still end
	logic       fw_took, cr_took, rg_took, im_took, ss_took, wl_took, fs_took;  // the request still shows in the clock of its answer
	logic       fw_busy, im_busy, wl_busy, fs_busy;  // a read is on its way
	logic [2:0] t_n = 3'd0;  // reads on their way
	wire        free = !((DDRAM_RD || DDRAM_WE) && DDRAM_BUSY);
	wire        can_rd = t_n < 3'd6;
	wire        rg_r = rg_rreq && !rg_took && can_rd;
	wire        cr_r = cr_req && !cr_took && (cr_we || can_rd);
	wire        fw_r = fw_req && !fw_took && !fw_busy && (fw_we || can_rd);
	wire        im_r = im_req && !im_took && !im_busy && (im_we || can_rd);
	wire        ss_r = ss_req && !ss_took && (ss_we || can_rd);
	wire        wl_r = wl_req && !wl_took && !wl_busy && (wl_we || can_rd);
	wire        fs_r = fs_req && !fs_took && !fs_busy && (fs_we || can_rd);
	wire        idle = free && w_left == 4'd0 && !rst;
	wire        go_w = idle && q_n >= 7'd8 && (q_n >= 7'd48 && !(rg_r && rg_hurry) || !(rg_r || cr_r || fw_r || im_r || ss_r));
	wire        go_rg = idle && !go_w && rg_r;
	wire        go_cr = idle && !go_w && !rg_r && cr_r;
	// Clearing a picture takes many lines. Read ahead of it, leaving a read free for the DS.
	wire        go_dv = idle && !go_w && !rg_r && !cr_r && dv_req && t_n < 3'd5 && (fb_req || !(fw_r || im_r || ss_r || wl_r || fs_r));
	wire        go_fb = idle && !go_w && !rg_r && !cr_r && fb_req && !go_dv;
	wire        rest = idle && !go_w && !rg_r && !cr_r && !fb_req;
	wire        go_fw = rest && fw_r;
	wire        go_im = rest && !fw_r && im_r;
	wire        go_ss = rest && !fw_r && !im_r && ss_r;
	wire        go_wl = rest && !fw_r && !im_r && !ss_r && wl_r;
	wire        go_fs = rest && !fw_r && !im_r && !ss_r && !wl_r && fs_r;
	wire        rd_go = go_dv || (go_fs && !fs_we) || (go_wl && !wl_we) || (go_ss && !ss_we) || go_rg || (go_cr && !cr_we) || (go_fw && !fw_we) || (go_im && !im_we);
	wire        beat_go = free && w_left != 4'd0;
	assign q_pop = go_w || (beat_go && w_who == W_RING);
	assign fb_next = go_fb || (beat_go && w_who == W_PIC);
	assign dv_ack = go_dv;
	assign rg_rack = rg_took, cr_ack = cr_took, ss_ack = ss_took;

	always_ff @(posedge clk) begin
		rg_took <= go_rg;
		cr_took <= go_cr;
		fw_took <= go_fw && fw_we;
		im_took <= go_im && im_we;
		ss_took <= go_ss;
		wl_took <= go_wl && wl_we;
		fs_took <= go_fs && fs_we;
		if (q_push) q_wp <= q_wp + 7'd1;
		if (q_pop) begin
			q_rp     <= q_rp + 7'd2;
			rg_wpcnt <= rg_wpcnt + 9'd2;
		end
		rg_wdrained <= q_n == 7'd0 && !q_push && (w_left == 4'd0 || w_who != W_RING) && free;
		if (free) begin
			DDRAM_RD <= 1'b0;
			DDRAM_WE <= 1'b0;
		end
		if (beat_go || go_w || go_fb) begin
			DDRAM_WE  <= 1'b1;
			DDRAM_DIN <= fb_next ? fb_data : q_d;
			DDRAM_BE  <= 8'hFF;
			w_left    <= go_w ? 4'd3 : go_fb ? {4{fb_burst}} : w_left - 4'd1;
		end
		if (go_w) w_who <= W_RING;
		if (go_fb) begin
			w_who          <= W_PIC;
			DDRAM_ADDR     <= fb_addr;
			DDRAM_BURSTCNT <= fb_burst ? 8'd16 : 8'd1;
		end
		if (go_w) begin
			DDRAM_ADDR     <= OURS + {14'd0, q_a};
			DDRAM_BURSTCNT <= 8'd4;
		end
		if (rd_go) DDRAM_RD <= 1'b1;
		if (go_rg || go_dv) begin
			DDRAM_ADDR     <= go_dv ? dv_addr : OURS + {14'd0, rg_raddr[15:1]};
			DDRAM_BURSTCNT <= 8'd4;
		end
		if (go_cr) begin
			DDRAM_ADDR     <= &cr_addr[30:29] ? FONT + {12'd0, cr_addr[19:4], cr_we && cr_word[3]} :
				cr_addr[30] ? NAND + {8'd0, cr_addr[23:4], cr_we && cr_word[3]} :
				cr_addr[29] ? GBA + {7'd0, cr_addr[24:4], 1'b0} : CARD + {3'd0, cr_addr[28:4], cr_we && cr_word[3]};
			DDRAM_BURSTCNT <= cr_we ? 8'd1 : 8'd2;
			DDRAM_WE       <= cr_we;
			DDRAM_DIN      <= {2{cr_wdata}};
			DDRAM_BE       <= cr_word[2] ? 8'hF0 : 8'h0F;
		end
		if (go_fw) begin
			DDRAM_ADDR     <= OURS + {13'd0, 1'b1, fw_addr[17:3]};
			DDRAM_BURSTCNT <= 8'd1;
			DDRAM_WE       <= fw_we;
			DDRAM_DIN      <= {8{fw_wd}};
			DDRAM_BE       <= fw_addr[2] ? {fw_be, 4'd0} : {4'd0, fw_be};
			fw_busy        <= !fw_we;
		end
		if (go_ss) begin
			DDRAM_ADDR     <= ss_base + {9'd0, ss_addr[22:3]};
			DDRAM_BURSTCNT <= {6'd0, ss_n[2:1]} + 8'd1;
			DDRAM_WE       <= ss_we;
			DDRAM_DIN      <= {2{ss_wdata}};
			DDRAM_BE       <= ss_addr[2] ? {ss_be, 4'd0} : {4'd0, ss_be};
		end
		if (go_wl) begin
			// the upper bits are fixed: nothing outside the 64 KiB can be reached
			DDRAM_ADDR     <= {16'h1FF0, wl_addr[15:3]};
			DDRAM_BURSTCNT <= 8'd1;
			DDRAM_WE       <= wl_we;
			DDRAM_DIN      <= {2{wl_wdata}};
			DDRAM_BE       <= wl_addr[2] ? {wl_be, 4'd0} : {4'd0, wl_be};
			wl_busy        <= !wl_we;
		end
		if (go_fs) begin
			DDRAM_ADDR     <= NAND + {8'd0, fs_addr[23:3]};
			DDRAM_BURSTCNT <= 8'd1;
			DDRAM_WE       <= fs_we;
			DDRAM_DIN      <= {2{fs_wdata}};
			DDRAM_BE       <= fs_addr[2] ? {fs_be, 4'd0} : {4'd0, fs_be};
			fs_busy        <= !fs_we;
		end
		if (go_im) begin
			DDRAM_ADDR     <= im_nand ? NAND + {8'd0, im_addr[23:3]} : OURS + {13'd0, 1'b1, im_addr[17:3]};
			DDRAM_BURSTCNT <= 8'd1;
			DDRAM_WE       <= im_we;
			DDRAM_DIN      <= {2{im_wdata}};
			DDRAM_BE       <= im_addr[2] ? 8'hF0 : 8'h0F;
			im_busy        <= !im_we;
		end
		if (fw_ack) fw_busy <= 1'b0;
		if (im_ack) im_busy <= 1'b0;
		if (wl_ack) wl_busy <= 1'b0;
		if (fs_ack) fs_busy <= 1'b0;
		if (rst_im) im_busy <= 1'b0;
		if (rst) begin
			// (what the port has begun goes on: reads still arrive, a burst is written to its end)
			if (w_who == W_RING) w_who <= W_NONE;
			q_wp     <= 7'd0;
			q_rp     <= 7'd0;
			rg_wpcnt <= 9'd0;
			rg_took  <= 1'b0;
			cr_took  <= 1'b0;
			fw_took  <= 1'b0;
			fw_busy  <= 1'b0;
			wl_took  <= 1'b0;
			wl_busy  <= 1'b0;
			fs_took  <= 1'b0;
			fs_busy  <= 1'b0;
		end
	end

	// ---------------------------------------------------------------- read data: beats in, words out
	typedef struct packed {
		client_t    who;
		logic [2:0] words;  // less one
		logic       high;  // firmware: the word is the beat's upper half
		logic       dead;  // asked for before a reset
	} tag_t;
	tag_t       tags [8];
	logic [2:0] t_wp = 3'd0, t_rp = 3'd0;
	logic [4:0] b_wp = 5'd0, b_rp = 5'd0;
	logic [2:0] word = 3'd0;
	logic [63:0] beat;
	tag_t        t;
	assign t = tags[t_rp];
	wire         have = b_wp != b_rp;
	wire         last = word == t.words;
	gpu3d_lram #(
		.W (64),
		.AW(5)
	) u_beats (
		.clk,
		.we   (DDRAM_DOUT_READY),
		.waddr(b_wp),
		.wdata(DDRAM_DOUT),
		.raddr(b_rp),
		.rdata(beat)
	);
	logic [31:0] rdata;
	logic        fw_v, im_v, wl_v, fs_v;
	always_ff @(posedge clk) begin
		rg_rvalid <= have && t.who == T_RING && !t.dead && !rst;
		cr_rvalid <= have && t.who == T_CARD && !t.dead && !rst;
		fw_v      <= have && t.who == T_FW && !t.dead && !rst;
		im_v      <= have && t.who == T_IMG && !rst_im;
		ss_rvalid <= have && t.who == T_SS && !t.dead && !rst;
		wl_v      <= have && t.who == T_WIFI && !t.dead && !rst;
		fs_v      <= have && t.who == T_SAVE && !t.dead && !rst;
		dv_valid  <= have && t.who == T_DV && !t.dead && !rst;
		rdata     <= (t.who == T_RING || t.who == T_CARD || |t.words ? word[0] : t.high) ? beat[63:32] : beat[31:0];
		if (DDRAM_DOUT_READY) b_wp <= b_wp + 5'd1;
		if (have) begin
			word <= last ? 3'd0 : word + 3'd1;
			if (last || word[0]) b_rp <= b_rp + 5'd1;
			if (last) t_rp <= t_rp + 3'd1;
		end
		if (rst) for (int i = 0; i < 8; i++) tags[i].dead <= 1'b1;
		if (rd_go) begin
			tags[t_wp] <= '{
				who: go_rg ? T_RING : go_cr ? T_CARD : go_fw ? T_FW : go_im ? T_IMG : go_ss ? T_SS : go_wl ? T_WIFI : go_fs ? T_SAVE : T_DV,
				words: go_rg || go_dv ? 3'd7 : go_cr ? 3'd3 : go_ss ? ss_n : 3'd0,
				high: go_fw ? fw_addr[2] : go_im ? im_addr[2] : go_ss ? ss_addr[2] : go_wl ? wl_addr[2] : fs_addr[2],
				dead: 1'b0
			};
			t_wp <= t_wp + 3'd1;
		end
		t_n <= t_n + 3'(rd_go) - 3'(have && last);
	end
	assign rg_rdata = rdata, cr_rdata = rdata, fw_rdata = rdata, im_rdata = rdata, ss_rdata = rdata, wl_rdata = rdata, fs_rdata = rdata;
	assign dv_data = rdata;
	assign fw_ack = fw_v || fw_took;
	assign im_ack = im_v || im_took;
	assign wl_ack = wl_v || wl_took;
	assign fs_ack = fs_v || fs_took;
endmodule
