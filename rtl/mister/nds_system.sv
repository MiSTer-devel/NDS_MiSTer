// The DS with everything it needs on MiSTer: memories, start-up, picture and controls. Only the framework's
// own parts (hps_io, PLL, pin cells) are outside, in NDS.sv.
//
// Files:
//   index 0x00  ARM9 BIOS, 4 KiB (boot0.rom)      loaded word by word through ioctl_*
//   index 0x40  ARM7 BIOS, 16 KiB (boot1.rom)    the same; boot3.rom is not ours
//   index 0x80  the system font for DSi games (boot2.rom), up to 1 MiB, the same way into DDR3. Other cores have
//               another file of this name; the DSi games' ARM7 program looks whether it is a font
//   index 1     game; Main writes it straight into DDR3 at 0x22E00000, or sends one that is too long for that
//   index 5     GBA game for the second slot, likewise at 0x3E000000
//   index 255   cheats (nds_cheats)
//   image 0     the game's save, mounted by Main with the game
//   image 1     firmware, 128 or 256 KiB (boot1.vhd); a blank one gets default settings and keeps changes
//   image 2     the GBA game's save
//
// The DS starts when a game has been loaded. Without BIOS files it uses the open BIOS that nds_wram starts with
// (sw/bios), without a firmware file it gets default settings, which are not kept. The DS's own menu needs all
// three files, but no game; if one is missing the game starts directly. The reset always ends in step with the picture (nds_video). A GBA game or its save picked during a game counts from the next
// start; without a GBA game the slot holds a Rumble Pak.
module nds_system #(
	parameter bit MEM_DIRTY = 1'b1, // memory powers up random: the boot program clears it, 0.3 s
	parameter int SECOND    = 67027964,  // clocks in a second
	parameter int ASK       = 27    // clocks without a file until the player is told what the DS's menu lacks: 2^27, 2 s
) (
	input  logic        clk,          // 67.03 MHz
	input  logic        clk_2x,
	input  logic        clk_sys_e,
	input  logic        rst,          // framework reset, or the clocks are not ready
	input  logic        restart,      // menu: reset the DS
	input  logic        big_sdram,    // the SDRAM module has 64 MB or more
	// menu
	input  logic        set_toggle,
	input  logic        set_stack,    // stacked, else side by side
	input  logic        set_sizes,    // a large and a small screen
	input  logic        set_dual,     // one screen on HDMI, the other on the analog output
	input  logic        set_direct,   // Direct Video to a 31 kHz scaler
	input  logic        doubler,      // the framework's line doubler is on
	input  logic [ 1:0] set_turn,     // the screens turned: 1 left, 2 right
	input  logic        set_upright,  // but not D-pad and cursor
	input  logic [ 6:0] set_gap,      // pixels between them
	input  logic        set_lower,
	input  logic        set_center,   // the touch cursor goes back to the middle with the stick
	input  logic [ 2:0] set_range,    // and how far it goes: 100, 125, 150, 175, 200 %
	input  logic [ 1:0] set_gyro,     // a controller's gyro moves the cursor: off, slow, normal, fast
	input  logic        set_tilt,     // sideways by tilting it like a steering wheel, not by turning it
	input  logic [ 1:0] set_pad,      // a PlayStation touchpad is a mouse, a pointer, or the touch screen
	input  logic        set_menu,     // start with the DS's own menu
	input  logic        set_open,     // the built-in BIOS, also with BIOS files
	input  logic        set_lid,      // the lid is closed
	// save states
	input  logic        ss_save,      // one clock
	input  logic        ss_restore,
	input  logic [ 1:0] ss_slot,
	// controls
	input  logic [31:0] joy,
	input  logic [15:0] stick,        // the cursor
	input  logic [15:0] stick_pad,    // a D-pad
	input  logic [24:0] mouse,
	input  logic [64:0] rtc,          // hps_io's RTC, BCD; bit 64 changes with each new time
	// files
	input  logic        ioctl_download,
	input  logic [ 7:0] ioctl_index,
	input  logic        ioctl_wr,
	input  logic [26:0] ioctl_addr,
	input  logic [15:0] ioctl_dout,
	output logic        ioctl_wait,
	input  logic [ 2:0] img_mounted,  // one clock: 0 the game's save, 1 the firmware, 2 the GBA save
	input  logic        img_readonly,
	input  logic [63:0] img_size,
	input  logic        osd,          // the menu is open
	output logic [31:0] sd_lba,
	output logic [ 2:0] sd_rd,
	output logic [ 2:0] sd_wr,
	output logic [ 5:0] sd_blk_cnt,   // of image 0: blocks at once, less one
	input  logic [ 2:0] sd_ack,
	input  logic [10:0] sd_buff_addr,
	input  logic [15:0] sd_buff_dout,
	output logic [15:0] sd_buff_din,
	input  logic        sd_buff_wr,
	// SDRAM: registers for the pin cells
	output logic [12:0] sd_a,
	output logic [ 1:0] sd_ba,
	output logic        sd_ras_n,
	output logic        sd_cas_n,
	output logic        sd_we_n,
	output logic [15:0] sd_dq_o,
	output logic        sd_dq_oe,
	input  logic [15:0] sd_dq_i,
	// DDR3, on clk
	input  logic        DDRAM_BUSY,
	output logic [ 7:0] DDRAM_BURSTCNT,
	output logic [28:0] DDRAM_ADDR,
	input  logic [63:0] DDRAM_DOUT,
	input  logic        DDRAM_DOUT_READY,
	output logic        DDRAM_RD,
	output logic [63:0] DDRAM_DIN,
	output logic [ 7:0] DDRAM_BE,
	output logic        DDRAM_WE,
	// picture and sound
	output logic        ce_pixel,
	output logic [ 7:0] r,
	output logic [ 7:0] g,
	output logic [ 7:0] b,
	output logic        hs,
	output logic        vs,
	output logic        hb,
	output logic        vb,
	output logic        direct,
	output logic [27:0] direct_out,   // CE, HS, VS, DE, RGB
	output logic        toggle,       // the shown mode, for the aspect ratio
	output logic        fb_on,        // HDMI shows the picture in DDR3 (nds_layout)
	output logic        fb_dark,      // ... or black
	output logic [31:0] fb_base,
	output logic [11:0] fb_w,
	output logic [11:0] fb_h,
	output logic [13:0] fb_stride,
	output logic [ 9:0] one_w,        // the shown picture in the DS's pixels, with two sizes the large screen's
	output logic [ 9:0] one_h,
	output logic [15:0] aud_l,
	output logic [15:0] aud_r,
	output logic [ 3:0] have,         // {game, firmware, ARM7 BIOS, ARM9 BIOS}
	output logic        gba_have,     // a GBA game was picked
	output logic        rumble,       // the Rumble Pak shakes
	// tell the player: 1 no BIOS files, 2 no firmware for the DS's menu, 3 state restored, 4 slot empty,
	// 5 no save state possible now, 6 game too large, 7 GBA games do not run, 8 encrypted game without
	// the DS's own ARM7 BIOS, 9 a DSi game needs more SDRAM, 10 this one the font
	output logic [ 3:0] notice
);
	// ---- settings for a DS without a firmware file, or with a blank one
	logic        df_go, df_have;  // they are being put into place; they are there
	logic [ 8:0] df_n;
	logic [31:0] df_d;

	// ---------------------------------------------------------------- files
	logic        bios_wr, bios_7;
	logic [31:0] bios_d;
	logic [13:2] bios_a;
	logic        dl_q, game_dl;
	wire         is_bios = ioctl_index[5:0] == 6'd0 && !ioctl_index[7];
	logic        have_game;
	logic        bios_busy;
	logic [ 1:0] have_bios;  // the DS's own, ARM7 and ARM9
	logic [ 1:0] got_bios, use_bios;  // whole files; those the DS starts with
	wire  [ 1:0] own_bios = have_bios & use_bios;
	logic        new_game;  // its header has not been read yet
	logic [ 9:0] nand_base;  // where a NAND card's save starts, else 0
	logic        flash8;  // the card has a save chip of 8 MiB (Art Academy), or a DSi game wants more than 1 MiB. It is kept
	                      // like a NAND save
	logic        im_loading, im_req, im_fw, im_nand, im_we, im_ack, sd_im_ack, dd_im_ack, sv_new, fw_have, fw_menu, fw_half;
	logic [23:2] im_addr;
	logic [31:0] im_wdata, im_rdata, sd_im_rdata, dd_im_rdata;
	logic [20:0] save_size;
	logic        df_req, sv_pending, sv_fill;
	assign have = {have_game, fw_have, have_bios};

	// A file that does not fit into DDR3 as a whole, an untrimmed 512 MiB card, comes over the slow link. It is
	// stored as far as there is room: up to the GBA slot's game, or over that if the card's used part (header, 0x80)
	// is longer. The rest is padding, and reads FFh. ioctl_addr is too short to count it.
	localparam logic [31:0] ROOM = 32'd466 << 20, ROOM_GBA = 32'd434 << 20;
	logic        ld_on;  // the game came that way
	logic        ld_req;  // a word is on its way to DDR3
	logic        ld_font;  // ... of the DSi games' font
	logic        have_font;
	logic [19:2] font_a;
	logic        ld_half;  // of the next word
	logic [28:2] ld_n;  // words stored
	logic [31:0] ld_d;
	logic        too_big;  // the used part has no room
	wire  [31:0] dl_word = {ioctl_dout, bios_d[31:16]};
	wire         ld_full = too_big || ld_n[28:20] == (gba_have ? ROOM_GBA[28:20] : ROOM[28:20]);
	logic        ch_file, ch_wait;  // cheats, which the DS runs on with; the last ones are in use
	assign ioctl_wait = ld_req || bios_busy || ch_wait;
	always_ff @(posedge clk) begin
		dl_q    <= ioctl_download;
		bios_wr <= 1'b0;
		if (ioctl_wr) bios_d <= dl_word;
		if (ioctl_wr && is_bios) begin
			if (ioctl_addr[1]) begin
				bios_wr <= ioctl_index[7:6] == 2'd0 ? ioctl_addr[26:12] == 15'd0 : ioctl_addr[26:14] == 13'd0;
				bios_a  <= ioctl_addr[13:2];
				bios_7  <= ioctl_index[7:6] != 2'd0;
			end
		end
		if (dl_q && !ioctl_download) begin
		end
		if (bios_wr && (bios_7 ? &bios_a : &bios_a[11:2])) got_bios[bios_7] <= 1'b1;
		else if (bios_wr && bios_a == 12'd0) {got_bios[bios_7], have_bios[bios_7]} <= 2'd0;
		if (bios_wr && !bios_7 && &bios_a[11:2]) have_bios[0] <= 1'b1;
		if (ds_rst) use_bios <= set_open ? 2'd0 : got_bios;
		// (the first word of the DS's own key table: an open BIOS has none, and can't start the menu)
		if (bios_wr && bios_7 && bios_a == 12'h00C && bios_d == 32'h5F20_D599) have_bios[1] <= 1'b1;
		game_dl <= ioctl_download && ioctl_index[5:0] == 6'd1;
		if (ioctl_download && ioctl_index[5:0] == 6'd5) gba_have <= 1'b1;

		// ---- a game over the link
		if (ld_req && cr_ack) begin
			ld_req <= 1'b0;
			if (!ld_font) ld_n <= ld_n + 27'd1;
		end
		if (ioctl_wr && ioctl_index == 8'h80 && ioctl_addr[26:20] == 7'd0 && ioctl_addr[1]) begin
			if (ioctl_addr[19:2] == 18'd0) have_font <= dl_word == 32'hFFFF_0100;  // (sw/dsifont)
			ld_req  <= 1'b1;
			ld_font <= 1'b1;
			ld_d    <= dl_word;
			font_a  <= ioctl_addr[19:2];
		end
		if (ioctl_download && !dl_q && ioctl_index[5:0] == 6'd1) begin
			{ld_on, ld_half, too_big} <= 3'd0;
			ld_n                      <= 27'd0;
		end
		if (ioctl_wr && ioctl_index[5:0] == 6'd1) begin
			ld_on   <= 1'b1;
			ld_half <= !ld_half;
			if (ld_half && !ld_full) begin
				ld_req <= 1'b1;
				ld_font <= 1'b0;
				ld_d   <= dl_word;
				if (ld_n == 27'h20) begin
					too_big <= dl_word > ROOM;
					if (dl_word > ROOM_GBA && dl_word <= ROOM) gba_have <= 1'b0;
				end
			end
		end

		// ---- default settings
		if (df_start) begin
			df_go  <= 1'b1;
			df_n   <= 9'd0;
		end
		if (df_req && dd_im_ack) begin
			df_req <= 1'b0;
			df_n   <= df_n + 9'd1;
			if (&df_n) {df_go, df_have} <= 2'b01;
		end else if (df_go) df_req <= 1'b1;
		if (img_mounted[1]) {df_go, df_have, df_req} <= 3'd0;
		if (rst) begin
			{have_bios, got_bios}    <= 4'd0;
			gba_have                 <= 1'b0;
			have_font                <= 1'b0;
			ld_req                   <= 1'b0;
			{df_go, df_have, df_req} <= 3'd0;
		end
	end
	wire [15:0] df_at = df_n[8:7] == 2'd0 ? {7'd0, df_n} : {!fw_half, 6'h3F, df_n};
	nds_fwinit u_fwinit (
		.n   (df_n),
		.half(fw_half),
		.d   (df_d)
	);

	nds_images u_images (
		.clk,
		.rst,
		.mounted   (img_mounted),
		.size      (img_size),
		.readonly  (img_readonly),
		.osd,
		.running   (bs == B_RUN || bs == B_SYNC),
		.sd_lba,
		.sd_rd,
		.sd_wr,
		.sd_blk_cnt,
		.sd_ack,
		.sd_buff_addr,
		.sd_buff_dout,
		.sd_buff_din,
		.sd_buff_wr,
		// the DS writes save memory a word at a time on its video memory port
		.save_mark (vm_req && vm_we && sd_vm_ack && vm_addr[20]),
		.gba_mark  (vm_req && vm_we && sd_vm_ack && vm_addr[20:17] == 4'b0110),
		.save_fill (sv_fill && !sv_dsi),  // (sv_fill keeps its last value while the ARM7's window writes)
		.save_block(vm_addr[19:9]),
		.fw_mark   (sr_req && sr_fw && sr_we && fw_ack || df_req && dd_im_ack),
		.fw_block  (df_req ? df_at[15:7] : sr_addr[17:9]),
		.nand_base,
		.nand_wait (new_game),
		.nand_mark (ds_cr_req && ds_cr_we && cr_ack && !hd_req || fs_req && fs_we && fs_ack),
		.nand_piece(flash8 ? fs_at[23:12] : ds_cr_addr[23:12]),
		.m_req     (im_req),
		.m_fw      (im_fw),
		.m_nand    (im_nand),
		.m_we      (im_we),
		.m_addr    (im_addr),
		.m_wdata   (im_wdata),
		.m_ack     (im_ack),
		.m_rdata   (im_rdata),
		.loading   (im_loading),
		.pending   (sv_pending),
		.save_new  (sv_new),
		.save_size,
		.fw_have,
		.fw_menu,
		.fw_half
	);
	wire im_dd = im_fw || im_nand;
	assign im_ack   = im_dd ? dd_im_ack && !df_req : sd_im_ack && !hi_sel;
	assign im_rdata = im_dd ? dd_im_rdata : sd_im_rdata;

	// ---------------------------------------------------------------- start-up
	// A game's size is not told by the load itself (its address counter is too short), so it comes from the
	// card's header: the chip's capacity at 0x14, 128 KiB << n. Where a NAND card's save starts is at 0x96, in
	// 128 KiB; only the first Japanese game leaves that empty (its save is taken to be where the European one is).
	typedef enum logic [2:0] {
		B_WAIT,
		B_HEAD,
		B_WORDS,
		B_SYNC,
		B_RUN
	} boot_t;
	boot_t       bs;
	logic        sv_dsi;
	logic        ds_rst, ds_go, pwr_off, gba_start, no_key;
	logic        cr_gba;  // the last read was for the GBA slot
	logic        cr_none;  // ... for the font, and there is none
	logic        gba_on, rum_tick;
	logic        dsi_game;  // a DSi's download game: the title ID's upper half at 0x234
	logic        dsi_no;  // it can't run
	logic [31:0] dsi_save;  // bytes it wants for saves: 0x238 and 0x23C, its two volumes
	logic [ 3:0] hw;  // header line at 0x10, 0x90, 0x00 or 0x230, and its word
	logic [31:0] rom_size, rom_end;
	logic [26:0] file_size;  // Main tells it as the address, without its upper bits; 0: not told
	logic        hd_req;
	logic        cr_ack, cr_rvalid;
	logic [31:0] cr_rdata;
	logic        menu_q, moved;
	wire         dsi_runs = dsi_game && big_sdram;
	// the smallest chip of 64 KiB and up that holds its volumes: the part behind a loaded save is blanked, and saved
	wire  [ 2:0] dsi_chip = dsi_save > 32'h8_0000 ? 3'd7 : dsi_save > 32'h4_0000 ? 3'd6 : dsi_save > 32'h2_0000 ? 3'd5 :
		dsi_save > 32'h1_0000 ? 3'd4 : 3'd3;
	wire         use_menu = set_menu && fw_menu && &own_bios && !dsi_runs;  // (a DS's menu can't start those)
	wire         df_start = bs == B_WAIT && have[3] && !use_menu && !have[2] && !im_loading && !df_go && !df_have;
	always_ff @(posedge clk) begin
		if (game_dl) {new_game, dsi_no} <= 2'b10;
		if (ioctl_download && ioctl_index[5:0] == 6'd1) file_size <= ioctl_addr;
		menu_q <= set_menu;
		if (cr_ack) {cr_gba, cr_none} <= {ds_cr_addr[29], &ds_cr_addr[30:29] && !have_font};
		ds_rst <= bs != B_RUN;
		case (bs)
			B_WAIT:
			if (!ioctl_download && !ld_req && moved) begin
				if (new_game) begin
					hd_req <= 1'b1;
					hw     <= 4'd0;
					bs     <= B_HEAD;
				end else if (im_loading) begin
				end else if (use_menu ? 1'b1 : have[3] && (have[2] || df_have)) bs <= B_SYNC;
			end
			B_HEAD:
			if (cr_ack) begin
				hd_req <= 1'b0;
				bs     <= B_WORDS;
			end
			B_WORDS:
			if (cr_rvalid) begin
				hw <= hw + 4'd1;
				if (hw == 4'd1) rom_size <= too_big || cr_rdata[3:0] > 4'd12 ? 32'd0 : 32'h2_0000 << cr_rdata[3:0];
				if (hw == 4'd2) begin
					rom_end <= rom_size;
					if (ld_on) rom_end <= {3'd0, ld_n, 2'd0};
					else if (file_size != 27'd0 && rom_size[28]) rom_end <= {5'd1, file_size};  // (128 MiB and more)
					else if ({5'd0, file_size} < rom_size && file_size != 27'd0 && !rom_size[29]) rom_end <= {5'd0, file_size};
				end
				if (hw == 4'd5) nand_base <= rom_size[27] && cr_rdata[31:16] >= 16'h350 && cr_rdata[31:16] < 16'h3D0 ? cr_rdata[25:16] : 10'd0;
				if (hw == 4'd8 + 4'd3 && rom_size[27] && cr_rdata == "JBXU") nand_base <= 10'h390;
				if (hw[1:0] == 2'd3 && hw[3:2] != 2'd3) begin
					hd_req <= 1'b1;
					bs     <= B_HEAD;
				end
				if (hw == 4'd11) begin
					flash8 <= 1'b0;
					if (cr_rdata == "EAAV" || cr_rdata == "VAAV" || cr_rdata == "JAAV" || cr_rdata == "KAAV")
						{flash8, nand_base} <= {1'b1, 10'h390};
				end
				if (hw == 4'd13) dsi_game <= cr_rdata == 32'h0003_0004;
				if (hw == 4'd14) dsi_save <= cr_rdata;
				if (hw == 4'd15) begin
					dsi_save   <= dsi_save + cr_rdata;
					if (dsi_game && big_sdram && dsi_save + cr_rdata > 32'h10_0000) {flash8, nand_base} <= {1'b1, 10'h350};
					dsi_no     <= dsi_game && !big_sdram;
					have_game  <= rom_size != 32'd0 && !(dsi_game && !big_sdram);
					new_game <= 1'b0;
					bs       <= B_WAIT;
				end
			end
			B_SYNC: begin
				gba_on <= gba_have && (!rom_size[29] || ld_on);  // a 512 MiB game may lie over the GBA game
				if (ds_go) bs <= B_RUN;
			end
			default: ;
		endcase
		// (another GBA game overwrites the one in use)
		if (rst || restart || (ioctl_download && !ch_file && (ioctl_index[5:0] != 6'd5 || gba_on)) || pwr_off || gba_start || menu_q != set_menu ||
			img_mounted[1:0] != 2'd0) begin
			bs     <= B_WAIT;
			hd_req <= 1'b0;
		end
		if (rst) begin
			new_game <= 1'b0;
			have_game  <= 1'b0;
			rom_size <= 32'd0;
			nand_base <= 10'd0;
			flash8 <= 1'b0;
			dsi_game <= 1'b0;
			dsi_no <= 1'b0;
		end
	end

	logic [2:0] st_note;
	logic       locked, lock_press;
	logic       big_q, dsi_q;
	logic       font_no, font_q;  // a DSi game opens the font, and there is none
	logic       ask;  // whether the DS's menu has its files. A saved setting comes before them, so wait for a pause
	logic [ASK-1:0] ask_n;
	// ---- why the DS does not start
	always_ff @(posedge clk) begin
		notice <= st_note > 3'd1 ? {1'b0, st_note} + 4'd1 : 4'd0;
		if (lock_press) notice <= locked ? 4'd12 : 4'd11;
		big_q  <= too_big;
		if (too_big && !big_q) notice <= 4'd6;
		else if (ask && &ask_n && set_menu) notice <= own_bios != 2'b11 ? 4'd1 : !fw_menu ? 4'd2 : 4'd0;
		dsi_q <= dsi_no;
		if (dsi_no && !dsi_q) notice <= 4'd9;
		font_no <= !ds_rst && (font_no || cr_ack && !hd_req && &ds_cr_addr[30:29] && !have_font);
		font_q  <= font_no;
		if (font_no && !font_q) notice <= 4'd10;
		if (gba_start && !ds_rst) notice <= 4'd7;
		if (no_key && !own_bios[1]) notice <= 4'd8;
		ask_n <= ask_n + 1'd1;
		if (&ask_n) ask <= 1'b0;
		if (rst || (set_menu && !menu_q)) ask <= 1'b1;
		if (rst || menu_q != set_menu || ioctl_download || im_loading || img_mounted != 3'd0) ask_n <= '0;
	end

	// ---------------------------------------------------------------- picture and controls
	logic        px_valid, px_eng, disp_swap, frame, lower, cur_on, pen, lid, blow;
	logic [ 7:0] px_line, px_x, cur_x, cur_y;
	logic [17:0] px_rgb;
	logic [11:0] keys;
	// Which engine is on which screen counts from a line's first pixel to its end, as on a DS: a game may swap
	// in VBlank while line 191 is still being drawn. Two lines are kept, one engine may be a little ahead.
	logic [ 7:0] sw_line[2];
	logic [ 1:0] sw_held;
	wire         sw_new = sw_line[px_line[0]] != px_line;
	wire         px_swap = sw_new ? disp_swap : sw_held[px_line[0]];
	always_ff @(posedge clk)
		if (px_valid && sw_new) begin
			sw_line[px_line[0]] <= px_line;
			sw_held[px_line[0]] <= disp_swap;
		end
	// one screen each: HDMI has the primary one
	wire         dual = set_dual && !toggle;
	logic [10:0] line_ra;
	logic [17:0] line_rd;
	nds_video u_video (
		.clk,
		.rd_a    (line_ra),
		.rd_q    (line_rd),
		.dark    (ds_rst),
		.ds_go,
		.frame,
		.toggle  (toggle || dual),
		.even    (doubler),
		.lower   (lower ^ dual),
		.cur_on  (cur_on && !ds_rst),
		.cur_down(pen),
		.cur_red (locked && pen),
		.cur_x,
		.cur_y,
		.ce_pixel,
		.r,
		.g,
		.b,
		.hs,
		.vs,
		.hb,
		.vb
	);
	logic signed [12:0] gyro_x, gyro_y;
	logic               pad_on, pad_down;
	logic        [11:0] pad_x, pad_y;
	nds_controls u_controls (
		.clk,
		.gyro_x,
		.gyro_y,
		.set_pad,
		.pad_on,
		.pad_down,
		.pad_x,
		.pad_y,
		.rst,
		.unlock   (ds_rst || st_note == 3'd2),
		.frame,
		.joy,
		.stick,
		.stick_pad,
		.mouse,
		.turn     (set_upright ? 2'd0 : set_turn),
		.set_mode ({set_toggle || set_dual, set_stack || set_dual}),
		.set_sizes,
		.set_lower,
		.set_center,
		.set_range,
		.toggle,
		.lower,
		.keys,
		.lid,
		.blow,
		.pen,
		.locked,
		.lock_press,
		.cur_x,
		.cur_y,
		.cur_on
	);

	logic        fb_ready, fb_req, fb_burst, fb_next;
	logic [28:0] fb_addr;
	logic [63:0] fb_data;
	always_ff @(posedge clk) begin
		if (frame) direct <= set_direct;
		if (rst) direct <= 1'b0;
		fb_on <= direct || set_turn != 2'd0 || dual || ((set_stack || set_sizes || set_gap != 7'd0) && !toggle);
		one_w <= !fb_on ? (toggle ? 10'd256 : 10'd512) : set_sizes && !toggle && !dual ? fb_w[10:1] : fb_w[9:0];
		one_h <= !fb_on ? 10'd192 : set_sizes && !toggle && !dual ? fb_h[10:1] : fb_h[9:0];
	end
	assign fb_dark = fb_on && (ds_rst || !fb_ready);  // (the framework blanks the other modes too)
	nds_layout u_layout (
		.clk,
		.on       (fb_on && !rst),
		.one      (toggle || dual),
		.stacked  (set_stack),
		.sizes    (set_sizes),
		.lower,
		.turn     (set_turn),
		.gap      (set_gap),
		.px_valid,
		.px_eng,
		.px_line,
		.px_x,
		.px_rgb,
		.disp_swap(px_swap),
		.cur_on,
		.cur_down (pen),
		.cur_red  (locked && pen),
		.cur_x,
		.cur_y,
		.wr_req   (fb_req),
		.wr_burst (fb_burst),
		.wr_addr  (fb_addr),
		.wr_data  (fb_data),
		.wr_next  (fb_next),
		.fb_ready,
		.fb_base,
		.fb_w,
		.fb_h,
		.fb_stride
	);

	// Direct Video bypasses the HDMI scaler. Read the same finished picture for an external one.
	wire         ddr_rst = rst || (ds_rst && bs == B_RUN);
	logic        dv_req, dv_ack, dv_valid;
	logic [28:0] dv_addr;
	logic [31:0] dv_data;
	logic        dv_ce, dv_hs, dv_vs, dv_hb, dv_vb;
	logic [ 7:0] dv_r, dv_g, dv_b;
	nds_direct u_direct (
		.clk,
		.rst     (ddr_rst),
		.on      (direct),
		.ready   (fb_ready && !ds_rst),
		.fb_base,
		.fb_w,
		.fb_h,
		.fb_stride,
		.dv_req,
		.dv_addr,
		.dv_ack,
		.dv_valid,
		.dv_data,
		.line_we (px_valid),
		.line_wa ({px_eng == px_swap, px_line[1:0], px_x}),
		.line_wd (px_rgb),
		.line_ra,
		.line_rd,
		.ce_pixel(dv_ce),
		.r       (dv_r),
		.g       (dv_g),
		.b       (dv_b),
		.hs      (dv_hs),
		.vs      (dv_vs),
		.hb      (dv_hb),
		.vb      (dv_vb)
	);
	assign direct_out = {dv_ce, dv_hs, dv_vs, !(dv_hb || dv_vb), dv_r, dv_g, dv_b};

	// ---------------------------------------------------------------- the DS
	logic        st_start, st_load, st_gone, st_ack, st_busy, st_ok, st_vm_ack, st_vm_rvalid, sd_vm_ack, sd_vm_rvalid;
	logic [ 3:0] st_page;
	// The video memory port leads to SDRAM or, for a save state's pages, to DDR3. Their answers take different times, and
	// the DS counts on one after another: two at once would be one word less, and it would wait for ever. So the port
	// changes sides only when no read is under way; the picture reads at any time.
	logic [ 3:0] st_at;    // the page in use
	logic        vm_out;   // a request shows, not taken yet
	logic [ 7:0] vm_owed;  // words still to come
	wire         st_on = st_at != 4'd0;
	wire         st_turn = st_page != st_at;
	wire         vm_go = vm_req && (vm_out || !st_turn);
	assign vm_ack    = sd_vm_ack || st_vm_ack;
	assign vm_rvalid = sd_vm_rvalid || st_vm_rvalid;
	logic [11:0] st_pages;
	logic        dd_ss_req, dd_ss_we, dd_ss_ack, dd_ss_rvalid;
	logic [ 2:0] dd_ss_n;
	logic [28:0] dd_ss_base;
	logic [22:2] dd_ss_addr;
	logic [ 3:0] dd_ss_be;
	logic [31:0] dd_ss_wdata, dd_ss_rdata;
	logic        hi_req, hi_we, hi_sel;
	logic [21:2] hi_addr;
	logic [ 3:0] hi_be;
	logic [31:0] hi_wdata;
	logic        mr_req, mr_we, mr_ack, mr_n8, mr_n16, mr_w4, mr_wnext, mr_rvalid;
	logic [24:2] mr_addr;
	logic [ 3:0] mr_be, vm_be, fr_be, sr_be;
	logic        wl_req, wl_we, wl_ack;
	logic [15:2] wl_addr;
	logic [ 3:0] wl_be;
	logic [31:0] wl_wdata, wl_rdata;
	logic        mn_req, mn_we, mn_ack;  // ... and with what else Main brings (nds_main)
	logic [15:2] mn_addr;
	logic [ 3:0] mn_be;
	logic [31:0] mn_wdata;
	logic [11:0] mic;
	logic        mic_use;
	logic [31:0] mr_wdata, mr_rdata, vm_wdata, vm_rdata, cw_data, fr_wdata, fr_rdata, sr_rdata, rg_wdata, rg_rdata;
	logic        cw_valid, sd_cw_ack, st_cw_ack, vm_req, vm_we, vm_blk, vm_half, vm_ack, vm_rvalid, hurry2d, sd_ready;
	logic [23:0] cw_addr, rg_waddr, rg_raddr;
	logic [ 1:0] cw_he, sr_sel;
	logic [ 8:0] cw_fill, sd_cw_pcnt, st_cw_n, rg_wfill, rg_wpcnt;
	logic        rg_wreq, rg_wack, rg_rreq, rg_rack, rg_rvalid, rg_wdrained, rg_hurry;
	logic [20:2] vm_addr;
	logic        fr_req, fr_we, fr_done, fr_last, fr_burst;
	logic [19:2] fr_addr;
	logic        sr_req, sr_we, sr_ack, ds_cr_req, ds_cr_we;
	logic [ 3:2] ds_cr_word;
	logic [31:0] ds_cr_wdata;
	logic [19:2] sr_addr;
	logic [ 7:0] sr_wd;
	logic [31:4] ds_cr_addr;
	logic [21:0] rum_t;  // each move is felt for 60 ms
	always_ff @(posedge clk) begin
		rum_t  <= ds_rst ? 22'd0 : rum_tick ? '1 : rum_t - 22'(rumble);
		rumble <= rum_t > 22'd1;
	end
	logic        ch_on, ch_busy;
	logic [ 3:0] ch_we;
	logic [11:2] ch_addr;
	logic [15:0] ch_d;
	logic        fs_req, fs_we, fs_ack;
	logic [23:2] fs_addr;
	logic [ 3:0] fs_be;
	logic [31:0] fs_wdata, fs_rdata;
	wire  [23:2] fs_at = {fs_addr[23:17] + nand_base[6:0], fs_addr[16:2]};  // in the 16 MiB at 0x3D000000, as nds_images
	logic        aud_step;
	logic [15:0] ds_l, ds_r;
	nds_audio u_audio (
		.clk,
		.rst  (ds_rst),
		.step (aud_step),
		.in_l (ds_l),
		.in_r (ds_r),
		.out_l(aud_l),
		.out_r(aud_r)
	);

	logic [2:0] sv_kind;
	always_comb
		case (save_size)
			21'h000200: sv_kind = 3'd1;
			21'h002000: sv_kind = 3'd2;
			21'h010000: sv_kind = 3'd3;
			21'h020000: sv_kind = 3'd4;
			21'h040000: sv_kind = 3'd5;
			21'h080000: sv_kind = 3'd6;
			21'h100000: sv_kind = 3'd7;
			default:    sv_kind = 3'd0;
		endcase

	// Main sends the time only once, while the core is still in reset. The DS starts later, and again after each
	// reset: the seconds in between count too, whatever rst does.
	logic        rtc_q = 1'b0, rtc_have = 1'b0;
	logic [25:0] rtc_part = '0;
	logic [31:0] rtc_since = '0;
	always_ff @(posedge clk) begin
		rtc_q    <= rtc[64];
		rtc_part <= rtc_part + 26'd1;
		if (rtc_part == 26'(SECOND - 1)) begin
			rtc_part  <= '0;
			rtc_since <= rtc_since + 32'(rtc_have);
		end
		if (rtc[64] != rtc_q) begin
			rtc_have  <= 1'b1;
			rtc_part  <= '0;
			rtc_since <= '0;
		end
	end

	nds_top u_ds (
		.clk,
		.clk_cpu    (1'b0),
		.clk_2x,
		.clk_sys_e,
		.rst        (ds_rst),
		.rst_3d     (ds_rst),
		.go         (sd_ready),
		.rom_size   (have[3] ? rom_size : 32'd0),
		.rom_end    (have[3] ? rom_end : 32'd0),
		.fw_half,
		.dsi_game   (dsi_runs),
		.mem_dirty  (MEM_DIRTY),
		// a save's size names its chip, for games the boot program does not know
		.save_info  (dsi_runs ? {1'b1, dsi_chip, 4'd0} : {4'd0, sv_kind != 3'd0, sv_kind}),
		.sv_loaded  (save_size),
		.sv_new,
		.sv_wr      (),
		.sv_fill,
		.sv_dsi,
		.gba_on,
		.gba_wr     (),
		.rumble     (rum_tick),
		.save_type  (),
		.nand_base  (flash8 ? 10'd0 : nand_base),
		.flash8,
		.fs_req,
		.fs_we,
		.fs_addr,
		.fs_be,
		.fs_wdata,
		.fs_ack,
		.fs_rdata,
		.clk_74a    (clk),
		.ss_start   (st_start),
		.ss_load    (st_load),
		.ss_rn      (1'b1),
		.ss_other   (1'b0),
		.ss_tsv     (1'b0),
		.ss_tack    (1'b0),
		.ss_fls     (1'b0),
		.ss_prq     (1'b0),
		.ss_gone    (st_gone),
		.ss_svw     (sv_pending),
		.ss_blk     (),
		.ss_rerun   (),
		.sst_ack    (st_ack),
		.sst_busy   (st_busy),
		.sst_ok     (st_ok),
		.sst_err    (),
		.ss_run     (),
		.ss_prog    (),
		.ss_took    (),
		.ss_pages   (st_pages),
		.ss_page    (st_page),
		.lid        (lid || set_lid),
		.blow,
		.keys,
		.pen,
		.pen_x      (cur_x),
		.pen_y      (cur_y),
		.fw_boot    (use_menu),
		.rtc_valid  (1'b1),
		.rtc_date   ({8'h20, rtc[47:40], rtc[39:32], rtc[31:24]}),
		.rtc_time   ({8'h00, rtc[23:0]}),
		.rtc_since,
		.mr_req,
		.mr_we,
		.mr_addr,
		.mr_be,
		.mr_wdata,
		.mr_ack,
		.mr_n8,
		.mr_n16,
		.mr_w4,
		.mr_wnext,
		.mr_rvalid,
		.mr_rdata,
		.cw_valid,
		.cw_cap     (),
		.cw_addr,
		.cw_data,
		.cw_he,
		.cw_ack     (sd_cw_ack || st_cw_ack),
		.cw_fill,
		.cw_pcnt    (sd_cw_pcnt + st_cw_n),
		.rg_wreq,
		.rg_waddr,
		.rg_wdata,
		.rg_wack,
		.rg_rreq,
		.rg_raddr,
		.rg_rack,
		.rg_rvalid,
		.rg_rdata,
		.rg_wdrained,
		.rg_wfill,
		.rg_wpcnt,
		.rg_wlast   (),
		.rg_hurry,
		.vm_req,
		.vm_we,
		.vm_blk,
		.vm_half,
		.vm_tex     (),
		.vm_addr,
		.vm_be,
		.vm_wdata,
		.vm_ack,
		.vm_rvalid,
		.vm_rdata   (st_vm_rvalid ? dd_ss_rdata : vm_rdata),
		.fr_req,
		.fr_pre     (),
		.fr_we,
		.fr_addr,
		.fr_be,
		.fr_wdata,
		.fr_done,
		.fr_last,
		.fr_burst,
		.fr_rdata,
		.sr_req,
		.sr_sel,
		.sr_addr,
		.sr_ack,
		.sr_rdata,
		.sr_we,
		.sr_wd,
		.sr_be,
		.cr_req     (ds_cr_req),
		.cr_we      (ds_cr_we),
		.cr_addr    (ds_cr_addr),
		.cr_word    (ds_cr_word),
		.cr_wdata   (ds_cr_wdata),
		.cr_ack     (cr_ack && !hd_req),
		.cr_rvalid  (cr_rvalid),
		.cr_rdata   ((have_game || cr_gba) && !cr_none ? cr_rdata : 32'hFFFF_FFFF),  // DDR3 may still hold an earlier game
		.px_valid,
		.px_eng,
		.px_line,
		.px_x,
		.px_rgb,
		.line_start (),
		.vcount     (),
		.powcnt1    (),
		.disp_swap,
		.aud_valid  (),
		.wl_req,
		.wl_we,
		.wl_addr,
		.wl_be,
		.wl_wdata,
		.wl_ack,
		.wl_rdata,
		.mic,
		.mic_use,
		.aud_step,
		.aud_l      (ds_l),
		.aud_r      (ds_r),
		.rs_pend    (1'b0),
		.ss_busy    (),
		.ch_on      (ch_on && !dsi_game),  // (there a stray code could reach the save and our ARM7 program)
		.ch_busy,
		.pwr_off,
		.gba_start,
		.no_key,
		.running    (),
		.hurry2d
	);

	// ---------------------------------------------------------------- microphone, gyro and touchpad, by Main
	nds_main u_main (
		.clk,
		.rst     (ds_rst),
		.frame,
		.set_gyro,
		.set_tilt,
		.set_pad,
		.mic_use,
		.mic,
		.gyro_x,
		.gyro_y,
		.pad_on,
		.pad_down,
		.pad_x,
		.pad_y,
		.wf_req  (wl_req),
		.wf_we   (wl_we),
		.wf_addr (wl_addr),
		.wf_be   (wl_be),
		.wf_wdata(wl_wdata),
		.wf_ack  (wl_ack),
		.wl_req  (mn_req),
		.wl_we   (mn_we),
		.wl_addr (mn_addr),
		.wl_be   (mn_be),
		.wl_wdata(mn_wdata),
		.wl_ack  (mn_ack),
		.wl_rdata
	);

	// ---------------------------------------------------------------- cheats
	nds_cheats u_cheats (
		.clk,
		.rst,
		.ds_rst,
		.restored(st_note == 3'd2),
		.frame,
		.busy    (ch_busy),
		.download(ioctl_download),
		.index   (ioctl_index),
		.wr      (ioctl_wr),
		.addr    (ioctl_addr),
		.d       (ioctl_dout),
		.mine    (ch_file),
		.hold    (ch_wait),
		.run     (ch_on),
		.we      (ch_we),
		.a       (ch_addr),
		.q       (ch_d)
	);

	// ---------------------------------------------------------------- save states
	always_ff @(posedge clk) begin
		vm_out  <= vm_go && !vm_ack;
		vm_owed <= vm_owed + (vm_go && vm_ack && !vm_we ? vm_blk ? vm_half ? 8'd4 : 8'd8 : 8'd1 : 8'd0) - {7'd0, vm_rvalid && vm_owed != 8'd0};  // (words may still come after a reset)
		if (!vm_go && vm_owed == 8'd0) st_at <= st_page;
		if (ds_rst) begin
			vm_out  <= 1'b0;
			vm_owed <= 8'd0;
			st_at   <= 4'd0;
		end
	end
	nds_states u_states (
		.clk,
		.rst      (ds_rst),
		.run      (bs == B_RUN && have_game),
		.save     (ss_save),
		.load     (ss_restore),
		.slot     (ss_slot),
		.notice   (st_note),
		.ss_start (st_start),
		.ss_load  (st_load),
		.ss_gone  (st_gone),
		.sst_ack  (st_ack),
		.sst_busy (st_busy),
		.sst_ok   (st_ok),
		.pages    (st_pages),
		.vm_req   (vm_go && st_on),
		.vm_we,
		.vm_blk,
		.vm_half,
		.page     (st_at[3] ? {1'b0, st_at[2:0]} : {1'b0, st_at[2:0]} + 4'd7),
		.vm_addr  (vm_addr[18:2]),
		.vm_be,
		.vm_wdata,
		.vm_ack   (st_vm_ack),
		.vm_rvalid(st_vm_rvalid),
		.cw_req   (cw_valid && st_on && !st_turn),
		.cw_addr  (cw_addr[16:0]),
		.cw_data,
		.cw_he,
		.cw_ack   (st_cw_ack),
		.cw_n     (st_cw_n),
		.dd_req   (dd_ss_req),
		.dd_we    (dd_ss_we),
		.dd_n     (dd_ss_n),
		.dd_base  (dd_ss_base),
		.dd_addr  (dd_ss_addr),
		.dd_be    (dd_ss_be),
		.dd_wdata (dd_ss_wdata),
		.dd_ack   (dd_ss_ack),
		.dd_rvalid(dd_ss_rvalid),
		.dd_rdata (dd_ss_rdata)
	);

	// ---------------------------------------------------------------- memories
	// The SDRAM's spare client serves the upper half of the work RAM (nds_wram) and the save's file. The work
	// RAM goes first, but not into the middle of the other's access.
	wire  sv_req = im_req && !im_dd;
	logic sv_out;
	assign hi_sel = hi_req && !sv_out;
	always_ff @(posedge clk) sv_out <= !rst && sv_req && !hi_sel && !sd_im_ack;
	nds_sdram u_sdram (
		.clk,
		.clk_2x,
		.rst,
		.ready   (sd_ready),
		.mr_req,
		.mr_we,
		.mr_addr,
		.mr_be,
		.mr_wdata,
		.mr_n8,
		.mr_n16,
		.mr_w4,
		.mr_ack,
		.mr_wnext,
		.mr_rvalid,
		.mr_rdata,
		.vm_req  (vm_go && !st_on),
		.vm_we,
		.vm_blk,
		.vm_half,
		.vm_addr,
		.vm_be,
		.vm_wdata,
		.vm_hurry(hurry2d),
		.vm_ack  (sd_vm_ack),
		.vm_rvalid(sd_vm_rvalid),
		.vm_rdata,
		.cw_valid(cw_valid && !st_on && !st_turn),
		.cw_addr (cw_addr[18:0]),
		.cw_data,
		.cw_he,
		.cw_ack  (sd_cw_ack),
		.cw_fill,
		.cw_pcnt (sd_cw_pcnt),
		.im_req  (hi_sel || sv_req),
		.im_now  (hi_sel),
		.im_we   (hi_sel ? hi_we : im_we),
		.im_addr (hi_sel ? hi_addr : {1'b0, im_addr[20:2]}),
		.im_be   (hi_sel ? hi_be : 4'hF),
		.im_wdata(hi_sel ? hi_wdata : im_wdata),
		.im_ack  (sd_im_ack),
		.im_rdata(sd_im_rdata),
		.sd_a,
		.sd_ba,
		.sd_ras_n,
		.sd_cas_n,
		.sd_we_n,
		.sd_dq_o,
		.sd_dq_oe,
		.sd_dq_i
	);

	logic        bt_ack, fw_ack;
	logic [31:0] bt_rdata, fw_rdata;
	wire         sr_fw = sr_sel == 2'd2;
	assign sr_ack   = sr_fw ? fw_ack : bt_ack;
	assign sr_rdata = sr_fw ? fw_rdata : bt_rdata;
	// The ARM7's FIQ vector, which DS software does not use, branches to the save states' program at 0xE000.
	nds_wram u_wram (
		.clk,
		.rst     (ds_rst),
		.fr_req,
		.fr_we,
		.fr_addr,
		.fr_be,
		.fr_wdata,
		.fr_burst,
		.fr_done,
		.fr_last,
		.fr_rdata,
		.sr_req  (sr_req && !sr_fw),
		.sr_sel,
		.sr_addr,
		.sr_ack  (bt_ack),
		.sr_rdata(bt_rdata),
		.hi_ready(sd_ready),
		.moved,
		.hi_req,
		.hi_we,
		.hi_addr,
		.hi_be,
		.hi_wdata,
		.hi_ack  (sd_im_ack && hi_sel),
		.hi_rdata(sd_im_rdata),
		.ld_we   (bios_wr),
		.ld_7    (bios_7),
		.ld_addr (bios_a),
		.ld_data (bios_7 && bios_a == 12'd7 ? 32'hEA00_37F7 : bios_d),
		.ld_busy (bios_busy),
		.use_7   (use_bios[1]),
		.use_9   (use_bios[0]),
		.ch_we,
		.ch_addr,
		.ch_d
	);

	nds_ddr3 u_ddr3 (
		.clk,
		.rst      (ddr_rst),
		.rg_wreq,
		.rg_waddr (rg_waddr[15:0]),
		.rg_wdata,
		.rg_wack,
		.rg_wfill,
		.rg_wpcnt,
		.rg_wdrained,
		.rg_rreq,
		.rg_raddr (rg_raddr[15:0]),
		.rg_hurry,
		.rg_rack,
		.rg_rvalid,
		.rg_rdata,
		.cr_req   (hd_req || ld_req || (ds_cr_req && !ds_rst)),
		.cr_we    (ld_req || (ds_cr_we && !hd_req)),
		.cr_addr  (ld_req ? (ld_font ? {11'b110_0000_0000, font_a[19:4]} : {2'b00, ld_n[28:4]}) :
				   hd_req ? (&hw[3:2] ? 27'h23 : {hw[2], 2'b00, !hw[3]}) : ds_cr_addr[30:4]),
		.cr_word  (ld_req ? (ld_font ? font_a[3:2] : ld_n[3:2]) : ds_cr_word),
		.cr_wdata (ld_req ? ld_d : ds_cr_wdata),
		.cr_ack,
		.cr_rvalid,
		.cr_rdata,
		.fw_req   (sr_req && sr_fw && !ds_rst),
		.fw_we    (sr_we),
		.fw_addr  (sr_addr[17:2]),
		.fw_wd    (sr_wd),
		.fw_be    (sr_be),
		.fw_ack,
		.fw_rdata,
		.ss_req   (dd_ss_req),
		.ss_we    (dd_ss_we),
		.ss_n     (dd_ss_n),
		.ss_base  (dd_ss_base),
		.ss_addr  (dd_ss_addr),
		.ss_be    (dd_ss_be),
		.ss_wdata (dd_ss_wdata),
		.ss_ack   (dd_ss_ack),
		.ss_rvalid(dd_ss_rvalid),
		.ss_rdata (dd_ss_rdata),
		.wl_req   (mn_req && !ds_rst),
		.wl_we    (mn_we),
		.wl_addr  (mn_addr),
		.wl_be    (mn_be),
		.wl_wdata (mn_wdata),
		.wl_ack   (mn_ack),
		.wl_rdata,
		.fs_req   (fs_req && !ds_rst),
		.fs_we,
		.fs_addr  (fs_at),
		.fs_be,
		.fs_wdata,
		.fs_ack,
		.fs_rdata,
		.rst_im   (rst),
		.im_req   (df_req || (im_req && im_dd)),
		.im_we    (df_req || im_we),
		.im_nand  (im_nand && !df_req),
		.im_addr  (df_req ? df_at : im_addr),
		.im_wdata (df_req ? df_d : im_wdata),
		.im_ack   (dd_im_ack),
		.im_rdata (dd_im_rdata),
		.fb_req,
		.fb_burst,
		.fb_addr,
		.fb_data,
		.fb_next,
		.dv_req,
		.dv_addr,
		.dv_ack,
		.dv_valid,
		.dv_data,
		.DDRAM_BUSY,
		.DDRAM_BURSTCNT,
		.DDRAM_ADDR,
		.DDRAM_DOUT,
		.DDRAM_DOUT_READY,
		.DDRAM_RD,
		.DDRAM_DIN,
		.DDRAM_BE,
		.DDRAM_WE
	);
endmodule
