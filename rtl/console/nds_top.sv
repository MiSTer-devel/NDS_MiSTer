// The DS system: both CPUs, DMA and system I/O, main RAM and WRAM paths, VRAM, the 2D and 3D engines,
// sound, the game card, SPI and RTC. Memories, the card ROM, video, audio and input are outside, on the
// ports below.
//
// Request ports hold a request and its fields until the one-clock ack (or done). The request is still high
// in that clock, so the far side must not take it twice. Read data on an rvalid strobe follows the ack by
// at least one clock.
//
// Start: after rst, once go is high, BIOS9, BIOS7, the boot ROM and the save state program are copied from
// the boot image (sr_*) into the external SRAM (fr_*). Then both CPUs leave reset (running).
module nds_top #(
	parameter integer G3D_SWL = 15
) (
	// 67.03 MHz, twice the DS bus clock; everything here is on it but the save state handshake (clk_74a)
	input  logic  clk,
	input  logic  clk_cpu,    // not used in this module
	input  logic  clk_2x,     // 2 x clk, phase aligned, for double-pumped RAMs
	input  logic  clk_sys_e,  // clk 1 ns early, for the ARM9 instruction tag RAM
	input  logic  rst,        // active high
	input  logic  rst_3d,     // reset of the 3D engine
	input  logic  go,         // the boot image can be read
	// The loaded game and its saves. All are static before the CPUs start, except sv_wr, sv_fill and save_type.
	input  logic [31:0] rom_size,   // bytes of the game card's chip, a power of two
	input  logic [31:0] rom_end,    // ... of the game's file in it
	input  logic        fw_half,    // the firmware image is 128 KiB, mirrored over the 256 KiB flash
	input  logic        dsi_game,   // the card is a DSi's download game, and the memories for one are there
	input  logic        mem_dirty,  // main RAM and VRAM power up random: the boot program clears them
	input  logic [ 7:0] save_info,  // {tables valid, type, save file size valid, type}
	input  logic [20:0] sv_loaded,  // bytes of the save file already in save memory
	input  logic        sv_new,     // one clock, in reset: another game's save memory
	output logic        sv_wr,      // one clock per word written to save memory
	output logic        sv_fill,    // the card is filling a blank chip
	output logic        sv_dsi,     // the save memory's request on vm_* is a DSi game's: any write is a save
	output logic [ 2:0] save_type,  // 0 none, 1-4 EEPROM, 5-7 FLASH (nds_cart)
	input  logic [26:17] nand_base, // the card is NAND flash (nds_nand): where its save starts; 0: it is not
	// The card's save chip is 8 MiB of FLASH. Its memory is outside, filled before the start: a word, held until
	// fs_ack; a read's word with it
	input  logic        flash8,
	output wire         fs_req,
	output wire         fs_we,
	output wire  [23:2] fs_addr,
	output wire  [ 3:0] fs_be,
	output wire  [31:0] fs_wdata,
	input  logic        fs_ack,
	input  logic [31:0] fs_rdata,
	// GBA slot (nds_gbaslot): a GBA game, its save already in the VRAM port's memory, or a Rumble Pak
	input  logic        gba_on,     // a GBA game is in the slot; static while the DS runs
	output logic        gba_wr,     // one clock per word written to its save
	output logic        rumble,     // one clock each time the Rumble Pak's actuator moves
	// Save states (nds_ss). The host side of the handshake is on clk_74a, its own clock. A save or load
	// request (ss_start, ss_load) is acknowledged on sst_ack, shows sst_busy and ends with sst_ok or sst_err.
	input  logic        clk_74a,
	input  logic        ss_start,  // save a state
	input  logic        ss_load,   // load a state
	input  logic        ss_rn,     // low: the host holds the core in reset
	input  logic        ss_other,  // the host has gone on to another command
	input  logic        ss_tsv,    // a save-file flush command is in flight
	input  logic        ss_tack,   // ... and has been acknowledged
	input  logic        ss_fls,    // the flush's run starts
	input  logic        ss_prq,    // the host reads a save slot itself
	input  logic        ss_gone,   // the DS did not take the load in time: ends as an error
	input  logic        ss_svw,    // (clk) the game's save is not on storage yet: no save state for now
	output logic        ss_blk,    // start no new save flush
	output logic        ss_rerun,  // run the flush once more
	output logic        sst_ack,
	output logic        sst_busy,
	output logic        sst_ok,
	output logic        sst_err,
	output logic        ss_run,    // a save is done: the host's read starts over at the state buffer
	output logic        ss_prog,   // (clk) the save state program runs, or has finished
	output logic        ss_took,   // (clk) the program holds the lid closed
	output logic [11:0] ss_pages,  // (clk) state size in 2 KiB pages, stable after the answer
	output logic [ 3:0] ss_page,   // (clk) 512 KiB page of the VRAM port's RAM: 0 VRAM, else state buffer (nds_ss)
	// Controls
	input  logic        lid,        // 1: closed
	input  logic        blow,       // 1: blowing into the microphone
	input  logic [11:0] mic,        // what it hears otherwise; 800h is silence
	output logic        mic_use,    // one clock: the game took a sample
	input  logic [11:0] keys,       // 1: pressed; bit 0 up: A B Select Start Right Left Up Down R L X Y
	input  logic        pen,        // 1: touching
	input  logic [ 7:0] pen_x,      // 0-255
	input  logic [ 7:0] pen_y,      // 0-191
	input  logic        fw_boot,    // start through the firmware instead of booting the game directly
	input  logic        rtc_valid,  // date and time below are set, and stay
	input  logic [31:0] rtc_date,   // BCD 0xYYYYMMDD
	input  logic [31:0] rtc_time,   // BCD 0x00HHMMSS
	input  logic [31:0] rtc_since,  // seconds that have passed since then
	// Main RAM (4 MiB; for a DSi's game 16, its address bits 23:22 on mr_addr[24:23]) and, with mr_addr[22], the
	// 3D engine's polygon store. mr_addr is a word address. One request at a time (nds_mr_arb): it ends with mr_ack for a write, with its last word for a
	// read.
	// - read: after mr_ack the words come on mr_rvalid: 4 from the aligned 16 bytes; with mr_n8, 8 of the
	//   32-byte line, starting at mr_addr and wrapping (ARM9 line fills are critical word first); with mr_n16
	//   too, 16 from the aligned 64 bytes
	// - write: one word with mr_be, taken at mr_ack
	// - block write (mr_we with mr_n8): 8 words of a 32-byte line, or with mr_w4 4 of a 16-byte one, all
	//   bytes. Each mr_wnext takes mr_wdata, and the next word is there the clock after; mr_addr may step
	//   with the words. mr_ack with the last or later
	output logic        mr_req,
	output logic        mr_we,
	output logic [24:2] mr_addr,
	output logic [ 3:0] mr_be,
	output logic [31:0] mr_wdata,
	input  logic        mr_ack,
	output logic        mr_n8,
	output logic        mr_n16,
	output logic        mr_w4,
	input  logic        mr_wnext,
	// VRAM words to be queued for writing: display capture (cw_cap) and posted CPU writes. cw_addr is a word
	// address as vm_addr; cw_valid is held until cw_ack.
	output logic        cw_valid,
	output logic        cw_cap,  // the word is a captured one
	output logic [23:0] cw_addr,
	output logic [31:0] cw_data,
	output logic [ 1:0] cw_he,   // halfwords to write: {high, low}
	input  logic        cw_ack,
	// Words waiting, and words that have left (mod 512): VRAM reads hold back until theirs is in memory. Both
	// must be from the same view, and a word does not count in the clock that takes it.
	input  logic [ 8:0] cw_fill,
	input  logic [ 8:0] cw_pcnt,
	// The 3D engine's line buffers in external RAM (word addresses).
	// - write: blocks of 8 consecutive words. rg_wreq is held and each rg_wack takes one word; rg_waddr and
	//   rg_wdata then show the next
	// - read: rg_rreq until rg_rack, then 8 words on rg_rvalid
	// Reads may overtake the writes: rg_wfill and rg_wpcnt are to them what cw_fill and cw_pcnt are to the cw_*
	// words. rg_wdrained: every word so far is in memory.
	output logic        rg_wreq,
	output logic [23:0] rg_waddr,
	output logic [31:0] rg_wdata,
	input  logic        rg_wack,
	output logic        rg_rreq,
	output logic [23:0] rg_raddr,
	input  logic        rg_rack,
	input  logic        rg_rvalid,
	input  logic [31:0] rg_rdata,
	input  logic        rg_wdrained,
	input  logic [ 8:0] rg_wfill,
	input  logic [ 8:0] rg_wpcnt,
	input  logic        mr_rvalid,  // mr_*'s read strobe
	input  logic [31:0] mr_rdata,
	// The WiFi block's mailbox, 64 KiB of memory shared with the host (nds_wifi): a word, held until wl_ack; a
	// read's word with it
	output logic        wl_req,
	output logic        wl_we,
	output logic [15:2] wl_addr,
	output logic [ 3:0] wl_be,
	output logic [31:0] wl_wdata,
	input  logic        wl_ack,
	input  logic [31:0] wl_rdata,
	// VRAM (656 KiB), the GBA game's save (128 KiB at 0x0C0000), the WiFi block's memory (0x0F0000) and save
	// memory (1 MiB at 0x100000), as one word address space (nds_vram). vm_req is held until vm_ack.
	// - write (vm_we): one word with vm_be, taken at vm_ack
	// - single read: one word on vm_rvalid
	// - block read (vm_blk): 8 words of the aligned 32 bytes, or with vm_half 4 of the aligned 16, on
	//   vm_rvalid. Further block reads may be asked before the words are in; words return in request order
	output logic        vm_req,
	output logic        vm_we,
	output logic        vm_blk,
	output logic        vm_half,
	output logic        vm_tex,  // the block is a 3D texture or texture palette
	output logic [20:2] vm_addr,
	output logic [ 3:0] vm_be,
	output logic [31:0] vm_wdata,
	input  logic        vm_ack,
	input  logic        vm_rvalid,
	input  logic [31:0] vm_rdata,
	// External SRAM, 256 KiB (nds_fr_arb): shared WRAM, ARM7 WRAM, both BIOSes, the boot ROM and the save
	// state's copy of write-only registers. For a DSi's game two parts more: 0x40000 what its start needs
	// (sw/boot/dsi.c), 0x80000 512 KiB of extra work RAM. fr_req is held until fr_done (read data with it); the next access
	// may follow. fr_burst (reads): 4 words from fr_addr, wrapping in the aligned 16 bytes, one fr_done each,
	// fr_last with the fourth. fr_last is 1 for any single access.
	output logic        fr_req,
	output logic        fr_pre,  // a client owns the SRAM; set whenever fr_req is, maybe earlier
	output logic        fr_we,
	output logic [19:2] fr_addr,
	output logic [ 3:0] fr_be,
	output logic [31:0] fr_wdata,
	input  logic        fr_done,
	input  logic        fr_last,
	output logic        fr_burst,
	input  logic [31:0] fr_rdata,
	// The boot image and firmware flash, outside: sr_req is held until sr_ack (read data with it).
	// sr_sel: 0 BIOS9, 1 BIOS7, 2 firmware, 3 boot ROM (the save state program at its byte 32 KiB).
	// sr_we writes byte sr_wd at lane sr_be, firmware only. The boot image is read again at any time: the
	// game card takes its KEY1 table from BIOS7.
	output logic        sr_req,
	output logic [ 1:0] sr_sel,
	output logic [19:2] sr_addr,
	input  logic        sr_ack,
	input  logic [31:0] sr_rdata,
	output wire         sr_we,
	output wire  [ 7:0] sr_wd,
	output wire  [ 3:0] sr_be,
	// Card ROM: cr_addr is a 16-byte block. cr_req is held until cr_ack, then 4 words on cr_rvalid. With
	// bit 29 set it is the GBA game's ROM, at cr_addr[24:4]; with bit 30 a NAND card's save, at cr_addr[23:4].
	// Only that is written: one word, cr_word in the block, done with cr_ack. With both bits set it is the DSi
	// games' font, 1 MiB.
	output logic        cr_req,
	output logic        cr_we,
	output logic [31:4] cr_addr,
	output logic [ 3:2] cr_word,
	output logic [31:0] cr_wdata,
	input  logic        cr_ack,
	input  logic        cr_rvalid,
	input  logic [31:0] cr_rdata,
	// Video: a pixel a clock while px_valid, no back-pressure.
	output logic        px_valid,
	output logic        px_eng,      // 2D engine: 0 A, 1 B
	output logic [ 7:0] px_line,     // 0-191
	output logic [ 7:0] px_x,
	output logic [17:0] px_rgb,      // {B, G, R}, 6 bits each; black while that screen's backlight is off
	output logic        line_start,  // one clock at the start of each scanline
	output logic [ 8:0] vcount,      // 0-262
	output logic [15:0] powcnt1,     // the DS's POWCNT1
	output logic        disp_swap,   // 1: engine A is the upper screen (POWCNT1 bit 15, see below)
	// Audio, signed 16 bit, one pair about every 2,048 clocks (32.73 kHz)
	output logic        aud_valid,  // one clock: aud_l and aud_r are both new
	output logic        aud_step,   // every 2,048 clocks: the sound engine starts on the next pair
	output logic [15:0] aud_l,
	output logic [15:0] aud_r,
	input  logic        rs_pend,    // switched off, a restart follows: start no save state
	output logic        ss_busy,    // the save state program's mode
	input  logic        ch_on,      // (clk) cheats: a list is there (sw/cheats)
	output logic        ch_busy,    // the ARM7 works through it, or is about to
	output logic        pwr_off,    // one clock: the game switched the console off
	output logic        gba_start,  // one clock: the DS's menu starts the GBA game (HALTCNT 40h), which we can't
	output logic        no_key,     // one clock: the start-up program could not decrypt the game (0xF04 bit 10)
	output logic        running,    // loaded and out of reset
	output logic        hurry2d,    // the 2D engine is late: serve its VRAM blocks first
	output logic        rg_wlast,   // always 0
	output logic        rg_hurry    // the 3D line read is late: serve it first
);

	// Write monitor for simulation traces
	logic        mon_we;

	logic [31:0] mon_addr;

	logic        tick;  // high every other clock: the 33.51 MHz enable
	always_ff @(posedge clk) tick <= rst ? 1'b0 : !tick;
	// ---------------------------------------------------------------- BIOS loader
	// Copies the boot image into the SRAM: BIOS9 (1K words, sr_sel 0), BIOS7 (4K, 1), the boot ROM
	// (2K, 3) and the save state program (4K, 3, at 32 KiB). One word is read, then written (nds_fr_arb).

	logic ld_busy, ld_done, ld_sel, ld_bt, ld_ss;
	logic [11:0] ld_a;
	logic        ld_we;
	logic [31:0] ld_d;
	logic fw_req, fw_ack;
	logic [17:2] fw_addr;
	logic        lw_done;
	always_ff @(posedge clk) begin
		ld_we <= 1'b0;
		if (rst) begin
			ld_busy <= 1'b0;
			ld_done <= 1'b0;
			ld_sel  <= 1'b0;
			ld_bt   <= 1'b0;
			ld_ss   <= 1'b0;
			ld_a    <= 12'd0;
		end else if (!ld_done) begin
			if (!ld_busy) begin
				if (go) ld_busy <= 1'b1;
			end else if (sr_ack) begin
				ld_we <= 1'b1;
				ld_d  <= sr_rdata;
			end else if (lw_done) begin
				if (!ld_sel && ld_a == 12'd1023) begin
					ld_sel <= 1'b1;
					ld_a   <= 12'd0;
				end else if (ld_sel && !ld_bt && ld_a == 12'd4095) begin
					ld_bt <= 1'b1;
					ld_a  <= 12'd0;
				end else if (ld_bt && !ld_ss && ld_a == 12'd2047) begin
					ld_ss <= 1'b1;
					ld_a  <= 12'd0;
				end else if (ld_ss && ld_a == 12'd4095) begin
					ld_done <= 1'b1;
					ld_busy <= 1'b0;
				end else ld_a <= ld_a + 12'd1;
			end
		end
	end
	// A word waits for its SRAM write; the next read holds off
	logic lw_v;
	always_ff @(posedge clk)
		if (rst) lw_v <= 1'b0;
		else if (ld_we) lw_v <= 1'b1;
		else if (lw_done) lw_v <= 1'b0;
	wire         ld_fin = ld_done && !lw_v && !ld_we;
	// After that the firmware flash and the game card (BIOS7 words for KEY1) share the port. The card goes
	// first, but not while a flash request is out.
	wire         kb_req;
	wire  [13:2] kb_addr;
	logic        fw_out;
	wire         kb_sel = kb_req && !fw_out;
	wire         kb_ack = !ld_busy && kb_sel && sr_ack;
	always_ff @(posedge clk) fw_out <= !rst && !ld_busy && !kb_sel && fw_req && !sr_ack;
	assign sr_req  = ld_busy ? !lw_v && !ld_we : kb_sel || fw_req;
	assign sr_sel  = ld_busy ? (ld_bt ? 2'd3 : {1'b0, ld_sel}) : kb_sel ? 2'd1 : 2'd2;
	assign sr_addr = ld_busy ? {4'd0, ld_ss, 1'b0, ld_a} : kb_sel ? {6'd0, kb_addr} : {2'd0, fw_addr};
	assign fw_ack  = !ld_busy && !kb_sel && sr_ack;
	wire fw_we;
	assign sr_we   = !ld_busy && !kb_sel && fw_we;
	assign running = ld_fin;

	// ---------------------------------------------------------------- CPUs
	logic b9_req, b9_we, b9_ack;
	logic [31:0] b9_addr, b9_wdata, b9_rdata;
	logic [3:0] b9_be;
	logic       b9_gx;
	logic [5:0] b9_cost;
	logic b9_lock, f7_lock, f7_more, lk9, lk7;
	logic f7_n8, f7_rvalid;

	// wake7: ARM7 HALTCNT, halted until IE & IF
	logic irq9, irq7, wake7;
	logic [1:0] dma_busy;
	logic       dm_wr7;

	logic       exmem_o7, exmem_g7, exmem_p7;
	logic [4:0] exmem_tm;
	logic       rcnt_irq;
	logic       rtc_add, rtc_adding;

	logic gb_req, gb_ack;
	logic [27:0] gb_addr;
	logic [31:0] gb_rdata;

	logic [1:0] wramcnt;
	logic vramcnt_chg;

	logic [31:0] boot_qa, boot_qb;

	assign boot_qa = 32'd0;
	assign boot_qb = 32'd0;

	// Save states (nds_ss)
	logic ss_trap, ss_mode, ss_ctrap;
	logic [ 6:0] ss_rd;
	logic [ 6:0] ss_gxpage;
	logic        ss_lid;
	logic [31:0] bootctl;
	wire         dsi = bootctl[9];  // a DSi's game runs
	logic        post9;  // the ARM9's POSTFLG
	logic        bios_lock;
	logic        cart_k1;  // the card is still in its KEY1 start-up
	logic        nand_save;  // a NAND card is on its save's side, which no save state keeps

	logic x7_req, x7_we, x7_done, x7_stores, x7_burst, fx_req, fx_we, fx_done, fr_inv;
	logic [17:2] x7_addr, fr_inv_a;
	logic [19:2] fx_addr;
	logic [3:0] x7_be, fx_be;
	logic [31:0] x7_wdata, fx_wdata;
	nds_fr_arb u_frarb (
		.clk,
		.rst,
		.l_req(lw_v),
		.l_addr(ld_ss ? {4'b1001, ld_a} :
				ld_bt ? {5'b01111, ld_a[10:0]} : ld_sel ? {4'b0110, ld_a} : {6'b011100, ld_a[9:0]}),
		.l_wdata(ld_d),
		.l_done(lw_done),
		.a_req(x7_req),
		.a_we(x7_we),
		.a_addr(x7_addr),
		.a_be(x7_be),
		.a_wdata(x7_wdata),
		.a_stores(x7_stores),
		.a_burst(x7_burst),
		.a_done(x7_done),
		.f_req(fx_req),
		.f_we(fx_we),
		.f_addr(fx_addr),
		.f_be(fx_be),
		.f_wdata(fx_wdata),
		.f_done(fx_done),
		.inv(fr_inv),
		.inv_addr(fr_inv_a),
		.fr_req,
		.fr_pre,
		.fr_we,
		.fr_addr,
		.fr_be,
		.fr_wdata,
		.fr_done,
		.fr_last,
		.fr_burst
	);

	// ARM7 accesses that go through the fabric
	logic f7_req, f7_we, f7_ack;
	logic [31:0] f7_addr, f7_wdata, f7_rdata;
	logic [3:0] f7_be;

	// The CPU reset is a register so it can use a global line; the CPUs leave reset a clock after the loader
	// ends. A copy per CPU is kept so each can be placed near its core.
	reg         cpu_rst_q = 1'b1;
	always_ff @(posedge clk) cpu_rst_q <= rst || !ld_fin;
	(* preserve, dont_merge *)reg cpu_rst9_q = 1'b1;
	(* preserve, dont_merge *)reg cpu_rst7_q = 1'b1;
	always_ff @(posedge clk) begin
		cpu_rst9_q <= rst || !ld_fin;
		cpu_rst7_q <= rst || !ld_fin;
	end
	logic b9_n8;
	logic b9_rvalid;

	logic b9_pre;
	// Asleep (HALTCNT C0h, with the lid closed): until an interrupt wakes the ARM7, the ARM9, the timers, sound and
	// all that the picture sets off stand still. A save state needs them, so a request for one suspends it.
	logic asleep;
	always_ff @(posedge clk) asleep <= !rst && ss_rd[2] && !wake7 && !ss_lid && !ss_rd[4] && !ss_rd[3] && ss_rd[1:0] == 2'd0;
	cpu_domain u_cpud (
		.dsi,
		.clk,
		.clk_2x,
		.clk_sys_e,
		.rst,
		.cpu_rst (cpu_rst_q),
		.cpu_rst9(cpu_rst9_q),
		.cpu_rst7(cpu_rst7_q),
		.run     ({!(dma_busy[1] || dm_wr7) || lk7, !asleep}),
		.irq     ({irq7, irq9}),
		.fiq     ({ss_trap || ss_ctrap, ss_trap}),
		.wake7,
		.wramcnt,
		.vram_chg(vramcnt_chg),
		.bios_lock,
		.b9_n8,
		.b9_rvalid,
		.b9_req,
		.b9_we,
		.b9_addr,
		.b9_wdata,
		.b9_be,
		.b9_gx,
		.b9_cost,
		.b9_lock,
		.b9_ack,
		.b9_pre,
		.b9_rdata,
		.boot_qa,
		.boot_qb,
		.x7_req,
		.x7_we,
		.x7_addr,
		.x7_be,
		.x7_wdata,
		.x7_stores,
		.x7_burst,
		.x7_done,
		.x7_rdata(fr_rdata),
		.fr_inv,
		.fr_inv_a,
		.f7_req,
		.f7_we,
		.f7_addr,
		.f7_be,
		.f7_wdata,
		.f7_lock,
		.f7_more,
		.f7_n8,
		.f7_rvalid,
		.f7_ack,
		.f7_rdata,
		.mon_we,
		.mon_addr
	);

	// ---------------------------------------------------------------- fabric
	logic sn_req, sn_we, sn_ack;
	logic [31:0] sn_addr, sn_wdata, sn_rdata;
	logic        snd_ack;
	logic [31:0] snd_rdata;
	logic dm_req, dm_we, dm_cpu, dm_size32, dm_ack, dm_pair, dm_new;
	logic [31:0] dm_addr, dm_wdata, dm_rdata, dm_dst, dm_src;
	logic dm_unit;
	logic dx_valid, dx_ready, dx_idle;  // DMA words posted to the geometry engine
	logic io_cr;
	logic io_req, io_pre, io_tmr, io_cpu, io_we, io_ack;
	logic gx_park, gxp_done;  // a parked read of the 3D registers (nds_fabric)
	logic [31:0] gxp_rdata;
	logic [ 3:0] io_be;
	logic [23:2] io_addr;
	logic [31:0] io_wdata, io_rdata;
	logic vc_req, vc_cpu, vc_we, vc_ack, vc_dma, vc_wack, vc_wpost, vc_n8, vc_rv;
	logic [23:2] vc_addr;
	logic [ 3:0] vc_be;
	logic [31:0] vc_wdata, vc_rdata;
	logic pal_we, oam_we;
	// Main RAM clients: the fabric (fm_) and the 3D polygon store (g3_)
	logic fm_req, fm_we, fm_ack, fm_rvalid, g3_req, g3_we, g3_ack, g3_rvalid, g3_urg;
	logic g3_n8, g3_w4, g3_wnext;
	logic fm_n8, fm_wnext;

	logic [23:2] fm_addr;
	wire         fm_w4;  // 4-word block write
	wire         fm_n16;  // 64-byte read-ahead for DMA
	wire  [ 1:0] dm_ln;
	logic [22:2] g3_addr;
	logic [ 3:0] fm_be;
	logic [31:0] fm_wdata, g3_wdata;
	nds_mr_arb u_mrarb (
		.clk,
		.rst,
		.a_req   (fm_req),
		.a_we    (fm_we),
		.a_addr  (fm_addr),
		.a_be    (fm_be),
		.a_wdata (fm_wdata),
		.a_ack   (fm_ack),
		.a_rvalid(fm_rvalid),
		.a_n8    (fm_n8),
		.a_w4    (fm_w4),
		.a_n16   (fm_n16),
		.a_wnext (fm_wnext),
		.b_req   (g3_req),
		.b_we    (g3_we),
		.b_addr  (g3_addr),
		.b_wdata (g3_wdata),
		.b_urg   (g3_urg),
		.b_n8    (g3_n8),
		.b_w4    (g3_w4),
		.b_ack   (g3_ack),
		.b_rvalid(g3_rvalid),
		.b_wnext (g3_wnext),
		.mr_req,
		.mr_we,
		.mr_addr,
		.mr_be,
		.mr_wdata,
		.mr_ack,
		.mr_rvalid,
		.mr_n8,
		.mr_n16,
		.mr_w4,
		.mr_wnext
	);
	logic [ 8:0] po_waddr;
	logic [31:0] po_wdata;
	logic [ 3:0] po_be;
	logic [31:0] pal_cq, oam_cq;
	logic oam_cre, oam_cgnt;
	logic       io_cart_hit;
	logic [2:0] io_cart_reg;
	assign ss_busy = ss_mode;
	assign ch_busy = ss_ctrap;
	assign ss_took = ss_lid;
	nds_ss u_ss (
		.st     (!post9 || bootctl[0] || cart_k1),
		.clk,
		.rst,
		.io_req,
		.io_we,
		.io_cpu,
		.io_be,
		.io_addr,
		.io_wdata,
		.rd_bits(ss_rd),
		.vbl    (line_start && vcount == 9'd192),
		.wake7,
		.k1     (cart_k1 || nand_save),
		.off    (rs_pend),
		.svw    (ss_svw || nand_save),
		.rn     (ss_rn),
		.other  (ss_other),
		.tsv    (ss_tsv),
		.tack   (ss_tack),
		.fls    (ss_fls),
		.prq    (ss_prq),
		.gone   (ss_gone),
		.blk    (ss_blk),
		.rerun  (ss_rerun),
		.lid    (ss_lid),
		.trap   (ss_trap),
		.ctrap  (ss_ctrap),
		.ch_on,
		.mode   (ss_mode),
		.page   (ss_page),
		.gxpage (ss_gxpage),
		.clk_74a,
		.start  (ss_start),
		.load   (ss_load),
		.ack    (sst_ack),
		.busy   (sst_busy),
		.ok     (sst_ok),
		.err    (sst_err),
		.pages  (ss_pages),
		.prog   (ss_prog),
		.rd_run (ss_run)
	);
	logic        gx_on;
	logic [15:0] io_rdlo;
	nds_fabric u_fab (
		.clk,
		.rst,
		.dsi,
		.wramcnt,
		.dm_req,
		.dm_we,
		.dm_cpu,
		.dm_size32,
		.dm_addr,
		.dm_src,
		.dm_pair,
		.dm_new,
		.dm_unit,
		.dm_ln,
		.dm_dst,
		.dx_valid,
		.dx_ready,
		.dx_idle,
		.dm_wdata,
		.dm_ack,
		.dm_wr7,
		.dm_rdata,
		.a9_req   (b9_req && (!dma_busy[0] || lk9)),
		.a9_we    (b9_we),
		.a9_addr  (b9_addr),
		.a9_be    (b9_be),
		.a9_gx    (b9_gx),
		.a9_cost  (b9_cost),
		.a9_lock  (b9_lock),
		.a9_lk    (lk9),
		.a9_wdata (b9_wdata),
		.a9_ack   (b9_ack),
		.a9_pre   (b9_pre),
		.a9_rdata (b9_rdata),
		.a9_n8    (b9_n8),
		.a9_rvalid(b9_rvalid),
		.a9_wnext (),
		.a7_req   (f7_req),
		.a7_we    (f7_we),
		.a7_addr  (f7_addr),
		.a7_be    (f7_be),
		.a7_wdata (f7_wdata),
		.a7_lock  (f7_lock),
		.a7_more  (f7_more && exmem_p7),
		.a7_n8    (f7_n8),
		.a7_rvalid(f7_rvalid),
		.a7_lk    (lk7),
		.a7_ack   (f7_ack),
		.a7_rdata (f7_rdata),
		.sn_req   (sn_req),
		.sn_we    (sn_we),
		.sn_addr  (sn_addr),
		.sn_wdata (sn_wdata),
		.sn_ack   (sn_ack),
		.sn_rdata (sn_rdata),
		.mr_req   (fm_req),
		.mr_we    (fm_we),
		.mr_addr  (fm_addr),
		.mr_be    (fm_be),
		.mr_wdata (fm_wdata),
		.mr_ack   (fm_ack),
		.mr_rvalid(fm_rvalid),
		.mr_rdata,
		.mr_n8    (fm_n8),
		.mr_w4    (fm_w4),
		.mr_n16   (fm_n16),
		.mr_wnext (fm_wnext),
		.ss_mode,
		.ss_win   (|ss_rd[1:0]),
		.ch_win   (ss_ctrap),
		.fx_req,
		.fx_we,
		.fx_addr,
		.fx_be,
		.fx_wdata,
		.fx_done,
		.fx_rdata (fr_rdata),
		.boot_q   (boot_qb),
		.io_cart_hit,
		.io_cart_reg,
		.io_req,
		.io_cr,
		.io_pre,
		.io_tmr,
		.io_cpu,
		.io_we,
		.io_be,
		.io_addr,
		.io_wdata,
		.io_ack,
		.io_rdata,
		.gx_park,
		.gxp_done,
		.gxp_rdata,
		.vr_req   (vc_req),
		.vr_cpu   (vc_cpu),
		.vr_dma   (vc_dma),
		.vr_we    (vc_we),
		.vr_addr  (vc_addr),
		.vr_be    (vc_be),
		.vr_wdata (vc_wdata),
		.vr_ack   (vc_ack),
		.vr_wack  (vc_wack),
		.vr_wpost (vc_wpost),
		.vr_n8    (vc_n8),
		.vr_rv    (vc_rv),
		.vr_rdata (vc_rdata),
		.gb_own7  (exmem_g7),
		.gb_req,
		.gb_addr,
		.gb_ack,
		.gb_rdata,
		.gx_on,
		.io_rdlo,
		.pow2d    ({powcnt1[9], powcnt1[1]}),
		.pal_we,
		.oam_we,
		.po_waddr,
		.po_wdata,
		.po_be,
		.pal_cq,
		.oam_cre,
		.oam_cgnt,
		.oam_cq,
		.mon_we,
		.mon_addr
	);

	// ---------------------------------------------------------------- I/O
	logic sys_req, disp_req, cart_req, spi_req, rtc_req, snd_req;
	logic [2:0] cart_reg;
	logic [31:0] sys_rdata, disp_rdata, cart_rdata, spi_rdata, rtc_rdata;
	logic [1:0] powcnt2, vramstat;
	logic [71:0] vramcnt;
	logic irq_key9, irq_key7, pen_down;
	logic [1:0] pow2d;  // POWCNT1 bits 9 and 1, for nds_disp
	logic gx_req, gx_ack, gx_ovf, gx_udf, gx_irq, gx_dma_low;
	logic dsi_req, dsi_ack;
	logic [31:0] dsi_rdata;
	logic wf_req, wf_ack, wf_irq;
	logic [31:0] wf_rdata;
	logic [31:0] gx_rdata;
	logic [15:0] disp3dcnt;
	logic [13:0] tsc_kx, tsc_ky, tsc_ox, tsc_oy;  // touch calibration, nds_io to nds_spi
	logic vr_wb_busy;  // acked VRAM writes still wait: nds_io holds a VRAMCNT write
	logic mrx_sel, mrx_req;  // nds_io's mirror words, kept in nds_sys's register RAM
	logic [3:0] mrx_i, mrx_be;
	logic [31:0] mrx_mk, mrx_or;
	// I/O read data is 0 except in its answer, so the sources can be ORed
	logic sys_rd;
	nds_io u_io (
		.clk,
		.rst,
		.io_pre,
		.io_cart_hit,
		.io_cart_reg,
		.mrs_o      (mrx_sel),
		.mrr_o      (mrx_req),
		.mri_o      (mrx_i),
		.mrb_o      (mrx_be),
		.mrm_o      (mrx_mk),
		.mrv_o      (mrx_or),
		.io_req,
		.io_cpu,
		.io_we,
		.io_be,
		.io_addr,
		.io_wdata,
		.io_ack,
		.io_rdata,
		.sys_rd,
		.gx_on,
		.io_rdlo,
		.sys_req,
		.sys_rdata,
		.disp_req,
		.disp_rdata,
		.cart_req,
		.cart_reg,
		.cart_rdata,
		.spi_req,
		.spi_rdata,
		.rtc_req,
		.rtc_rdata,
		.snd_req,
		.snd_ack,
		.snd_rdata,
		.gx_req,
		.gx_ack,
		.gx_rdata,
		.gx_park,
		.gxp_done,
		.gxp_rdata,
		.gx_ovf,
		.gx_udf,
		.disp3dcnt_o(disp3dcnt),
		.tsc_kx,
		.tsc_ky,
		.tsc_ox,
		.tsc_oy,
		.dsi_req,
		.dsi_ack,
		.dsi_rdata,
		.wf_req,
		.wf_ack,
		.wf_rdata,
		.keys,
		.pen_down,
		.ss_rd,
		.lid_closed (lid || ss_lid),
		.mem_dirty,
		.dsi_game,
		.fw_boot,
		.save_info,
		.rtc_valid,
		.rtc_date,
		.rtc_time,
		.rtc_add,
		.rtc_adding,
		.vramstat,
		.vr_busy    (vr_wb_busy),
		.powcnt1,
		.pow2d,
		.powcnt2,
		.exmem_o    (exmem_o7),
		.exmem_g7,
		.exmem_p7,
		.exmem_tm,
		.rcnt_irq,
		.wramcnt,
		.vramcnt,
		.vramcnt_chg,
		.bootctl,
		.post9,
		.bios_lock,
		.irq_key9,
		.irq_key7
	);

	// display
	logic [1:0] irq_vbl, irq_hbl, irq_vct;

	logic dma_vbl, dma_hbl, dma_dst, dma_dstop, dma_mm, dma_mmstop;
	logic hb_regs, hb_mem;
	logic g_req, g_ack, g_rvalid, d_req, d_ack, d_rvalid, t_req, t_ack, t_rvalid;
	logic t_half, g_half;
	logic [1:0] t_word;
	gpu2d_pkg::blk_t g_blk, d_blk, t_blk;
	logic [1:0] d_word, g_word;
	logic l3d_go;
	logic [7:0] l3d_line, l3d_raddr;
	logic [31:0] l3d_rdata;
	logic [63:0] g_rdata;
	logic cap_we, cap_ready;
	assign cw_cap = !cap_ready;

	logic [17:0] cap_addr;
	logic [15:0] cap_data;
	// Banks A-D mapped as LCDC (display capture and VRAM display sources)
	wire [3:0] lcdc_ab = {
		vramcnt[31] && vramcnt[26:24] == 3'd0,
		vramcnt[23] && vramcnt[18:16] == 3'd0,
		vramcnt[15] && vramcnt[9:8] == 2'd0,
		vramcnt[7] && vramcnt[1:0] == 2'd0
	};

	// A CPU or DMA write to VRAM, for the 2D engine's cache restart
	wire vc_wr = (vc_req && vc_we && vc_ack) || vc_wpost;
	wire vc_vbl = vcount >= 9'd192;
	// The 3D caches restart only on a VRAMCNT change: CPU and DMA writes reach the ARM7, BG, OBJ and LCDC
	// views only, never a bank mapped as texture or texture palette
	wire g3d_flush = vramcnt_chg;

	`define ABL_AREQ d_req
	`define ABL_DACK d_ack
	`define ABL_DRV d_rvalid
	`define ABL_VRD g_rdata

	logic [1:0] bl_off, eng_dark;  // backlight off: by screen {upper, lower}, by engine {B, A}
	wire hurry2d_a;  // a copy of hurry2d for the block arbiter
	nds_disp u_disp (
		.hurry2d,
		.hurry2d_a,
		.clk,
		.rst,
		.w_v       (vc_wr),
		.w_arm7    (vc_cpu),
		.w_view    (vc_addr[23:21]),
		.w_vbl     (vc_vbl),
		.w_chg     (vramcnt_chg),
		.io_req    (disp_req),
		.io_cpu,
		.io_we,
		.io_be,
		.io_addr   (io_addr[12:2]),
		.io_wdata,
		.io_rdata  (disp_rdata),
		.powcnt1   ({powcnt1[15:10], pow2d[1], powcnt1[8:2], pow2d[0], powcnt1[0]}),
		.lcdc_ab,
		.vcount,
		.line_start,
		.irq_vblank(irq_vbl),
		.irq_hblank(irq_hbl),
		.irq_vcount(irq_vct),
		.dma_vblank(dma_vbl),
		.dma_hblank(dma_hbl),
		.hb_regs,
		.hb_mem,
		.dma_dstart(dma_dst),
		.dma_dstop,
		.dma_mm,
		.dma_mmstop,
		.vr_req    (d_req),
		.vr_blk    (d_blk),
		.vr_word   (d_word),
		.vr_ack    (`ABL_DACK),
		.vr_rvalid (`ABL_DRV),
		.vr_rdata  (`ABL_VRD),
		.l3d_go,
		.l3d_line,
		.l3d_raddr,
		.l3d_rdata,
		.cap_we,
		.cap_addr,
		.cap_data,
		.cap_ready,
		.pal_we,
		.oam_we,
		.po_waddr,
		.po_wdata,
		.po_be,
		.pal_cq,
		.oam_cre,
		.oam_cgnt,
		.oam_cq,
		.px_valid,
		.px_eng,
		.px_line,
		.px_x,
		.px_rgb,
		.eng_dark
	);

	// Which screen is upper, for a late 3D frame. Dual-screen 3D games flip POWCNT1 bit 15 every frame, so
	// each 3D frame belongs with one value of it. If the 3D engine finishes a swap late, its frame shows
	// a frame late and the live bit would put it on the other screen. So each swap taken at VBlank is tagged
	// with the display frame it is due in; the tag follows the polygon bank through sorting and drawing,
	// and a frame showing 3D older than the newest swap uses bit 15 as it was at line 0 of the tagged frame.
	// Otherwise the live bit is used. The choice is made at line 0 and held for the frame.
	logic g3_swtake, g3_swdone, g3_frgo;
	logic [2:0] sr_fc;  // frames, counted at line 0
	logic [7:0] sr_bh;  // POWCNT1 bit 15 at each frame's line 0, by sr_fc
	logic [2:0] sr_q[0:3];  // tags of swaps taken and not yet sorted
	logic [2:0] sr_n;
	logic sr_ovf;  // more than 4 of them: use the live bit until drained
	logic [2:0] sr_rt, sr_st, sr_dt;  // tag of: the last sorted bank, the drawn frame, the last swap
	logic sr_rv, sr_sv, sr_dv, sr_fg;
	logic sr_fl, sr_fb;  // this frame is late, and its bit 15
	wire       sr_l0 = line_start && vcount == 9'd0;
	wire [2:0] sr_lag = sr_dt - sr_st;
	wire       sr_late = sr_fg && sr_sv && sr_dv && !sr_ovf && sr_lag != 3'd0 && sr_lag < 3'd4;

	// Engine A is the upper screen while disp_swap is set. POWCNT1 bit 0 clear (LCDs unpowered, as for ~80
	// frames of the BIOS start) darkens both screens.
	always_ff @(posedge clk) eng_dark <= (disp_swap ? {bl_off[0], bl_off[1]} : bl_off) | {2{!powcnt1[0]}};

	assign disp_swap = sr_fl ? sr_fb : powcnt1[15];
	always_ff @(posedge clk) begin
		if (rst) begin
			sr_fc  <= 3'd0;
			sr_n   <= 3'd0;
			sr_ovf <= 1'b0;
			sr_rv  <= 1'b0;
			sr_sv  <= 1'b0;
			sr_dv  <= 1'b0;
			sr_fg  <= 1'b0;
			sr_fl  <= 1'b0;
		end else begin
			if (sr_l0) begin
				sr_fc <= sr_fc + 3'd1;
				sr_fg <= 1'b0;

				sr_fl <= sr_late;

				sr_fb <= sr_bh[sr_st];
			end
			if (g3_swtake) begin
				sr_dt <= sr_fc + 3'd1;
				sr_dv <= 1'b1;
			end
			if (g3_swtake) begin
				// A take pushes and a sort's end pops; never both at once, as a sort ends long after its take
				if (sr_n == 3'd4) sr_ovf <= 1'b1;
				else begin
					sr_q[sr_n[1:0]] <= sr_fc + 3'd1;
					sr_n            <= sr_n + 3'd1;
				end
			end else if (g3_swdone && sr_n != 3'd0) begin
				sr_rt   <= sr_q[0];
				sr_rv   <= 1'b1;
				sr_q[0] <= sr_q[1];
				sr_q[1] <= sr_q[2];
				sr_q[2] <= sr_q[3];
				sr_n    <= sr_n - 3'd1;
				if (sr_n == 3'd1) sr_ovf <= 1'b0;
			end
			if (g3_frgo) begin
				sr_st <= sr_rt;
				sr_sv <= sr_rv;
				sr_fg <= 1'b1;
			end
		end

		// No reset: a tag always names a frame whose line 0 came after the reset, so its bit is written first
		if (sr_l0) sr_bh[sr_fc+3'd1] <= powcnt1[15];
	end

	// 3D: geometry engine and rasterizer. Their texture caches share the VRAM block port with the 2D engine,
	// which goes first.
	wire         g_bsel;  // the block port's request is the 3D side's

	logic [ 7:0] g3_ra;  // 3D line read address after the X scroll
	logic [31:0] g3_rd;
	nds_blk_arb u_arb (
		.clk,
		.rst,
		.a_req   (`ABL_AREQ),
		.a_hurry (hurry2d_a),
		.a_blk   (d_blk),
		.a_word  (d_word),
		.a_ack   (d_ack),
		.a_rvalid(d_rvalid),
		.b_req   (t_req),
		.b_blk   (t_blk),
		.b_half  (t_half),
		.b_word  (t_word),
		.b_ack   (t_ack),
		.b_rvalid(t_rvalid),
		.g_req,
		.g_blk,
		.g_half,
		.g_word,
		.b_sel   (g_bsel),
		.g_ack,
		.g_rvalid
	);
	nds_gpu3d u_gpu3d (
		.clk,
		.clk_2x,
		.rst       (rst_3d),
		.tick,
		.geom_en   (powcnt1[3]),
		.rend_en   (powcnt1[2]),
		.vblank    (line_start && vcount == 9'd192),
		.line215   (line_start && vcount == 9'd215),
		.sw_close  (line_start && vcount == 9'(215 + G3D_SWL)),
		.sw_lim    (line_start && vcount == 9'(222 + G3D_SWL)),
		.disp3dcnt,
		.io_req    (gx_req),
		.io_cr,
		.io_we,
		.io_be,
		.io_addr   (io_addr[11:2]),
		.io_wdata,
		.io_ack    (gx_ack),
		.io_rdata  (gx_rdata),
		.dx_valid,
		.dx_ready,
		.dx_idle,
		.irq_gxfifo(gx_irq),
		.dma_gx_low(gx_dma_low),
		.ovf_set   (gx_ovf),
		.udf_set   (gx_udf),
		.p_req     (g3_req),
		.p_we      (g3_we),
		.p_urg     (g3_urg),
		.p_addr    (g3_addr),
		.p_wdata   (g3_wdata),
		.p_n8      (g3_n8),
		.p_w4      (g3_w4),
		.p_wnext   (g3_wnext),
		.p_ack     (g3_ack),
		.p_rvalid  (g3_rvalid),
		.p_rdata   (mr_rdata),
		.ss_gxpage,
		.vram_wr   (g3d_flush),
		.t_req,
		.t_blk,
		.t_half,
		.t_word,
		.t_ack,
		.t_rvalid,
		.t_rdata   (g_rdata),
		.l3d_go,
		.l3d_line,
		.l3d_raddr (g3_ra),
		.l3d_rdata (g3_rd),
		.rg_wlast,
		.rg_wreq,
		.rg_waddr,
		.rg_wdata,
		.rg_wack,
		.rg_rreq,
		.rg_hurry,
		.rg_raddr,
		.rg_rack,
		.rg_rvalid,
		.rg_rdata,
		.rg_wdrained,
		.rg_wfill,
		.rg_wpcnt,
		.ev_swtake (g3_swtake),
		.ev_swdone (g3_swdone),
		.ev_frgo   (g3_frgo)
	);
	// Engine A's BG0HOFS scrolls the 3D layer
	nds_l3d_xscroll u_xscroll (
		.clk,
		.rst,
		.go       (l3d_go),
		.rend_en  (powcnt1[2]),
		.io_req,
		.io_cpu,
		.io_we,
		.io_be,
		.io_addr,
		.io_wdata,
		.raddr    (l3d_raddr),
		.rdata    (l3d_rdata),
		.l3d_raddr(g3_ra),
		.l3d_rdata(g3_rd)
	);

	wire         vs_req;
	wire         vs_we;
	wire  [20:2] vs_addr;
	wire  [ 3:0] vs_be;
	wire  [31:0] vs_wdata;
	logic        vs_ack;
	logic [31:0] vs_rdata;
	nds_vram u_vram (
		.clk,
		.rst,
		.vramcnt,
		.c_req   (vc_req),
		.c_cpu   (vc_cpu),
		.c_dma   (vc_dma),
		.c_we    (vc_we),
		.c_addr  (vc_addr),
		.c_be    (vc_be),
		.c_wdata (vc_wdata),
		.c_ack   (vc_ack),
		.c_wack  (vc_wack),
		.c_n8    (vc_n8),
		.c_rv    (vc_rv),
		.c_rdata (vc_rdata),
		.g_req,
		.g_blk,
		.g_half,
		.g_word,
		.g_a     (`ABL_AREQ),
		.g_b     (g_bsel),
		.g_ablk  (d_blk),
		.g_bblk  (t_blk),
		.g_ack,
		.g_rvalid,
		.g_rdata,
		.cap_we,
		.cap_addr,
		.cap_data,
		.cap_ready,
		.cw_valid,
		.cw_addr,
		.cw_data,
		.cw_he,
		.cw_ack,
		.cw_fill,
		.cw_pcnt,
		.sv_req  (vs_req),
		.sv_we   (vs_we),
		.sv_addr (vs_addr),
		.sv_be   (vs_be),
		.sv_wdata(vs_wdata),
		.sv_ack  (vs_ack),
		.sv_rdata(vs_rdata),
		.vm_req,
		.vm_we,
		.vm_blk,
		.vm_half,
		.vm_tex,
		.vm_addr,
		.vm_be,
		.vm_wdata,
		.vm_ack,
		.vm_rvalid,
		.vm_rdata,
		.vramstat,
		.wb_busy (vr_wb_busy)
	);

	// card
	logic cart_irq, cart_drq;
	logic sv_req, sv_we, sv_ack;
	logic [19:2] sv_addr;
	logic        sv_gba;  // the save request is the GBA slot's
	// The card's own save and ROM requests
	logic k_sv_req, k_sv_we, k_sv_ack;
	logic [22:2] k_sv_addr;
	logic [ 3:0] k_sv_be;
	logic [31:0] k_sv_wdata;
	// The large save: the card's chip, or what a DSi game keeps
	logic big_req;
	assign fs_req   = flash8 && (dsi ? big_req : k_sv_req);
	assign fs_we    = dsi ? vc_we : k_sv_we;
	assign fs_addr  = dsi ? gb_addr[23:2] : {1'b0, k_sv_addr};
	assign fs_be    = dsi ? vc_be : k_sv_be;
	assign fs_wdata = dsi ? vc_wdata : k_sv_wdata;
	logic k_cr_req, k_cr_we, k_cr_ack, k_cr_rvalid;
	logic [31:4] k_cr_addr;
	assign sv_wr  = sv_req && sv_we && sv_ack && !sv_gba;
	always_ff @(posedge clk) begin
		gba_start <= io_req && io_we && io_cpu && io_addr[23:2] == 22'h0000C0 && io_be[1] && io_wdata[15:8] == 8'h40;
		no_key    <= io_req && io_we && io_cpu && io_addr[23:2] == 22'h0003C1 && io_be[1] && io_wdata[10];
	end
	assign gba_wr = sv_req && sv_we && sv_ack && sv_gba;

	// nds_vram's lowest-priority port is shared by the card's save memory (0x100000 up), the GBA game's
	// (0x0C0000 up) and the WiFi block's memory; one owns it from grant to ack
	logic wm_req, wm_we, wm_ack;
	logic [20:2] wm_addr;
	logic [ 3:0] wm_be;
	logic [31:0] wm_wdata;
	logic vs_busy, vs_wifi;

	always_ff @(posedge clk)
		if (rst) begin
			vs_busy <= 1'b0;
			vs_wifi <= 1'b0;
		end else if (!vs_busy) begin
			if (sv_req) begin
				vs_busy <= 1'b1;
				vs_wifi <= 1'b0;
			end else if (wm_req) begin
				vs_busy <= 1'b1;
				vs_wifi <= 1'b1;
			end
		end else if (vs_ack) vs_busy <= 1'b0;
	assign vs_req  = vs_busy && (vs_wifi ? wm_req : sv_req);
	assign vs_we   = vs_wifi ? wm_we : sv_we;
	assign vs_addr = vs_wifi ? wm_addr : {!sv_gba, sv_addr};
	logic [3:0] sv_be;
	assign vs_be = vs_wifi ? wm_be : sv_be;
	logic [31:0] sv_wdata;
	assign vs_wdata = vs_wifi ? wm_wdata : sv_wdata;
	logic [31:0] sv_rdata;
	assign sv_ack    = vs_ack && !vs_wifi, wm_ack = vs_ack && vs_wifi, sv_rdata = vs_rdata;

	assign save_type = bootctl[6:4];
	nds_cart u_cart (
		.clk,
		.rst,
		.tick,
		.owner7    (exmem_o7),
		.raw       (bootctl[0]),
		.hurry     (|ss_rd[1:0]),
		.ir        (bootctl[1]),
		.dsi       (bootctl[7]),
		.nand_base,
		.nand_save,
		.save_type (bootctl[6:4]),
		.flash8,
		.sv_loaded,
		.sv_new,
		.rom_size,
		.rom_end,
		.key1      (bootctl[8]),
		.k1_wt     (cart_k1),
		.bios_req  (kb_req),
		.bios_addr (kb_addr),
		.bios_ack  (kb_ack),
		.bios_rdata(sr_rdata),
		.io_req    (cart_req),
		.io_cpu,
		.io_we,
		.io_be,
		.io_reg    (cart_reg),
		.io_wdata,
		.io_rdata  (cart_rdata),
		.irq       (cart_irq),
		.drq       (cart_drq),
		.cr_req    (k_cr_req),
		.cr_we     (k_cr_we),
		.cr_addr   (k_cr_addr),
		.cr_word,
		.cr_wdata,
		.cr_ack    (k_cr_ack),
		.cr_rvalid (k_cr_rvalid),
		.cr_rdata,
		.sv_req    (k_sv_req),
		.sv_we     (k_sv_we),
		.sv_fill,
		.sv_addr   (k_sv_addr),
		.sv_be     (k_sv_be),
		.sv_wdata  (k_sv_wdata),
		.sv_ack    (flash8 ? fs_ack : k_sv_ack),
		.sv_rdata  (flash8 ? fs_rdata : sv_rdata)
	);

	nds_gbaslot u_gba (
		.clk,
		.rst,
		.tick,
		.dsi,
		.big_save(flash8),
		.gba_on,
		.tm      (exmem_tm),
		.rumble,
		.req     (gb_req),
		.we      (vc_we),
		.addr    (gb_addr),
		.be      (vc_be),
		.wdata   (vc_wdata),
		.ack     (gb_ack),
		.rdata   (gb_rdata),
		.c_req   (k_cr_req),
		.c_we    (k_cr_we),
		.c_addr  (k_cr_addr),
		.c_ack   (k_cr_ack),
		.c_rvalid(k_cr_rvalid),
		.p_req   (cr_req),
		.p_we    (cr_we),
		.p_addr  (cr_addr),
		.p_ack   (cr_ack),
		.p_rvalid(cr_rvalid),
		.p_rdata (cr_rdata),
		.cs_req  (k_sv_req && !flash8),
		.cs_we   (k_sv_we),
		.cs_addr (k_sv_addr[19:2]),
		.cs_be   (k_sv_be),
		.cs_wdata(k_sv_wdata),
		.cs_ack  (k_sv_ack),
		.s_req   (sv_req),
		.s_we    (sv_we),
		.s_gba   (sv_gba),
		.s_dsi   (sv_dsi),
		.s_addr  (sv_addr),
		.s_be    (sv_be),
		.s_wdata (sv_wdata),
		.s_ack   (sv_ack),
		.s_rdata (sv_rdata),
		.b_req   (big_req),
		.b_ack   (fs_ack || !flash8),
		.b_rdata (flash8 ? fs_rdata : 32'd0)
	);

	// SPI (firmware, touchscreen, power management) and RTC
	logic spi_irq;
	nds_spi u_spi (
		.clk,
		.rst,
		.tick,
		.io_req  (spi_req),
		.io_we,
		.io_be,
		.io_wdata,
		.io_rdata(spi_rdata),
		.irq     (spi_irq),
		.pwr_off,
		.bl_off  (bl_off),
		.fw_req,
		.fw_addr,
		.fw_half,
		.fw_ack,
		.fw_rdata(sr_rdata),
		.fw_we,
		.fw_wd   (sr_wd),
		.fw_be   (sr_be),
		.blow,
		.mic,
		.mic_use,
		.pen,
		.tx      (pen_x),
		.ty      (pen_y),
		.kx      (tsc_kx),
		.ky      (tsc_ky),
		.ox      (tsc_ox),
		.oy      (tsc_oy),
		.pen_down
	);

	// The clock's interrupt pin is on the serial port's SI input
	logic rtc_int_n, rtc_int_q;
	nds_rtc u_rtc (
		.clk,
		.rst,
		.tick,
		.io_req  (rtc_req),
		.io_we,
		.io_be,
		.io_wdata,
		.io_rdata(rtc_rdata),
		.int_n   (rtc_int_n),
		.add_we  (rtc_add),
		.add     (io_wdata),
		.since   (rtc_since),
		.adding  (rtc_adding)
	);
	always_ff @(posedge clk) rtc_int_q <= rtc_int_n;
	wire rtc_irq = rtc_int_q && !rtc_int_n && rcnt_irq;

	// ---------------------------------------------------------------- sound
	// The engine runs every clock; an output step is every 1,024 bus clocks (32.73 kHz), from nds_sys
	logic sys_f1024;

	logic step;
	always_ff @(posedge clk) step <= !rst && sys_f1024;
	assign aud_step = step;
	// Registers: the request is held until the engine's one-clock ack; the fabric holds io_* meanwhile
	logic        r_busy;
	logic        reg_ack;
	logic [31:0] reg_rdata;
	always_ff @(posedge clk) begin
		snd_ack <= 1'b0;
		if (rst) begin
			r_busy    <= 1'b0;
			snd_rdata <= 32'd0;
		end else if (snd_req) r_busy <= 1'b1;
		else if (r_busy && reg_ack) begin
			r_busy    <= 1'b0;
			snd_ack   <= 1'b1;
			snd_rdata <= reg_rdata;
		end else if (io_ack) snd_rdata <= 32'd0;  // the I/O word is 0 outside its answer
	end
	wire [1:0] r_size = io_be == 4'hF ? 2'd2 : (io_be == 4'b0011 || io_be == 4'b1100) ? 2'd1 : 2'd0;
	wire [8:0] r_addr = {io_addr[8:2], io_be[0] ? 2'd0 : io_be[1] ? 2'd1 : io_be[2] ? 2'd2 : 2'd3};
	// Sample memory goes through the fabric, one access at a time; its ack also carries the read data
	logic mem_req, mem_we, m_pend;
	logic [24:0] mem_addr;
	logic [31:0] mem_wdata;
	wire         mem_ack = m_pend && sn_ack;
	wire         mem_rvalid = mem_ack && !mem_we;
	always_ff @(posedge clk) begin
		if (rst) m_pend <= 1'b0;
		else if (mem_ack) m_pend <= 1'b0;
		else if (mem_req && !m_pend) begin
			m_pend  <= 1'b1;
			sn_addr <= {5'd0, mem_addr, 2'b00};
		end
	end
	assign sn_req   = m_pend;
	assign sn_we    = mem_we;
	assign sn_wdata = mem_wdata;

	sound u_snd (
		.clk,
		.rst,
		.tick     (step),
		.power    (powcnt2[0]),
		.reg_req  (r_busy),
		.reg_we   (io_we),
		.reg_size (r_size),
		.reg_addr (r_addr),
		.reg_wdata(io_wdata),
		.reg_ack,
		.reg_rdata,
		.mem_req,
		.mem_we,
		.mem_addr,
		.mem_wdata,
		.mem_ack,
		.mem_rvalid,
		.mem_rdata(sn_rdata),
		.out_valid(aud_valid),
		.out_pre  (),
		.out_l    (aud_l),
		.out_r    (aud_r)
	);

	// ---------------------------------------------------------------- system blocks
	logic cam_irq, dsp_irq;
	wire [31:0] ext9 = {
		6'd0, cam_irq, dsp_irq, 2'd0, gx_irq, 1'b0, cart_irq && !exmem_o7, 6'd0, irq_key9, 9'd0, irq_vct[0] && !asleep, irq_hbl[0] && !asleep, irq_vbl[0] && !asleep
	};

	nds_wifi u_wifi (
		.clk,
		.rst,
		.tick,
		.power   (powcnt2[1]),
		.hold    (ss_mode),
		.wf_req,
		.wf_we   (io_we),
		.wf_be   (io_be),
		.wf_addr (io_addr),
		.wf_wdata(io_wdata),
		.wf_ack,
		.wf_rdata,
		.irq     (wf_irq),
		.wm_req,
		.wm_we,
		.wm_addr,
		.wm_be,
		.wm_wdata,
		.wm_ack,
		.wm_rdata(vs_rdata),
		.mb_req  (wl_req),
		.mb_we   (wl_we),
		.mb_addr (wl_addr),
		.mb_be   (wl_be),
		.mb_wdata(wl_wdata),
		.mb_ack  (wl_ack),
		.mb_rdata(wl_rdata)
	);

	logic lid_q = 1'b0, lid_irq = 1'b0;
	always_ff @(posedge clk) begin
		lid_q   <= lid || ss_lid;
		lid_irq <= lid_q && !(lid || ss_lid);
	end
	wire [31:0] ext7 = {
		7'd0,
		wf_irq,
		spi_irq,
		lid_irq,
		2'd0,
		cart_irq && exmem_o7,
		6'd0,
		irq_key7,
		4'd0,
		rtc_irq,
		4'd0,
		irq_vct[1] && !asleep,
		irq_hbl[1] && !asleep,
		irq_vbl[1] && !asleep
	};

	// a DSi's registers. Its new DMA channels are set up through the ARM7's DMA registers
	logic        ns_on, ns_req;
	logic [11:2] ns_addr;
	logic [31:0] ns_wdata;
	logic [ 3:0] ndma_en;
	logic        cam_go;
	nds_dsi u_dsi (
		.clk,
		.rst,
		.boot   (bootctl[0]),
		.req    (dsi_req),
		.we     (io_we),
		.be     (io_be),
		.addr   (io_addr[9:2]),
		.wdata  (io_wdata),
		.ack    (dsi_ack),
		.rdata  (dsi_rdata),
		.s_on   (ns_on),
		.s_req  (ns_req),
		.s_addr (ns_addr),
		.s_wdata(ns_wdata),
		.en     (ndma_en),
		.cam_go,
		.cam_irq,
		.dsp_irq
	);

	nds_sys u_sys (
		.clk,
		.rst,
		.tick,
		.dsi,
		.ndma_en,
		.dma_cam_go(cam_go),
		.asleep,
		.f1024     (sys_f1024),
		.mx_sel    (mrx_sel),
		.mx_req    (mrx_req),
		.mx_i      (mrx_i),
		.mx_be     (mrx_be),
		.mx_mk     (mrx_mk),
		.mx_or     (mrx_or),
		.io_req    (sys_req || ns_req),
		.sys_rd,
		.io_tmr,
		.io_cpu    (io_cpu || ns_on),
		.io_we,
		.io_be,
		.io_addr   (ns_on ? {9'd0, ns_addr} : io_addr[20:2]),
		.io_wdata  (ns_on ? ns_wdata : io_wdata),
		.io_rdata  (sys_rdata),
		.dma_trig9 ({1'b0, 1'b0, cart_drq && !exmem_o7, {dma_mm, dma_dst, dma_hbl, dma_vbl} & {4{!asleep}}}),
		.dma_gx_low(gx_dma_low),
		.hb_regs,
		.hb_mem,
		.dma_stop9 ({3'b000, dma_mmstop, dma_dstop, 2'b00}),
		.dma_trig7 ({1'b0, cart_drq && exmem_o7, dma_vbl && !asleep}),
		.prio7     (exmem_p7),
		.m_req     (dm_req),
		.m_we      (dm_we),
		.m_cpu     (dm_cpu),
		.m_size32  (dm_size32),
		.m_addr    (dm_addr),
		.m_src     (dm_src),
		.m_pair    (dm_pair),
		.m_new     (dm_new),
		.m_unit    (dm_unit),
		.m_ln      (dm_ln),
		.m_dst     (dm_dst),
		.m_wdata   (dm_wdata),
		.m_ack     (dm_ack),
		.m_rdata   (dm_rdata),
		.dma_busy,
		.irq_ext9  (ext9),
		.irq_ext7  (ext7),
		.if_put    (ss_mode),
		.irq9,
		.irq7,
		.wake7
	);

endmodule
