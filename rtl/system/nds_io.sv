// I/O hub of the DS. The fabric sends one access at a time (io_req for one clock) and holds
// io_* until io_ack, which comes with io_rdata the next clock, or later for sound, WiFi, the 3D
// engine and a held VRAMCNT write. Blocks outside (nds_sys, nds_disp, nds_cart, nds_spi,
// nds_rtc) get a select strobe; the small registers live here:
//   both  0x130 KEYINPUT/KEYCNT        ARM9  0x204 EXMEMCNT, 0x300 POSTFLG, 0x304 POWCNT1
//   ARM9  0x240-0x249 VRAMCNT, WRAMCNT, 0x060 DISP3DCNT (0x320-0x7FF go to nds_gpu3d)
//   ARM7  0x134 RCNT, 0x136 EXTKEYIN, 0x204 EXMEMSTAT, 0x240 VRAMSTAT/WRAMSTAT
//   ARM7  0x300 POSTFLG/HALTCNT, 0x304 POWCNT2, 0x308 BIOSPROT
//   ARM9  0x4000-0x433F a DSi's switches, new DMA, camera and DSP (nds_dsi)
//   both  0xF00-0xF27 core registers for the boot program (not DS registers)
module nds_io (
	input  logic        clk,
	input  logic        rst,
	input  logic        io_req,
	input  logic        io_pre,
	input  logic        io_cart_hit,
	input  logic  [2:0] io_cart_reg,
	input  logic        io_cpu,
	input  logic        io_we,
	input  logic  [3:0] io_be,
	input  logic [23:2] io_addr,
	input  logic [31:0] io_wdata,
	output logic        io_ack,
	output logic [31:0] io_rdata,  // blocks outside: select strobes (address/data are the fabric's)
	output logic        sys_req,
	input  logic [31:0] sys_rdata,
	output logic        sys_rd,    // a read of a word that nds_sys answers
	output logic        mrs_o,     // the access is one of this block's own registers (from the held address)
	output logic        mrr_o,     // io_req on such a register
	output logic  [3:0] mri_o,     // the mirror's word in nds_sys's RAM (15: none)
	output logic  [3:0] mrb_o,     // the bytes a write changes (0 for a word that is not mirrored)
	output logic [31:0] mrm_o,     // the bits it keeps (all ones for a word that is not mirrored)
	output logic [31:0] mrv_o,     // the live bits a read ORs in, at the request
	output logic        disp_req,
	input  logic [31:0] disp_rdata,
	output logic        cart_req,
	output logic  [2:0] cart_reg,
	input  logic [31:0] cart_rdata,
	output logic        spi_req,
	input  logic [31:0] spi_rdata,
	output logic        rtc_req,
	input  logic [31:0] rtc_rdata,
	output logic        snd_req,   // sound engine; else the register stub answers
	input  logic        snd_ack,
	input  logic [31:0] snd_rdata,
	output logic        gx_req,    // nds_gpu3d: 0x320-0x7FF
	input  logic        gx_ack,
	input  logic [31:0] gx_rdata,
	// An ARM9 read of the geometry engine that the fabric has parked is answered by gxp_done (one
	// clock, with gxp_rdata) instead of io_ack; other requests may come meanwhile.
	input  logic        gx_park,
	output logic        gxp_done,
	output logic [31:0] gxp_rdata,
	input  logic        gx_ovf,   // DISP3DCNT bit 13: polygon/vertex RAM overflow
	input  logic        gx_udf,   // DISP3DCNT bit 12: RDLINES underflow
	output logic        dsi_req,  // nds_dsi, as the WiFi block
	input  logic        dsi_ack,
	input  logic [31:0] dsi_rdata,
	output logic        wf_req,   // the WiFi block (ARM7 0x04800000+): answered with wf_ack
	input  logic        wf_ack,
	input  logic [31:0] wf_rdata,  // 0 but in the clock after wf_ack, which is io_ack's
	output logic        gx_on,    // io_ack's clock of an access to the 3D engine
	output logic [15:0] io_rdlo,  // lower halves of the card's, SPI's, RTC's and WiFi's read data
	output logic [15:0] disp3dcnt_o,
	output logic [13:0] tsc_kx,
	output logic [13:0] tsc_ky,   // touch calibration for nds_spi (0xF08: {ky, kx}, unsigned 6.8)
	output logic [13:0] tsc_ox,
	output logic [13:0] tsc_oy,   // (0xF0C: {oy, ox}, signed); reset k 16.0, o 8: raw = pixel * 16 + 8
	// inputs
	input  logic [11:0] keys,       // DS order: A B Sel Start Right Left Up Down R L X Y (1 = pressed)
	input  logic        pen_down,
	input  logic        lid_closed,
	input  logic        mem_dirty,  // main RAM / VRAM power up random (the boot program clears them)
	input  logic        dsi_game,   // the boot program starts a DSi's game
	input  logic        fw_boot,    // start the firmware, not the game directly
	input  logic  [7:0] save_info,  // static: {tables valid, type, .sav size valid, type}
	input  logic        rtc_valid,  // date and time (BCD 0xYYYYMMDD, 0x00HHMMSS), static once valid,
	input  logic [31:0] rtc_date,   // read by the boot program, which sets the RTC (nds_rtc) from them
	input  logic [31:0] rtc_time,
	output logic        rtc_add,    // the boot program writes 0xF20: seconds to move the clock forward by
	input  logic        rtc_adding,
	input  logic  [1:0] vramstat,
	input  logic        vr_busy,    // nds_vram: acked VRAM writes still wait for their bank
	// register outputs
	output logic [15:0] powcnt1,
	output logic  [1:0] pow2d,        // {powcnt1[9], powcnt1[1]}
	output logic  [1:0] powcnt2,
	output wire         exmem_o,      // EXMEMCNT bit 11: the ARM7 has the card slot
	output logic        exmem_g7,     // EXMEMCNT bit 7: the ARM7 has the GBA slot
	output logic        exmem_p7,     // EXMEMCNT bit 15: the ARM7 goes first in main RAM
	output logic  [4:0] exmem_tm,     // EXMEMCNT bits 4:0 of the CPU that has the GBA slot: its times
	output logic        rcnt_irq,     // RCNT lets the clock's interrupt through
	output logic  [1:0] wramcnt,
	output logic [71:0] vramcnt,
	output logic        vramcnt_chg,  // a clock with vramcnt just changed
	output logic [31:0] bootctl,
	output logic        post9,        // ARM9 POSTFLG bit 0: set by the BIOS or the boot program
	output logic        bios_lock,    // BIOSPROT is set, and stays as it is until a reset
	input  logic  [6:0] ss_rd,        // nds_ss's status
	output logic        irq_key9,
	output logic        irq_key7
);
	localparam logic snd_real = 1'd1;
	localparam logic gx_real  = 1'd1;
	wire [21:0] wa = io_addr[23:2];
	wire a9 = !io_cpu;
	wire wr = io_req && io_we;
	wire dsi = bootctl[9];
	wire disp_word = a9 ? (wa[11:0] <= 12'h017 || (wa[11:0] >= 12'h019 && wa[11:0] <= 12'h01B) ||
						   (wa[11:0] >= 12'h400 && wa[11:0] <= 12'h417) || wa[11:0] == 12'h41B) :
		wa[11:0] == 12'h001;

	// ---------------------------------------------------------------- decode
	typedef enum logic [3:0] {
		D_NONE,
		D_SYS,
		D_DISP,
		D_CART,
		D_SPI,
		D_RTC,
		D_MISC,
		D_SND,
		D_GX,
		D_WIFI,
		D_DSI
	} dev_t;
	dev_t dev;

	always_comb begin
		dev = D_NONE;

		if (io_cart_hit) begin
			dev = D_CART;
		end else if (!a9 && wa[21]) dev = D_WIFI;
		else if (dsi && a9 && (wa[21:7] == 15'h0020 || wa[21:3] == 19'h00210 || wa[21:4] == 18'h0010C)) dev = D_DSI;
		else if (dsi && !a9 && wa >= 22'h02C && wa <= 22'h037) dev = D_NONE;  // (the channels are the ARM9's)
		else if (wa == 22'h04_0000) dev = D_SYS;  // 0x4100000 IPCFIFORECV
		else if (wa[21:12] == 10'd0) begin
			// 0x04000000-0x04003FFF
			if (disp_word) dev = D_DISP;
			else if ((wa[11:0] >= 12'h02C && wa[11:0] <= 12'h03B) ||
					 (wa[11:0] >= 12'h040 && wa[11:0] <= 12'h043) ||
					 (wa[11:0] >= 12'h060 && wa[11:0] <= 12'h062) || wa[11:0] == 12'h082 || wa[11:0] ==
					 12'h084 || wa[11:0] == 12'h085 || (a9 && wa[11:0] >= 12'h0A0 && wa[11:0] <= 12'h0AF))
				dev = D_SYS;
			else if (!a9 && wa[11:0] == 12'h070) dev = D_SPI;
			else if (!a9 && wa[11:0] == 12'h04E) dev = D_RTC;
			else if (!a9 && wa[11:0] >= 12'h100 && wa[11:0] <= 12'h147) dev = D_SND;
			else if (a9 && wa[11:0] >= 12'h0C8 && wa[11:0] <= 12'h1FF) dev = D_GX;
			else dev = D_MISC;
		end
	end
	assign sys_req = io_req && dev == D_SYS;
	assign sys_rd  = io_pre && !io_we && (dev == D_SYS || dev == D_MISC);

	// A display access cannot hit the fabric's GX holds, so it is decoded a clock ahead of io_pre.
	logic disp_hit;
	always_ff @(posedge clk) disp_hit <= wa[21:12] == 10'd0 && disp_word;
	assign disp_req = io_pre && disp_hit;

	// Cartridge addresses cannot hit the GX holds either.
	assign cart_req = io_pre && io_cart_hit;
	assign cart_reg = io_cart_reg;
	wire req7 = io_pre;
	assign spi_req = req7 && dev == D_SPI;
	assign rtc_req = req7 && dev == D_RTC;

	// ---------------------------------------------------------------- misc registers
	logic [15:0] keycnt9, keycnt7;
	logic [1:0] postflg9;
	assign post9 = postflg9[0];
	logic        postflg7;
	logic [ 7:0] vcnt       [9];
	logic [31:0] disp3dcnt;
	logic [ 1:0] gx_irqmode;
	logic        exmem_o7;
	assign exmem_o = exmem_o7;
	logic [ 6:0] exmem_l9, exmem_l7;  // bits 6:0, which each CPU has for itself
	assign exmem_tm = exmem_g7 ? exmem_l7[4:0] : exmem_l9[4:0];
	logic [31:0] snd_q;
	// (explicit genvar: Quartus Standard rejects inline genvars)
	genvar gb;
	generate
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_vc
			assign vramcnt[gb*8+:8] = vcnt[gb];
		end
	endgenerate
	function automatic logic [7:0] vmask(input int b);
		case (b)
			0, 1:       return 8'h9B;
			2, 3, 5, 6: return 8'h9F;
			4:          return 8'h87;
			default:    return 8'h83;
		endcase
	endfunction

	// Sound register stub, used only without the sound engine (snd_real 0). With the engine the
	// ARM7's unused I/O at 0x520-0x7FF reads 0, as on a DS.

	logic [3:0] snd_we;
	// word 0x100.. -> 0..71 (wa[8] set)
	assign snd_we = (wr && dev == D_MISC && !a9 && wa[11:8] == 4'h1 && !snd_real) ? io_be : 4'd0;
	nds_sdp_ram #(
		.AW(7)
	) u_snd (
		.clk,
		.we   (snd_we),
		.waddr(wa[6:0]),
		.wdata(io_wdata),
		.raddr(wa[6:0]),
		.rdata(snd_q)
	);

	assign snd_req = req7 && dev == D_SND;

	assign gx_req  = io_req && dev == D_GX;

	assign wf_req  = req7 && dev == D_WIFI;
	assign dsi_req = io_req && dev == D_DSI;

	// keys
	wire [9:0] keyin = ~keys[9:0];
	wire [7:0] extkey = {lid_closed, !pen_down, 3'b111, 1'b1, ~keys[11], ~keys[10]};
	function automatic logic key_irq(input logic [15:0] kc);
		logic [9:0] sel;
		sel = kc[9:0] & keys[9:0];
		if (!kc[14]) return 1'b0;
		return kc[15] ? (sel == kc[9:0] && kc[9:0] != 10'd0) : (sel != 10'd0);
	endfunction
	logic kirq9_q, kirq7_q;
	// An ARM9 VRAMCNT write (0x240-0x24F) while nds_vram still holds acked writes (vr_busy) waits,
	// unanswered and not applied (vc_wait), until they have reached their banks: on the DS they
	// landed under the VRAMCNT of their time.
	logic       vc_wait;
	wire        vc_reg = a9 && wa[11:2] == 10'h024;  // (0x240-0x24F: the three VRAMCNT words)

	wire        vc_hold = vc_reg && vr_busy;

	wire        misc_w = wr ? !vc_hold : vc_wait && !vr_busy;
	assign rtc_add = misc_w && dev == D_MISC && !a9 && wa[11:0] == 12'h3C8 && io_be == 4'hF;

	(* preserve, dont_merge *)logic [1:0] pw_c = 2'd0;
	always_ff @(posedge clk)
		if (rst) pw_c <= 2'd0;
		else if (misc_w && dev == D_MISC && wa[11:0] == 12'h0C1 && a9) begin  // (as powcnt1 below)
			if (io_be[0]) pw_c[0] <= io_wdata[1];

			if (io_be[1]) pw_c[1] <= io_wdata[9];

		end
	assign pow2d = pw_c;

	always_ff @(posedge clk) begin

		vramcnt_chg <= 1'b0;
		if (rst) begin
			keycnt9    <= 16'd0;
			keycnt7    <= 16'd0;
			postflg9   <= 2'd0;
			postflg7   <= 1'b0;
			bios_lock  <= 1'b0;
			powcnt1    <= 16'd0;
			powcnt2    <= 2'd0;
			exmem_o7   <= 1'b0;
			exmem_g7   <= 1'b0;
			exmem_p7   <= 1'b0;
			exmem_l9   <= 7'd0;
			exmem_l7   <= 7'd0;
			rcnt_irq   <= 1'b0;
			wramcnt    <= 2'd0;
			bootctl    <= 32'd0;
			tsc_kx     <= 14'h1000;
			tsc_ky     <= 14'h1000;
			tsc_ox     <= 14'd8;
			tsc_oy     <= 14'd8;
			disp3dcnt  <= 32'd0;
			gx_irqmode <= 2'd0;
			for (int b = 0; b < 9; b++) vcnt[b] <= 8'd0;
			kirq9_q <= 1'b0;
			kirq7_q <= 1'b0;
		end else begin
			kirq9_q <= key_irq(keycnt9);
			kirq7_q <= key_irq(keycnt7);
			if (gx_ovf) disp3dcnt[13] <= 1'b1;
			if (gx_udf) disp3dcnt[12] <= 1'b1;
			if (misc_w && dev == D_MISC) begin
				if (wa[11:0] == 12'h04C) begin  // 0x130 KEYCNT (high half)
					if (a9) begin
						if (io_be[2]) keycnt9[7:0] <= io_wdata[23:16];
						if (io_be[3]) keycnt9[15:8] <= io_wdata[31:24] & 8'hC3;
					end else begin
						if (io_be[2]) keycnt7[7:0] <= io_wdata[23:16];
						if (io_be[3]) keycnt7[15:8] <= io_wdata[31:24] & 8'hC3;
					end
				end
				// 0x134 RCNT: general purpose mode with the SI interrupt; the rest only reads back, from the
				// mirror, as does 0xF04 scratch
				if (!a9 && wa[11:0] == 12'h04D && io_be[1]) rcnt_irq <= io_wdata[15:14] == 2'b10 && io_wdata[8];
				// 0x204 EXMEMCNT: bits 6:0 and the slots' bits here; the rest only reads back, for both CPUs
				// from the ARM9's mirror
				if (a9 && wa[11:0] == 12'h081 && io_be[1]) {exmem_p7, exmem_o7} <= {io_wdata[15], io_wdata[11]};
				if (a9 && wa[11:0] == 12'h081 && io_be[0]) {exmem_g7, exmem_l9} <= io_wdata[7:0];
				if (!a9 && wa[11:0] == 12'h081 && io_be[0]) exmem_l7 <= io_wdata[6:0];

				if (a9 && wa[11:0] == 12'h090)  // 0x240 VRAMCNT_A-D
					for (int b = 0; b < 4; b++)
					if (io_be[b]) begin
						vcnt[b] <= io_wdata[b*8+:8] & vmask(b);
						if ((io_wdata[b*8+:8] & vmask(b)) != vcnt[b]) vramcnt_chg <= 1'b1;
					end
				if (a9 && wa[11:0] == 12'h091) begin  // 0x244 VRAMCNT_E-G, WRAMCNT
					for (int b = 0; b < 3; b++)
					if (io_be[b]) begin
						vcnt[4+b] <= io_wdata[b*8+:8] & vmask(4 + b);
						if ((io_wdata[b*8+:8] & vmask(4 + b)) != vcnt[4+b]) vramcnt_chg <= 1'b1;
					end
					if (io_be[3]) wramcnt <= io_wdata[25:24];
				end
				if (a9 && wa[11:0] == 12'h092) begin  // 0x248 VRAMCNT_H, I
					if (io_be[0]) begin
						vcnt[7] <= io_wdata[7:0] & 8'h83;
						if ((io_wdata[7:0] & 8'h83) != vcnt[7]) vramcnt_chg <= 1'b1;
					end
					if (io_be[1]) begin
						vcnt[8] <= io_wdata[15:8] & 8'h83;
						if ((io_wdata[15:8] & 8'h83) != vcnt[8]) vramcnt_chg <= 1'b1;
					end
				end
				if (wa[11:0] == 12'h0C0) begin  // 0x300 POSTFLG (+ HALTCNT on the ARM7)
					if (a9) begin
						if (io_be[0]) postflg9 <= {io_wdata[1], postflg9[0] | io_wdata[0]};
					end else begin
						if (io_be[0] && io_wdata[0]) postflg7 <= 1'b1;

					end
				end
				if (!a9 && wa[11:0] == 12'h0C2 && io_be[1:0] == 2'b11 && io_wdata[15:1] != 15'd0) bios_lock <= 1'b1;
				if (wa[11:0] == 12'h0C1) begin  // 0x304 POWCNT
					if (a9) begin
						if (io_be[0]) powcnt1[7:0] <= io_wdata[7:0] & 8'h0F;
						if (io_be[1]) powcnt1[15:8] <= io_wdata[15:8] & 8'h82;
					end else if (io_be[0]) powcnt2 <= io_wdata[1:0];
				end
				if (a9 && wa[11:0] == 12'h018) begin  // 0x060 DISP3DCNT
					if (io_be[0]) disp3dcnt[7:0] <= io_wdata[7:0];
					if (io_be[1]) begin
						disp3dcnt[11:8] <= io_wdata[11:8];
						disp3dcnt[14]   <= io_wdata[14];
						if (io_wdata[12]) disp3dcnt[12] <= 1'b0;  // acknowledged by writing 1
						if (io_wdata[13]) disp3dcnt[13] <= 1'b0;
					end
				end
				if (a9 && wa[11:0] == 12'h180 && io_be[3])  // 0x600 GXSTAT: IRQ mode
					gx_irqmode <= io_wdata[31:30];
				// core registers 0xF00-0xF1F
				if (wa[11:0] == 12'h3C0)
					for (int b = 0; b < 4; b++) if (io_be[b]) bootctl[b*8+:8] <= io_wdata[b*8+:8];
				if (wa[11:0] == 12'h3C2) begin  // halfword stores
					if (io_be[0]) tsc_kx <= io_wdata[13:0];
					if (io_be[2]) tsc_ky <= io_wdata[29:16];
				end
				if (wa[11:0] == 12'h3C3) begin
					if (io_be[0]) tsc_ox <= io_wdata[13:0];
					if (io_be[2]) tsc_oy <= io_wdata[29:16];
				end
			end
		end
	end
	assign irq_key9    = key_irq(keycnt9) && !kirq9_q;
	assign irq_key7    = key_irq(keycnt7) && !kirq7_q;

	assign disp3dcnt_o = disp3dcnt[15:0];

	// Read data of this block's own registers. Those only the CPU writes are read back from a mirror
	// with the same masks and byte rules; the live bits (KEYINPUT, EXTKEYIN, ...) are taken at the
	// request and ORed in. The mirror words are kept in nds_sys's RAM (mrs_o..mrv_o). Words: 0/1 KEYCNT
	// ARM9/ARM7 (high half), 2-4 VRAMCNT A-D, E-G + WRAMCNT, H-I, 5 POWCNT1, 6 RCNT, 7 POWCNT2,
	// 8 BIOSPROT, 9 BOOTCTL, 10 scratch, 11 EXMEMCNT.
	logic [3:0] mr_i;
	logic       mr_hit;
	always_comb begin
		mr_hit = 1'b1;
		mr_i   = 4'd0;
		if (wa[11:0] == 12'h04C) mr_i = a9 ? 4'd0 : 4'd1;
		else if (a9 && wa[11:0] == 12'h090) mr_i = 4'd2;
		else if (a9 && wa[11:0] == 12'h091) mr_i = 4'd3;
		else if (a9 && wa[11:0] == 12'h092) mr_i = 4'd4;
		else if (a9 && wa[11:0] == 12'h0C1) mr_i = 4'd5;
		else if (!a9 && wa[11:0] == 12'h04D) mr_i = 4'd6;
		else if (!a9 && wa[11:0] == 12'h0C1) mr_i = 4'd7;
		else if (!a9 && wa[11:0] == 12'h0C2) mr_i = 4'd8;
		else if (wa[11:0] == 12'h3C0) mr_i = 4'd9;
		else if (wa[11:0] == 12'h3C1) mr_i = 4'd10;
		else if (wa[11:0] == 12'h081) mr_i = 4'd11;

		// (a miss reads word 15, which is never written and reads 0)
		else begin
			mr_hit = 1'b0;
			mr_i   = 4'd15;
		end

	end
	// The write's bytes and masks, as the registers take them. A byte a word never writes keeps its
	// mask bits at 1.
	logic [ 3:0] mr_be;
	logic [31:0] mr_mk;
	logic [31:0] misc_r;  // the live bits (below)
	always_comb begin
		mr_be = io_be;
		mr_mk = 32'hFFFF_FFFF;
		case (mr_i)

			4'd0, 4'd1: begin
				mr_be = io_be & 4'b1100;
				mr_mk = 32'hC3FF_FFFF;
			end

			4'd2:    mr_mk = 32'h9F9F_9B9B;
			4'd3:    mr_mk = 32'h039F_9F87;
			4'd4: begin
				mr_be = io_be & 4'b0011;
				mr_mk = 32'hFFFF_8383;
			end
			4'd5: begin
				mr_be = io_be & 4'b0011;
				mr_mk = 32'hFFFF_820F;
			end
			4'd6:    mr_be = io_be & 4'b0011;
			4'd7: begin
				mr_be = io_be & 4'b0001;
				mr_mk = 32'hFFFF_FF03;
			end
			4'd8: begin
				mr_be = io_be[1:0] == 2'b11 && !bios_lock ? 4'b0011 : 4'b0000;
				mr_mk = 32'hFFFF_FFFE;
			end
			4'd11: begin
				mr_be = a9 ? io_be & 4'b0011 : 4'b0000;
				mr_mk = 32'hFFFF_FF80;
			end
			default: ;
		endcase
	end
	assign mrs_o = dev == D_MISC;
	assign mrr_o = io_req && dev == D_MISC;
	assign mri_o = mr_i;

	assign mrb_o = mr_be & {4{mr_hit}};

	assign mrm_o = mr_mk;
	assign mrv_o = misc_r;
	wire             mr_we = 1'b0;  // never written, so this RAM drops out; nds_sys holds the mirror
	(* ramstyle = "M10K" *)logic [3:0][7:0] mr                                                                              [0:15];
	initial for (int i = 0; i < 16; i++) mr[i] = 32'd0;
	logic [31:0] mr_q;
	wire  [31:0] mr_wdk = io_wdata & mr_mk;
	always_ff @(posedge clk) begin
		if (mr_we) begin
			if (mr_be[0]) mr[mr_i][0] <= mr_wdk[7:0];
			if (mr_be[1]) mr[mr_i][1] <= mr_wdk[15:8];
			if (mr_be[2]) mr[mr_i][2] <= mr_wdk[23:16];
			if (mr_be[3]) mr[mr_i][3] <= mr_wdk[31:24];
		end
		if (io_req) mr_q <= mr[mr_i];
	end
	// the addresses are all different, so at most one term is on
	always_comb begin
		misc_r = 32'd0;
		if (wa[11:0] == 12'h04C) misc_r |= {16'd0, 6'd0, keyin};
		if (!a9 && wa[11:0] == 12'h04D) misc_r |= {8'd0, extkey, 16'd0};
		if (wa[11:0] == 12'h081) misc_r |= {25'd0, a9 ? exmem_l9 : exmem_l7};
		if (!a9 && wa[11:0] == 12'h090) misc_r |= {16'd0, 6'd0, wramcnt, 6'd0, vramstat};
		if (wa[11:0] == 12'h0C0) misc_r |= a9 ? {30'd0, postflg9} : {31'd0, postflg7};
		if (a9 && wa[11:0] == 12'h018) misc_r |= disp3dcnt;
		// GXSTAT stub, without the 3D engine only (gx_real 0): FIFO empty, engine idle, stacks at 0

		if (a9 && !gx_real && wa[11:0] == 12'h180) misc_r |= {gx_irqmode, 3'd0, 1'b1, 1'b1, 25'd0};


		if (wa[11:0] == 12'h3C6) misc_r |= {29'd0, dsi_game, fw_boot, mem_dirty};  // 0xF18
		// 0xF1C: [7:0] save information (the boot program's save type), [22:16] nds_ss's status (the
		// save state program). Both must be in this one word.
		if (wa[11:0] == 12'h3C7) misc_r |= {9'd0, ss_rd, 8'd0, save_info};

		if (wa[11:0] == 12'h3C8) misc_r |= rtc_date;  // 0xF20

		if (wa[11:0] == 12'h3C9) misc_r |= {rtc_valid, rtc_adding, 6'd0, rtc_time[23:0]};  // 0xF24
	end

	// ---------------------------------------------------------------- answer
	dev_t        dev_q;
	logic [31:0] misc_q;
	logic        snd_wait;
	logic        gx_wait;  // a geometry-engine request waits for gx_ack
	logic snd_stub, snd_cnt;
	always_ff @(posedge clk) begin
		io_ack <= 1'b0;
		if (rst) begin
			dev_q    <= D_NONE;
			snd_wait <= 1'b0;
			gx_wait  <= 1'b0;
			gxp_done <= 1'b0;
			vc_wait  <= 1'b0;
		end else begin
			if (io_req) begin
				dev_q    <= dev;
				misc_q   <= misc_r;
				snd_stub <= dev == D_MISC && !a9 && wa[11:8] == 4'h1 && !snd_real;
				snd_cnt  <= wa[1:0] == 2'd0;  // SOUNDxCNT word (channel stride 16 bytes)
				if (dev == D_SND || dev == D_WIFI || dev == D_DSI) snd_wait <= 1'b1;
				else if (dev == D_GX) gx_wait <= 1'b1;
				else if (io_we && dev == D_MISC && vc_hold) vc_wait <= 1'b1;
				else io_ack <= 1'b1;
			end
			if (snd_wait && (dev_q == D_WIFI ? wf_ack : dev_q == D_DSI ? dsi_ack : snd_ack)) begin
				snd_wait <= 1'b0;
				io_ack   <= 1'b1;
			end
			if (vc_wait && !vr_busy) begin
				vc_wait <= 1'b0;
				io_ack  <= 1'b1;
			end
			// the geometry engine has its own wait, so a parked read's answer (gx_park) goes to gxp_done
			// while other devices are answered
			gxp_done <= 1'b0;
			if (gx_wait && gx_ack) begin
				gx_wait <= 1'b0;
				if (gx_park) gxp_done <= 1'b1;
				else io_ack <= 1'b1;
			end
		end
	end
	// A parked read's answer is the engine's read data itself: nds_gpu3d holds it in gxp_done's
	// clock, as the fabric sends it no other register request while a read is parked.

	assign gxp_rdata = gx_rdata;

	// Gates of the words that are not 0 by themselves.

	assign gx_on     = io_ack && dev_q == D_GX;

	wire on_rtc = io_ack && dev_q == D_RTC;
	wire        on_mi = io_ack && dev_q == D_MISC && snd_stub;  // (nds_io's own word: the sound stub's)
	wire [31:0] rd_b;

	(* keep = 1 *)wire [31:0] rd_k;
	assign rd_k    = disp_rdata | snd_rdata | dsi_rdata | {cart_rdata[31:16] | spi_rdata[31:16] | wf_rdata[31:16], 16'd0};
	assign rd_b    = rd_k;

	// (the RTC's word is a byte)
	assign io_rdlo = cart_rdata[15:0] | spi_rdata[15:0] | ({16{on_rtc}} & rtc_rdata[15:0]) | wf_rdata[15:0];
	always_comb begin
		io_rdata = sys_rdata | rd_b |
			({32{on_mi}} & (snd_stub ? (snd_cnt ? {1'b0, snd_q[30:0]} : snd_q) : misc_q | mr_q));
	end
endmodule
