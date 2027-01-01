// The GBA slot: a GBA game for DS games to look at, or without one a Rumble Pak. GBA games do not run.
//   0x08000000-0x09FFFFFF  ROM, 16-bit bus, read through the game card's ROM port at byte 0x20000000 up
//   0x0A000000-0x0AFFFFFF  save, 8-bit bus: a 128 KiB flash chip (Sanyo LE26FV10N1TS) kept in the VRAM
//                          port's memory at byte 0xC0000. The Rumble Pak has none and reads all ones
// The Rumble Pak only connects data bit 1. The other bits read back what the bus still holds, the halfword's
// own address, which drifts to ones when the access is slow; bit 1 reads 0. Writing the other value to it moves
// the actuator once.
// The fabric brings one access at a time, only from the CPU that has the slot.
// With `dsi` there is no slot. The ARM7's program for DSi games finds instead, as fast as the memories are:
//   0x08000000-0x0BFFFFFF  the game's file   0x0D000000  save memory, 1 MiB   0x0D100000  the font file, 1 MiB
//   0x0C000000-0x0CFFFFFF  the save of a game that wants more, in DDR3 (b_*); its address, data and byte enables are the fabric's
module nds_gbaslot (
	input  logic        clk,
	input  logic        rst,
	input  logic        tick,    // 33.51 MHz enable
	input  logic        dsi,
	input  logic        big_save, // the game's save is the one in DDR3, at both addresses (older save states use the lower one)
	input  logic        gba_on,  // a GBA game is in the slot
	input  logic [ 4:0] tm,      // EXMEMCNT bits 4:0, the access times
	output logic        rumble,  // one clock each time the actuator moves
	// The fabric: req is held until ack, rdata comes with it
	input  logic        req,
	input  logic        we,
	input  logic [27:0] addr,    // bit 25: the save
	input  logic [ 3:0] be,
	input  logic [31:0] wdata,   // a byte is in all four lanes
	output logic        ack,
	output logic [31:0] rdata,
	// The game card's ROM requests, and the port both share
	input  logic        c_req,
	input  logic        c_we,
	input  logic [31:4] c_addr,
	output logic        c_ack,
	output logic        c_rvalid,
	output logic        p_req,
	output logic        p_we,
	output logic [31:4] p_addr,
	input  logic        p_ack,
	input  logic        p_rvalid,
	input  logic [31:0] p_rdata,
	// The game card's save requests, and the port both share
	input  logic        cs_req,
	input  logic        cs_we,
	input  logic [19:2] cs_addr,
	input  logic [ 3:0] cs_be,
	input  logic [31:0] cs_wdata,
	output logic        cs_ack,
	output logic        s_req,
	output logic        s_we,
	output logic        s_gba,   // the request is this unit's
	output logic        s_dsi,   // ... from the DSi games' window
	output logic [19:2] s_addr,
	output logic [ 3:0] s_be,
	output logic [31:0] s_wdata,
	input  logic        s_ack,
	input  logic [31:0] s_rdata,
	output logic        b_req,   // held until b_ack
	input  logic        b_ack,
	input  logic [31:0] b_rdata
);
	typedef enum logic [2:0] { G_IDLE, G_ROMQ, G_ROMD, G_SV, G_BIG, G_ER, G_FIN } gst_t;
	gst_t       st;
	logic [6:0] wc;  // 33.51 MHz cycles the access must still take
	logic [1:0] bt;  // word of the ROM block
	logic [9:0] ec;  // word of the sector being erased

	// Flash commands: AA to 5555, 55 to 2AAA, then the command to 5555
	typedef enum logic [2:0] { F_IDLE, F_AA, F_55, F_E0, F_E1, F_E2, F_PRG, F_BANK } fst_t;
	fst_t fs;
	logic idm;   // reads give the chip's ID
	logic bank;  // 64 KiB half

	logic r_bit;  // Rumble Pak: the last bit 1 written

	wire        sram = addr[25] && !dsi;
	wire        fsave = addr[26:24] == 3'd5 && !addr[20];  // (with dsi) save memory
	wire        fbig = addr[26:24] == 3'd4 || big_save && fsave;  // ... or a large one
	// the last 16 bytes read through the ROM port, for the ARM7's word by word reads
	logic        bk_v;
	logic [26:4] bk_a;
	logic [31:0] bk_q;
	wire         bk_hit = bk_v && bk_a == addr[26:4];
	gpu3d_lram #(
		.W (32),
		.AW(2)
	) u_bk (
		.clk,
		.we   (dsi && st == G_ROMD && p_rvalid),
		.waddr(bt),
		.wdata(p_rdata),
		.raddr(addr[3:2]),
		.rdata(bk_q)
	);
	wire [15:0] a = addr[15:0];
	wire [ 7:0] wd = wdata[7:0];
	wire        a5 = a == 16'h5555, a2 = a == 16'h2AAA;

	// the ones in the first halfword at 10 and at 18 cycles (GBATEK, for an empty slot)
	wire [15:0] ones = tm[3:2] == 2'd0 ? 16'hFE08 : tm[3:2] == 2'd3 ? 16'hFFFD : 16'h0000;

	// ---------------------------------------------------------------- access time
	function automatic logic [4:0] cycles(input logic [1:0] k);
		case (k)
			2'd0:    cycles = 5'd10;
			2'd1:    cycles = 5'd8;
			2'd2:    cycles = 5'd6;
			default: cycles = 5'd18;
		endcase
	endfunction
	wire       w32 = be == 4'hF;
	wire       w16 = be == 4'h3 || be == 4'hC;
	wire [4:0] t_sv = cycles(tm[1:0]), t_rom = cycles(tm[3:2]);
	// the save goes byte by byte, the ROM's second halfword is faster
	wire [6:0] wt = sram ? (w32 ? {t_sv, 2'd0} : w16 ? {1'b0, t_sv, 1'b0} : {2'd0, t_sv})
	                     : {2'd0, t_rom} + (!w32 ? 7'd0 : tm[4] ? 7'd4 : 7'd6);

	// ---------------------------------------------------------------- the shared ports
	// Each port changes hands only while no request is on it and no words are due
	logic       p_own, p_fly;
	logic [1:0] p_bt;
	wire        gq = st == G_ROMQ;
	assign p_req    = p_own ? gq : c_req;
	assign p_we     = c_we && !p_own;
	assign p_addr   = !p_own ? c_addr : !dsi ? {7'b0010000, addr[24:4]} :
		addr[26] ? {12'b0110_0000_0000, addr[19:4]} : {6'd0, addr[25:4]};  // (bits 30 and 29: the font)
	assign c_ack    = p_ack && !p_own;
	assign c_rvalid = p_rvalid && !p_own;

	logic s_own, s_gap;
	wire  er = st == G_ER;
	wire  sw = st == G_SV || er;
	wire  g_ack = s_ack && s_own;
	assign s_req   = s_own ? sw && !s_gap : cs_req;
	assign s_gba   = s_own && !dsi;
	assign s_dsi   = s_own && dsi;
	assign s_we    = s_own ? er || we : cs_we;
	assign s_addr  = s_own && dsi ? addr[19:2] : s_own ? {3'b110, bank, a[15:12], er ? ec : a[11:2]} : cs_addr;
	assign s_be    = s_own && dsi ? be : s_own ? (er ? 4'hF : 4'b0001 << a[1:0]) : cs_be;
	assign s_wdata = s_own && dsi ? wdata : s_own ? (er ? 32'hFFFF_FFFF : {4{wd}}) : cs_wdata;
	assign cs_ack  = s_ack && !s_own;

	assign ack = st == G_FIN && wc == 7'd0;
	assign b_req = st == G_BIG;

	always_ff @(posedge clk) begin
		if (p_ack && !p_we) begin
			p_fly <= 1'b1;
			p_bt  <= 2'd0;
		end
		if (p_rvalid) begin
			p_bt <= p_bt + 2'd1;
			if (p_bt == 2'd3) p_fly <= 1'b0;
		end
		if (!p_fly && !p_ack) begin
			if (!p_own && gq && !c_req) p_own <= 1'b1;
			else if (p_own && !gq) p_own <= 1'b0;
		end
		s_gap <= s_ack;
		if (!s_own && sw && !cs_req) s_own <= 1'b1;
		else if (s_own && !sw) s_own <= 1'b0;

		// ------------------------------------------------------------ the access
		rumble <= 1'b0;
		if (tick && wc != 7'd0) wc <= wc - 7'd1;
		case (st)
			G_IDLE: if (req && dsi) begin
				wc    <= 7'd0;
				rdata <= bk_q;
				st    <= fbig ? G_BIG : fsave ? G_SV : we || bk_hit ? G_FIN : G_ROMQ;
			end else if (req) begin
				wc <= wt;
				st <= G_FIN;
				// the answers that need no memory
				if (!sram) rdata <= {addr[16:3], 2'b01, addr[16:3], 2'b00} | {be[1:0] == 2'd0 ? ones : 16'd0, ones};
				else rdata <= idm ? 32'h1362_1362 : 32'hFFFF_FFFF;

				if (!gba_on) begin
					// a word is two halfwords, the upper one last
					if (we && !sram && (be[0] || be[2])) begin
						r_bit  <= be[2] ? wdata[17] : wdata[1];
						rumble <= r_bit != (be[2] ? wdata[17] : wdata[1]);
					end
				end else if (!we) begin
					if (!sram) st <= G_ROMQ;
					else if (!idm) st <= G_SV;
				end else if (sram) begin
					fs <= F_IDLE;
					case (fs)
						F_IDLE:
							if (a5 && wd == 8'hAA) fs <= F_AA;
							else if (a5 && wd == 8'hF0) idm <= 1'b0;
						F_AA: if (a2 && wd == 8'h55) fs <= F_55;
						F_55: if (a5) case (wd)
							8'h80: fs <= F_E0;
							8'h90: idm <= 1'b1;
							8'hA0: fs <= F_PRG;
							8'hB0: fs <= F_BANK;
							8'hF0: idm <= 1'b0;
							default: ;
						endcase
						F_E0: if (a5 && wd == 8'hAA) fs <= F_E1;
						F_E1: if (a2 && wd == 8'h55) fs <= F_E2;
						F_E2: if (wd == 8'h30) begin  // erase the 4 KiB sector
							st <= G_ER;
							ec <= 10'd0;
						end
						F_PRG: st <= G_SV;
						F_BANK: if (a == 16'h0000) bank <= wd[0];
					endcase
				end
			end
			G_ROMQ: if (p_own && p_ack) begin
				st <= G_ROMD;
				bt <= 2'd0;
			end
			G_ROMD: if (p_rvalid) begin
				bt <= bt + 2'd1;
				if (bt == addr[3:2]) rdata <= p_rdata;
				if (bt == 2'd3) begin
					st   <= G_FIN;
					bk_v <= dsi;
					bk_a <= addr[26:4];
				end
			end
			G_SV: if (g_ack) begin
				rdata <= s_rdata;
				st    <= G_FIN;
			end
			G_BIG: if (b_ack) begin
				rdata <= b_rdata;
				st    <= G_FIN;
			end
			G_ER: if (g_ack) begin
				ec <= ec + 10'd1;
				if (ec == 10'h3FF) st <= G_FIN;
			end
			default: if (wc == 7'd0) st <= G_IDLE;  // G_FIN
		endcase
		if (rst) begin
			st     <= G_IDLE;
			bk_v   <= 1'b0;
			wc     <= 7'd0;
			p_own  <= 1'b0;
			p_fly  <= 1'b0;
			s_own  <= 1'b0;
			s_gap  <= 1'b0;
			fs     <= F_IDLE;
			idm    <= 1'b0;
			bank   <= 1'b0;
			r_bit  <= 1'b0;
			rumble <= 1'b0;
		end
	end
endmodule
