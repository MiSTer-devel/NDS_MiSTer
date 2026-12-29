// The DS game card slot: ROM transfers (0x1A4-0x1AF, data at 0x4100010) and the save chip or infrared port
// on the AUX SPI (0x1A0, 0x1A2). Only the CPU EXMEMCNT bit 11 selects can access them; the other reads
// zeros.
// The card starts in KEY2 data mode, as after a direct boot (KEY2 is transparent to software):
//   0xB7 aaaaaaaa  data read. Past the chip's end the address wraps; below 0x8000, also after that, it
//                  reads 0x8000 + (a & 0x1FF) unless `raw`
//   0xB8           chip ID
//   other          zeros
// ROM data comes in 16-byte reads (cr_*), the next while one is taken, and DRQ follows as each arrives. The DMA trigger
// is DRQ as a level: a DMA still moving the last word takes the next when it is done. Addresses step within
// a 4 KiB page.
// A transfer takes the time ROMCTRL asks for, in card clocks of 5 or 8 cycles (bit 27), one byte each:
//   command 8 | gap 1 | gap 2 | 200h bytes | gap 2 | 200h bytes ...
// Two words wait for the CPU or DMA; then the card's clock stops until one is taken. A word that DDR3 brings
// late does not stop it. Nobody waits for the card's clock in the boot program (`raw`), nor while a save state is
// due (`hurry`): the state needs a moment without a transfer.
// The save chip is EEPROM (512 B to 128 KiB) or FLASH, with its memory outside (sv_*). FLASH erases fill
// with 0xFF and page program ANDs, as the chips do; an erase runs in the background with the status busy
// bit set.
// With `key1` the card starts before data mode, as a real one, and nds_key1 answers its commands.
// A card with NAND flash (`nand_base`) has no save chip: nds_nand keeps its save, reached over cr_* with bit 30 set.
// QFE: the line buffer is read on the falling clock edge
module nds_cart #(
	parameter bit QFE = 1'b0
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        tick,       // 33.51 MHz enable
	input  logic        owner7,     // EXMEMCNT bit 11: the ARM7 owns the slot
	input  logic        raw,        // boot program: no 0x8000 redirect
	input  logic        hurry,      // no waiting for the card's clock
	input  logic        ir,         // infrared cart: the first SPI byte is an IR command
	input  logic        dsi,        // DSi-enhanced or exclusive cart: chip ID bit 30
	input  logic [26:17] nand_base, // NAND flash: where its save starts; 0: none
	output wire         nand_save,  // the card is on its save's side
	input  logic [ 2:0] save_type,  // 0 none, 1-4 EEPROM, 5-7 FLASH
	input  logic [20:0] sv_loaded,  // bytes of the save file already in save memory
	input  logic        sv_new,     // save memory is another game's: fill it again
	input  logic [31:0] rom_size,   // bytes of the chip, a power of two from 128 KiB
	input  logic [31:0] rom_end,    // bytes of the file; the rest of the chip reads FFh
	input  logic        key1,       // BOOTCTL bit 8: start in KEY1
	output wire         k1_wt,      // no data mode yet: no save state is loaded
	// ARM7 BIOS words for KEY1: request held until ack, read data with it
	output wire         bios_req,
	output wire  [13:2] bios_addr,
	input  logic        bios_ack,
	input  logic [31:0] bios_rdata,
	input  logic        io_req,
	input  logic        io_cpu,
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [ 2:0] io_reg,  // 0 AUXSPI, 1 ROMCTRL, 2/3 command, 4 data, 5+ seeds
	input  logic [31:0] io_wdata,
	output logic [31:0] io_rdata,
	output logic        irq,     // pulse: transfer done
	output logic        drq,     // level: a data word is readable (DMA trigger)
	// ROM: 16-byte reads, request held until ack, then four words on rvalid. Only a NAND card's save is
	// written, a word at a time
	output logic        cr_req,
	output wire         cr_we,
	output logic [31:4] cr_addr,
	output wire  [ 3:2] cr_word,
	output wire  [31:0] cr_wdata,
	input  logic        cr_ack,
	input  logic        cr_rvalid,
	input  logic [31:0] cr_rdata,
	// save memory, word address within it: request held until ack, read data with it
	output logic        sv_req,
	output wire         sv_we,
	output logic [19:2] sv_addr,
	output wire  [ 3:0] sv_be,
	output wire  [31:0] sv_wdata,
	input  logic        sv_ack,
	input  logic [31:0] sv_rdata
);

	logic [15:0] spc;  // AUXSPICNT without bit 7 (busy, see spicnt)
	logic [ 7:0] spidata;
	logic        ro_start;  // ROMCTRL bit 31
	logic [30:0] ctl;  // ROMCTRL as written
	logic [39:8] cmd;  // command bytes 1-4 (the address)
	// The bytes only KEY1 and NAND need (0 and 5-7), and whether data mode has been reached
	logic [ 7:0] k1_c0;
	logic [23:0] k1_c57;
	logic        k1_kd;

	wire         k1_on = key1 && !k1_kd;

	assign k1_wt = k1_on;
	logic [  1:0] cmd_k;  // transfer kind from byte 0: B7 0, B8 1, other 2
	logic [ 17:0] rl_s;  // the last 4 KiB page of the file (bits 28:12 of rom_end - 1)

	// Chip ID, from the chip's size: bits 15:8 are (MiB - 1) up to 128 MiB,
	// else 0x100 - (size >> 28). Bit 30 marks DSi-enhanced cards: such games store the ID
	// at boot and check it later, and take a mismatch as the card being pulled out.
	// Cards with NAND are Samsung's (ECh) with bit 27 set; theirs also have
	// bit 31, which asks for start-up commands sent twice, as nds_key1 does not expect them.
	wire [28:0] m = 29'(rom_size - 32'd1);  // (no card: all ones)
	wire [16:0] chip_id = m[19] && !m[27] ? {1'b0, m[27:20], 8'hC2} :
		m[27] ? {1'b0, 7'h7F, !m[28], 8'hC2} : 17'h1_00C2;

	wire mine = io_cpu == owner7;
	wire rd = io_req && !io_we && mine;
	wire wr = io_req && io_we && mine;

	// SPI busy time left, in 33.51 MHz cycles (64 << baud)
	logic [9:0] sp_cq;

	wire [10:0] sp_cnt = {1'b0, sp_cq};

	wire [15:0] spicnt = {spc[15:8], sp_cnt != 11'd0, spc[6:0]};

	logic [3:0] sp_pos;  // bytes since chip select (saturates); 0: released

	wire sp_sel = sp_pos != 4'd0;

	// The SPI command byte and the IR byte, kept only as the classes tested for
	logic [3:0] sp_c;
	logic ir_z, ir_8;

	function automatic logic [3:0] spc_of(input logic [7:0] v);
		case (v)
			8'h01: spc_of = 4'd1;
			8'h02: spc_of = 4'd2;
			8'h03: spc_of = 4'd3;
			8'h05: spc_of = 4'd4;
			8'h0A: spc_of = 4'd5;

			8'h0B: spc_of = 4'd6;

			8'h9F:   spc_of = 4'd7;
			8'hD8:   spc_of = 4'd8;
			8'hDB:   spc_of = 4'd9;
			default: spc_of = 4'd0;
		endcase
	endfunction
	wire         sp_c3 = sp_c == 4'd5 || sp_c == 4'd6;  // bit 3 of 0A/0B
	logic [ 3:0] sp_st;  // status: [3:2] write protect, [1] write enable
	logic        sp_wr;  // the command has written or erased: its end clears the write enable
	logic [19:0] sp_a;  // address of the command
	logic        sp_over;  // ... has left these 20 bits
	logic [ 7:0] pf;  // the byte a read returns next
	// A SPIDATA write is handled in two clocks, for timing: the write sets busy, the next clock (sb_go)
	// answers the byte at position sb_p
	logic        sb_go;
	wire  [ 7:0] sb_v = spidata;
	logic [ 3:0] sb_p;
	// This byte starts a save memory access, so the erase holds back this clock
	logic        sb_so;
	logic [ 2:0] sv_ab;
	logic [ 1:0] sv_kind;
	always_comb begin
		logic [3:0] sq;
		logic pass, adr, rdc, wrc;
		sq = ir ? sb_p - 4'd1 : sb_p;
		pass = !ir || (sb_p != 4'd0 && ir_z);
		adr = sq <= {1'b0, sv_ab};
		rdc = sp_c == 4'd3 || (sv_kind == 2'd1 && sp_c == 4'd6) ||
			(sv_kind == 2'd3 && sp_c == 4'd6 && sq != 4'd4);
		wrc = sp_c == 4'd2 || (sv_kind != 2'd3 ? sv_kind == 2'd1 && sp_c == 4'd5 : sp_c == 4'd5);
		sb_so = sb_go && pass && sv_kind != 2'd0 && sq != 4'd0 && sp_c != 4'd4 &&
			!(sp_c == 4'd1 && sv_kind != 2'd3) && sp_c != 4'd7 &&
			((rdc && (sq == {1'b0, sv_ab} || !adr)) || (wrc && !adr && sp_st[1]));
	end
	// Save memory accesses: one for SPI (so_*), one for the erase
	typedef enum logic [1:0] {
		O_RD,
		O_WR,
		O_PRG
	} op_t;
	logic so_v, sv_er;
	op_t         so_op;
	logic [ 7:0] so_d;
	// The save address and erase address plus one, the last ROM page and the page compare share DSP blocks
	logic [18:0] sa_s;

	wire  [19:0] sp_a1 = {sp_a[19:18] + {1'b0, sa_s[18]}, sa_s[17:0]};
	wire         sp_a1_over = sp_over || (&sp_a[19:18] && sa_s[18]);

	logic [17:0] er_a;  // erase: next word
	logic [18:0] er_a1;
	wire [17:0] sa_l, er_l;
	nds_dsp_add2 #(
		.W1(17)
	) u_rlsa (
		.a0(rom_end[28:12]),
		.b0(rom_end[11:0] == 12'd0 ? 17'h1FFFF : 17'd0),
		.s0(rl_s),
		.a1(sp_a[16:0]),
		.b1(17'd1),
		.s1(sa_l)
	);
	assign sa_s  = {sp_a[17] && sa_l[17], sp_a[17] ^ sa_l[17], sa_l[16:0]};
	assign er_a1 = {er_a[17] && er_l[17], er_a[17] ^ er_l[17], er_l[16:0]};
	logic [1:0] er_k;  // erase: 0 none, 1 page, 2 sector, 3 chip
	logic [2:0] st_q;  // save type the memory was blanked for
	logic [19:0] sv_mask;
	wire [17:0] sz_w = sv_mask[19:2];
	logic sv_full = 1'b0;  // the save memory has been filled; kept through reset
	wire [18:0] sv_lw = sv_loaded[20:2];  // loaded words
	wire er_last =  // the erase's last word
	&(er_a | ~(er_k == 2'd1 ? 18'h3F : er_k == 2'd2 ? 18'h3FFF : sz_w));
	wire [2:0] sv_type = nand_base != '0 ? 3'd0 : save_type;
	// A small chip starts again at 0 past its end. The largest type also stands for 8 MiB chips (Art Academy),
	// with memory for the first MiB: past it nothing is written and reads give FFh.
	wire sp_none = sv_type == 3'd7 && sp_over;
	always_comb begin
		// sv_kind: 0 none, 1 512 B EEPROM, 2 EEPROM, 3 FLASH. sv_ab: address bytes.
		case (sv_type)
			3'd1: begin
				sv_kind = 2'd1;
				sv_ab   = 3'd1;
				sv_mask = 20'h001FF;
			end
			3'd2: begin
				sv_kind = 2'd2;
				sv_ab   = 3'd2;
				sv_mask = 20'h01FFF;
			end
			3'd3: begin
				sv_kind = 2'd2;
				sv_ab   = 3'd2;
				sv_mask = 20'h0FFFF;
			end
			3'd4: begin
				sv_kind = 2'd2;
				sv_ab   = 3'd3;
				sv_mask = 20'h1FFFF;
			end
			3'd5: begin
				sv_kind = 2'd3;
				sv_ab   = 3'd3;
				sv_mask = 20'h3FFFF;
			end
			3'd6: begin
				sv_kind = 2'd3;
				sv_ab   = 3'd3;
				sv_mask = 20'h7FFFF;
			end
			3'd7: begin
				sv_kind = 2'd3;
				sv_ab   = 3'd3;
				sv_mask = 20'hFFFFF;
			end
			default: begin
				sv_kind = 2'd0;
				sv_ab   = 3'd0;
				sv_mask = 20'h0;
			end
		endcase
	end
	// ---- ROM transfer
	typedef enum logic [2:0] {
		R_IDLE,
		R_FETCH,
		R_FILL,
		R_READY,
		R_END,
		R_ASK,
		R_WAIT  // for the line asked for ahead
	} r_t;
	(* syn_encoding = "compact" *)r_t          rs;

	logic [ 1:0] here;  // words the card has sent that are not taken yet
	wire         ro_drq = rs == R_READY && (here != 2'd0 || raw || hurry);  // ROMCTRL bit 23
	wire         take = ro_drq && (nd == 2'd3 ? wr : rd) && io_reg == 3'd4;

	logic [28:0] raddr;  // next word's card address
	logic [13:0] left;  // words left
	logic [ 1:0] kind;  // 0 data, 1 chip ID, 2 zeros, 3 0xFF
	typedef enum logic [1:0] {
		A_NONE,
		A_ASK,
		A_FILL,
		A_HERE
	} ahead_t;
	ahead_t      ah;  // the line read ahead
	// Steps both counters on a data port read: the address within its page and the word count, in one adder
	// (a DSP block in synthesis)
	wire  [24:0] rom_step_in = {left, 1'b0, raddr[11:2]};
	localparam logic [24:0] ROM_STEP_ADD = {14'h3FFF, 1'b0, 10'd1};
	wire [24:0] rom_step;
`ifdef ALTERA_RESERVED_QIS
	wire [53:0] rom_step_product;
	cyclonev_mac #(
		.operation_mode     ("m27x27"),
		.ax_width           (2),
		.ay_scan_in_width   (25),
		.az_width           (25),
		.result_a_width     (54),
		.operand_source_may ("preadder"),
		.preadder_subtract_a("false"),
		.signed_max         ("false"),
		.signed_may         ("false")
	) u_rom_step (
		.ax     (2'd1),
		.ay     (rom_step_in),
		.az     (ROM_STEP_ADD),
		.resulta(rom_step_product)
	);
	assign rom_step = rom_step_product[24:0];
`else
	assign rom_step = rom_step_in + ROM_STEP_ADD;
`endif
	// Past the file's last page: reads return 0xFF without asking for ROM. The compare is against rom_end
	// itself, not rl_s, so sp_a has no timing path through both DSP blocks. A NAND card's save is not in
	// the file.
	logic [17:0] rp_s;
	wire         r_b = rom_end[11:0] == 12'd0;
	wire         r_z = r_b && !rl_s[17];

	nds_dsp_add2 #(
		.W1(17)
	) u_rper (
		.a0(raddr[28:12]),
		.b0(~rom_end[28:12]),
		.s0(rp_s),
		.a1(er_a[16:0]),
		.b1(17'd1),
		.s1(er_l)
	);

	wire r_past = !nd[0] && !r_z && (rp_s[17] || (r_b && &rp_s[16:0]));

	// Before data mode
	logic k1_done, k1_data;
	logic [1:0] k1_kind;
	logic [15:12] k1_block;
	logic k1_rom_req;
	logic [14:4] k1_rom_addr;
	wire area_hit;
	wire [31:0] area_rdata;
	// The command's bytes in bus order
	wire [63:0] k1_cmd = {
		k1_c0, cmd[15:8], cmd[23:16], cmd[31:24], cmd[39:32], k1_c57[7:0], k1_c57[15:8], k1_c57[23:16]
	};
	nds_key1 u_key1 (
		.clk,
		.rst,
		.ask       (rs == R_ASK && (ah == A_NONE || ah == A_HERE)),
		.cmd       (k1_cmd),
		.done      (k1_done),
		.kind      (k1_kind),
		.block     (k1_block),
		.data_mode (k1_data),
		.bios_req,
		.bios_addr,
		.bios_ack,
		.bios_rdata,
		.rom_req   (k1_rom_req),
		.rom_addr  (k1_rom_addr),
		.rom_ack   (cr_ack),
		.rom_rvalid(cr_rvalid),
		.rom_rdata (cr_rdata),
		.area_addr (raddr[14:2]),
		.area_hit,
		.area_rdata
	);
	// The word comes from the encrypted secure area
	wire         r_area = k1_on && area_hit;
	wire         ask = rs == R_FETCH && ah == A_NONE && kind == 2'd0 && !r_past && !r_area;  // for the line needed now

	// ---- the card's clock
	logic        ck_go;  // a transfer has just started
	logic        ck_on;  // the clock runs
	logic [ 2:0] ck_div;  // cycles left of this card clock, less one
	logic [13:0] ck_n;  // card clocks until the next word is here
	logic [13:0] ck_due;  // words the card still has to send
	wire  [ 2:0] ck_len = ctl[27] ? 3'd7 : 3'd4;
	wire         ck_end = ck_on && tick && ck_div == 3'd0 && ck_n == 14'd1;
	wire         ck_word = ck_end && ck_due != 14'd0;
	wire  [ 1:0] here_n = here + 2'(ck_word) - 2'(take && here != 2'd0);
	always_ff @(posedge clk) begin
		if (ck_on && tick) begin
			ck_div <= ck_div == 3'd0 ? ck_len : ck_div - 3'd1;
			if (ck_div == 3'd0) ck_n <= ck_n - 14'd1;
		end
		here <= here_n;
		if (ck_end || take) ck_on <= ck_due != 14'(ck_word) && here_n != 2'd2;
		if (ck_word) begin
			ck_due <= ck_due - 14'd1;
			ck_n   <= 14'd4 + (ck_due[6:0] == 7'd1 ? {8'd0, ctl[21:16]} : 14'd0);
		end
		ck_go <= ro_go && !raw;
		if (ck_go) begin
			ck_on  <= 1'b1;
			ck_div <= ck_len;
			ck_due <= left;
			ck_n   <= 14'd8 + {1'b0, ctl[12:0]} + (left != 14'd0 ? {8'd0, ctl[21:16]} + 14'd4 : 14'd0);
		end
		if (rst || ro_go) begin
			ck_on  <= 1'b0;
			ck_due <= 14'd0;
			here   <= 2'd0;
		end
	end

	// NAND flash. nd: what the transfer moves, as nds_nand's `kind`
	wire  [28:0] cmd_a = {cmd[12:8], cmd[23:16], cmd[31:24], cmd[39:32]};
	logic [ 1:0] nd, nd_kind;
	logic [31:0] nd_rdata;
	logic        nd_busy, nd_req;
	logic [23:2] nd_addr;
	wire         ro_go = wr && io_reg == 3'd1 && io_be[3] && io_wdata[31] && !ro_start && spicnt[15] &&
		!spicnt[13] && !nd_busy;
	nds_nand u_nand (
		.clk,
		.rst,
		.base     (nand_base),
		.start    (ro_go && !k1_on),
		.op       (k1_c0),
		.addr     (cmd_a),
		.kind     (nd_kind),
		.raddr    (raddr[16:2]),
		.rdata    (nd_rdata),
		.we       (take && nd == 2'd3),
		.wdata    (io_wdata),
		.busy     (nd_busy),
		.save_side(nand_save),
		.m_req    (nd_req),
		.m_addr   (nd_addr),
		.m_wdata  (cr_wdata),
		.m_ack    (cr_ack && ah != A_ASK)
	);

	// Two 16-byte lines, written as they arrive: the one being read and the next (`ah`). Software may cut a transfer
	// short and start another. What memory still owes then ends as a line ahead, and the new transfer's first line
	// waits for it.
	logic [11:4] ah_a;  // its address in the page
	logic [ 1:0] fw;
	wire  [ 1:0] ptr = raddr[3:2];
	wire         more = left[13:3] != 11'd0 || {1'b0, left[2:0]} + {2'd0, ptr} > 4'd4;  // words after this line
	wire         line_end = take && ptr == 2'd3;
	always_ff @(posedge clk) begin
		case (ah)
			A_NONE:
			if (ro_go) begin
				if (ask) ah <= cr_ack ? A_FILL : A_ASK;
				else if (rs == R_FILL && !(cr_rvalid && fw == 2'd3)) ah <= A_FILL;
			end else if (rs == R_READY && kind == 2'd0 && !r_past && !k1_on && more && !line_end) begin
				ah   <= A_ASK;
				ah_a <= raddr[11:4] + 8'd1;
			end
			A_ASK: if (cr_ack) ah <= A_FILL;
			A_FILL: if (cr_rvalid && fw == 2'd3) ah <= A_HERE;
			default: if (line_end || rs == R_WAIT || rs == R_FETCH) ah <= A_NONE;
		endcase
		if (rst) ah <= A_NONE;
	end
	logic [31:0] q_rd;
	gpu3d_lram #(
		.W (32),
		.AW(3),
		.FE(QFE)
	) u_q (
		.clk,
		.we   (!rst && (rs == R_FILL || ah == A_FILL) && cr_rvalid),
		.waddr({ah == A_FILL ? ah_a[4] : raddr[4], fw}),
		.wdata(cr_rdata),
		.raddr(raddr[4:2]),
		.rdata(q_rd)
	);

	always_ff @(posedge clk) begin
		irq <= 1'b0;
		if (rst) begin
			rs       <= R_IDLE;
			ro_start <= 1'b0;
			ctl      <= 31'd0;
			spc      <= 16'h8000;
			cmd      <= 32'd0;
			cmd_k    <= 2'd2;
			nd       <= 2'd0;
			k1_kd    <= 1'b0;
			k1_c0    <= 8'd0;
		end else begin
			if (wr)
				// register writes
				case (io_reg)
					3'd0: begin
						logic [15:0] m, v;
						m = {io_be[1] ? 8'hFF : 8'h00, io_be[0] ? 8'hFF : 8'h00};
						v = io_wdata[15:0] & m;
						spc <= (spc & ~m) | (v & 16'hE043);
					end
					3'd1: begin
						for (int b = 0; b < 3; b++) if (io_be[b]) ctl[b*8+:8] <= io_wdata[b*8+:8];
						// a transfer starts on bit 31's rising edge with AUXSPICNT in ROM mode
						if (io_be[3]) begin
							ro_start   <= io_wdata[31];
							ctl[30:24] <= io_wdata[30:24] | {1'b0, ctl[29], 5'd0};
						end
						if (ro_go) begin
							logic [ 2:0] ds;
							logic [28:0] a;
							logic [13:0] n;
							ds = io_wdata[26:24];
							n  = ds == 3'd0 ? 14'd0 : ds == 3'd7 ? 14'd1 : (14'd64 << ds);
							a  = cmd_a & m;
							if (!raw && a < 29'h8000) a = 29'h8000 | (a & 29'h1FF);
							raddr <= {a[28:2], 2'b00};
							left  <= n;
							kind  <= nd_kind[1] && !k1_on ? 2'd3 : cmd_k;
							nd    <= k1_on ? 2'd0 : nd_kind;
							rs    <= n == 14'd0 ? R_END : R_FETCH;
							if (k1_on) rs <= R_ASK;
						end
					end
					3'd2: begin
						if (io_be[0])
							cmd_k <= io_wdata[7:0] == 8'hB7 ? 2'd0 : io_wdata[7:0] == 8'hB8 ? 2'd1 : 2'd2;
						if (io_be[0]) k1_c0 <= io_wdata[7:0];
						for (int b = 1; b < 4; b++) if (io_be[b]) cmd[b*8+:8] <= io_wdata[b*8+:8];
					end
					3'd3: begin
						if (io_be[0]) cmd[39:32] <= io_wdata[7:0];
						for (int b = 1; b < 4; b++) if (io_be[b]) k1_c57[(b-1)*8+:8] <= io_wdata[b*8+:8];
					end
					default: ;
				endcase

			if (cr_ack && (ask || ah == A_ASK)) fw <= 2'd0;
			else if (cr_rvalid && (rs == R_FILL || ah == A_FILL)) fw <= fw + 2'd1;
			case (ro_go ? R_IDLE : rs)
				R_ASK:
				if (k1_done) begin
					kind  <= k1_kind;
					raddr <= {13'd0, k1_block, 12'd0};
					k1_kd <= k1_data;
					rs    <= left == 14'd0 ? R_END : R_FETCH;
				end
				R_FETCH: begin
					if (kind != 2'd0 || r_past || r_area) begin
						rs <= R_READY;
					end else if (ask && cr_ack) rs <= R_FILL;
				end
				R_FILL: if (cr_rvalid && fw == 2'd3) rs <= R_READY;
				R_READY:
				// the CPU or DMA took the word, or gave one
				if (take) begin
					raddr <= {raddr[28:12], rom_step[9:0], raddr[1:0]};
					left  <= rom_step[24:11];
					if (left == 14'd1) rs <= R_END;
					else if (kind != 2'd0 || r_area || r_past) rs <= R_FETCH;
					else if (ptr == 2'd3 && ah != A_HERE) rs <= ah == A_NONE ? R_FETCH : R_WAIT;
				end
				R_WAIT: if (ah == A_HERE) rs <= R_READY;
				R_END:
				if (!nd_busy && !ck_go && (!ck_on || hurry)) begin
					ro_start <= 1'b0;
					if (spicnt[14]) irq <= 1'b1;
					rs <= R_IDLE;
				end
				default: ;
			endcase
		end
		if (rst) begin
			// ---- save chip
			sp_cq   <= 10'd0;
			sp_pos  <= 4'd0;
			spidata <= 8'd0;
			sp_st   <= 4'd0;
			sp_wr   <= 1'b0;
			sp_c    <= 4'd0;
			ir_z    <= 1'b1;
			ir_8    <= 1'b0;
			sp_a    <= 20'd0;
			sp_over <= 1'b0;

			so_v    <= 1'b0;
			sv_req  <= 1'b0;
			er_k    <= 2'd0;
			st_q    <= 3'd0;
			sb_go   <= 1'b0;
		end else begin
			// The count stops at 1 until the byte's save memory access is done
			if (tick && sp_cnt != 11'd0 && !(sp_cnt == 11'd1 && (so_v || (sv_req && !sv_er)))) begin
				sp_cq <= sp_cq - 10'd1;
			end
			// clearing bit 13 releases chip select
			if (wr && io_reg == 3'd0 && io_be[1] && !io_wdata[13]) sp_pos <= 4'd0;
			// one access at a time; SPI first, then the erase
			if (sv_req) begin
				if (sv_ack) begin
					sv_req <= 1'b0;
					if (!sv_er) begin
						logic [7:0] b;
						b = sv_rdata[sp_a[1:0]*8+:8];
						if (so_op == O_RD) begin
							pf   <= sp_none ? 8'hFF : b;
							so_v <= 1'b0;
						end else if (so_op == O_PRG) begin
							so_op <= O_WR;
							so_d  <= so_d & b;
						end else begin
							so_v    <= 1'b0;
							sp_a    <= sp_a1;
							sp_over <= sp_a1_over;
						end
					end
				end
			end else if (so_v) begin
				sv_req  <= 1'b1;
				sv_er   <= 1'b0;
				sv_addr <= sp_a[19:2] & sz_w;
			end else if (er_k != 2'd0 && !sb_so) begin
				sv_req  <= 1'b1;
				sv_er   <= 1'b1;
				sv_addr <= er_a;
				er_a    <= er_a1[17:0] & sz_w;
				if (er_last) er_k <= 2'd0;
			end
			// A new save type: the memory past the loaded save file is filled with 0xFF, so a short file is
			// padded and no file is a blank chip. Once filled it is left alone.
			if (st_q != 3'd0 && er_k == 2'd0) sv_full <= 1'b1;
			if (sv_type != st_q) begin
				st_q <= sv_type;
				if (sv_type != 3'd0) begin
					if ((|(sv_lw & ~{1'b0, sz_w})) || sv_full) er_k <= 2'd0;
					else begin
						er_a <= sv_lw[17:0];
						er_k <= 2'd3;
					end
				end
			end
			if (sp_wr && !sp_sel) {sp_wr, sp_st[1]} <= 2'b00;
			sb_go <= 1'b0;
			if (wr && io_reg == 3'd0 && io_be[2] && spicnt[15] && spicnt[13] && !spicnt[7]) begin
				logic [3:0] p;
				p = sp_sel ? sp_pos : 4'd0;
				sb_go   <= 1'b1;
				spidata <= io_wdata[23:16];
				sb_p    <= p;
				sp_cq   <= 10'd64 << spicnt[1:0];
				sp_pos  <= spicnt[6] ? (p == 4'hF ? p : p + 4'd1) : 4'd0;
			end
			if (sb_go) begin
				logic [7:0] v, r;
				logic [3:0] p, sq;
				logic [19:0] a;
				logic        pass;
				v    = sb_v;
				p    = sb_p;
				r    = 8'hFF;
				pass = 1'b1;
				sq   = p;
				if (ir) begin
					// IR command byte: 0x00 passes the rest to the save chip, 0x08 (ID) answers 0xAA;
					// anything else is for the IR transceiver, which is not there, and answers 0
					sq = p - 4'd1;
					if (p == 4'd0) begin
						ir_z <= v == 8'h00;
						ir_8 <= v == 8'h08;
						r    = 8'h00;
						pass = 1'b0;
					end else if (!ir_z) begin
						r    = ir_8 ? 8'hAA : 8'h00;
						pass = 1'b0;
					end
				end
				if (pass) begin
					a = sp_a;
					if (sv_kind == 2'd0) r = 8'h00;
					else if (sq == 4'd0) begin
						if (v == 8'h04) begin
							sp_st[1] <= 1'b0;
							r = 8'h00;
						end else if (v == 8'h06) begin
							sp_st[1] <= 1'b1;
							r = 8'h00;
						end else begin
							sp_c    <= spc_of(v);
							sp_a    <= 20'd0;
							sp_over <= 1'b0;
						end
					end else begin
						logic adr, rdc, wrc;
						// address bytes, then data; reads return the byte fetched ahead
						adr = sq <= {1'b0, sv_ab};
						rdc = sp_c == 4'd3 || (sv_kind == 2'd1 && sp_c == 4'd6) ||
							(sv_kind == 2'd3 && sp_c == 4'd6 && sq != 4'd4);
						wrc = sp_c == 4'd2 ||
							(sv_kind != 2'd3 ? sv_kind == 2'd1 && sp_c == 4'd5 : sp_c == 4'd5);
						if (sp_c == 4'd4) r = {sv_kind == 2'd1 ? 4'hF : 4'h0, sp_st[3:1], er_k != 2'd0};
						else if (sp_c == 4'd1 && sv_kind != 2'd3) begin
							if (sq == 4'd1) sp_st[3:2] <= v[3:2];
							sp_wr <= 1'b1;
							r = 8'h00;
						end else if (sp_c == 4'd7) r = 8'hFF;
						else if (rdc || wrc ||
								 (sv_kind == 2'd3 && (sp_c == 4'd8 || sp_c == 4'd9 || sp_c == 4'd6))) begin
							r = 8'h00;
							if (adr) begin
								a = (sv_kind == 2'd1) ? {11'd0, sp_c3, v} : {sp_a[11:0], v};
								sp_a <= a;
								if (sq == 4'd1) sp_over <= v[7:4] != 4'd0;
							end else if (!(sv_kind == 2'd3 && sp_c == 4'd6 && sq == 4'd4))
								if (rdc) begin
									r = pf;
									a = sp_a1;
									sp_a <= a;
									sp_over <= sp_a1_over;
								end else if (wrc) begin
									if (sp_st[1]) begin
										sp_wr <= 1'b1;
										so_v  <= !sp_none;
										so_op <= (sv_kind == 2'd3 && sp_c == 4'd2) ? O_PRG : O_WR;
										so_d  <= v;
									end
								end
							// fetch the next byte a read returns
							if (rdc && (sq == {1'b0, sv_ab} || !adr)) begin
								so_v  <= 1'b1;
								so_op <= O_RD;
							end
							// erase the 64 KiB sector (D8) or 256-byte page (DB) holding the address
							if (sq == 4'd3 && sp_st[1] && (sp_c == 4'd8 || sp_c == 4'd9)) begin
								if (!sp_none) begin
									er_a <= {sp_a[11:0], v[7:2]} & sz_w;
									er_k <= sp_c == 4'd8 ? 2'd2 : 2'd1;
								end
								sp_wr <= 1'b1;
							end
						end else r = 8'hFF;
					end
				end
				spidata <= r;
			end
		end
		if (sv_new) sv_full <= 1'b0;
	end
	// The request's data, lanes and write flag follow the access, which holds until answered
	assign sv_we    = sv_er || so_op == O_WR;
	assign sv_be    = sv_er ? 4'hF : 4'b0001 << sp_a[1:0];
	assign sv_wdata = sv_er ? 32'hFFFF_FFFF : {4{so_d}};
	assign drq      = ro_drq;
	// nds_key1 reads the ROM only while no transfer does: commands after its first read wait for it
	assign cr_req   = k1_rom_req || nd_req || ah == A_ASK || ask;
	assign cr_addr  = k1_rom_req ? {17'd0, k1_rom_addr} : nd_req ? {8'h40, nd_addr[23:4]} :
		{1'b0, nd[0], 1'b0, raddr[28:12], ah == A_ASK ? ah_a : raddr[11:4]};
	assign cr_we    = nd_req && ah != A_ASK;
	assign cr_word  = nd_addr[3:2];

	always_ff @(posedge clk) begin
		// ---- register reads
		logic [31:0] r;
		r = 32'd0;
		if (rd)
			case (io_reg)

				3'd0: r = {8'd0, (spicnt[15] && spicnt[13] && !spicnt[7]) ? spidata : 8'd0, spicnt};

				3'd1: r = {ro_start, ctl[30:24], ro_drq, ctl[22:16], 1'b0, ctl[14:0]};
				3'd4:
				r = nd == 2'd2 ? nd_rdata : kind == 2'd0 ? (r_past ? 32'hFFFF_FFFF : r_area ? area_rdata : q_rd) :
					kind == 2'd1 ? (nand_base != '0 ? 32'h0800_7FEC : {1'b0, dsi, 13'd0, chip_id}) : kind[0] ? 32'hFFFF_FFFF : 32'd0;
				default: r = 32'd0;
			endcase
		io_rdata <= r;
	end

endmodule
