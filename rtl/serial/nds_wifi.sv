// The DS's WiFi chip (ARM7 0x04800000-0x0480FFFF): registers, timers, interrupts, power states and the radio.
// Whoever is in range is on the other side of a mailbox in DDR3 (below). As long as nobody answers there, frames
// take their time on the air and one to a single station is never acknowledged, as with nobody in range.
//
// The registers 0x000-0x3FF, the counters among them, are in one RAM. Flip-flops hold only what logic needs at
// any time. One state machine serves the ARM7 and, every 8 us, steps the timers and the radio. A step takes up
// to about 140 of the 536 clocks until the next, and more while the memory is busy; a late one is caught up.
//
// Everything else is in the VRAM port's memory, from byte 0x0F0000:
//   0x0000  WiFi RAM, 8 KiB (0x04804000)
//   0x2000  registers 0x400-0xFFF, at 0x2000 + register
//   0x3000  the 256 baseband registers, a halfword each
//   0x3200  the 32 RF registers, a word each (18 bits)
//
// The mailbox, 64 KiB, written here (->) or by the other side (<-):
//   0x0000 ->  "N", start number, frames read, frames written (a byte each, from the top; the counts wrap)
//   0x0008 <-  "W", the start number it answers, frames written, frames read
//   0x4000 ->  8 slots of 2 KiB for frames sent
//   0x8000 <-  16 slots of 2 KiB for frames to receive
// A slot begins with two halfwords: the rate (0Ah or 14h, only for frames to receive) and the length in bytes,
// which counts the 4 bytes of checksum in frames sent, though they are not there. The 802.11 frame follows.
// Every reset takes a new start number. Until it is answered only the first word is written, and nothing waits
// for an answer.
module nds_wifi (
	input  logic        clk,
	input  logic        rst,
	input  logic        tick,      // 33.51 MHz enable
	input  logic        power,     // POWCNT2 bit 1; without it reads give 0 and writes do nothing
	input  logic        hold,      // the radio stands still: a save state uses the memory
	// The ARM7: one access per wf_req, held until wf_ack
	input  logic        wf_req,
	input  logic        wf_we,
	input  logic [ 3:0] wf_be,
	input  logic [23:2] wf_addr,
	input  logic [31:0] wf_wdata,
	output logic        wf_ack,
	output logic [31:0] wf_rdata,  // in the clock after wf_ack; 0 at all other times
	output logic        irq,       // one clock: sets the ARM7's IF bit 24
	// Memory
	output logic        wm_req,
	output logic        wm_we,
	output logic [20:2] wm_addr,
	output logic [ 3:0] wm_be,
	output logic [31:0] wm_wdata,
	input  logic        wm_ack,
	input  logic [31:0] wm_rdata,
	// The mailbox: one access per mb_req, held until mb_ack; a read's word comes with it
	output logic        mb_req,
	output logic        mb_we,
	output logic [15:2] mb_addr,
	output logic [ 3:0] mb_be,
	output logic [31:0] mb_wdata,
	input  logic        mb_ack,
	input  logic [31:0] mb_rdata
);
	typedef enum logic [6:0] {
		S_CLR_REG, S_CLR_MEM, S_IDLE, S_GET, S_MEM, S_PWR,
		// the ARM7's access, a halfword at a time
		A_HALF, A_NEXT, A_REG, A_RAM, A_MODE, A_DEF, A_LATCH, A_REPLY, A_REPLY0,
		B_WR, B_RD, F_RD0, F_RD1, F_WR0, F_WR1,
		P_ADDR, P_MEM, P_END, P_BEGIN, P_GAP, P_DISP, P_WRAP, P_PUT, P_COUNT,
		// the timers' step
		T_START, T_US, T_US1, T_CARRY, T_PRE, T_PRE1, T_PRE2, T_MS, T_CMP, T_CMP1,
		T_BEACON, T_AGAIN, T_POST, T_POST1, T_CMD, T_CMD1, T_FREE,
		I_BEACON, I_RELOAD, I_SET, I_TXBUF, I_LISTEN, I_LISTEN0,
		// the radio's step
		R_STEP, R_SLOT, R_ADDR, R_HDR, R_HDR1, R_PRE, R_SEQ, R_SEQ1, R_SEQ2, R_PUT, R_GO, R_MOVE, R_MOVE1,
		R_ERR, R_LIMIT, R_DONE, R_CNT, R_CMD,
		// ... receiving
		X_START, X_PUT, X_STEP, X_END, X_BEGIN, X_FULL, X_CHECK, X_SAME, X_MORE, X_FILTER, X_FILTER1, X_ALIGN,
		X_FLAGS, X_FLAGS1, X_DONE, X_NEXT
	} st_t;
	st_t st, nx;       // nx: where S_GET, S_MEM and S_PWR go on
	st_t i_nx;         // where the I_ states (interrupt 14) go on

	logic [15:0] r_if, r_ie;
	logic [15:0] t;    // a halfword kept for later

	// ---------------------------------------------------------------- register RAM
	// get(r, s) reads register r; its value is in q in state s
	logic        rf_we;
	logic [ 8:0] rf_wa, rf_ra;
	logic [15:0] rf_wd, q;
	sys_ram #(
		.W (16),
		.AW(9)
	) u_regs (
		.clk,
		.we   (rf_we),
		.waddr(rf_wa),
		.wdata(rf_wd),
		.raddr(rf_ra),
		.rdata(q)
	);

	task automatic get(input logic [11:0] r, input st_t s);
		rf_ra <= r[9:1];
		st    <= S_GET;
		nx    <= s;
	endtask
	task automatic put(input logic [11:0] r, input logic [15:0] v);
		rf_we <= 1'b1;
		rf_wa <= r[9:1];
		rf_wd <= v;
	endtask

	// Power-up values; the ID is the DS Lite's chip
	logic [11:0] clr;
	logic [15:0] clr_v;
	always_comb
		case ({clr[8:0], 1'b0})
			10'h000: clr_v = 16'hC340;
			10'h02C: clr_v = 16'h0707;
			10'h036, 10'h0BC, 10'h0D4, 10'h0EE, 10'h1A2: clr_v = 16'h0001;
			10'h038, 10'h224: clr_v = 16'h0003;
			10'h050: clr_v = 16'h4000;
			10'h052: clr_v = 16'h4800;
			10'h08C: clr_v = 16'h0064;
			10'h09C: clr_v = 16'h0050;
			10'h0D0: clr_v = 16'h0401;
			10'h0D8: clr_v = 16'h0004;
			10'h0DA: clr_v = 16'h0602;
			10'h0E0: clr_v = 16'h0008;
			10'h0EC: clr_v = 16'h3F03;
			10'h0F0: clr_v = 16'hFC00;
			10'h0F2, 10'h0F4, 10'h0F6, 10'h134, 10'h290: clr_v = 16'hFFFF;
			10'h120: clr_v = 16'h0048;
			10'h122: clr_v = 16'h4840;
			10'h130: clr_v = 16'h0142;
			10'h132: clr_v = 16'h8064;
			10'h142: clr_v = 16'h2443;
			10'h144: clr_v = 16'h0042;
			10'h146, 10'h148, 10'h14A: clr_v = 16'h0016;
			10'h14C: clr_v = 16'h162C;
			10'h150: clr_v = 16'h0204;
			10'h154: clr_v = 16'h0058;
			10'h160: clr_v = 16'h0100;
			10'h168: clr_v = 16'h800D;
			10'h17C: clr_v = 16'h0800;
			10'h17E: clr_v = 16'hC008;
			10'h184: clr_v = 16'h0018;
			10'h230: clr_v = 16'h0047;
			10'h234: clr_v = 16'h0EFF;
			10'h278: clr_v = 16'h000F;
			10'h27C: clr_v = 16'h000A;
			default: clr_v = 16'h0000;
		endcase

	// ---------------------------------------------------------------- memory, by halfword
	// mem(we, a, v, s) reads or writes halfword a; a read's value is in t in state s
	logic m_hi;
	task automatic mem(input logic w, input logic [12:0] a, input logic [15:0] v, input st_t s);
		wm_req   <= 1'b1;
		wm_we    <= w;
		wm_addr  <= {7'h3C, a[12:1]};
		wm_be    <= a[0] ? 4'b1100 : 4'b0011;
		wm_wdata <= {v, v};
		m_hi     <= a[0];
		st       <= S_MEM;
		nx       <= s;
	endtask

	// ---------------------------------------------------------------- the ARM7's access
	logic        req_pend, a_we, a_h;  // a_h: the upper halfword's turn
	logic [ 3:0] a_be;
	logic [23:2] a_addr;
	logic [31:0] a_wd, a_rd;
	wire  [14:0] off = {a_addr[14:2], a_h, 1'b0};
	wire  [11:0] ix = off[11:0];
	wire  [ 1:0] hbe = a_h ? a_be[3:2] : a_be[1:0];
	wire  [15:0] wv = a_h ? a_wd[31:16] : a_wd[15:0];
	wire         mirror = off[14:12] != 3'd0;  // register mirrors: the data ports do not step there

	task automatic answer(input logic [15:0] v);
		if (a_h) a_rd[31:16] <= v;
		else a_rd[15:0] <= v;
	endtask

	// What a write leaves in a register
	function automatic logic [15:0] keep(input logic [11:0] r, input logic [15:0] v);
		case (r)
			12'h004, 12'h0E8, 12'h0EA: keep = v & 16'h0001;
			12'h006: keep = v & 16'h007F;
			12'h028: keep = v & 16'h000F;
			12'h02A: keep = v & 16'h07FF;
			12'h030: keep = v & 16'hFF0E;
			12'h036, 12'h038: keep = v & 16'h0003;
			12'h040: keep = v & 16'h8001;
			12'h058, 12'h062, 12'h068, 12'h074: keep = v & 16'h1FFE;
			12'h056, 12'h05A, 12'h05C, 12'h064, 12'h06C, 12'h076: keep = v & 16'h0FFF;
			12'h070, 12'h0AC, 12'h0AE, 12'h0B4: keep = 16'h0000;
			12'h0F0: keep = v & 16'hFC00;
			12'h184: keep = v & 16'h413F;
			default: keep = v;
		endcase
	endfunction
	function automatic logic read_only(input logic [11:0] r);
		case (r)
			12'h000, 12'h034, 12'h044, 12'h054, 12'h060, 12'h098, 12'h0B0, 12'h0B6, 12'h0B8, 12'h15C, 12'h15E,
			12'h180, 12'h19C, 12'h1A8, 12'h1AC, 12'h1C4, 12'h210, 12'h214, 12'h268: read_only = 1'b1;
			default: read_only = 1'b0;
		endcase
	endfunction

	// W_MODE_RST's defaults: 0-25 with bit 14, 26-30 with bit 13
	logic [ 4:0] def_i;
	logic [27:0] def;  // {register, value}
	always_comb
		case (def_i)
			5'd0:    def = {12'h006, 16'h0000};
			5'd1:    def = {12'h008, 16'h0000};
			5'd2:    def = {12'h00A, 16'h0000};
			5'd3:    def = {12'h018, 16'h0000};
			5'd4:    def = {12'h01A, 16'h0000};
			5'd5:    def = {12'h01C, 16'h0000};
			5'd6:    def = {12'h020, 16'h0000};
			5'd7:    def = {12'h022, 16'h0000};
			5'd8:    def = {12'h024, 16'h0000};
			5'd9:    def = {12'h028, 16'h0000};
			5'd10:   def = {12'h02A, 16'h0000};
			5'd11:   def = {12'h02C, 16'h0707};
			5'd12:   def = {12'h02E, 16'h0000};
			5'd13:   def = {12'h050, 16'h4000};
			5'd14:   def = {12'h052, 16'h4800};
			5'd15:   def = {12'h084, 16'h0000};
			5'd16:   def = {12'h0BC, 16'h0001};
			5'd17:   def = {12'h0D0, 16'h0401};
			5'd18:   def = {12'h0D4, 16'h0001};
			5'd19:   def = {12'h0E0, 16'h0008};
			5'd20:   def = {12'h0EC, 16'h3F03};
			5'd21:   def = {12'h194, 16'h0000};
			5'd22:   def = {12'h198, 16'h0000};
			5'd23:   def = {12'h1A2, 16'h0001};
			5'd24:   def = {12'h224, 16'h0003};
			5'd25:   def = {12'h230, 16'h0047};
			5'd26:   def = {12'h056, 16'h0000};
			5'd27:   def = {12'h0C0, 16'h0000};
			5'd28:   def = {12'h0C4, 16'h0000};
			5'd29:   def = {12'h1A4, 16'h0000};
			default: def = {12'h278, 16'h000F};
		endcase

	// Baseband registers with a fixed value
	function automatic logic bb_fixed(input logic [7:0] r);
		bb_fixed = r == 8'h00 || (r >= 8'h0D && r <= 8'h12) || (r >= 8'h16 && r <= 8'h1A) || r == 8'h27 || r == 8'h4D
		        || (r >= 8'h5D && r <= 8'h61) || r == 8'h64 || r == 8'h66 || r >= 8'h69;
	endfunction
	function automatic logic [15:0] bb_value(input logic [7:0] r);
		case (r)
			8'h00:   bb_value = 16'h006D;
			8'h64:   bb_value = 16'h00FF;
			default: bb_value = 16'h0000;
		endcase
	endfunction

	// The RAM data ports count in halfwords; bit 12 is a gap's overflow
	logic [12:0] p_a;
	wire         p_tx = ix[4];  // 0x070, else 0x060

	// The random number: 11 bits that change with every tick. A read gives the value at the read before.
	logic [10:0] rnd, rnd_q;

	// ---------------------------------------------------------------- power
	logic       mode_on;      // W_MODE_RST bit 0
	logic [2:0] pw_mode;      // W_MODE_WEP bits 2:0
	logic       clk_off;      // W_POWER_US bit 0
	logic [1:0] pw_tx;        // W_POWER_TX: bit 0 wakes on interrupt 15, bit 1 stays on after interrupt 13
	logic [1:0] pw_deep;      // 0x048: bit 0 keeps the power on, bit 1 forces it on
	logic       ps_off, ps_change, ps_on_rq, ps_off_rq;  // W_POWERSTATE bits 9, 8, 1, 0
	logic       pf_en, pf_off;  // W_POWERFORCE bits 15, 0
	logic       trx;          // the transceiver is on (0x034)
	logic [3:0] rf_status;    // 0 after reset, 1 receiving, 9 idle
	logic [8:0] wake;         // steps until the power is on: 2,048 us
	logic       go_on, go_off;  // S_PWR: a timer wants the power on or off

	// S_PWR brings power and transceiver to what the registers ask for
	wire want_on  = go_on || (!go_off && ps_off && ps_on_rq);
	wire want_off = go_off || (!go_on && !ps_off && ps_off_rq);
	logic set_on, set_off;
	always_comb begin
		set_on  = 1'b0;
		set_off = 1'b0;
		if (pf_en) begin
			set_on  = !pf_off;
			set_off = pf_off;
		end else if (!mode_on) set_off = 1'b1;
		else if (want_on || pw_deep[1]) set_on = 1'b1;
		else if (want_off && !pw_deep[0]) set_off = 1'b1;
	end
	// Power-save modes 1 and 2 force bits of 0x048 while W_POWER_TX bit 1 is set
	function automatic logic [1:0] deep(input logic [2:0] mode, input logic [1:0] v);
		deep = v | {mode == 3'd1 || mode == 3'd2, mode == 3'd2};
	endfunction

	task automatic power_update(input logic on, input logic off_, input st_t s);
		go_on  <= on;
		go_off <= off_;
		st     <= S_PWR;
		nx     <= s;
	endtask

	// ---------------------------------------------------------------- timers
	// 8 us are 268.112 ticks: every ninth step takes 269
	logic [8:0] pre;
	logic [3:0] ninth;
	logic [3:0] steps;                  // steps due: the memory may keep one waiting for longer than 8 us
	wire        step_due = tick && power && !clk_off && pre == 9'd1 && steps != 4'd15;
	wire        step_go = st == S_IDLE && steps != 4'd0;
	logic       us_en, cmp_en, cmd_en;  // W_US_COUNTCNT, W_US_COMPARECNT, W_CMD_COUNTCNT
	logic       block;                  // no interrupt 14 from the beacon counter until the compare matches
	logic [9:3] us;                     // the microsecond counter's low bits after this step
	logic [1:0] word;                   // word of the 64-bit counter
	logic [2:0] tens;                   // W_CMD_COUNT counts 10 us: four of five steps take one off
	logic       i_from_beacon;

	wire [16:0] us_n = {1'b0, q} + 17'd8;

	// ---------------------------------------------------------------- radio
	// A frame to send goes through these phases; `left` counts the steps of 8 us until the next:
	//   GAP   the air must be free for a while, then the waiting frame with the highest priority is next
	//   PRE   preamble; interrupt 7 at its end
	//   DATA  one halfword a step at 2 Mbit/s, every second step at 1 Mbit/s
	//   ACK   time for the answer of a single receiver. Without one the frame is sent again from GAP on, until
	//         W_TX_RETRYLIMIT is used up
	//   CMD   after a multiplayer command, time for the other consoles' replies, then the acknowledgement, with
	//         interrupt 7 at the end of its preamble
	// A frame to receive has only PRE, with interrupt 6 at its end, and DATA. The halfwords go straight into the
	// receive buffer; whether the frame was for us shows at its end, and only then the buffer's write cursor moves.
	typedef enum logic [2:0] {H_IDLE, H_GAP, H_PRE, H_DATA, H_ACK, H_CMD} ph_t;
	ph_t         ph;
	logic [13:0] left;
	logic [ 5:0] tx_on;     // bit 15 of W_TXBUF_LOC1, CMD, LOC2, LOC3, REPLY2, REPLY1
	logic [ 3:0] tx_req;    // W_TXREQ_READ, for the first four
	logic        bcn_due;   // the beacon waits or is on the air
	logic [ 2:0] slot;      // the frame on the air: a bit number of tx_on, or 4 for the beacon
	logic [11:0] ra;        // its header, a halfword address in WiFi RAM
	logic [ 4:0] k;         // halfword of the frame, counted from the header, for R_HDR and R_PUT
	logic        fast;      // 2 Mbit/s
	logic        own_seq;   // it keeps the sequence number it has
	logic        no_ack;    // it needs no answer: sent to a group, or a command that asks nobody
	logic        err7;      // W_TX_ERR_COUNT bit 7
	logic        cmd0;      // W_CMD_COUNT is 0
	logic        rx;        // the frame on the air, or the last one, is received
	logic        rx_on;     // W_RXCNT bit 15
	logic        to_us;     // its receiver is W_MACADDR
	logic        ours;      // its network is W_BSSID

	wire  [ 3:0] tx_want = tx_on[3:0] & tx_req;
	wire  [ 3:0] tx_air = ph == H_IDLE || ph == H_GAP || rx || slot[2] ? 4'd0 : 4'd1 << slot[1:0];
	wire  [11:0] rk = ra + {7'd0, k};
	wire  [15:0] q_inc = q + 16'd1, q_dec = q - 16'd1;
	wire  [ 3:0] q_low = q[3:0];

	function automatic logic [11:0] slot_reg(input logic [2:0] n);
		case (n)
			3'd0:    slot_reg = 12'h0A0;
			3'd1:    slot_reg = 12'h090;
			3'd2:    slot_reg = 12'h0A4;
			3'd3:    slot_reg = 12'h0A8;
			default: slot_reg = 12'h080;
		endcase
	endfunction

	// ---------------------------------------------------------------- mailbox
	// mb_kind and the fixed bits below keep writes out of everything but the first word and the slots for frames sent
	enum logic [1:0] {M_OURS, M_THEIRS, M_TX, M_RX} mb_kind;
	logic        mb_new;    // no start number yet
	logic        mb_on;     // the start number is answered
	logic        mb_tx;     // the frame on the air goes to the mailbox
	logic [ 7:0] mb_num;
	logic [ 3:0] tw, tr;    // frames sent: written, read by the other side
	logic [ 4:0] rw, rr;    // frames to receive: written by the other side, read
	logic [ 9:0] mb_i;      // halfword in the slot
	logic [15:0] mb_wd;
	logic [31:0] mb_d;      // the last two halfwords read
	wire         mb_room = mb_on && !slot[2] && slot != 3'd1 && tw != {~tr[3], tr[2:0]};
	assign mb_we    = mb_kind == M_OURS || mb_kind == M_TX;
	assign mb_be    = mb_kind == M_OURS ? 4'b1111 : mb_i[0] ? 4'b1100 : 4'b0011;
	assign mb_wdata = mb_kind == M_OURS ? {8'h4E, mb_num, 3'd0, rr, 4'd0, tw} : {2{mb_wd}};
	always_comb
		case (mb_kind)
			M_OURS:   mb_addr = 14'd0;
			M_THEIRS: mb_addr = 14'd2;
			M_TX:     mb_addr = {2'b01, tw[2:0], mb_i[9:1]};
			default:  mb_addr = {1'b1, rr[3:0], mb_i[9:1]};
		endcase
	wire [15:0] mb_h = mb_i[0] ? mb_d[31:16] : mb_d[15:0];

	// The register a halfword of a received frame is compared with: receiver, sender or network. From the access
	// point the sender is the network; between stations and in management frames it has a place of its own.
	logic [11:0] same;
	always_comb
		case (mb_i[3:0])
			4'd4:        same = 12'h018;
			4'd5:        same = 12'h01A;
			4'd6:        same = 12'h01C;
			4'd7, 4'd10: same = 12'h020;
			4'd8, 4'd11: same = 12'h022;
			default:     same = 12'h024;
		endcase
	wire         from_ap = ra[9:8] == 2'b10;  // ra holds a received frame's control field
	wire         beacon = ra[7:2] == 6'b1000_00;
	wire  [12:0] mb_hw = mb_d[29:17] + {12'd0, mb_d[16]};  // the slot's length in halfwords

	// What is written next: the frame, or before it the rate, the length and the strength of the signal (a good one)
	logic [15:0] x_wd;
	always_comb
		if (ph == H_DATA) x_wd = mb_h;
		else
			case (k)
				5'd3:    x_wd = {8'd0, mb_d[7:0]};
				5'd4:    x_wd = mb_d[31:16];
				5'd5:    x_wd = 16'h4080;
				default: x_wd = 16'h0040;
			endcase

	// ---------------------------------------------------------------- interrupt
	logic act_q;
	wire  act = (r_if & r_ie) != 16'd0;
	assign irq = act && !act_q;

	always_ff @(posedge clk) begin
		rf_we    <= 1'b0;
		wf_ack   <= 1'b0;
		wf_rdata <= wf_ack ? a_rd : 32'd0;
		act_q    <= act;

		if (mb_ack) begin
			mb_req <= 1'b0;
			mb_d   <= mb_rdata;
			if (mb_kind == M_THEIRS) begin
				if (mb_new) begin
					// a number that is not answered yet, whatever is there
					mb_new  <= 1'b0;
					mb_num  <= mb_rdata[23:16] + 8'd1;
					mb_kind <= M_OURS;
					mb_req  <= 1'b1;
				end else begin
					mb_on <= mb_rdata[31:16] == {8'h57, mb_num};
					rw    <= mb_rdata[12:8];
					tr    <= mb_rdata[3:0];
				end
			end
		end

		if (tick) rnd <= {rnd[9:0], rnd[10] ^ rnd[0]};
		if (tick && power && !clk_off) begin
			pre <= pre - 9'd1;
			if (pre == 9'd1) begin
				pre       <= ninth == 4'd8 ? 9'd269 : 9'd268;
				ninth     <= ninth == 4'd8 ? 4'd0 : ninth + 4'd1;
			end
		end
		steps <= steps + {3'd0, step_due} - {3'd0, step_go};
		if (wf_req) begin
			req_pend <= 1'b1;
			a_we     <= wf_we;
			a_be     <= wf_be;
			a_addr   <= wf_addr;
			a_wd     <= wf_wdata;
		end

		case (st)
			S_CLR_REG: begin
				put({2'd0, clr[8:0], 1'b0}, clr_v);
				clr <= clr[8:0] == 9'd511 ? 12'd0 : clr + 12'd1;
				if (clr[8:0] == 9'd511) st <= S_CLR_MEM;
			end
			S_CLR_MEM: begin
				wm_req   <= !wm_ack;
				wm_we    <= 1'b1;
				wm_addr  <= {7'h3C, clr};
				wm_be    <= 4'hF;
				wm_wdata <= 32'd0;
				if (wm_ack) clr <= clr + 12'd1;
				if (wm_ack && clr == 12'hC9F) st <= S_IDLE;
			end
			S_IDLE:
				if (step_go) st <= T_START;
				else if (req_pend) begin
					req_pend <= 1'b0;
					a_rd     <= 32'd0;
					a_h      <= a_be[1:0] == 2'b00;
					st       <= A_HALF;
				end
			S_GET: st <= nx;
			S_MEM: if (wm_ack) begin
				wm_req <= 1'b0;
				t      <= m_hi ? wm_rdata[31:16] : wm_rdata[15:0];
				st     <= nx;
			end
			S_PWR: begin
				st <= nx;
				if (set_on && (ps_off || !trx)) begin
					trx       <= 1'b1;
					ps_change <= 1'b1;
					if (!trx) rf_status <= 4'd1;
					if (ps_off && wake == 9'd0) begin
						wake     <= 9'd256;
						r_if[11] <= 1'b1;
					end
				end
				if (set_off) begin
					trx       <= 1'b0;
					rf_status <= 4'd9;
					ps_off    <= 1'b1;
					ps_change <= 1'b0;
					ps_off_rq <= 1'b0;
					wake      <= 9'd0;
				end
			end

			// ---------------------------------------------------- the ARM7
			A_HALF: begin
				st <= A_NEXT;
				if (hbe == 2'b00 || a_addr[23:16] != 8'h80 || !power) ;
				else if (off[14:13] == 2'b01) begin
					if (!a_we) answer(16'hFFFF);
				end else if (a_we && hbe != 2'b11) ;  // the chip ignores byte writes
				else if (off[14:13] == 2'b10) mem(a_we, {1'b0, off[12:1]}, wv, A_RAM);
				else if (ix[11:10] != 2'd0) mem(a_we, {2'b10, ix[11:1]}, wv, A_RAM);
				else if (a_we) begin
					if (!read_only(ix)) put(ix, keep(ix, wv));
					case (ix)
						12'h004: begin
							mode_on <= wv[0];
							def_i   <= wv[14] ? 5'd0 : 5'd26;
							if (wv[14]) pw_mode <= 3'd0;
							if (wv[0] != mode_on) st <= A_MODE;
							else if (wv[14:13] != 2'd0) st <= A_DEF;
						end
						12'h006: begin
							pw_mode <= wv[2:0];
							if (pw_tx[1]) begin
								pw_deep <= deep(wv[2:0], pw_deep);
								if (wv[2:0] != 3'd3) {ps_on_rq, ps_off_rq} <= 2'd0;
								power_update(1'b0, 1'b0, A_NEXT);
							end
						end
						12'h010: r_if <= r_if & (~wv | {10'd0, err7, 5'd0});
						12'h012: r_ie <= wv;
						12'h1C0: err7 <= wv[7];
						12'h21C: r_if <= r_if | (wv & 16'hFBFF);
						12'h030: begin
							rx_on <= wv[15];
							if (wv[0]) begin
								get(12'h056, A_LATCH);
								if (rx && ph != H_IDLE) begin  // what is on the air starts over in the empty buffer
									ph        <= H_IDLE;
									rf_status <= 4'd1;
								end
							end else if (wv[7]) get(12'h094, A_REPLY);
						end
						12'h036: clk_off <= wv[0];
						12'h038: begin
							pw_tx <= wv[1:0];
							if (wv[1]) begin
								pw_deep <= deep(pw_mode, pw_deep);
								power_update(1'b0, 1'b0, A_NEXT);
							end
						end
						12'h03C: if (pw_mode == 3'd3) begin
							// only the change away from the present state can be asked for
							ps_on_rq  <= wv[1] && ps_off && !ps_change;
							ps_off_rq <= wv[0] && !(ps_off && !ps_change);
							if (!ps_off) ps_change <= 1'b0;
							power_update(1'b0, 1'b0, A_NEXT);
						end
						12'h040: begin
							pf_en  <= wv[15];
							pf_off <= wv[0];
							if (wv[15] && wv[0]) tx_req <= 4'd0;
							power_update(1'b0, 1'b0, A_NEXT);
						end
						12'h048: begin
							pw_deep <= pw_tx[1] ? deep(pw_mode, wv[1:0]) : wv[1:0];
							power_update(1'b0, 1'b0, A_NEXT);
						end
						12'h060: if (!mirror) get(12'h05C, P_COUNT);
						12'h070: if (!mirror) get(12'h068, P_ADDR);
						12'h0A0: tx_on[0] <= wv[15];
						12'h0A4: tx_on[2] <= wv[15];
						12'h0A8: tx_on[3] <= wv[15];
						12'h094: tx_on[5] <= wv[15];
						12'h090: begin  // a command can only start while W_CMD_COUNT runs, and wakes the chip
							tx_on[1] <= wv[15] && (tx_on[1] || !cmd0);
							if (wv[15] && !cmd0) power_update(1'b1, 1'b0, A_NEXT);
						end
						12'h0AC: tx_req <= tx_req & ~wv[3:0];
						12'h0AE: tx_req <= tx_req | wv[3:0];
						12'h0B4: tx_on <= tx_on & ~{wv[7:6], wv[3:0]};
						12'h0E8: us_en <= wv[0];
						12'h0EA: begin
							cmp_en <= wv[0];
							if (wv[1] && cmp_en) begin
								i_nx <= A_NEXT;
								st   <= I_SET;
							end
						end
						12'h0EE: cmd_en <= wv[0];
						12'h0F0: if (wv[0]) block <= 1'b1;
						12'h118: begin
							tens <= 3'd0;
							cmd0 <= wv == 16'd0;
						end
						12'h158: if (wv[15:12] == 4'h5 && !bb_fixed(wv[7:0])) get(12'h15A, B_WR);
						12'h17C:
							if (wv[7]) mem(1'b0, {7'b1100100, wv[6:2], 1'b0}, 16'd0, F_RD0);
							else get(12'h17E, F_WR0);
						default: ;
					endcase
				end else
					case (ix)
						12'h010: answer(r_if);
						12'h012: answer(r_ie);
						12'h034: answer({15'd0, trx});
						12'h03C: answer({6'd0, ps_off, ps_change, 6'd0, ps_on_rq, ps_off_rq});
						12'h044: begin
							answer({5'd0, rnd_q});
							rnd_q <= rnd;
						end
						12'h048: answer({14'd0, pw_deep});
						12'h060: get(mirror ? 12'h060 : 12'h058, mirror ? A_REG : P_ADDR);
						12'h0B0: answer({11'd0, !(pf_en && pf_off), tx_req});
						12'h0B6: answer({11'd0, bcn_due, tx_want | tx_air});
						12'h15C: get(12'h158, B_RD);
						12'h15E, 12'h180, 12'h21C: ;  // the serial ports are never busy
						12'h19C:
							case (rf_status)
								4'd1, 4'd5: answer(16'h0084);
								4'd3:       answer(ph == H_DATA ? 16'h0046 : 16'h0044);
								4'd6:       answer(ph == H_DATA ? 16'h0087 : 16'h0085);
								4'd8, 4'd9: answer(16'h0046);
								default:    answer(16'h0004);
							endcase
						12'h214: answer({12'd0, rf_status});
						default: get(ix, A_REG);
					endcase
			end
			A_NEXT:
				if (!a_h && a_be[3:2] != 2'b00) begin
					a_h <= 1'b1;
					st  <= A_HALF;
				end else begin
					wf_ack <= 1'b1;
					st     <= S_IDLE;
				end
			A_REG: begin
				case (ix)
					12'h090: answer({tx_on[1], q[14:0]});
					12'h094: answer({tx_on[5], q[14:0]});
					12'h098: answer({tx_on[4], q[14:0]});
					12'h0A0: answer({tx_on[0], q[14:0]});
					12'h0A4: answer({tx_on[2], q[14:0]});
					12'h0A8: answer({tx_on[3], q[14:0]});
					12'h0BC: answer(q & 16'h0003);
					default: answer(q);
				endcase
				if (ix[11:4] == 8'h1D || ix == 12'h1C0) put(ix, 16'd0);  // a read clears the error counters
				if (ix == 12'h1C0) err7 <= 1'b0;
				st <= A_NEXT;
			end
			A_RAM: begin
				if (!a_we) answer(t);
				st <= A_NEXT;
			end
			A_MODE: begin
				put(12'h27C, wv[0] ? 16'h0005 : 16'h000A);
				if (!trx) rf_status <= 4'd9;
				power_update(1'b0, 1'b0, wv[14:13] != 2'd0 ? A_DEF : A_NEXT);
			end
			A_DEF: begin
				put(def[27:16], def[15:0]);
				def_i <= def_i + 5'd1;
				if (def_i == 5'd30 || (def_i == 5'd25 && !wv[13])) st <= A_NEXT;
			end
			// W_RXCNT bit 0: the receive buffer's write cursor starts at W_RXBUF_WR_ADDR
			A_LATCH: begin
				put(12'h054, q);
				if (wv[7]) get(12'h094, A_REPLY);
				else st <= A_NEXT;
			end
			// W_RXCNT bit 7: the reply to send next becomes the current one
			A_REPLY: begin
				put(12'h098, q);
				tx_on[5:4] <= {1'b0, tx_on[5]};
				st         <= A_REPLY0;
			end
			A_REPLY0: begin
				put(12'h094, 16'd0);
				st <= A_NEXT;
			end

			// Baseband: a write takes W_BB_WRITE, a read of W_BB_READ fetches the register W_BB_CNT names
			B_WR: mem(1'b1, {5'b11000, wv[7:0]}, {8'd0, q[7:0]}, A_NEXT);
			B_RD: begin
				st <= A_NEXT;
				if (q[15:12] == 4'h6) begin
					if (bb_fixed(q[7:0])) answer(bb_value(q[7:0]));
					else mem(1'b0, {5'b11000, q[7:0]}, 16'd0, A_RAM);
				end
			end
			// RF: 18 bits, W_RF_DATA1 and bits 1:0 of W_RF_DATA2
			F_RD0: begin
				put(12'h17E, t);
				mem(1'b0, {7'b1100100, wv[6:2], 1'b1}, 16'd0, F_RD1);
			end
			F_RD1: begin
				put(12'h17C, {wv[15:2], t[1:0]});
				st <= A_NEXT;
			end
			F_WR0: mem(1'b1, {7'b1100100, wv[6:2], 1'b0}, q, F_WR1);
			F_WR1: mem(1'b1, {7'b1100100, wv[6:2], 1'b1}, {14'd0, wv[1:0]}, A_NEXT);

			// RAM data ports: 0x070 writes at W_TXBUF_WR_ADDR, 0x060 reads at W_RXBUF_RD_ADDR. The address then
			// steps, past the end of the receive buffer to its start, and over the gap.
			P_ADDR: begin
				p_a <= {1'b0, q[12:1]};
				mem(p_tx, {1'b0, q[12:1]}, wv, P_MEM);
			end
			P_MEM: begin
				if (!p_tx) begin
					answer(t);
					put(12'h060, t);
				end
				p_a <= {1'b0, p_a[11:0] + 12'd1};
				if (p_tx) get(12'h074, P_GAP);
				else get(12'h052, P_END);
			end
			P_END: begin
				t <= q;
				if (p_a[11:0] == q[12:1]) get(12'h050, P_BEGIN);
				else get(12'h062, P_GAP);
			end
			P_BEGIN: begin
				p_a <= {1'b0, q[12:1]};
				get(12'h062, P_GAP);
			end
			P_GAP:
				if (p_a[11:0] == q[12:1]) get(p_tx ? 12'h076 : 12'h064, P_DISP);
				else st <= P_PUT;
			P_DISP: begin
				p_a <= p_a + {1'b0, q[11:0]};
				if (p_tx) st <= P_PUT;
				else begin
					put(12'h064, 16'd0);  // the DS Lite's chip uses a receive gap once
					get(12'h050, P_WRAP);
				end
			end
			P_WRAP: begin
				if (p_a >= {1'b0, t[12:1]}) p_a <= p_a + {1'b0, q[12:1]} - {1'b0, t[12:1]};
				st <= P_PUT;
			end
			P_PUT: begin
				put(p_tx ? 12'h068 : 12'h058, {3'd0, p_a[11:0], 1'b0});
				get(p_tx ? 12'h06C : 12'h05C, P_COUNT);
			end
			P_COUNT: begin
				if (q != 16'd0) put(p_tx ? 12'h06C : 12'h05C, q_dec);
				if (q == 16'd1) r_if[p_tx ? 8 : 9] <= 1'b1;
				st <= A_NEXT;
			end

			// ---------------------------------------------------- the timers, 8 us on
			T_START: begin
				st <= T_US;
				if (wake != 9'd0) wake <= wake - 9'd1;
				if (wake == 9'd1) begin
					{ps_off, ps_change, ps_on_rq, ps_off_rq} <= 4'd0;
					rf_status <= 4'd1;
					power_update(1'b0, 1'b0, T_US);
				end
			end
			T_US:
				if (us_en) get(12'h0F8, T_US1);
				else st <= T_CMD;
			T_US1: begin
				put(12'h0F8, us_n[15:0]);
				us   <= us_n[9:3];
				word <= 2'd1;
				if (us_n[16]) get(12'h0FA, T_CARRY);
				else st <= T_PRE;
			end
			T_CARRY: begin
				put({9'h01F, word, 1'b0}, q_inc);
				word <= word + 2'd1;
				if (q == 16'hFFFF && word != 2'd3) get({9'h01F, word + 2'd1, 1'b0}, T_CARRY);
				else st <= T_PRE;
			end
			// Interrupt 15 comes W_PRE_BEACON us before the beacon counter runs out, which is in
			// (count - 1) * 1024 + (-us mod 1024) us
			T_PRE:
				if (cmp_en) get(12'h11C, T_PRE1);
				else st <= T_MS;
			T_PRE1: begin
				t <= q;
				get(12'h110, T_PRE2);
			end
			T_PRE2: begin
				st <= T_MS;
				if (t == {10'd0, q[15:10]} + 16'd1 && us == -q[9:3]) begin
					r_if[15] <= 1'b1;
					if (pw_tx[0]) power_update(1'b1, 1'b0, T_MS);
				end
			end
			// The rest counts in units of 1,024 us
			T_MS: begin
				word <= 2'd0;
				if (us != 7'd0) st <= T_CMD;
				else if (cmp_en) get(12'h0F8, T_CMP);
				else get(12'h11C, T_BEACON);
			end
			T_CMP: begin
				t <= q;
				get({9'h01E, word, 1'b0}, T_CMP1);
			end
			T_CMP1: begin
				word <= word + 2'd1;
				if (word == 2'd0 ? t[15:10] != q[15:10] : t != q) get(12'h11C, T_BEACON);
				else if (word != 2'd3) get({9'h01F, word + 2'd1, 1'b0}, T_CMP);
				else begin
					block         <= 1'b0;
					i_from_beacon <= 1'b0;
					i_nx          <= T_AGAIN;
					get(12'h08C, I_BEACON);
				end
			end
			T_AGAIN: get(12'h11C, T_BEACON);
			T_BEACON: begin
				i_from_beacon <= 1'b1;
				i_nx          <= T_POST;
				if (q != 16'd0) put(12'h11C, q_dec);
				if (q == 16'd0) get(12'h08C, I_RELOAD);
				else if (q == 16'd1) get(12'h08C, I_BEACON);
				else st <= T_POST;
			end
			T_POST: get(12'h134, T_POST1);
			T_POST1: begin
				if (q != 16'd0) put(12'h134, q_dec);
				st <= T_CMD;
				if (q == 16'd1) begin
					r_if[13] <= 1'b1;
					if (pw_mode == 3'd0 && !pw_tx[1]) power_update(1'b0, 1'b1, T_CMD);
				end
			end
			T_CMD: get(12'h118, T_CMD1);
			T_CMD1: begin
				if (cmd_en) begin
					tens <= tens == 3'd4 ? 3'd0 : tens + 3'd1;
					if (tens != 3'd0 && q != 16'd0) put(12'h118, q_dec);
				end
				cmd0 <= q == 16'd0;
				get(12'h10C, T_FREE);
			end
			T_FREE: begin
				if (q != 16'd0) put(12'h10C, q < 16'd8 ? 16'd0 : q - 16'd8);
				st <= R_STEP;
			end

			// ---------------------------------------------------- interrupt 14, the beacon
			I_RELOAD: begin
				put(12'h11C, q);
				st <= i_nx;
			end
			I_BEACON: begin
				put(12'h11C, q);
				st <= cmp_en && !(block && i_from_beacon) ? I_SET : i_nx;
			end
			I_SET: begin
				r_if[14] <= 1'b1;
				put(12'h134, 16'hFFFF);
				tx_req <= tx_req & 4'b0010;
				get(12'h080, I_TXBUF);
			end
			I_TXBUF: begin
				bcn_due <= q[15];
				get(12'h088, I_LISTEN);
			end
			I_LISTEN: begin
				if (q == 16'd0) get(12'h08E, I_LISTEN0);
				else begin
					put(12'h088, q_dec);
					st <= i_nx;
				end
			end
			I_LISTEN0: begin
				put(12'h088, q_dec);
				st <= i_nx;
			end

			// ---------------------------------------------------- the radio, 8 us on
			R_STEP: begin
				st <= S_IDLE;
				if (hold || (mb_req && mb_on)) ;
				else if (!trx || ps_off) begin
					ph <= H_IDLE;  // a frame that was cut off waits for the power
					if (!mode_on) bcn_due <= 1'b0;
				end else if (ph != H_IDLE && left[13:1] != 13'd0 && !(ph == H_GAP && bcn_due)) begin
					left <= left - 14'd1;
					if (ph == H_DATA && (fast || !left[0])) get(12'h268, rx ? X_PUT : R_MOVE);
					if (rx && ph == H_PRE && left < 14'd9) get(left[3] ? 12'h054 : 12'h268, left[3] ? X_START : X_PUT);
					if (ph == H_CMD && no_ack && left[4:0] == 5'd29) begin
						put(12'h268, 16'h0FC0);
						rf_status <= 4'd8;
					end
					if (ph == H_CMD && no_ack && left[4:0] == 5'd17) r_if[7] <= 1'b1;
				end else
					case (ph)
						H_IDLE: begin
							// what is there to receive? Asked now and then, and always before a frame is sent
							if (!mb_req && (mb_new || rnd[4:0] == 5'd0 || tx_want != 4'd0)) begin
								mb_kind <= M_THEIRS;
								mb_req  <= 1'b1;
							end
							if (!bcn_due && mb_on && rw != rr && rx_on && !(rx && tx_want != 4'd0)) begin
								rx        <= 1'b1;
								ph        <= H_PRE;
								left      <= 14'd24;
								rf_status <= 4'd6;
								mb_kind   <= M_RX;
								mb_i      <= 10'd0;
								mb_req    <= 1'b1;
							end else if (bcn_due || tx_want != 4'd0) begin
								// a DS takes 50 to 500 us
								ph   <= H_GAP;
								left <= bcn_due ? 14'd1 : 14'd6 + {8'd0, rnd[4:0], 1'b0};
							end
						end
						H_GAP:
							if (bcn_due || tx_want != 4'd0) begin
								rx   <= 1'b0;
								slot <= bcn_due ? 3'd4 : tx_want[3] ? 3'd3 : tx_want[2] ? 3'd2 : tx_want[1] ? 3'd1 : 3'd0;
								st   <= R_SLOT;
							end else ph <= H_IDLE;
						H_PRE:
							if (rx) begin
								fast    <= mb_d[7:0] == 8'h14;
								left    <= mb_d[7:0] == 8'h14 ? {1'b0, mb_hw} + 14'd1 : {mb_hw, 1'b1};
								r_if[6] <= 1'b1;
								ph      <= H_DATA;
								mb_i    <= 10'd2;
								mb_req  <= 1'b1;
							end else begin
								k  <= 5'd5;
								st <= R_HDR;
							end
						H_DATA:
							if (rx) get(12'h0E0, X_FILTER);
							else if (slot[2] || slot == 3'd1) get(12'h008, R_CNT);
							else if (no_ack) st <= R_SLOT;
							else begin
								ph        <= H_ACK;
								left      <= fast ? 14'd32 : 14'd39;  // 14 bytes and their preamble
								rf_status <= 4'd1;
							end
						H_ACK:
							if (mb_tx) begin
								no_ack <= 1'b1;
								st     <= R_SLOT;
							end else get(12'h1C0, R_ERR);
						default: if (no_ack || cmd0) get(12'h008, R_CNT);
					endcase
			end
			R_SLOT: get(slot_reg(slot), ph == H_GAP ? R_ADDR : ph == H_PRE ? R_SEQ : R_DONE);
			R_ADDR: begin
				ra <= q[11:0];
				k  <= 5'd4;
				st <= R_HDR;
			end
			R_HDR: mem(1'b0, {1'b0, rk}, 16'd0, R_HDR1);
			R_HDR1:
				case (k)
					5'd4: get(12'h0BC, R_PRE);
					5'd5: begin
						mb_tx <= mb_room;
						if (mb_room) begin
							mb_kind <= M_TX;
							mb_i    <= 10'd1;
							mb_wd   <= {2'd0, t[13:0]};
							mb_req  <= 1'b1;
						end
						left <= fast ? {1'b0, t[13:1]} + {13'd0, t[0]} : t[13:0];
						k    <= 5'd8;
						st   <= R_HDR;
					end
					5'd8: begin
						no_ack <= t[0];
						k      <= 5'd2;
						st     <= R_HDR;
					end
					5'd2: begin
						// how often it was sent before: a retry keeps its sequence number
						own_seq <= t[7:0] != 8'd0;
						mem(1'b1, {1'b0, rk}, {8'd0, t[7:0] + 8'(ph == H_ACK)}, ph == H_ACK ? S_IDLE : R_SLOT);
						if (ph == H_ACK) ph <= H_IDLE;
					end
					default: begin
						no_ack <= t[15:1] == 15'd0;  // the consoles a command asks
						st     <= S_IDLE;
					end
				endcase
			R_PRE: begin
				fast      <= t[7:0] == 8'h14;
				ph        <= H_PRE;
				left      <= t[7:0] == 8'h14 && q[2] ? 14'd12 : 14'd24;  // 96 or 192 us
				rf_status <= 4'd3;
				st        <= S_IDLE;
			end
			R_SEQ: begin
				if (q[13] && !slot[2]) own_seq <= 1'b1;
				get(12'h194, R_SEQ1);
			end
			R_SEQ1: begin
				k <= 5'd6;
				if (own_seq || q[2]) st <= R_GO;
				else get(12'h210, R_SEQ2);
			end
			R_SEQ2: begin
				put(12'h210, {4'd0, q_inc[11:0]});
				t  <= {q[11:0], 4'd0};
				k  <= 5'd17;
				st <= R_PUT;
			end
			R_PUT: begin
				k <= 5'd6;
				mem(1'b1, {1'b0, rk}, t, ph == H_PRE ? R_GO : S_IDLE);
			end
			R_GO: begin
				put(12'h268, {4'd0, rk});
				r_if[7] <= 1'b1;
				ph      <= H_DATA;
				st      <= S_IDLE;
			end
			R_MOVE: begin
				put(12'h268, {4'd0, q_inc[11:0]});
				st <= S_IDLE;
				if (mb_tx) mem(1'b0, {1'b0, q[11:0]}, 16'd0, R_MOVE1);
			end
			R_MOVE1: begin
				st <= S_IDLE;
				if (mb_i != 10'h3FF) begin
					mb_i   <= mb_i + 10'd1;
					mb_wd  <= t;
					mb_req <= 1'b1;
				end
			end
			// No answer: once more, or the end
			R_ERR: begin
				put(12'h1C0, {8'd0, q_inc[7:0]});
				r_if[3] <= 1'b1;
				if (q_inc[7]) begin
					r_if[5] <= 1'b1;
					err7    <= 1'b1;
				end
				get(12'h02C, R_LIMIT);
			end
			R_LIMIT: begin
				k  <= 5'd2;
				st <= R_SLOT;
				if (q[7:0] != 8'd0) begin
					put(12'h02C, q_dec);
					r_if[1] <= 1'b1;
					st      <= R_HDR;
				end
			end
			R_DONE: begin
				put(12'h0B8, {2'd0, slot == 3'd3, slot == 3'd2, 1'b0, {3{q[12]}}, 6'd0, !no_ack, 1'b1});
				if (mb_tx) begin
					tw      <= tw + 4'd1;
					mb_kind <= M_OURS;
					mb_req  <= 1'b1;
				end
				tx_on[{1'b0, slot[1:0]}] <= 1'b0;

				r_if[1]   <= 1'b1;
				rf_status <= 4'd1;
				ph        <= H_IDLE;
				t         <= no_ack ? 16'h0001 : 16'h0003;
				k         <= 5'd0;
				st        <= R_PUT;
			end
			// W_TXSTATCNT decides whether the end of a beacon, of a command and of its reply time shows
			R_CNT: begin
				t         <= no_ack || slot[2] ? 16'h0001 : 16'h0005;
				k         <= 5'd0;
				ph        <= H_IDLE;
				rf_status <= 4'd1;
				if (slot[2]) begin
					bcn_due <= 1'b0;
					st      <= R_PUT;
				end else if (ph == H_CMD) begin
					tx_on[1] <= 1'b0;
					r_if[12] <= 1'b1;
					get(12'h210, R_CMD);
				end else begin
					ph        <= H_CMD;
					left      <= 14'd30;  // 2 with nobody asked, 12 and 16 for the acknowledgement of 32 bytes
					rf_status <= 4'd5;
					k         <= 5'd19;
					st        <= R_HDR;
				end
				if (slot[2] ? q[15] : ph == H_CMD ? q[13] && no_ack : q[14]) begin
					put(12'h0B8, slot[2] ? 16'h0301 : ph == H_CMD ? 16'h0B01 : 16'h0800);
					r_if[1] <= 1'b1;
				end
			end
			R_CMD: begin
				put(12'h210, {4'd0, q_inc[11:0]});
				st <= R_PUT;
			end

			// ---------------------------------------------------- receiving. The preamble's last steps write the
			// 12 bytes before the frame, k counts their halfwords
			X_START: begin
				put(12'h268, q);
				k  <= 5'd0;
				st <= S_IDLE;
			end
			X_PUT: begin
				p_a <= {1'b0, q[11:0]};
				if (ph == H_PRE && k == 5'd2) st <= X_STEP;  // a DS leaves this one as it was
				else mem(1'b1, {1'b0, q[11:0]}, x_wd, X_STEP);
			end
			// The next place, around the buffer's end. A frame that reaches the read cursor is lost
			X_STEP: begin
				p_a <= {1'b0, p_a[11:0] + 12'd1};
				get(12'h052, X_END);
			end
			X_END: get(p_a[11:0] == q[12:1] ? 12'h050 : 12'h05A, p_a[11:0] == q[12:1] ? X_BEGIN : X_FULL);
			X_BEGIN: begin
				p_a <= {1'b0, q[12:1]};
				get(12'h05A, X_FULL);
			end
			X_FULL: begin
				put(12'h268, {4'd0, p_a[11:0]});
				k  <= k + 5'd1;
				st <= p_a[11:0] == q[11:0] ? X_NEXT : ph == H_DATA ? X_CHECK : ph == H_ACK ? X_FLAGS : S_IDLE;
			end
			// The addresses decide whose the frame is
			X_CHECK: begin
				st <= X_MORE;
				if (mb_i == 10'd2) begin
					ra    <= mb_h[11:0];
					to_us <= 1'b1;
					ours  <= 1'b1;
				end
				if (mb_i == 10'd4) no_ack <= mb_h[0];
				if (mb_i > 10'd3 && mb_i < 10'd13) get(same, X_SAME);
				// a beacon of the DS's own network sets the clock
				if (mb_i > 10'd13 && mb_i < 10'd18 && beacon && ours) put({9'h01F, ~mb_i[1], mb_i[0], 1'b0}, mb_h);
			end
			X_SAME: begin
				st <= X_MORE;
				if (q != mb_h) begin
					if (mb_i[3:0] < 4'd7) to_us <= 1'b0;
					else if (from_ap == (mb_i[3:0] < 4'd10)) ours <= 1'b0;
				end
			end
			X_MORE: begin
				mb_i   <= mb_i + 10'd1;
				mb_req <= mb_i[0];
				st     <= S_IDLE;
			end
			// The frame is there. W_RXFILTER2 shuts out data by its direction; GBATEK: one to W_MACADDR is always
			// taken, one to a group from another network only with bit 0 of W_RXFILTER
			X_FILTER: begin
				t <= {15'd0, ra[2] || (ra[3] && q_low[ra[9:8]])};
				get(12'h0D0, X_FILTER1);
			end
			X_FILTER1: begin
				ph <= H_ACK;
				if (!t[0] && (no_ack ? ours || q[0] : to_us)) get(12'h268, X_ALIGN);
				else st <= X_NEXT;
			end
			X_ALIGN: begin
				p_a <= {1'b0, q[11:0]};
				st  <= q[0] ? X_STEP : X_FLAGS;
			end
			X_FLAGS: get(12'h054, X_FLAGS1);
			X_FLAGS1: mem(1'b1, {1'b0, q[11:0]}, {ours, 5'd0, {2{ra[10]}}, 4'h1, ra[3], 2'b00, beacon}, X_DONE);
			X_DONE: begin
				put(12'h054, {4'd0, p_a[11:0]});
				r_if[0] <= 1'b1;
				st      <= X_NEXT;
			end
			default: begin  // X_NEXT
				rr        <= rr + 5'd1;
				mb_kind   <= M_OURS;
				mb_req    <= 1'b1;
				ph        <= H_IDLE;
				rf_status <= 4'd1;
				st        <= S_IDLE;
			end
		endcase

		if (rst) begin
			st        <= S_CLR_REG;
			clr       <= 12'd0;
			wm_req    <= 1'b0;
			req_pend  <= 1'b0;
			steps     <= 4'd0;
			r_if      <= 16'd0;
			r_ie      <= 16'd0;
			act_q     <= 1'b0;
			rnd       <= 11'd1;
			rnd_q     <= 11'd1;
			pre       <= 9'd268;
			ninth     <= 4'd0;
			tens      <= 3'd0;
			{mode_on, clk_off, pw_mode, pw_tx, pw_deep, trx} <= {1'b0, 1'b1, 3'd0, 2'd3, 2'd0, 1'b0};
			{ps_off, ps_change, ps_on_rq, ps_off_rq, pf_en, pf_off} <= 6'b100000;
			{us_en, cmp_en, cmd_en, block} <= 4'b0010;
			rf_status <= 4'd0;
			wake      <= 9'd0;
			ph        <= H_IDLE;
			tx_on     <= 6'd0;
			tx_req    <= 4'd0;
			bcn_due   <= 1'b0;
			err7      <= 1'b0;
			cmd0      <= 1'b1;
			rx        <= 1'b0;
			rx_on     <= 1'b0;
			mb_req    <= 1'b0;
			mb_new    <= 1'b1;
			mb_on     <= 1'b0;
			mb_tx     <= 1'b0;
			tw        <= 4'd0;
			rr        <= 5'd0;
		end
	end
endmodule
