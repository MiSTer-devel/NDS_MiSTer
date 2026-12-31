// The DS's memories in one 16-bit SDRAM (AS4C32M16SB, -6 or -7) at 134 MHz: main RAM, the 3D polygon store,
// video, WiFi and save memory.
//
// Decisions are made at 67 MHz (clk), each for two SDRAM clocks (clk_2x):
//
//   slot       A                      B
//   command    READ or WRITE          ACTIVE or PRECHARGE, for the next request's bank
//   data       a 32-bit word: the low half with A's clock, the high half with B's (bursts of 2)
//
// So a word moves every clk while the next request's row opens beside it. Two requests are in work: e0 moves
// its words, e1 gets its row ready. With -7 timing at 7.46 ns: ACTIVE to READ/WRITE 3 clocks, PRECHARGE to
// ACTIVE 3 (4 here), ACTIVE to PRECHARGE 6, refresh 9.
//
// MiSTer's boards wire the byte masks to A11 and A12. A row whose number has one of these bits is only opened in
// a clock that moves no word. The first 2,048 rows of 1 KiB in each bank have none, so a DS's memories are there:
//
//   banks 0, 1   rows 0-2047 main RAM, 4 MiB; all 8,192 rows a DSi's, 16 MiB
//   banks 2, 3   rows 0-1023 polygon store, 2 MiB; rows 1024-2047 video, WiFi and save memory, 2 MiB
//                rows 3072-4095 the DSi games' extra memory and programs, 2 MiB (nds_wram)
//
// Neighbouring rows of a memory are in its two banks in turn, so a run of words never waits for a row.
module nds_sdram #(
	parameter int RD_LAT  = 4,      // clk_2x from a READ in the pins' registers to its first half in sd_dq_i
	parameter int PWR_UP  = 13500,  // clk: 200 us
	parameter int REFRESH = 520     // clk: 7.8 us
) (
	input  logic  clk,
	input  logic  clk_2x,  // 2 x clk, edges aligned
	input  logic  rst,
	output logic  ready,   // the chip is initialised
	// main RAM and polygon store: nds_top's mr_*
	input  logic        mr_req,
	input  logic        mr_we,
	input  logic [24:2] mr_addr,   // 22: polygon store; 24:23: which 4 MiB of a DSi's main RAM
	input  logic [ 3:0] mr_be,
	input  logic [31:0] mr_wdata,
	input  logic        mr_n8,
	input  logic        mr_n16,
	input  logic        mr_w4,
	output logic        mr_ack,
	output logic        mr_wnext,
	output logic        mr_rvalid,
	output logic [31:0] mr_rdata,
	// video memory: nds_top's vm_*
	input  logic        vm_req,
	input  logic        vm_we,
	input  logic        vm_blk,
	input  logic        vm_half,
	input  logic [20:2] vm_addr,
	input  logic [ 3:0] vm_be,
	input  logic [31:0] vm_wdata,
	input  logic        vm_hurry,  // the 2D engine is late
	output logic        vm_ack,
	output logic        vm_rvalid,
	output logic [31:0] vm_rdata,
	// posted video memory writes: nds_top's cw_*
	input  logic        cw_valid,
	input  logic [20:2] cw_addr,
	input  logic [31:0] cw_data,
	input  logic [ 1:0] cw_he,
	output logic        cw_ack,
	output logic [ 8:0] cw_fill,  // words waiting, without one taken in this clock
	output logic [ 8:0] cw_pcnt,    // words that have left, mod 512
	// the spare client, in video memory: a word, held until ack; a read's word with it. Goes last, or before
	// all but late video while im_now
	input  logic        im_req,
	input  logic        im_now,
	input  logic        im_we,
	input  logic [21:2] im_addr,   // 21: the DSi games' 2 MiB behind it
	input  logic [ 3:0] im_be,
	input  logic [31:0] im_wdata,
	output logic        im_ack,
	output logic [31:0] im_rdata,
	// chip, all on clk_2x and straight from registers. The clock to the chip is made outside.
	output logic [12:0] sd_a,    // 12:11 also are the byte masks
	output logic [ 1:0] sd_ba,
	output logic        sd_ras_n,
	output logic        sd_cas_n,
	output logic        sd_we_n,
	output logic [15:0] sd_dq_o,
	output logic        sd_dq_oe,
	input  logic [15:0] sd_dq_i  // registered once already
);
	localparam logic [2:0] NOP = 3'b111, ACT = 3'b011, READ = 3'b101, WRITE = 3'b100;
	localparam logic [2:0] PRE = 3'b010, REF = 3'b001, MRS = 3'b000;
	localparam logic [12:0] ALL = 13'h0400;  // PRECHARGE: every bank
	localparam logic [12:0] MODE = 13'h0031;  // CAS latency 3, bursts of 2

	typedef enum logic [1:0] {
		C_MR,
		C_VM,
		C_CW,
		C_IM
	} client_t;
	typedef struct packed {
		logic        v;
		client_t     who;
		logic        we;
		logic [1:0]  bank;
		logic [12:0] row;
		logic [7:0]  col;   // the next word in the row
		logic        lin;   // a run of 16: the address counts to 16, else it wraps in 8
		logic [3:0]  left;  // words after this one
		logic [3:0]  be;    // single writes
		logic        blk;   // a block write takes its words as they go
	} req_t;
	req_t e0, e1;
	logic [31:0] wd0, wd1;  // single writes' words

	function automatic logic [14:0] place_main(input logic [24:2] a);  // {bank, row}
		place_main = a[22] ? {1'b1, a[10], 3'b000, a[20:11]} : {1'b0, a[10], a[24:23], a[21:11]};
	endfunction
	function automatic logic [14:0] place_video(input logic [21:2] a);
		place_video = {1'b1, a[10], 1'b0, a[21], 1'b1, a[20:11]};
	endfunction
	function automatic logic [7:0] step(input logic [7:0] c, input logic lin);
		logic [3:0] n;
		n    = c[3:0] + 4'd1;
		step = {c[7:4], lin ? n[3] : c[3], n[2:0]};
	endfunction

	// ---------------------------------------------------------------- posted writes
	localparam int QA = 6;
	logic [QA:0] q_wp, q_rp;
	logic        q_pop;
	wire  [QA:0] q_n = q_wp - q_rp;
	wire         q_full = q_n[QA];
	wire         q_v = q_n != '0;
	wire         q_push = cw_valid && !q_full;
	assign cw_ack = q_push;
	logic [18:0] q_a;
	logic [31:0] q_d;
	logic [ 1:0] q_he;
	gpu3d_lram #(
		.W (53),
		.AW(QA)
	) u_q (
		.clk,
		.we   (q_push),
		.waddr(q_wp[QA-1:0]),
		.wdata({cw_he, cw_addr, cw_data}),
		.raddr(q_rp[QA-1:0]),
		.rdata({q_he, q_a, q_d})
	);
	wire [14:0] q_place = place_video({1'b0, q_a});
	assign cw_fill = 9'(q_n);
	always_ff @(posedge clk) begin
		if (q_push) q_wp <= q_wp + 1'd1;
		if (q_pop) begin
			q_rp    <= q_rp + 1'd1;
			cw_pcnt <= cw_pcnt + 9'd1;
		end
		if (rst) begin
			q_wp    <= '0;
			q_rp    <= '0;
			cw_pcnt <= 9'd0;
		end
	end

	// ---------------------------------------------------------------- refresh and start-up
	logic [13:0] t_init;
	logic [ 9:0] t_ref;
	logic [ 3:0] owed;  // refreshes due
	logic [ 2:0] rf;  // steps of a refresh
	wire         rf_now = owed >= 4'd6;  // of the 8 the chip lets us put off

	// ---------------------------------------------------------------- which request next
	logic        mr_busy;  // its request is taken; mr_req still shows it until the ack
	logic        vm_took;
	logic        turn;  // main RAM went last
	logic        im_busy;  // its request is taken
	wire         mr_w = mr_req && !mr_busy;
	wire         vm_w = vm_req && !vm_took;
	wire         cw_w = q_v && !(e0.v && e0.who == C_CW) && !(e1.v && e1.who == C_CW);
	wire         im_w = im_req && !im_busy;
	wire         e0_end;
	wire         room = !e0.v || !e1.v || e0_end;
	req_t        nx;
	logic [31:0] nx_d;
	always_comb begin
		nx     = '0;
		nx_d   = mr_wdata;
		nx.who = C_MR;
		if (ready && !rf_now && rf == 3'd0) begin
			if (vm_w && vm_hurry) nx.who = C_VM;
			else if (im_w && im_now) nx.who = C_IM;
			else if (cw_w && q_n[QA-1]) nx.who = C_CW;
			else if (mr_w && !(vm_w && turn)) nx.who = C_MR;
			else if (vm_w) nx.who = C_VM;
			else if (cw_w) nx.who = C_CW;
			else if (im_w) nx.who = C_IM;
			nx.v = mr_w || vm_w || cw_w || im_w;
		end
		case (nx.who)
			C_VM: begin
				{nx.bank, nx.row} = place_video({1'b0, vm_addr});
				nx.we             = vm_we;
				nx.col            = vm_addr[9:2] & (vm_blk ? (vm_half ? 8'hFC : 8'hF8) : 8'hFF);
				nx.left           = !vm_blk ? 4'd0 : vm_half ? 4'd3 : 4'd7;
				nx.be             = vm_be;
				nx_d              = vm_wdata;
			end
			C_IM: begin
				{nx.bank, nx.row} = place_video(im_addr);
				nx.we             = im_we;
				nx.col            = im_addr[9:2];
				nx.be             = im_be;
				nx_d              = im_wdata;
			end
			C_CW: begin
				{nx.bank, nx.row} = q_place;
				nx.we             = 1'b1;
				nx.col            = q_a[7:0];
				nx.left           = 4'd15;
			end
			default: begin
				{nx.bank, nx.row} = place_main(mr_addr);
				nx.we             = mr_we;
				nx.col            = mr_addr[9:2];
				nx.be             = mr_be;
				nx.blk            = mr_we && mr_n8;
				if (mr_we) begin
					nx.left = !mr_n8 ? 4'd0 : mr_w4 ? 4'd3 : 4'd7;
					if (mr_n8) nx.col = mr_addr[9:2] & (mr_w4 ? 8'hFC : 8'hF8);
				end else begin
					nx.left = !mr_n8 ? 4'd3 : mr_n16 ? 4'd15 : 4'd7;
					nx.lin  = mr_n8 && mr_n16;
					if (!mr_n8) nx.col = mr_addr[9:2] & 8'hFC;
					else if (mr_n16) nx.col = mr_addr[9:2] & 8'hF0;
				end
			end
		endcase
	end

	// ---------------------------------------------------------------- banks
	// (A row closes only after a request used it, which is later than ACTIVE to PRECHARGE needs.)
	logic [ 3:0] open;
	logic [12:0] row                                                                                  [4];
	logic [ 3:0] act_wait;  // PRECHARGE was in the clock before
	logic [ 3:0] cas_wait;  // ACTIVE was in the clock before
	logic [ 1:0] wr_wait;  // the bus still carries read data

	// e0 moves a word
	wire         e0_row = open[e0.bank] && row[e0.bank] == e0.row;
	// a run of posted writes ends with the queue, its row, or 16 words
	wire         cw_off = e0.who == C_CW && !(q_v && {e0.bank, e0.row} == q_place);
	wire         cas = e0.v && e0_row && !cw_off && !cas_wait[e0.bank] && !(e0.we && wr_wait != 2'd0);
	assign e0_end = e0.v && (cw_off || (cas && e0.left == 4'd0));
	assign q_pop  = cas && e0.who == C_CW;

	wire [ 3:0] mask = !e0.we || e0.blk ? 4'h0 : e0.who == C_CW ? ~{{2{q_he[1]}}, {2{q_he[0]}}} : ~e0.be;
	wire [ 7:0] cas_col = e0.who == C_CW ? q_a[7:0] : e0.col;
	wire [31:0] cas_d = e0.who == C_CW ? q_d : e0.blk ? mr_wdata : wd0;
	assign mr_wnext = cas && e0.blk;

	// slot B: a row command for e0, else for e1 in another bank. A masked high half needs A11 and A12.
	wire b_free = !(cas && mask[3:2] != 2'b00);
	wire p1 = !(e0.v && !e0_row);  // e0 has its row
	wire [1:0] b_bank = p1 ? e1.bank : e0.bank;
	wire [12:0] b_row = p1 ? e1.row : e0.row;
	wire b_want = b_free && (!p1 || (e1.v && !(e0.v && e1.bank == e0.bank))) &&
		!(open[b_bank] && row[b_bank] == b_row);
	wire b_pre = b_want && open[b_bank];
	// (a row number with a mask bit would blank half of the word that slot A moves)
	wire b_act = b_want && !open[b_bank] && !act_wait[b_bank] && !(cas && b_row[12:11] != 2'b00);

	logic [2:0] a_cmd = NOP, b_cmd = NOP;
	logic [12:0] a_a, b_a;
	logic [1:0] a_ba, b_ba;
	logic [31:0] w_d;
	logic        w_oe;

	always_ff @(posedge clk) begin
		// ---- the two slots' commands
		a_cmd    <= cas ? (e0.we ? WRITE : READ) : NOP;
		// (a mask without its write would blank read data two clocks later)
		a_a      <= {cas ? mask[1:0] : 2'b00, 2'b00, cas_col, 1'b0};
		a_ba     <= e0.bank;
		b_cmd    <= b_pre ? PRE : b_act ? ACT : NOP;
		b_a      <= b_act ? b_row : {cas ? mask[3:2] : 2'b00, 11'd0};
		b_ba     <= b_bank;
		w_d      <= cas_d;
		w_oe     <= cas && e0.we;

		// ---- bank timing
		act_wait <= 4'd0;
		cas_wait <= 4'd0;
		if (wr_wait != 2'd0) wr_wait <= wr_wait - 2'd1;
		if (cas && !e0.we) wr_wait <= 2'd2;
		if (b_pre) begin
			open[b_bank]     <= 1'b0;
			act_wait[b_bank] <= 1'b1;
		end
		if (b_act) begin
			open[b_bank]     <= 1'b1;
			row[b_bank]      <= b_row;
			cas_wait[b_bank] <= 1'b1;
		end

		// ---- requests in work
		if (cas) begin
			e0.col  <= step(e0.col, e0.lin);
			e0.left <= e0.left - 4'd1;
		end
		if (e0_end || !e0.v) begin
			e0  <= e1.v ? e1 : nx;
			wd0 <= e1.v ? wd1 : nx_d;
			e1  <= e1.v ? nx : '0;
			wd1 <= nx_d;
		end else if (!e1.v) begin
			e1  <= nx;
			wd1 <= nx_d;
		end
		mr_ack  <= 1'b0;
		vm_ack  <= 1'b0;
		vm_took <= 1'b0;
		if (nx.v && room) begin
			if (nx.who == C_MR) begin
				mr_busy <= 1'b1;
				turn    <= 1'b1;
				if (!nx.blk) mr_ack <= 1'b1;
			end
			if (nx.who == C_VM) begin
				vm_ack  <= 1'b1;
				vm_took <= 1'b1;
				turn    <= 1'b0;
			end
		end
		if (nx.v && room && nx.who == C_IM) im_busy <= 1'b1;
		if (im_ack) im_busy <= 1'b0;
		if (e0_end && e0.blk) mr_ack <= 1'b1;
		if (mr_ack) mr_busy <= 1'b0;

		// ---- refresh: every bank closed, then once for each that is owed
		if (t_ref == 10'd0) t_ref <= 10'(REFRESH - 1);
		else t_ref <= t_ref - 10'd1;
		if (t_ref == 10'd0 && ready) owed <= owed + 4'd1;
		if (rf != 3'd0) rf <= rf - 3'd1;
		if (rf == 3'd6) b_cmd <= REF;
		if (ready && rf == 3'd0 && owed != 4'd0 && !e0.v && !e1.v && (!nx.v || rf_now)) begin
			b_cmd <= PRE;
			b_a   <= ALL;
			open  <= 4'd0;
			rf    <= 3'd7;
			owed  <= owed - (t_ref != 10'd0 ? 4'd1 : 4'd0);
		end

		// ---- start-up: 200 us, PRECHARGE ALL, 8 refreshes, mode
		if (!ready) begin
			t_init <= t_init + 14'd1;
			if (t_init == 14'(PWR_UP)) begin
				b_cmd <= PRE;
				b_a   <= ALL;
			end
			for (int i = 0; i < 8; i++) if (t_init == 14'(PWR_UP + 8 + 8 * i)) b_cmd <= REF;
			if (t_init == 14'(PWR_UP + 72)) begin
				b_cmd <= MRS;
				b_a   <= MODE;
				b_ba  <= 2'd0;
			end
			ready <= t_init == 14'(PWR_UP + 76);
		end
		if (rst) begin
			ready    <= 1'b0;
			t_init   <= 14'd0;
			t_ref    <= 10'd0;
			owed     <= 4'd0;
			rf       <= 3'd0;
			open     <= 4'd0;
			act_wait <= 4'd0;
			cas_wait <= 4'd0;
			wr_wait  <= 2'd0;
			e0.v     <= 1'b0;
			e1.v     <= 1'b0;
			mr_busy  <= 1'b0;
			im_busy  <= 1'b0;
			mr_ack   <= 1'b0;
			vm_ack   <= 1'b0;
			vm_took  <= 1'b0;
			turn     <= 1'b0;
			a_cmd    <= NOP;
			b_cmd    <= NOP;
			w_oe     <= 1'b0;
		end
	end

	// ---------------------------------------------------------------- the pins
	logic [2:0] cmd = NOP;  // no command at power-up
	assign {sd_ras_n, sd_cas_n, sd_we_n} = cmd;
	logic tg = 1'b0, tg_q = 1'b0;
	// The next clk_2x edge sends slot B. The pins lie far apart, so each few of them have a copy of their own.
	(* preserve, dont_merge *)logic [8:0] slot = 9'd0;
	always_ff @(posedge clk) tg <= rst ? 1'b0 : !tg;
	always_ff @(posedge clk_2x) begin
		tg_q     <= tg;
		slot     <= {9{tg != tg_q}};
		cmd      <= slot[0] ? b_cmd : a_cmd;
		sd_ba    <= slot[0] ? b_ba : a_ba;
		for (int i = 0; i < 13; i++) sd_a[i] <= slot[1+i/4] ? b_a[i] : a_a[i];
		for (int i = 0; i < 16; i++) sd_dq_o[i] <= slot[5+i/4] ? w_d[16+i] : w_d[i];
		sd_dq_oe <= w_oe;
	end

	// ---------------------------------------------------------------- read data
	// Who asked for a word travels beside it; it is complete RD_LAT + 1 clk_2x after the READ left
	localparam int RP = (RD_LAT + 2) / 2;
	logic [RP:0] rd_v, rd_m, rd_i;
	logic        im_wrote;
	logic [15:0] dq_q, dq_q2;
	always_ff @(posedge clk_2x) {dq_q2, dq_q} <= {dq_q, sd_dq_i};
	logic [31:0] rdata;
	always_ff @(posedge clk) begin
		rd_v      <= {rd_v[RP-1:0], cas && !e0.we};
		rd_m      <= {rd_m[RP-1:0], e0.who == C_MR};
		rd_i      <= {rd_i[RP-1:0], e0.who == C_IM};
		im_wrote  <= cas && e0.we && e0.who == C_IM;
		rdata     <= RD_LAT % 2 == 1 ? {sd_dq_i, dq_q} : {dq_q, dq_q2};
		mr_rvalid <= rd_v[RP] && rd_m[RP];
		vm_rvalid <= rd_v[RP] && !rd_m[RP] && !rd_i[RP];
		im_ack    <= (rd_v[RP] && rd_i[RP]) || im_wrote;
		if (rst) begin
			rd_v      <= '0;
			im_ack    <= 1'b0;
			im_wrote  <= 1'b0;
			mr_rvalid <= 1'b0;
			vm_rvalid <= 1'b0;
		end
	end
	assign mr_rdata = rdata, vm_rdata = rdata, im_rdata = rdata;
endmodule
