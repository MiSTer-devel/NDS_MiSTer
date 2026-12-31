// The DS sound hardware: 16 channels and two capture units (ARM7 0x04000400-0x0400051F), processed one
// after another with their state in block RAM. Each output step (tick) advances every channel timer by
// 512, each overflow takes a sample, and the current samples are mixed into one stereo pair.
// Ports: reg_req is held with its fields until the one-clock reg_ack. mem_req is held until mem_ack; reads
// must answer in order on mem_rvalid, and the module's user answers a read's ack and data in one clock,
// which the fetcher relies on.

// For each entry (channels 0-15, then captures 0-1) a step loads eight state words into one working set
// (w0-w3 registers, w4-w7 run-time), runs its timer and sample loop, stores w4-w7 and mixes. Register
// accesses are served between entries. A step takes some 400 clocks.
// Samples: an 8-word FIFO per channel, refilled through a request queue so memory latency overlaps other
// work. Each word carries a 2-bit lap tag and the engine waits only for a word not yet in. A start moves to
// a new lap and retags the old words, so stale data never looks current.
// A capture unit runs on the channel datapath, as a looping PCM8 or PCM16 channel.
module sound (
	input  logic  clk,
	input  logic  rst,
	input  logic  tick,   // one pulse per output step
	input  logic  power,  // POWCNT2 bit 0: 0 mutes
	// size 0/1/2 = 8/16/32 bits. Write data in its byte lanes; reads return the aligned word.
	input  logic        reg_req,
	input  logic        reg_we,
	input  logic [ 1:0] reg_size,
	input  logic [ 8:0] reg_addr,
	input  logic [31:0] reg_wdata,
	output logic        reg_ack,
	output logic [31:0] reg_rdata,
	// word addresses
	output logic        mem_req,
	output logic        mem_we,
	output logic [24:0] mem_addr,
	output logic [31:0] mem_wdata,
	input  logic        mem_ack,
	input  logic        mem_rvalid,
	input  logic [31:0] mem_rdata,
	output logic        out_valid,  // one clock: out_l and out_r are new
	output wire         out_pre,    // the clock before out_l, then out_r, load
	output logic [15:0] out_l,
	output logic [15:0] out_r
);

	// State words
	//   channel: w0 SOUNDxCNT, w1 source word address, w2 {loop start, timer reload}, w3 length,
	//     w4 {sample, timer}, w5 {loop index, timer bit 16, write lap, read lap, FIFO write word,
	//     FIFO read byte, position in nibbles}, w6 {ADPCM byte, FIFO level, fetch word offset},
	//     w7 {loop value, index, ADPCM value or noise LFSR}
	//   capture: w1 destination, w2 timer reload, w3 length, w4 timer, w5 position, w6 write word offset
	// The ADPCM loop state lives only in the run RAM's second row. w1 is not copied: it stays on the register
	// RAM's output.
	logic w0_k;  // word 0's key bit: with busy a start not yet taken, without it a one-shot's last sample
	logic [31:0] w0, w2, w3;
	logic [39:0] w4, w5, w6, w7;
	logic [4:0] ent;  // 0-15 channels, 16-17 captures
	// rr_q is the entry's run row in S_LOAD and its loop row otherwise (used to restore the ADPCM loop)
	localparam int R_POS = 32, R_W5H = 58, R_W6 = 72, R_W7 = 112, RW = 136;
	logic [RW-1:0] rr_q;

	logic [  31:0] cr_q;
	logic [   6:0] f_vol;
	assign f_vol = w0[6:0];
	logic [1:0] f_div;
	assign f_div = w0[9:8];
	logic [6:0] f_pan;

	assign f_pan = cr_q[22:16];

	logic [2:0] f_duty;
	assign f_duty = w0[26:24];
	logic [1:0] f_rep;
	assign f_rep = w0[28:27];
	logic [1:0] f_fmt;
	assign f_fmt = w0[30:29];
	logic [24:0] f_sad;
	assign f_sad = cr_q[26:2];
	logic [15:0] f_tmr;
	assign f_tmr = w2[15:0];
	logic [15:0] f_pnt;
	assign f_pnt = w2[31:16];
	logic [20:0] f_len;
	assign f_len = w3[20:0];
	logic f_t17;
	assign f_t17 = w5[38];
	logic [15:0] f_timer;
	assign f_timer = w4[15:0];
	logic [15:0] f_cs;
	assign f_cs = w4[31:16];
	logic [25:0] f_pos;
	assign f_pos = w5[25:0];
	logic [4:0] f_rp;
	assign f_rp = w5[30:26];
	logic [2:0] f_wp;
	assign f_wp = w5[33:31];
	logic [1:0] f_rlap;
	assign f_rlap = w5[35:34];
	logic [1:0] f_wlap;
	assign f_wlap = w5[37:36];
	logic [21:0] f_roff;
	assign f_roff = w6[21:0];
	logic [6:0] f_level;
	assign f_level = w6[28:22];
	logic [7:0] f_byte;
	assign f_byte = w6[36:29];
	logic [15:0] f_val;
	assign f_val = w7[15:0];
	logic [6:0] f_idx;
	assign f_idx = w7[22:16];

	logic [15:0] soundcnt  /*verilator public_flat_rw*/;
	logic [ 9:0] bias  /*verilator public_flat_rw*/;
	logic [ 7:0] capcnt0  /*verilator public_flat_rw*/;
	logic [ 7:0] capcnt1  /*verilator public_flat_rw*/;
	logic [ 1:0] cap_start;  // capture started: reset at its next run

	// ---- RAMs
	// register words, {word, entry}
	logic        cr_we;
	logic [ 3:0] cr_be;
	logic [6:0] cr_wa, cr_ra;
	logic [31:0] cr_wd;
	logic cr_wx, cr_qx;  // word 0's key bit
	sound_cpu_ram u_cpu (
		.clk,
		.we(cr_we),
		.be(cr_be),
		.wa(cr_wa),
		.wd(cr_wd),
		.ra(cr_ra),
		.q (cr_q),
		.wx(cr_wx),
		.qx(cr_qx)
	);
	logic          rr_we;
	logic [RW-1:0] rr_wd;
	logic [5:0] rr_wa, rr_ra;
	sound_run_ram u_run (
		.clk,
		.we(rr_we),
		.wa(rr_wa),
		.wd(rr_wd),
		.ra(rr_ra),
		.q (rr_q)
	);
	logic       cb_we;
	logic [3:0] cb_be;
	logic [3:0] cb_wa, cb_ra;  // bit 3: what a unit records from its channels, row 8 (unit 0) and 12 (unit 1)
	logic [31:0] cb_wd, cb_q;

	sound_capbuf u_cb (
		.clk,
		.we(cb_we),
		.be(cb_be),
		.wa(cb_wa[(3):0]),
		.wd(cb_wd),
		.ra(cb_ra[(3):0]),
		.q (cb_q)
	);

	// ADPCM table: the step is read from the FIFO RAM's upper half as S_ITB finishes a decode
	logic [ 9:0] itc_ra;
	logic [22:0] rom_q;

	logic        ff_we;
	logic [ 6:0] ff_wa;
	logic [ 7:0] ff_ra;
	logic [31:0] ff_wd, ff_q;
	logic       tg_we;
	logic [6:0] tg_wa;
	logic [1:0] tg_wd, tg_q;
	logic [39:0] fifo_row;
	logic [ 1:0] ff_hi_bypass;
	logic        ff_hi_valid;
	always_ff @(posedge clk) begin
		ff_hi_valid  <= ff_we && ff_ra == {1'b0, ff_wa};
		ff_hi_bypass <= ff_wd[31:30];
	end
	// A retag can be overtaken by an incoming word while reading the same slot; forward the two data bits in
	// lane 3 that it must keep
	wire [1:0] saved_hi = ff_hi_valid ? ff_hi_bypass : fifo_row[31:30];
	sound_fifo_ram u_fifo (
		.clk,
		.we     (tg_we),
		.data_we(ff_we),
		.wa     ({1'b0, tg_wa}),
		.wd     ({6'd0, tg_wd, ff_we ? ff_wd[31:30] : saved_hi, ff_wd[29:0]}),
		.ra     (ff_ra),
		.q      (fifo_row)
	);
	assign ff_q = fifo_row[31:0];
	assign tg_q = fifo_row[33:32];
	sound_adpcm_step u_adp (
		.step(ff_q[14:0]),
		.ra  (itc_ra),
		.q   (rom_q)
	);

	// Fetch request queue: a refill burst, or a capture word to write
	localparam int QW = (1 + 32) + 4 + 25 + 1 + 3 + 3 + 2;
	logic q_we;
	logic [3:0] q_wa, q_ra;
	logic [QW-1:0] q_wd;
	logic [   4:0] q_cnt;
	logic          q_pop;

	// ---- engine control
	typedef enum logic [4:0] {
		S_CLEAR,
		S_IDLE,
		S_BOUND,
		S_REG,
		S_REG2,
		S_LOAD,
		S_CH,
		S_RETAG,
		S_FILL,
		S_ITA,
		S_ITB,
		S_ITC,
		S_CAP,
		S_CAPA,
		S_CFL,
		S_STORE,
		S_MIX,
		S_OUT
	} state_t;
	state_t st  /*verilator public_flat_rd*/;
	localparam int CW = 5;
	logic [CW-1:0] cnt;  // load, mix, output and retag step; row being cleared in S_CLEAR
	logic          tick_pend;
	logic          win;  // a step is in progress: where a register access returns to
	logic [2:0] cfl_k, cfl_n;  // capture flush: next word, number of words
	logic       cfl_rdy;  // cb_q holds word cfl_k
	logic       cap_wrap;  // the flush ends at the buffer's end
	logic [1:0] fills;  // start-up refills left
	logic       dec_fill;  // refill after the ADPCM decode
	logic       adp_upd;  // the ADPCM value changed: the next S_ITA copies it to the sample
	logic [2:0] act;
	logic signed [27:0] accl, accr;  // mixer
	logic selpass;  // output select pass: channels 1 and 3 mixed again

	localparam logic [2:0] A_NONE = 3'd0, A_READ8 = 3'd1, A_READ16 = 3'd2, A_HDR = 3'd3, A_LOOP = 3'd4,
		A_DECRD = 3'd5, A_DECSH = 3'd6, A_HOLD = 3'd7;

	wire e4 = ent[4];  // a capture entry
	logic e_busy, e_keyon;
	assign e_busy  = w0[31];
	assign e_keyon = w0_k && e_busy;
	logic noise_ch;  // channels 14-15: format 3 is noise
	assign noise_ch = ent[3:1] == 3'b111;

	logic [7:0] ccnt;
	assign ccnt = (e4 ? ent[0] : ent[1]) ? capcnt1 : capcnt0;  // of channels 0-3: the unit they belong to
	// a capture is a looping PCM8 or PCM16 channel
	logic [1:0] e_fmt, e_rep;
	assign e_fmt = e4 ? {1'b0, !ccnt[3]} : f_fmt;
	assign e_rep = e4 ? 2'b01 : f_rep;

	// One multiplier for volume x pan (vp), sample x vp, and the master volume
	logic        [ 7:0] vp_b;
	logic        [19:0] vp;
	logic signed [27:0] mul_a;
	logic signed [19:0] mul_b;
	logic signed [47:0] mul_p;
	always_ff @(posedge clk) mul_p <= mul_a * mul_b;

	logic [7:0] vol8, pan8;
	assign vol8 = (f_vol == 7'd127) ? 8'd128 : {1'b0, f_vol};
	assign pan8 = (f_pan == 7'd127) ? 8'd128 : {1'b0, f_pan};
	logic [11:0] vs;
	always_comb
		case (f_div)
			2'd0:    vs = {vol8, 4'd0};
			2'd1:    vs = {1'b0, vol8, 3'd0};
			2'd2:    vs = {2'b0, vol8, 2'd0};
			default: vs = {4'b0, vol8};
		endcase

	logic [21:0] tot;
	logic        short;
	assign short = tot[21:2] == 20'd0;
	logic e_last;  // a one-shot's last sample plays: busy is already off, and the timer still runs
	assign e_last = w0_k && !e_busy;
	logic inactive;  // the channel outputs 0 and keeps its state
	// (GBATEK: less than four words make no sound. Measured on a DS Lite, a loop of three does.)
	assign inactive = !e_busy ? !e_last : (f_fmt == 2'd3 && !ent[3]) || (f_fmt != 2'd3 && short && !(f_rep[0] && w3[1:0] != 2'd0));

	// Positions count nibbles in every format: a sample is 2 for PCM8, 4 for PCM16, 1 for ADPCM and PSG
	logic [2:0] pinc;
	assign pinc = (e_fmt == 2'd0) ? 3'd2 : (e_fmt == 2'd1) ? 3'd4 : 3'd1;
	// loop start + length, on its own adder to keep the position adder short
	logic [21:0] tsum;

	assign tsum = {6'b0, w2[31:16]} + {1'b0, w3[20:0]} + {21'b0, e4 && w3[20:0] == 21'd0};

	logic [25:0] lstart;

	assign lstart = {7'b0, f_pnt, 3'b0};
	logic [25:0] posi;  // next position; while loading, the stored one

	logic        ld;
	assign posi = (ld ? rr_q[R_POS+:26] : f_pos) + {23'b0, ld || (st == S_CH) ? 3'd0 : pinc};

	// posi >= tot (in nibbles), from a registered difference plus this step's carry. A negative position
	// (start delay) is never past the end.
	logic       past_end;
	logic [2:0] pstep;
	assign pstep = st == S_CH ? 3'd0 : pinc;
	logic [3:0] plow;
	assign plow = {1'b0, f_pos[2:0]} + {1'b0, pstep};
	wire         pc = plow[3];
	logic [22:0] pdif;
	assign pdif = {1'b0, f_pos[24:3]} - {1'b0, tot};

	wire past_tm = !f_pos[25] && !(pc && (&f_pos[24:3])) && (!pdif[22] || (pc && (&pdif[21:0])));

	assign past_end = past_tm;
	logic pq_b, pq_m1, pq_top, pq_neg;

	always_ff @(posedge clk) begin
		pq_neg <= f_pos[25];
		pq_b   <= pdif[22];
		pq_m1  <= &pdif[21:0];
		pq_top <= &f_pos[24:3];
	end
	logic past_ch;
	assign past_ch = !f_pos[25] && !(pc && pq_top) && (!pq_b || (pc && pq_m1));
	wire  past_st = !pq_neg && !pq_b;

	logic sat;  // stop counting near the top
	assign sat = (f_pos[25:24] == 2'b01) && f_pos[23:2] == 22'h3FFFFF;

	// The PSG's square wave, a table by duty and the position before the step
	logic psg_hi;
	localparam logic [63:0] PSG_HI1 = 64'h007F_7E7C_7870_6040;
	assign psg_hi = PSG_HI1[{f_duty, f_pos[2:0]}];

	// decisions for formats 0-2
	logic it_pre;  // in the start delay (ADPCM: or the header)
	assign it_pre = posi[25] || (f_fmt == 2'd2 && posi < 26'd8);
	wire  oneshot = !f_rep[0] && f_rep[1];
	logic it_stop;  // one-shot end
	assign it_stop = e_last || (past_ch && oneshot);
	logic it_last;  // a one-shot's last sample starts: one before the end
	assign it_last = oneshot && !f_pos[25] && pq_b && pq_m1 && f_pos[2:0] == 3'd0 - {pinc[1:0], 1'b0};
	logic it_loop;
	assign it_loop = past_ch && f_rep[0];
	logic [2:0] it_act;
	always_comb begin
		if (f_fmt == 2'd2) begin
			if (it_pre) it_act = (posi == 26'd0) ? A_HDR : A_NONE;
			else if (past_ch) it_act = f_rep[0] ? A_LOOP : A_HOLD;
			else it_act = posi[0] ? A_DECSH : A_DECRD;
		end else it_act = posi[25] ? A_NONE : f_fmt[0] ? A_READ16 : A_READ8;
	end

	// Timer: +512 a step, reload + timer - 0x10000 a sample. Loading passes the stored value through the same
	// adder.
	logic tm_tmr;
	assign tm_tmr = (st == S_CH && e_keyon) || (st == S_CAP && cap_start[ent[0]]);
	logic tm_reload;
	assign tm_reload = (st == S_ITA) || (st == S_CAPA);
	logic [16:0] tm_sum;
	logic [17:0] tm_s;
	logic [16:0] tm_a;
	assign
		tm_a = ld ? {rr_q[R_W5H+12], rr_q[15:0]} : {f_t17 && !tm_reload && !tm_tmr, tm_tmr ? f_tmr : f_timer};

	nds_dsp_add u_tma (
		.clk,
		.a(tm_a),
		.b(tm_reload ? {1'b0, f_tmr} : ld ? 17'd0 : 17'd512),
		.s(tm_s)
	);

	assign tm_sum = tm_s[16:0];

	logic [7:0] fbyte;
	always_comb
		case (f_rp[1:0])
			2'd0:    fbyte = ff_q[7:0];
			2'd1:    fbyte = ff_q[15:8];
			2'd2:    fbyte = ff_q[23:16];
			default: fbyte = ff_q[31:24];
		endcase
	logic [15:0] fpcm;
	assign fpcm = f_fmt[0] ? (f_rp[1] ? ff_q[31:16] : ff_q[15:0]) : {fbyte, 8'd0};
	logic [6:0] hdr_idx;
	assign hdr_idx = (ff_q[22:16] > 7'd88) ? 7'd88 : ff_q[22:16];

	// IMA-ADPCM: S_ITB picks the nibble and reads the step, S_ITC decodes. The new value is one sum, the
	// difference's terms inverted to subtract.
	logic [3:0] nib;
	assign nib    = f_byte[3:0];

	assign itc_ra = {f_idx, f_byte[2:0]};

	logic [17:0] dt0, dt2, dt3;
	assign dt0 = {18{nib[3]}} ^ (itc_ra[0] ? {4'd0, ff_q[28:15]} : {6'd0, ff_q[14:3]});
	assign dt2 = {18{nib[3]}} ^ (itc_ra[1] ? {4'd0, ff_q[14:1]} : 18'd0);
	assign dt3 = {18{nib[3]}} ^ (itc_ra[2] ? {3'd0, ff_q[14:0]} : 18'd0);
	logic signed [17:0] vsum;
	assign vsum = {{2{f_val[15]}}, f_val} + dt0 + dt2 + dt3 + {16'd0, nib[3], nib[3]};

	logic [15:0] vnew;

	assign vnew = vsum[15:0];
	// The sum is clamped to +-0x7FFF a clock after it is taken: c_late, f_valc
	logic       itc_q;
	logic [1:0] vh;
	always_ff @(posedge clk) begin
		itc_q <= st == S_ITC;
		vh    <= vsum[17:16];
	end
	logic c_late;
	assign c_late = itc_q && (vh[1] ? (!vh[0] || !f_val[15] || f_val[14:0] == 15'd0) : (vh[0] || f_val[15]));
	wire  [15:0] v_sat = {vh[1], {14{!vh[1]}}, 1'b1};
	logic [15:0] f_valc;

	assign f_valc = c_late ? v_sat : f_val;

	logic [6:0] inew;
	assign inew = rom_q[22:16];
	logic at_loop;
	assign at_loop = (f_pos == lstart);

	logic [2:0] rsize;
	always_comb
		case (act)
			A_READ16:                rsize = 3'd2;
			A_HDR:                   rsize = 3'd4;
			A_DECSH, A_HOLD, A_NONE: rsize = 3'd0;
			default:                 rsize = 3'd1;
		endcase
	logic [5:0] rp_sum;
	assign rp_sum = {1'b0, f_rp} + {3'b0, rsize};
	logic signed [7:0] lev_sub;
	assign lev_sub = $signed({f_level[6], f_level}) - $signed({5'b0, rsize});
	logic [6:0] lev_new;
	assign lev_new = (lev_sub < -8'sd32) ? 7'h60 : lev_sub[6:0];
	logic need_fill;  // refill when 0 <= level <= 16
	assign need_fill = !lev_sub[7] && (lev_sub <= 8'sd16) && rsize != 3'd0;
	// A read below level 0 (manual repeat past the end) takes whatever the FIFO holds. A word read as it is
	// written shows its old tag, so that waits a clock.
	logic data_ok;
	assign data_ok = (tg_q == f_rlap) || lev_sub[7];
	logic itb_go;
	assign itb_go = (st == S_ITB) && (act == A_NONE || act == A_DECSH || act == A_HOLD || data_ok);

	// ---- refill, and a capture's write address and word offset
	// tot - roff, registered; a start's second fill, right after the first, counts the first's 4 words
	logic [22:0] rdiff;
	logic        f2;

	assign f2    = st == S_FILL && fills[1] && q_cnt != 5'd16;

	assign rdiff = {1'b0, tot} - {1'b0, f_roff[21:3], f_roff[2] || f2, f_roff[1:0]};
	logic rq_b, rq_hi0;
	logic [1:0] rq_lo;
	always_ff @(posedge clk) begin
		rq_b   <= rdiff[22];
		rq_hi0 <= rdiff[21:2] == 20'd0;
		rq_lo  <= rdiff[1:0];
	end
	wire       rd_b = rq_b;
	wire [1:0] rd_lo = rq_lo;
	logic en_c, en_lp, en_sk;  // capture; loops; stops at the end
	logic [2:0] en_lb;  // burst from the loop start
	always_ff @(posedge clk) begin
		en_c  <= e4;
		en_lp <= e_rep[0];
		en_sk <= !e_rep[0] && e_rep[1];
		en_lb <= e4 ? 3'd1 : (f_len[20:2] == 19'd0) ? {1'b0, f_len[1:0]} : 3'd4;
	end

	wire  fe_lp = en_lp;

	wire  fe_c = en_c;
	wire  fe_sk = en_sk;
	logic rd_hi0;
	assign rd_hi0 = rq_hi0;
	logic roff_end;
	assign roff_end = rd_b || (rd_hi0 && rd_lo == 2'd0);
	logic roff_lp;
	assign roff_lp = roff_end && fe_lp;
	logic [21:0] roff_e;
	assign roff_e = roff_lp ? {6'b0, f_pnt} : f_roff;
	logic fill_skip;
	assign fill_skip = roff_end && fe_sk;
	logic [2:0] burst;

	assign burst = roff_lp ? en_lb :
		fe_c ? 3'd1 : roff_lp ? ((f_len[20:2] == 19'd0) ? {1'b0, f_len[1:0]} : 3'd4) : (fill_skip || rd_b) ?
		3'd0 : rd_hi0 ? {1'b0, rd_lo} : 3'd4;
	logic [25:0] faddr;
	assign faddr = {1'b0, f_sad} + {4'b0, roff_e};
	logic [3:0] wp_sum;
	assign wp_sum = {1'b0, f_wp} + {1'b0, burst};
	logic fill_go;
	assign fill_go = (st == S_FILL) && (q_cnt != 5'd16 || burst == 3'd0);

	// ---- capture
	logic acc_r;  // the right accumulator (or capture unit 1)
	assign acc_r = (st == S_MIX) ? cnt[2] : (st == S_OUT) ? cnt == CW'(1) : ent[0];
	logic signed [27:0] cap_acc;
	// Channels 0-3 have three more mix steps, for a capture that takes channel 0 (2) instead of the mixer. Its
	// unpanned sample goes through the mixer adder into the capture buffer, as 16 bits and 8 of fraction. Then
	// channel 1 (3) replaces it, as on a DS: by the sum in add mode, which wraps, and by -8000h without it if
	// both are negative.
	logic tapch, tap6, tap7, tap_we;
	wire  ch_b = ent[4:2] == 3'd0 && ent[0];
	wire  add_b = ch_b && ccnt[7] && ccnt[0];  // channel 1 (3) is added to channel 0 (2), before the panning
	assign tapch = !selpass && ent[4:2] == 3'd0;
	assign tap6  = st == S_MIX && cnt[2:1] == 2'b11;
	assign tap7  = tap6 && cnt[0];
	// A capture rounds toward zero as the DS does: a negative sum gets 1 added below the bits kept
	logic cap_f8, rnd7, rnd15;
	assign cap_f8 = ccnt[3];
	assign rnd7   = !cap_f8,                                             rnd15 = cap_f8;
	logic ent_neg;
	assign ent_neg = st == S_CAP && cap_acc[27];
	wire [27:0] tap_q = {{4{cb_q[23]}}, cb_q[23:0]};
	assign cap_acc = tap6 && !ent[0] ? 28'd0 : tap6 || (st == S_CAP && ccnt[1]) ? tap_q : acc_r ? accr : accl;
	logic signed [27:0] cx;
	logic signed [27:0] acc_sum;
	assign acc_sum = cap_acc + cx;

	logic signed [19:0] cap_sh;

	assign cap_sh = acc_sum[27:8];

	logic [15:0] cap_smp;
	logic        c_ovf;
	assign c_ovf   = cap_sh[19:15] != {5{cap_sh[19]}};
	assign cap_smp = c_ovf ? {cap_sh[19], {15{!cap_sh[19]}}} : cap_sh[15:0];
	logic [7:0] cap8;
	assign cap8 = cap_smp[15:8];
	logic cword;  // this sample completes a word
	assign cword = posi[2:1] == 2'd0;
	logic [1:0] cslot;  // the sample's buffer word
	assign cslot = f_pos[4:3];

	logic capa_go;
	assign capa_go = (st == S_CAPA) && f_t17;
	logic cfl_go;
	assign cfl_go = (st == S_CFL) && cfl_k != cfl_n && cfl_rdy && q_cnt != 5'd16;
	logic cap_end;  // the capture position returns to 0
	assign cap_end = (capa_go && past_end && !cword) || (st == S_CFL && cfl_k == cfl_n && cap_wrap);

	// ---------------------------------------------------------------- register access decode
	// Up to two RAM writes per access
	logic op1_v, op2_v;
	logic [6:0] op1_a, op2_a;
	logic [3:0] op1_be;
	logic       rd_ram;
	logic [6:0] rd_a;

	logic [3:0] r_ch;
	assign r_ch = reg_addr[7:4];
	logic [3:0] r_off;
	assign r_off = reg_addr[3:0];
	logic r_glob;
	assign r_glob = reg_addr[8];
	logic [7:0] r_ga;
	assign r_ga = reg_addr[7:0];
	logic [6:0] r_cap;
	assign r_cap = {4'b1000, r_ga[3], 2'b00};
	localparam logic [31:0] CNTM = 32'hFF7F837F;
	logic cap_tmr;
	assign cap_tmr = (r_ch == 4'd1) || (r_ch == 4'd3);
	assign op2_a   = {4'b1000, r_ch[1], 2'd2};

	always_comb begin
		op1_v  = 1'b0;
		op1_a  = {1'b0, r_ch, 2'd0};
		op1_be = 4'b0;
		op2_v  = 1'b0;
		rd_ram = 1'b0;
		rd_a   = {1'b0, r_ch, 2'd0};
		// 8-bit writes reach SOUNDxCNT only, 16-bit every halfword but SAD's, 32-bit every word
		if (reg_we && !r_glob) begin
			op1_a[1:0] = (reg_size == 2'd0) ? 2'd0 : r_off[3:2];
			case (reg_size)
				2'd0: begin
					op1_v  = r_off[3:2] == 2'd0;
					op1_be = 4'b1 << r_off[1:0];
				end
				2'd1: begin
					op1_v  = r_off[3:2] != 2'd1;
					op1_be = r_off[1] ? 4'b1100 : 4'b0011;
				end
				default: begin
					op1_v  = 1'b1;
					op1_be = 4'b1111;
				end
			endcase
			op2_v = cap_tmr && reg_size != 2'd0 && r_off[3:2] == 2'd2 && !(reg_size == 2'd1 && r_off[1]);
			// capture DAD and LEN; SOUNDCNT, SOUNDBIAS and SNDCAPxCNT are flip-flops
		end else if (reg_we) begin
			if (reg_size == 2'd2 && (r_ga == 8'h10 || r_ga == 8'h18)) begin
				op1_v  = 1'b1;
				op1_a  = r_cap | 7'd1;
				op1_be = 4'b1111;
			end
			if (reg_size != 2'd0 && (r_ga == 8'h14 || r_ga == 8'h1C)) begin
				op1_v  = 1'b1;
				op1_a  = r_cap | 7'd3;
				op1_be = 4'b0011;
			end
		end else if (!r_glob) begin
			rd_ram = 1'b1;
		end else if (r_ga == 8'h10 || r_ga == 8'h18) begin
			rd_ram = 1'b1;
			rd_a   = r_cap | 7'd1;
		end
	end

	// read data: the aligned word
	logic [31:0] rd_word;
	assign reg_rdata = rd_word;
	always_comb begin
		rd_word = 32'd0;
		if (!r_glob) begin
			if (r_off[3:2] == 2'd0) rd_word = {cr_q[31], cr_q[30:0]} & CNTM;
		end else
			case (r_ga[4:2])
				3'd0:       rd_word = {16'b0, soundcnt};
				3'd1:       rd_word = {22'b0, bias};
				3'd2:       rd_word = {16'b0, capcnt1, capcnt0};
				3'd4, 3'd6: rd_word = cr_q & 32'h07FFFFFC;
				default:    ;
			endcase
	end

	function automatic logic [7:0] capset(input logic [7:0] v);
		logic [7:0] r;
		r = v & 8'h8F;
		if (!r[7]) r[0] = 1'b0;
		;
		return r;
	endfunction

	// ---------------------------------------------------------------- RAM ports
	// A register write reaches word op_a[1:0] of row op_a[6:2]
	logic [6:0] op_a;
	logic [3:0] op_be;
	assign op_a = (st == S_REG2) ? op2_a : op1_a;
	assign op_be = (st == S_REG2) ? 4'b0011 : op1_be;
	// The read address: the addressed register in S_REG; in an entry, words 0, 3, 2, 1 while loading, then
	// word 1 (the source or destination address, read from cr_q), except word 0 (pan) for mixing: channel 0's
	// for channel 1 in add mode
	assign cr_ra = (st == S_IDLE || st == S_BOUND) ? {2'd0, 1'b0, r_ch} : (st == S_REG || st == S_REG2) ?
		{rd_a[1:0], rd_a[6:2]} : (st == S_LOAD && !cnt[2]) ?
		{2'd0 - cnt[1:0], ent} : (st == S_CH || st == S_STORE || st == S_MIX) ? {2'd0, ent[4:1], ent[0] && !add_b} :
		{2'd1, ent};
	// Word 0's top byte is written back by the entry when a key-on is taken or a one-shot ends, and
	// cleared in S_CLEAR
	logic clearing;
	assign clearing = 1'b0;
	logic kb_clr, kb_on, kb_end;
	assign kb_clr = st == S_CLEAR;
	logic ch_start;
	assign kb_on  = ch_start;
	assign kb_end = st == S_ITA && f_t17 && f_fmt != 2'd3 && (it_stop || it_last);
	wire kb_ent = (st == S_CH || st == S_ITA);
	assign cr_we = clearing || kb_clr || kb_on || kb_end || (st == S_REG2 && reg_we) ||
		(st == S_REG && reg_we && op1_v);

	assign cr_wa = clearing || kb_clr ? 7'(cnt) : kb_ent ? {2'd0, ent} : {op_a[1:0], op_a[6:2]};

	assign cr_be = clearing ? 4'hF : kb_clr || kb_ent ? 4'h8 : op_be;

	assign cr_wx = !kb_clr && (kb_ent ? st == S_ITA && !it_stop : reg_wdata[31] && (cr_qx || !cr_q[31]));

	assign cr_wd = clearing || kb_clr ? 32'd0 : kb_ent ? {st == S_CH, w0[30:24], 24'd0} : reg_wdata;
	assign cb_we = capa_go || (tap7 && tap_we);
	logic cb_f8;
	assign cb_be = tap7 ? 4'hF : cb_f8 ? 4'(4'b1 << f_pos[2:1]) : (f_pos[2] ? 4'b1100 : 4'b0011);
	// Capture data and unit are registered: they hold throughout a capture entry
	logic [31:0] cb_d;
	logic        cb_e0;
	wire  [31:0] cb_dn = tap6 ? {8'd0, ch_b && !add_b ? 24'h800000 : acc_sum[23:0]} :
		cap_f8 ? {4{cap8}} : {cap_smp, cap_smp};
	always_ff @(posedge clk) begin
		if (st == S_CAP || tap6) cb_d <= cb_dn;
		tap_we <= !ch_b || add_b || (cb_q[23] && contrib[25]);
		cb_e0 <= ent[0];
		cb_f8 <= ccnt[3];
	end

	assign cb_wa = tap7 ? {1'b1, ent[1], 2'b00} : {1'b0, cb_e0, cslot};
	assign cb_wd = cb_d;

	assign cb_ra = st == S_LOAD ? {1'b1, ent[0], 2'b00} : st == S_MIX ? {1'b1, ent[1], 2'b00} :
		{1'b0, ent[0], cfl_k[1:0]};

	// The store writes the run row. The header and the loop point save the loop row, a clock later from w7.
	logic lsv_we, lsv_itc;
	assign lsv_itc = (st == S_ITC);
	assign lsv_we  = (itb_go && act == A_HDR) || (lsv_itc && at_loop);
	logic lsv_q;
	always_ff @(posedge clk) lsv_q <= lsv_we;
	assign rr_we = (st == S_STORE) || (st == S_CLEAR) || lsv_q;

	assign rr_wa = {lsv_q, ent};

	assign rr_ra = {st != S_LOAD, ent};
	assign rr_wd = {w7[23:16], f_valc, w6, w5[39:26], w5[25:0], w4[31:0]};

	always_comb begin
		// FIFO read address
		if (ch_start && f_fmt != 2'd3) ff_ra = {1'b0, ent[3:0], 3'd0};
		else if (st == S_RETAG) ff_ra = {1'b0, ent[3:0], cnt[2:0] + 3'(!ff_we)};
		else if (itb_go && (act == A_DECRD || act == A_DECSH)) ff_ra = {1'b1, f_idx};
		else ff_ra = {1'b0, ent[3:0], f_rp[4:2]};
	end

	// ---------------------------------------------------------------- working-set updates
	// Each field is assigned in one place, from a small choice of sources
	assign ld       = (st == S_LOAD) && cnt == CW'(1);
	assign ch_start = (st == S_CH) && !inactive && e_keyon && !selpass;
	logic ita_go;
	assign ita_go = (st == S_ITA) && f_t17;
	logic cap_go;
	assign cap_go = (st == S_CAP) && cap_start[ent[0]];

	// w4: timer and sample
	logic tm_en;
	assign tm_en = (st == S_CH && !selpass) || (st == S_CAP) || ita_go || capa_go;
	typedef enum logic [1:0] {
		CS_HOLD,
		CS_CONST,
		CS_PCM,
		CS_ADP
	} cs_t;
	cs_t  cs_sel;
	logic cs_zero;
	assign cs_zero = !(ita_go && f_fmt == 2'd3);
	// With SOUNDxCNT bit 15 an ended one-shot keeps its last sample, after a new start for one sample
	// period more. S_CH leaves the end test of such a channel to the next clock.
	logic snd_hold;

	assign snd_hold = w0[15] && (it_stop && f_fmt != 2'd3);

	wire  hold_q = w0[15] && f_fmt != 2'd3 && oneshot;
	logic zl_q, zl_st;
	always_ff @(posedge clk) begin
		zl_q  <= st == S_CH && (inactive || ch_start) && hold_q;
		zl_st <= ch_start;  // (a start may come during the last sample: its word is near enough)
	end
	wire ch_hold = hold_q;
	always_comb begin
		cs_sel = CS_HOLD;

		if (st == S_CLEAR || (st == S_CH && (inactive || e_keyon) && !ch_hold) || (zl_q && !past_st && !(zl_st && pq_m1 && !pq_neg)) ||
			(ita_go && (f_fmt == 2'd3 || (it_stop && !snd_hold) || posi[25])))
			cs_sel = CS_CONST;
		else if (itb_go && (act == A_READ8 || act == A_READ16)) cs_sel = CS_PCM;
		else if (st == S_ITA && adp_upd) cs_sel = CS_ADP;
	end
	logic psg_neg;
	assign psg_neg = noise_ch ? f_val[0] : !psg_hi;

	typedef enum logic [1:0] {
		// w5: position. A start begins negative: -3 samples, PSG -1
		PS_HOLD,
		PS_CONST,
		PS_POSN,
		PS_LSTART
	} ps_t;
	ps_t        ps_sel;
	logic [3:0] ps_const;
	assign ps_const = !ch_start ?
		4'h0 : (f_fmt == 2'd0) ? 4'hA : (f_fmt == 2'd1) ? 4'h4 : (f_fmt == 2'd2) ? 4'hD : 4'hF;
	always_comb begin
		ps_sel = PS_HOLD;
		if (ch_start || cap_go || cap_end) ps_sel = PS_CONST;
		else if (capa_go) ps_sel = PS_POSN;
		else if (ita_go) begin
			if (f_fmt == 2'd3) ps_sel = noise_ch ? PS_HOLD : PS_POSN;
			else if (it_loop) ps_sel = PS_LSTART;
			else if (!sat) ps_sel = PS_POSN;
		end
	end

	// w6: fetch word offset (a capture's write offset)
	logic roff_zero, roff_sum;
	assign roff_zero = ch_start || cap_go;
	assign roff_sum  = fill_go || cfl_go;

	always_ff @(posedge clk) begin
		// words 0, 3, 2 arrive in S_LOAD's clocks 1-3
		if (st == S_LOAD && cnt == CW'(1)) begin
			w0   <= cr_q;
			w0_k <= cr_qx;
		end
		if (st == S_LOAD && cnt == CW'(2)) w3 <= cr_q;
		if (st == S_LOAD && cnt == CW'(3)) w2 <= cr_q;
		if (st == S_LOAD && cnt == CW'(4)) tot <= tsum;

		if (ld || tm_en) {w5[38], w4[15:0]} <= tm_sum;
		if (ld) w4[31:16] <= rr_q[31:16];
		else begin
			case (cs_sel)
				CS_CONST: w4[31:16] <= cs_zero ? 16'd0 : psg_neg ? 16'h8001 : 16'h7FFF;
				CS_PCM:   w4[31:16] <= fpcm;
				CS_ADP:   w4[31:16] <= f_valc;
				default:  ;
			endcase
		end

		case (ld ? PS_POSN : ps_sel)
			PS_CONST:  w5[25:0] <= {{22{ch_start}}, ps_const};
			PS_POSN:   w5[25:0] <= posi;
			PS_LSTART: w5[25:0] <= lstart;
			default:   ;
		endcase
		if (ld) {w5[39], w5[37:26]} <= {rr_q[R_W5H+13], rr_q[R_W5H+:12]};
		else begin
			if (ch_start) w5[30:26] <= 5'd0;
			else if (itb_go) w5[30:26] <= rp_sum[4:0];
			if (ch_start) w5[33:31] <= 3'd0;
			else if (fill_go) w5[33:31] <= wp_sum[2:0];
			if (ch_start && f_fmt != 2'd3) w5[35:34] <= f_wlap + 2'd1;
			else if (itb_go && rp_sum[5]) w5[35:34] <= f_rlap + 2'd1;
			if ((ch_start && f_fmt != 2'd3) || (fill_go && wp_sum[3])) w5[37:36] <= f_wlap + 2'd1;
		end

		// the ADPCM byte's low bits start at 0: S_ITC only reads what S_ITB wrote
		if (ld) w6 <= {rr_q[R_W6+32+:8], 3'd0, rr_q[R_W6+:29]};
		else begin
			if (roff_zero) w6[21:0] <= 22'd0;
			else if (roff_sum) w6[21:0] <= roff_e + {19'b0, burst};
			if (ch_start) w6[28:22] <= 7'd0;
			else if (fill_go) w6[28:22] <= f_level + {2'b0, burst, 2'b0};
			else if (itb_go) w6[28:22] <= lev_new;
			if (itb_go && (act == A_LOOP || act == A_DECRD)) w6[36:29] <= fbyte;
			else if (itb_go && act == A_DECSH) w6[36:29] <= {4'd0, f_byte[7:4]};
		end

		// the load and the ADPCM loop restore both come from rr_q
		if (ld) w7[23] <= rr_q[R_W7+23];
		if (ld || (itb_go && act == A_LOOP)) w7[22:0] <= rr_q[R_W7+:23];
		else begin
			if (ch_start || (ita_go && f_fmt == 2'd3 && noise_ch))
				w7[15:0] <= ch_start ? 16'h7FFF :
					f_val[0] ? ({1'b0, f_val[15:1]} ^ 16'h6000) : {1'b0, f_val[15:1]};
			else if (itb_go && act == A_HDR) w7[15:0] <= ff_q[15:0];
			else if (st == S_ITC) w7[15:0] <= vnew;
			else if (c_late) w7[15:0] <= v_sat;
			if (itb_go && act == A_HDR) w7[22:16] <= hdr_idx;
			else if (st == S_ITC) w7[22:16] <= inew;
		end
	end

	// ---------------------------------------------------------------- mixer
	// Left is added in step 2 and right in step 4. Channels 1 and 3 can be left out (SOUNDCNT 12/13). The
	// output select (SOUNDCNT 8-11) is a second pass after the captures: the selected sides are cleared and
	// channels 1 and 3 mixed into them again. In add mode those two have no output of their own, and only sound
	// while channel 0 or 2 does (cr_q holds its word 0).
	logic signed [25:0] contrib;
	assign contrib = mul_p[35:10];
	assign cx      = {{2{contrib[25]}}, contrib} | {12'd0, ent_neg && rnd15, 7'd0, ent_neg && rnd7, 7'd0};
	logic [1:0] lsel, rsel;
	assign lsel = soundcnt[9:8];
	assign rsel = soundcnt[11:10];
	logic sel_go;
	assign sel_go = (st == S_BOUND) && !(reg_req && !reg_ack) && ent == (5'd18) &&
		(lsel != 2'd0 || rsel != 2'd0);
	logic mix_ex;
	assign mix_ex = (ent == 5'd1 && soundcnt[12]) || (ent == 5'd3 && soundcnt[13]);
	logic mix_l, mix_r, acc_clr, mix_end;
	wire  mix_no = add_b && (selpass || !(cr_q[31] || cr_qx));
	assign mix_l   = (st == S_MIX) && cnt == CW'(2) && !mix_no && (selpass ? (ent[1] ? lsel[1] : lsel[0]) : !mix_ex);
	assign mix_r   = (st == S_MIX) && cnt == CW'(4) && !mix_no && (selpass ? (ent[1] ? rsel[1] : rsel[0]) : !mix_ex);
	assign acc_clr = (st == S_IDLE) && !(reg_req && !reg_ack) && tick_pend;
	always_ff @(posedge clk) begin
		if (acc_clr || (sel_go && lsel != 2'd0)) accl <= '0;
		else if (mix_l) accl <= acc_sum;
		if (acc_clr || (sel_go && rsel != 2'd0)) accr <= '0;
		else if (mix_r) accr <= acc_sum;
	end

	assign mix_end = cnt == (tapch ? CW'(7) : CW'(4));
	assign vp_b    = cnt[1] ? pan8 : 8'd128 - (cnt[2] ? 8'd0 : pan8);

	assign vp      = mul_p[19:0];

	always_comb begin
		mul_a = '0;
		mul_b = '0;
		case (st)
			S_MIX:
			if (!cnt[0]) begin
				mul_a = {16'd0, vs};
				mul_b = {12'd0, vp_b};
			end else begin
				mul_a = {{12{f_cs[15]}}, f_cs};
				mul_b = vp;
			end
			S_OUT: begin
				mul_a = cap_acc;
				mul_b = {12'b0, (soundcnt[6:0] == 7'd127) ? 8'd128 : {1'b0, soundcnt[6:0]}};
			end
			default: ;
		endcase
	end

	logic signed [20:0] mo;  // (side * master) >> 15
	assign mo = mul_p[35:15];
	// SOUNDBIAS reads back but is not added: it is only a DC level, and putting it out clicks when software
	// ramps it around sleep
	logic signed [21:0] mob;

	assign mob = {mo[20], mo};

	logic [15:0] mclamp;
	logic        m_ovf;
	assign m_ovf  = mob[21:15] != {7{mob[21]}};
	assign mclamp = m_ovf ? {mob[21], {15{!mob[21]}}} : mob[15:0];

	// ---------------------------------------------------------------- engine sequence
	logic       ent_go;
	logic [4:0] ent_add;
	assign ent_go = st == S_CLEAR || sel_go || (st == S_BOUND && !(reg_req && !reg_ack) && e4 && !ent[1] && !ccnt[7]) ||
		(st == S_STORE && e4) || (st == S_MIX && mix_end);

	assign ent_add = sel_go ? (5'd15) : {3'b0, st == S_MIX && selpass, !(st == S_MIX && selpass)};

	always_ff @(posedge clk) begin
		reg_ack   <= 1'b0;
		out_valid <= 1'b0;

		case (st)
			S_CLEAR: begin
				if (&cnt) st <= S_IDLE;
			end

			S_IDLE: begin
				if (reg_req && !reg_ack) begin
					st <= S_REG;
				end else if (tick_pend) begin
					tick_pend <= 1'b0;
					win       <= 1'b1;
					st        <= soundcnt[15] ? S_BOUND : S_OUT;
				end
			end

			// between entries: a pending register access goes first
			S_BOUND: begin
				if (reg_req && !reg_ack) begin
					st <= S_REG;
				end else if (sel_go) begin
					selpass <= 1'b1;
				end else if (ent == (5'd18) || (selpass && ent == 5'd5)) st <= S_OUT;
				else if (!(e4 && !ccnt[7])) st <= S_LOAD;
			end

			// register access: writes happen here (the capture timer copy in S_REG2),
			// RAM reads return in S_REG2
			S_REG: begin
				if (!reg_we && rd_ram) st <= S_REG2;
				else begin
					if (reg_we && r_glob) begin
						case (reg_size)
							2'd0:
							case (r_ga)
								8'h00:   soundcnt[7:0] <= {1'b0, reg_wdata[6:0]};
								8'h01:   soundcnt[15:8] <= reg_wdata[15:8] & 8'hBF;
								8'h08: begin
									capcnt0 <= capset(reg_wdata[7:0]);
									if (reg_wdata[7] && !capcnt0[7]) cap_start[0] <= 1'b1;
								end
								8'h09: begin
									capcnt1 <= capset(reg_wdata[15:8]);
									if (reg_wdata[15] && !capcnt1[7]) cap_start[1] <= 1'b1;
								end
								default: ;
							endcase
							default:
							case (r_ga)
								8'h00:   soundcnt <= reg_wdata[15:0] & 16'hBF7F;
								8'h04:   bias <= reg_wdata[9:0];
								8'h08: begin
									capcnt0 <= capset(reg_wdata[7:0]);
									if (reg_wdata[7] && !capcnt0[7]) cap_start[0] <= 1'b1;
									capcnt1 <= capset(reg_wdata[15:8]);
									if (reg_wdata[15] && !capcnt1[7]) cap_start[1] <= 1'b1;
								end
								default: ;
							endcase
						endcase
					end

					if (reg_we && op2_v) st <= S_REG2;  // the capture timer too
					else begin
						reg_ack <= 1'b1;

						st      <= win ? S_BOUND : S_IDLE;
					end
				end
			end

			S_REG2: begin
				reg_ack <= 1'b1;
				st      <= win ? S_BOUND : S_IDLE;
			end

			S_LOAD: begin  // five clocks
				if (cnt == CW'(4)) st <= e4 ? S_CAP : S_CH;
			end

			S_CH: begin
				fills <= 2'd2;
				// (a level that is not held is gone for good)
				if (inactive || selpass) st <= inactive && !hold_q ? S_STORE : S_MIX;
				else if (e_keyon) begin
					st <= (f_fmt == 2'd3) ? S_ITA : S_RETAG;
				end else st <= S_ITA;
			end

			// the channel's FIFO tags become the old lap
			S_RETAG:
			if (!ff_we) begin
				if (cnt == CW'(7)) st <= S_FILL;
			end

			S_FILL:
			if (fill_go) begin
				if (fills != 2'd0) begin
					fills <= fills - 2'd1;
					if (fills == 2'd1) st <= S_ITA;
				end else st <= S_ITA;
			end

			S_ITA: begin
				act     <= it_act;
				adp_upd <= 1'b0;
				if (!f_t17) st <= S_STORE;
				else if (f_fmt == 2'd3) st <= S_ITA;
				else if (it_stop) begin
					st <= S_STORE;
				end else st <= S_ITB;
			end

			S_ITB:
			if (itb_go) begin
				if (act == A_LOOP) adp_upd <= 1'b1;
				st       <= (act == A_DECRD || act == A_DECSH) ? S_ITC : need_fill ? S_FILL : S_ITA;
				dec_fill <= need_fill;
				fills    <= 2'd0;
			end

			S_ITC: begin
				st      <= dec_fill ? S_FILL : S_ITA;
				adp_upd <= 1'b1;
			end

			// capture unit
			S_CAP: begin
				if (cap_start[ent[0]]) cap_start[ent[0]] <= 1'b0;
				st <= S_CAPA;
			end

			S_CAPA:
			if (!f_t17) st <= S_STORE;
			else begin
				cfl_k    <= 3'd0;
				cfl_rdy  <= 1'b0;
				cap_wrap <= past_end;
				cfl_n    <= {1'b0, cslot} + 3'd1;
				if (cword && (cslot == 2'd3 || past_end)) st <= S_CFL;
				else if (past_end && ccnt[2]) begin
					if (ent[0]) capcnt1[7] <= 1'b0;
					else capcnt0[7] <= 1'b0;
					st <= S_STORE;
				end
			end

			// write the buffered capture words
			S_CFL: begin
				cfl_rdy <= 1'b1;
				if (cfl_k == cfl_n) begin
					st <= S_CAPA;
					if (cap_wrap && ccnt[2]) begin
						if (ent[0]) capcnt1[7] <= 1'b0;
						else capcnt0[7] <= 1'b0;
						st <= S_STORE;
					end
				end else if (cfl_go) begin
					cfl_k   <= cfl_k + 3'd1;
					cfl_rdy <= 1'b0;
				end
			end

			S_STORE: begin
				st <= e4 ? S_BOUND : S_MIX;
			end

			S_MIX: begin
				if (mix_end) st <= S_BOUND;
			end

			// master volume and clamp
			S_OUT: begin
				if (cnt == CW'(2)) begin
					out_valid <= 1'b1;
					win       <= 1'b0;
					selpass   <= 1'b0;
					st        <= S_IDLE;
				end
			end

			default: st <= S_IDLE;
		endcase

		// cnt is only read in the states that count, and each is entered with it at 0
		if (st == S_CLEAR || st == S_LOAD || st == S_MIX || st == S_OUT || (st == S_RETAG && !ff_we))
			cnt <= cnt + 1'd1;
		else if (st != S_RETAG) cnt <= '0;

		// ent: 0 at a step's start, then one on per entry, two in the second pass (1, 3, then 5 ends it),
		// and back to channel 1 when that pass starts
		if (acc_clr) ent <= 5'd0;
		else if (ent_go) ent <= ent + ent_add;

		if (tick) begin
			tick_pend <= 1'b1;
		end

		if (rst) begin
			st        <= S_CLEAR;
			tick_pend <= 1'b0;
			win       <= 1'b0;
			soundcnt  <= '0;
			bias      <= '0;
			capcnt0   <= '0;
			capcnt1   <= '0;
			cap_start <= '0;
			selpass   <= 1'b0;
			ent       <= '1;  // (S_CLEAR stores a level of 0 in every row; the first store comes too early)
			cnt       <= '0;
		end
	end

	always_ff @(posedge clk) begin
		if (st == S_OUT && cnt == CW'(1)) out_l <= mclamp & {16{power}};
		if (st == S_OUT && cnt == CW'(2)) out_r <= mclamp & {16{power}};
	end
	assign out_pre = st == S_OUT && cnt == CW'(0);

	// ---------------------------------------------------------------- fetcher
	// Serves the queue one entry at a time: a refill burst, or one capture word
	typedef enum logic [1:0] {
		F_IDLE,
		F_HEAD,
		F_RUN
	} fstate_t;
	fstate_t fs;
	logic [3:0] q_wp, q_rp;
	// words received, and issued: the memory answers a read's request and data together
	logic [2:0] c_rcv;
	logic h_we, h_zero;
	logic [31:0] h_data;
	logic [ 3:0] h_ch;
	logic [2:0] h_n, h_wp;
	logic [ 1:0] h_lap;
	logic        q_tail;
	logic [38:0] q_word;
	// the head's word address, stepped per word received
	logic [24:0] a_cnt;

	// A capture entry takes two rows: the address (bit 38) and, a clock later, the data, read after it
	logic        cap_tail;
	logic        h_row;
	logic        play_zero;
	logic [ 2:0] play_n;

	always_ff @(posedge clk) begin
		cap_tail <= cfl_go && !rst;
		if (fs == F_HEAD) h_row <= q_word[38];
	end
	assign q_tail = cap_tail;
	sound_ram u_queue (
		.clk,
		.we(q_we || cap_tail),
		.wa({q_wa, cap_tail}),
		.wd(cap_tail ? {1'b1, 6'd0, cb_q} : {cfl_go, q_wd[37:0]}),
		.ra({q_ra, fs == F_HEAD ? q_word[38] : fs == F_RUN && h_row}),
		.q (q_word[38:0])
	);
	assign h_we = q_word[38];
	assign h_data = q_word[31:0];
	assign {h_ch, play_zero, play_n, h_wp, h_lap} = {q_word[37:34], q_word[8:0]};
	assign h_zero = !h_we && play_zero;
	assign h_n = h_we ? 3'd1 : play_n;

	assign q_wa = q_wp;
	assign q_ra = q_rp;
	// below main RAM there is nothing to play (the last words before it are asked for: a burst may run into it)
	wire q_none = faddr[25:23] == 3'd0 && !(&faddr[22:2]);
	assign q_wd = QW'({e4, cb_q, ent[3:0], faddr[24:0], q_none && !e4, burst, f_wp, f_wlap});

	logic [3:0] c_wsum;
	assign c_wsum    = {1'b0, h_wp} + {1'b0, c_rcv};
	assign ff_wa     = {h_ch, c_wsum[2:0]};
	assign ff_wd     = h_zero ? 32'd0 : mem_rdata;
	assign ff_we     = (fs == F_RUN) && !h_we && (h_zero || mem_rvalid);
	assign tg_we     = ff_we || st == S_RETAG;
	assign tg_wa     = ff_we ? ff_wa : {ent[3:0], cnt[2:0]};
	assign tg_wd     = ff_we ? h_lap + {1'b0, c_wsum[3]} : f_wlap - 2'd1;

	assign mem_req   = (fs == F_RUN) && !h_zero && c_rcv != h_n;
	assign mem_we    = h_we;

	assign mem_addr  = a_cnt;

	assign mem_wdata = h_data;
	assign q_pop     = (fs == F_RUN) && (h_we ? mem_ack : ff_we && (c_rcv + 3'd1 == h_n));
	assign q_we      = (fill_go && burst != 3'd0) || cfl_go;

	always_ff @(posedge clk) begin
		case (fs)
			F_IDLE:  if (q_cnt != 5'd0) fs <= F_HEAD;
			F_HEAD: begin
				c_rcv <= 3'd0;
				fs    <= F_RUN;
			end
			F_RUN: begin
				if (ff_we) c_rcv <= c_rcv + 3'd1;
				if (q_pop) fs <= F_IDLE;
			end
			default: fs <= F_IDLE;
		endcase

		if ((fill_go && burst != 3'd0) || q_tail) q_wp <= q_wp + 4'd1;

		if (fs == F_HEAD || (fs == F_RUN && ff_we))
			a_cnt <= (fs == F_HEAD ? q_word[33:9] : a_cnt) + {24'd0, fs != F_HEAD};
		if (q_pop) q_rp <= q_rp + 4'd1;
		q_cnt <= q_cnt + {4'b0, q_we} - {4'b0, q_pop};
		if (rst) begin
			fs    <= F_IDLE;
			q_wp  <= '0;
			q_rp  <= '0;
			q_cnt <= '0;
		end
	end
endmodule
