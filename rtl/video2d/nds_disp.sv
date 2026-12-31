// Display controller: DS line timing, DISPSTAT/VCOUNT of both CPUs, the 2D engines' registers with
// their per-line updates, and the line sequencer of the shared 2D engine (gpu2d). Runs at
// 67.03 MHz: a line is 355 dots x 6 = 2,130 system clocks = 4,260 clocks here, 263 lines a frame.
//
// Per line, in system clocks:
//   0     VCOUNT advances, HBlank flag clears, windows' vertical state, VBlank at 192 (flag, IRQ,
//         DMA, capture end), VBlank end at 262, display-start DMA on lines 2..193, VCount match
//   1608  HBlank flag and IRQ, then the line's register work: pre-draw updates, copy of each
//         engine's state, post-draw updates (before an interrupt handler can write the next line's
//         reference points), start of its jobs (BG of line n for A then B, OBJs of line n+1 beside them)
// A line's pixels come out during the next line. If the engine is still busy at the next HBlank
// (slow VRAM), the register work waits; a line whose HBlank comes while another still waits is
// not drawn, though its registers still update. An HBlank DMA must not change what the line is still
// drawn from: hb_regs and hb_mem tell sys_dma when it may write, at the latest at the next HBlank.
//
// AR_RAM keeps DISPCNT, BGnCNT, WINCNT, BLDCNT/BLDALPHA/BLDY, MASTER_BRIGHT and WIN0H/WIN1H in
// block RAM (u_ar: words of u_pr, with a second copy u_rb for CPU reads). Only the state copy and
// the CPU read them, both a clock after the address; the bits the sequencer tests are also kept
// in flip-flops. A window's X1 > X2 flag is set by the WINxH write, from the written bytes and
// u_rb's word, which was read the clock before (the fabric holds io_addr a clock before io_req).
module nds_disp
	import gpu2d_pkg::*;
#(
	parameter bit AR_RAM   = 1'b1,
	parameter int HURRY_AT = 1
) (
	// a CPU/DMA VRAM write (w_v) or VRAMCNT change (w_chg), for gpu2d_wdec
	input  logic        w_v,
	input  logic        w_arm7,
	input  logic        w_vbl,
	input  logic        w_chg,
	input  logic [ 2:0] w_view,
	// the 2D block of a CPU/DMA write through a BG/OBJ view
	input  logic [17:0] vw_blk,
	// 3D layer (nds_gpu3d): engine A's BG job for l3d_line reads x = l3d_raddr
	output logic        l3d_go,
	output logic [ 7:0] l3d_line,
	output logic [ 7:0] l3d_raddr,
	input  logic [31:0] l3d_rdata,
	input  logic        clk,
	input  logic        rst,
	// I/O: engine registers (ARM9 0x000-0x06F, 0x1000-0x106F) and DISPSTAT/VCOUNT (both CPUs);
	// read data the clock after io_req
	input  logic        io_req,
	input  logic        io_cpu,
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [12:2] io_addr,
	input  logic [31:0] io_wdata,
	output logic [31:0] io_rdata,
	input  logic [15:0] powcnt1,
	input  logic [ 3:0] lcdc_ab,  // banks A-D mapped to LCDC (capture, VRAM display)
	// events
	output logic [ 8:0] vcount,
	output logic        line_start,  // pulse at clock 0 of each line
	output logic [ 1:0] irq_vblank,  // pulses per CPU (9, 7)
	output logic [ 1:0] irq_hblank,
	output logic [ 1:0] irq_vcount,
	output logic        dma_vblank,  // pulse: VBlank DMA (both CPUs)
	output logic        dma_hblank,  // ARM9 HBlank DMA pulse. The two levels below fall with it:
	output wire         hb_regs,     // the line's registers are copied
	output wire         hb_mem,      // its backgrounds are drawn
	output logic [ 1:0] oam_wait,    // hold a new DMA to this engine's OAM
	output logic        dma_dstart,  // ARM9 display-start DMA
	output logic        dma_dstop,   // stop display-start DMA (line 194)
	output logic        dma_mm,      // main-memory-display DMA wanted, a level
	output logic        dma_mmstop,  // stop main-memory-display DMA (line 192)
	// the 2D engine's VRAM block port and capture writes
	output logic        vr_req,
	output blk_t        vr_blk,
	output logic [ 1:0] vr_word,  // the block's first 64-bit word (always 0)
	input  logic        vr_ack,
	input  logic        vr_rvalid,
	input  logic [63:0] vr_rdata,
	output logic        cap_we,
	output logic [17:0] cap_addr,
	output logic [15:0] cap_data,
	input  logic        cap_ready,
	// palette and OAM writes from the fabric
	input  logic        pal_we,
	input  logic        oam_we,
	input  logic [ 8:0] po_waddr,
	input  logic [31:0] po_wdata,
	input  logic [ 3:0] po_be,
	output logic [31:0] pal_cq,   // the CPU's palette read (gpu2d u_pal0)
	input  logic        oam_cre,  // the CPU's OAM read (see gpu2d)
	output logic        oam_cgnt,
	output logic [31:0] oam_cq,
	// pixels: engine, line, x, 18-bit colour (r[5:0] g[11:6] b[17:12])
	output logic        px_valid,
	output logic        px_eng,
	output logic [ 7:0] px_line,
	output logic [ 7:0] px_x,
	output logic [17:0] px_rgb,
	input  logic [ 1:0] eng_dark,  // engine {B, A}'s screen has its backlight off: black
	output logic        hurry2d,   // the BG job has run HURRY_AT clocks and is still busy
	output logic        hurry2d_a  // copy of hurry2d for nds_blk_arb alone (timing)
);
	// HBlank (flag, IRQ, DMA, register snapshot) is 1,608 system clocks into the line: a DS raises
	// its flag 22-26 clocks after the 48 + 256 x 6 = 1,584 that the dot timing suggests.
	localparam int LINE = 4260, HBL = 3216;

	// ---------------------------------------------------------------- timing
	logic [12:0] hc;
	logic [ 8:0] vc;
	// A write to VCOUNT gives the next line's number, if both are within 202 to 212 (GBATEK), so the frame gets
	// longer or shorter. The picture sent out does not wait: until the DS is back at its place, lines 213 to 242
	// of each frame are 142 clocks shorter or longer, one line in all.
	localparam int CATCH = LINE / 30;
	logic        vw;  // VCOUNT was written:
	logic [ 8:0] vw_n;  // the value
	logic [ 8:0] pl;  // the line it would be without any write
	logic        late, early;  // the DS is behind or ahead, as this frame corrects it
	logic [12:0] h_end;  // the line's last clock
	function automatic logic vw_ok(input logic [8:0] l);
		return l >= 9'd202 && l <= 9'd212;
	endfunction
	logic [15:0] dstat [2];  // DISPSTAT per CPU
	// the VCount match value: DISPSTAT bits 7 and 15:8
	logic [ 8:0] vmatch[2];
	always_comb for (int c = 0; c < 2; c++) vmatch[c] = {dstat[c][7], dstat[c][15:8]};

	wire         t_line = hc == 13'd0;
	wire         t_hbl = hc == HBL[12:0];
	logic        mm_on;  // main memory display: the DMA runs in this frame

	// ---------------------------------------------------------------- registers (per engine)
	logic [31:0] dispcnt                 [2];
	logic [15:0] bgcnt                   [2] [4];
	// BGxRef (stepped after each line) and its internal copy: nds_disp_refs, below
	logic [31:0] ref_cq, ref_sq, ref_cw, ref_pw;
	logic ref_cwe, ref_pwe;
	// (the BGxRef reload values are in u_pr)
	logic [7:0] win0[2][4];  // [2] Y1, [3] Y2 (WINxH's X values are in u_ar)
	logic [7:0] win1[2][4];

	logic w0x[2], w1x[2];  // X1 > X2 of WIN0H / WIN1H
	logic [7:0] wincnt[2][4];
	logic [3:0] bgmos[2][2];  // mosaic H, V size of the BG
	logic [3:0] objmos[2][2];
	logic [13:0] bldcnt[2];
	logic [12:0] bldalpha[2];  // as written (& 0x1F1F)
	logic [4:0] evy[2];
	logic [15:0] mbright[2];
	logic [31:0] capcnt;
	logic cap_enable;
	// the sequencer's bits of DISPCNT ([14:7]) and BG2/3CNT (bit 6)
	logic [7:0] dsh[2];
	logic [1:0] bg6[2];
	// per-line state
	logic [5:0] dlatch[2][2];  // DISPCNT bits 7..12 as latched (forced blank, OBJ)
	// The layer enables (DISPCNT 8..12) pass two HBlank stages, sampled at Q_PRE. A DS samples them
	// at the line boundary first, so a layer enabled in line n shows on line n + 3; without that
	// stage a layer enabled late in a line shows one line early. A disable applies at once.
	logic [5:1] bge[2][2];

	logic [4:0] layer_en[2];
	logic obj_en[2];
	logic fblank[2];
	logic [1:0] w0act[2], w1act[2];
	// BG mosaic: lines left of the block (its V size is latched at the block's start)
	logic [3:0] bgmosc[2], objmosy[2];
	logic bgmoslatch[2], objmoslatch[2];
	logic [8:0] bgmosline        [2];
	logic [8:0] objmosline       [2];

	wire        en0 = powcnt1[1];
	wire        en1 = powcnt1[9];
	function automatic logic eng_en(input logic e);
		return e ? en1 : en0;
	endfunction
	function automatic logic [14:7] dc_seq(input logic x);
		return dsh[x];
	endfunction
	function automatic logic dc_bit(input logic x, input int b);
		logic [14:7] d;
		d = dc_seq(x);
		return d[b];
	endfunction
	function automatic logic bgc6(input logic x, input logic i);
		return bg6[x][i];
	endfunction

	// ---------------------------------------------------------------- I/O
	wire       e = io_addr[12];
	wire [4:0] w = io_addr[6:2];
	wire       wr = io_req && io_we;

	// affine reference write: halfword or word only
	function automatic logic [31:0] refw(input logic [31:0] o, input logic [31:0] d, input logic [3:0] b);
		logic [31:0] r;
		r = o;
		if (b[1:0] == 2'b11) r[15:0] = d[15:0];
		if (b[3:2] == 2'b11) r[27:16] = d[27:16];
		// bits 31:28 are never read (u_refs keeps 28), so take d's
		r[31:28] = d[31:28];
		return r;
	endfunction
	wire        hw_lo = io_be[1:0] == 2'b11;
	wire        hw_hi = io_be[3:2] == 2'b11;

	// u_pr holds what only the CPU writes: scroll offsets, affine parameters, the affine reference
	// reload values and (AR_RAM) u_ar's registers:
	//   {0, e, 00, i}     {BGiVOFS, BGiHOFS}
	//   {0, e, 010, i}    {PC, PA} of BG 2+i (read by the line's state copy)
	//   {0, e, 011, i}    {PD, PB} of BG 2+i (added to the reference point)
	//   {0, e, 10, i, y}  0 (Q_PRE reads word 8 as the zero its copy adds)
	//   {0, e, 11, i, y}  BGxRef reload, written with the reference point
	//   {1, e, k}         u_ar's word k (below)
	// A PA/PB or PC/PD word write goes to both of its BG's words, the second a clock later (pw_*).
	// Cleared after reset. The internal reference copies are in u_refs; a Q_PRE step waits a clock
	// for a CPU write of the parameters. CPU writes are at least two clocks apart, so pw_v never
	// meets a u_ar write.
	logic [3:0] pr_we;
	logic [5:0] pr_wa, pr_ra;
	// the second half of a parameter write: word {pw_e, 011, pw_i}, its high lanes for PD (a PC/PD
	// write, pw_hi) or its low lanes for PB
	logic pw_e, pw_i, pw_hi;

	wire [4:0] pw_a = {pw_e, 3'b011, pw_i};

	wire [3:0] pw_be = {pw_hi, pw_hi, !pw_hi, !pw_hi};
	logic [31:0] pd_s, pd_m, pr_q;  // u_pr's write data: pd_s & pd_m
	logic [15:0] pw_d;  // the second half (both byte lanes get it; pw_be picks one)
	logic pw_v, sq_we, sq_ok;
	logic [5:0] pr_cl;
	logic [3:0] ar_we;
	logic [4:0] ar_wa;
	logic [31:0] ar_d, ar_m;
	nds_disp_ram #(
		.AW(6)
	) u_pr (
		.clk,
		.we(pr_we),
		.wa(pr_wa),
		.wd(pd_s & pd_m),
		.ra(pr_ra),
		.q (pr_q)
	);
	wire pr_io = wr && !io_cpu && eng_en(e);
	// a write of u_pr's parameter words now: the Q_PRE step waits
	logic pr_aq, pr_eq;  // a parameter write of u_pr is being requested; its engine
	always_ff @(posedge clk) begin

		pr_aq <= io_we && !io_cpu && w >= 5'h04 && w <= 5'h0F &&
			(w < 5'h0A || w == 5'h0C || w == 5'h0D || hw_lo || hw_hi);

		pr_eq <= e;
	end
	wire pr_bq = pr_cl != 6'd0 || pw_v || io_req && pr_aq && eng_en(pr_eq);
	always_comb begin
		pr_we = 4'd0;
		if (pr_cl != 6'd0) pr_we = 4'hF;
		else if (pw_v) pr_we = pw_be;
		else if (pr_io && w >= 5'h04 && w <= 5'h07) pr_we = io_be;
		else if (pr_io && (w == 5'h08 || w == 5'h0C)) pr_we = {2'b00, hw_lo, hw_lo};  // PA (PB follows)
		else if (pr_io && (w == 5'h09 || w == 5'h0D)) pr_we = {hw_lo, hw_lo, 2'b00};  // PC (PD follows)
		else if (pr_io && (w == 5'h0A || w == 5'h0B || w == 5'h0E || w == 5'h0F) && (hw_lo || hw_hi))
			pr_we = 4'hF;  // the reload copy: the reference point as this write leaves it (ref_cw)
		else begin

			if (ar_we != 4'd0) pr_we = ar_we;
		end
		sq_ok = !pr_bq;
		// the word address; only writes under pr_we matter
		if (pr_cl != 6'd0) pr_wa = pr_cl > 6'd32 ? {1'b1, pr_cl[1], 3'b011, pr_cl[0]} : 6'(pr_cl - 6'd1);
		else if (pw_v) pr_wa = {1'b0, pw_a};
		else
			case (w)
				5'h04, 5'h05, 5'h06, 5'h07: pr_wa = {1'b0, e, 2'b00, w[1:0]};

				5'h08, 5'h09, 5'h0C, 5'h0D: pr_wa = {1'b0, e, 3'b010, w[2]};

				5'h0A, 5'h0B, 5'h0E, 5'h0F: pr_wa = {1'b0, e, 2'b11, w[2], w[0]};
				default:                    pr_wa = {1'b1, ar_wa};
			endcase
	end
	// the data as a source and a mask (a lane pr_we leaves out takes either): {PD, PB} or {PC, PA}
	// halves, the reload value, the low halfword moved up (PC, MASTER_BRIGHT), else io_wdata
	always_comb begin
		logic rf, sw;
		rf   = w == 5'h0A || w == 5'h0B || w == 5'h0E || w == 5'h0F;
		sw   = w == 5'h09 || w == 5'h0D || w == 5'h1B;
		pd_s = pw_v ? {pw_d, pw_d} : rf ? ref_cw : {sw ? io_wdata[15:0] : io_wdata[31:16], io_wdata[15:0]};
		pd_m = pr_cl != 6'd0 ? 32'd0 : pw_v ? 32'hFFFFFFFF : ar_m;
	end

	always_ff @(posedge clk) begin
		if (rst) begin
			pr_cl <= 6'd36;
			pw_v  <= 1'b0;
		end else begin
			if (pr_cl != 6'd0) pr_cl <= pr_cl - 6'd1;
			pw_v <= 1'b0;
			if (pr_io && (w == 5'h08 || w == 5'h0C || w == 5'h09 || w == 5'h0D)) begin
				pw_v  <= hw_hi;
				pw_e  <= e;
				pw_i  <= w[2];
				pw_hi <= w[0];
				pw_d  <= io_wdata[31:16];
			end
		end
	end

	// (AR_RAM) u_ar: per engine {e, k}: 0 DISPCNT, 1 BG1CNT:BG0CNT,
	// 2 BG3CNT:BG2CNT, 3 WINCNT, 4 BLDALPHA:BLDCNT (as read back), 5
	// {MASTER_BRIGHT, BLDY as written}; u_rb is the same for CPU reads
	logic [4:0] ar_ra, rb_ra;
	logic [31:0] rb_q;
	logic rb_sel, rb_hi;
	always_comb begin
		ar_we = 4'd0;
		if (wr && !io_cpu) begin
			if (w == 5'h00) ar_we = io_be;
			else if (w == 5'h1B) ar_we = {io_be[1:0], 2'b00};
			else if (eng_en(e))
				case (w)
					5'h02, 5'h03, 5'h12, 5'h14: ar_we = io_be;
					5'h10:                      ar_we = io_be;
					5'h15:                      ar_we = {3'd0, io_be[0]};
					default:                    ;
				endcase
		end
		// the word {e, k}
		case (w)
			5'h02:        ar_wa = {e, 4'd1};
			5'h03:        ar_wa = {e, 4'd2};
			5'h10:        ar_wa = {e, 4'd6};
			5'h12:        ar_wa = {e, 4'd3};
			5'h14:        ar_wa = {e, 4'd4};
			5'h15, 5'h1B: ar_wa = {e, 4'd5};
			default:      ar_wa = {e, 4'd0};
		endcase
		// MASTER_BRIGHT's low halfword moved up, and the registers' masks
		ar_m = 32'hFFFFFFFF;
		if (w == 5'h00 && e) ar_m = 32'hC0B1FFF7;

		if (w == 5'h14) ar_m = 32'h1F1F3FFF;

		if (w == 5'h15) ar_m = 32'hFFFFFF1F;
		if (w == 5'h1B) ar_m = 32'hC01FFFFF;
		ar_d = (w == 5'h1B ? {2{io_wdata[15:0]}} : io_wdata) & ar_m;

		case (w)
			5'h02:   rb_ra = {e, 4'd1};
			5'h03:   rb_ra = {e, 4'd2};
			5'h12:   rb_ra = {e, 4'd3};
			5'h14:   rb_ra = {e, 4'd4};
			5'h1B:   rb_ra = {e, 4'd5};
			5'h10:   rb_ra = {e, 4'd6};  // the X1 > X2 flags; WIN0H/WIN1H read as 0
			default: rb_ra = {e, 4'd0};
		endcase
	end
	// a read of the address written at the same edge gives the old data; u_ar's words are u_pr's
	// {1, e, k}

	wire rb_cl = pr_cl > 6'd32;
	nds_disp_ram #(
		.AW(5)
	) u_rb (
		.clk,
		.we(rb_cl ? 4'hF : ar_we),
		.wa(rb_cl ? {pr_cl[1], 3'b011, pr_cl[0]} : ar_wa),
		.wd(rb_cl ? 32'd0 : ar_d),
		.ra(rb_ra),
		.q (rb_q)
	);

	logic [31:0] io_r;
	// the upper half's select is registered for u_rb words read as they lie (timing)
	logic        rb_up;
	wire  [31:0] rb_w = rb_sel ? (rb_hi ? {16'd0, rb_q[31:16]} : rb_q) : io_r;
	assign io_rdata = {({16{rb_up}} & rb_q[31:16]) | io_r[31:16], rb_w[15:0]};

	always_ff @(posedge clk) begin
		logic [31:0] r;
		r = 32'd0;
		rb_sel <= io_req && !io_we && !io_cpu &&
			(w == 5'h00 || w == 5'h02 || w == 5'h03 || w == 5'h12 || w == 5'h14 || w == 5'h1B);
		rb_hi <= w == 5'h1B;

		rb_up <= io_req && !io_we && !io_cpu &&
			(w == 5'h00 || w == 5'h02 || w == 5'h03 || w == 5'h12 || w == 5'h14);

		if (io_req && !io_we) begin
			if (w == 5'h01) r = io_cpu ? {7'd0, vc, dstat[1]} : (e ? 32'd0 : {7'd0, vc, dstat[0]});
			else if (!io_cpu)
				case (w)
					5'h00:   r = 32'd0;  // (AR_RAM: u_rb)
					5'h02:   r = 32'd0;
					5'h03:   r = 32'd0;
					5'h12:   r = 32'd0;
					5'h14:   r = 32'd0;
					5'h19:   r = e ? 32'd0 : capcnt;
					5'h1B:   r = 32'd0;
					default: r = 32'd0;
				endcase
		end
		io_r <= r;
	end

	// ---------------------------------------------------------------- line sequencer state
	typedef enum logic [2:0] {
		Q_IDLE,
		Q_WAIT,
		Q_PRE,
		Q_LOAD,
		Q_RUN,
		Q_POST
	} q_t;
	logic hb_pend, hb_seen;  // this line's BG jobs are not done; its run has started
	assign hb_mem  = !hb_pend;
	assign hb_regs = !hb_pend || hb_seen;
	logic hb_run = 1'b0;  // Q_RUN a clock ago
	logic ld_v, ld_eng;  // state word read last cycle (u_pr answers now)
	logic [ 4:0] ld_word;
	logic [31:0] ld_d;
	logic [ 2:0] pk_b;
	logic        pk_ph;  // Q_POST: second clock of a step, which leaves u_refs' port to a CPU write
	logic [ 3:0] pc_m;  // Q_PRE: {x, i} BGs whose reference is copied this line
	q_t          q;
	// c_n counts Q_PRE's copy steps (pc) and Q_POST's steps (pk); it is 0 outside those states
	logic [ 3:0] c_n;
	wire         q_postl = !(q == Q_IDLE || q == Q_WAIT || q == Q_PRE || q == Q_LOAD || q == Q_RUN);
	wire  [ 3:0] pc = q == Q_PRE ? c_n : 4'd0;
	wire  [ 3:0] pk = q_postl ? c_n : 4'd0;
	logic        q_eng;
	logic [ 4:0] q_word;
	logic [ 8:0] q_line;

	wire  [ 8:0] q_line_p1 = q_line + 9'd1;

	logic q_draw, q_reset, q_pend, q_pend_draw;
	logic       q_late;  // this line's BG was skipped (late): its OBJ jobs still run
	logic [8:0] q_pend_line;
	logic bg_busy, obj_busy;
	// the state word goes to the 2D engine the clock its RAM data arrives: the engine is idle
	// through Q_LOAD
	logic st_we, st_eng;
	logic [ 4:0] st_addr;
	logic [31:0] st_data;
	assign st_we   = ld_v;
	assign st_eng  = ld_eng;
	assign st_addr = ld_word;
	logic bg_start, obj_start, bg_eng, obj_eng, bg_slot, obj_slot;
	logic [7:0] bg_line, obj_line;
	logic [1:0] jobs_left;  // BG jobs to start (A, B)
	logic [1:0] ojobs_left;
	// ---- the affine reference points {x, i, y} (nds_disp_refs), stepped after each line. A CPU write
	// of BGxX/BGxY is merged into the current value, and u_pr's reload copy gets the same.
	assign
		ref_cwe = !rst && pr_io && (w == 5'h0A || w == 5'h0B || w == 5'h0E || w == 5'h0F) && (hw_lo || hw_hi);
	assign ref_cw = refw(ref_cq, io_wdata, io_be);
	// Q_POST step {x, i, y} (pk_b): the reload value at a frame's start, else += PB or PD.
	// Q_PRE step (pc - 1): internal entry {1, x, i, y} <- BGxRef through the same adder, adding 0.
	logic [3:0] ref_pa;
	assign ref_pwe = !rst && (q == Q_POST ? pk != 4'd0 && !pk_ph && eng_en(
		pk_b[2]
	) && layer_en[pk_b[2]][2+pk_b[1]] : sq_we && sq_ok);
	assign ref_pa = q == Q_POST ? {1'b0, pk_b} : {1'b1, 3'(pc - 4'd1)};
	assign ref_pw = q_reset && q == Q_POST ? pr_q :
		ref_sq + (pk_b[0] ? {{16{pr_q[31]}}, pr_q[31:16]} : {{16{pr_q[15]}}, pr_q[15:0]});
	// Q_POST writes every other clock and CPU writes are at least two apart, so one queue entry
	// in u_refs is enough

	nds_disp_refs u_refs (
		.clk,
		.rst,

		.c_a({e, w[2], w[0]}),
		.c_q(ref_cq),
		.c_we(ref_cwe),
		.c_wd(ref_cw),
		// the sequencer's reads: the Q_POST step, Q_LOAD's BGxRefInternal (words 7-10), the Q_PRE step
		.s_a(q == Q_POST ? {1'b0, pk_b} :
			 q == Q_LOAD ? {1'b1, q_eng, 2'(q_word + 5'd1)} : {1'b0, 3'(pc - 4'd1)}),
		.s_q(ref_sq),
		.p_we(ref_pwe),
		.p_a(ref_pa),
		.p_wd(ref_pw),
		.z_we(pr_cl != 6'd0),
		.z_a(pr_cl[3:0])
	);  // cleared with u_pr after reset

	// u_pr's read address: the state copy (Q_LOAD), Q_POST's {PD, PB}, else
	// word 8 (0: what Q_PRE's copy adds)
	always_comb begin
		// Q_POST step {x, i, y}: the reload word at a frame's start, else {PD, PB}
		if (q == Q_POST) pr_ra = q_reset ? {1'b0, pk[2], 2'b11, pk[1], pk[0]} : {1'b0, pk[2], 3'b011, pk[1]};
		else if (q != Q_LOAD) pr_ra = 6'd8;
		else if (ar_word(q_word) || wh_word(q_word)) pr_ra = {1'b1, ar_ra};
		else if (q_word == 5'd11 || q_word == 5'd12) pr_ra = {1'b0, q_eng, 3'b010, q_word == 5'd12};
		else pr_ra = {1'b0, q_eng, 2'b00, 2'(q_word - 5'd3)};  // (words 7-10: u_refs)
	end
	always_comb
		case (q_word)
			5'd1:         ar_ra = {q_eng, 4'd1};
			5'd2:         ar_ra = {q_eng, 4'd2};
			5'd15:        ar_ra = {q_eng, 4'd3};
			5'd18:        ar_ra = {q_eng, 4'd4};
			5'd19:        ar_ra = {q_eng, 4'd5};
			5'd13, 5'd14: ar_ra = {q_eng, 4'd6};
			default:      ar_ra = {q_eng, 4'd0};
		endcase
	// Q_PRE step {x, i, y}: BGxRefInternal <- BGxRef (u_refs: ref_pwe)
	always_comb begin
		logic [2:0] st;
		st    = 3'(pc - 4'd1);
		sq_we = q == Q_PRE && pc != 4'd0 && pc_m[st[2:1]];
	end

	// state words for engine x
	function automatic logic ar_word(input logic [4:0] a);
		return (a <= 5'd2 || a == 5'd15 || a == 5'd18 || a == 5'd19);
	endfunction
	function automatic logic wh_word(input logic [4:0] a);  // X bytes from u_ar word 6
		return (a == 5'd13 || a == 5'd14);
	endfunction
	function automatic logic [31:0] sword(input logic x, input logic [4:0] a);
		if (ar_word(a)) return 32'd0;  // from u_ar
		case (a)
			5'd0: return dispcnt[x];
			5'd1: return {bgcnt[x][1], bgcnt[x][0]};
			5'd2: return {bgcnt[x][3], bgcnt[x][2]};
			5'd3, 5'd4, 5'd5, 5'd6, 5'd11, 5'd12: return 32'd0;  // from u_pr
			5'd7, 5'd8, 5'd9, 5'd10: return 32'd0;  // from u_refs (into ld_d in Q_LOAD)
			5'd13: return {16'd0, 16'd0};
			5'd14: return {16'd0, 16'd0};
			5'd15: return {wincnt[x][3], wincnt[x][2], wincnt[x][1], wincnt[x][0]};
			5'd16:
			return {
				12'd0,
				objmos[x][0],
				bgmos[x][0],
				w1act[x],
				w0act[x],
				layer_en[x],
				obj_en[x],
				fblank[x],
				eng_en(x)
			};
			5'd17: return {8'd0, objmosline[x][7:0], 7'd0, bgmosline[x]};
			5'd18: return {3'd0, bldalpha[x], 2'd0, bldcnt[x]};
			5'd19: return {mbright[x], 11'd0, evy[x]};
			5'd20: return capcnt;
			default: return {27'd0, cap_enable, lcdc_ab};
		endcase
	endfunction
	assign st_data = ((ld_word >= 5'd3 && ld_word <= 5'd6) || ld_word == 5'd11 || ld_word == 5'd12 || ar_word(
		ld_word
	)) ? pr_q  // words 3-6, 11, 12 and u_ar's: u_pr

	: wh_word(
		ld_word
	) ? {16'd0, ld_word[0] ? {pr_q[7:0], pr_q[15:8]} : {pr_q[23:16], pr_q[31:24]}} : ld_d;

	// An immediate DMA can replace OAM just as the OBJ scan starts (Aliens: Infestation).
	// Leave room for a bank of 256 words at four clocks each. A later burst waits until
	// that engine is done, at most to the next line. A sequential burst keeps going.
	logic obj_run;
	always_ff @(posedge clk) begin
		obj_run <= obj_start || obj_busy;
		if (rst || t_line) oam_wait <= 2'd0;
		else if (hc == 13'(HBL - 256 * 4) && vc < 9'd191)
			for (int i = 0; i < 2; i++) oam_wait[i] <= eng_en(i[0]) && dc_bit(i[0], 12);
		else if (dstat[0][1] && obj_run && !obj_busy && !obj_start) oam_wait[obj_eng] <= 1'b0;
	end

	// ---------------------------------------------------------------- main
	always_ff @(posedge clk) begin
		irq_vblank <= 2'b00;
		irq_hblank <= 2'b00;
		irq_vcount <= 2'b00;
		dma_vblank <= 1'b0;
		dma_hblank <= 1'b0;
		dma_dstart <= 1'b0;
		dma_dstop  <= 1'b0;
		dma_mmstop <= 1'b0;
		line_start <= 1'b0;
		bg_start   <= 1'b0;
		obj_start  <= 1'b0;
		ld_v       <= 1'b0;
		if (rst) begin
			c_n        <= 4'd0;
			pk_ph      <= 1'b0;
			hc         <= 13'd0;
			vc         <= 9'd0;
			vw         <= 1'b0;
			pl         <= 9'd0;
			late       <= 1'b0;
			early      <= 1'b0;
			h_end      <= 13'(LINE - 1);
			dstat[0]   <= 16'd0;
			dstat[1]   <= 16'd0;
			capcnt     <= 32'd0;
			cap_enable <= 1'b0;
			q          <= Q_IDLE;
			q_pend     <= 1'b0;
			hb_pend    <= 1'b0;
			hb_seen    <= 1'b0;
			for (int x = 0; x < 2; x++) begin
				dispcnt[x]  <= 32'd0;
				bldcnt[x]   <= 14'd0;
				bldalpha[x] <= 13'd0;
				dsh[x]      <= 8'd0;
				bg6[x]      <= 2'd0;
				evy[x]      <= 5'd0;
				mbright[x]  <= 16'd0;
				for (int i = 0; i < 4; i++) begin
					bgcnt[x][i]  <= 16'd0;
					win0[x][i]   <= 8'd0;
					win1[x][i]   <= 8'd0;
					wincnt[x][i] <= 8'd0;
				end
				w0x[x] <= 1'b0;
				w1x[x] <= 1'b0;
				for (int i = 0; i < 2; i++) begin
					// (the reference points: u_refs clears them)
					bgmos[x][i]  <= 4'd0;
					objmos[x][i] <= 4'd0;
				end
				for (int i = 0; i < 2; i++) begin
					dlatch[x][i] <= 6'd0;
					bge[x][i]    <= 5'd0;
				end
				layer_en[x]    <= 5'd0;
				obj_en[x]      <= 1'b0;
				fblank[x]      <= 1'b0;
				w0act[x]       <= 2'd0;
				w1act[x]       <= 2'd0;
				bgmosc[x]      <= 4'd0;
				objmosy[x]     <= 4'd0;
				bgmoslatch[x]  <= 1'b1;
				objmoslatch[x] <= 1'b1;
				bgmosline[x]   <= 9'd0;
				objmosline[x]  <= 9'd0;
			end
		end else begin
			// ---- raster
			hc <= hc == h_end ? 13'd0 : hc + 13'd1;
			if (t_line) begin
				logic [8:0] nv;
				line_start <= 1'b1;
				nv = vw && vw_ok(vc) && vw_ok(vw_n) ? vw_n : (vc == 9'd262) ? 9'd0 : vc + 9'd1;
				vw <= 1'b0;
				if (nv == 9'd192) begin
					late  <= pl > 9'd191 || pl < 9'd60;
					early <= pl >= 9'd60 && pl < 9'd191;
				end
				if (nv == 9'd213) h_end <= late ? 13'(LINE - 1 - CATCH) : early ? 13'(LINE - 1 + CATCH) : 13'(LINE - 1);
				if (nv == 9'd243) h_end <= 13'(LINE - 1);
				dstat[0][1] <= 1'b0;
				dstat[1][1] <= 1'b0;
				// window vertical state, on the new line number
				for (int x = 0; x < 2; x++)
				if (eng_en(x)) begin
					if (nv[7:0] == win0[x][3]) w0act[x][0] <= 1'b0;
					else if (nv[7:0] == win0[x][2]) w0act[x][0] <= 1'b1;
					if (nv[7:0] == win1[x][3]) w1act[x][0] <= 1'b0;
					else if (nv[7:0] == win1[x][2]) w1act[x][0] <= 1'b1;
				end
				if (nv >= 9'd2 && nv < 9'd194) dma_dstart <= 1'b1;
				else if (nv == 9'd194) dma_dstop <= 1'b1;
				if (nv == 9'd0) begin

					if (capcnt[31]) cap_enable <= 1'b1;
				end else if (nv == 9'd192) begin
					for (int c = 0; c < 2; c++)
					if (!dstat[c][0]) begin
						dstat[c][0] <= 1'b1;
						if (dstat[c][3]) irq_vblank[c] <= 1'b1;
					end
					dma_vblank <= 1'b1;
					dma_mmstop <= mm_on;
					if (cap_enable) begin
						capcnt[31] <= 1'b0;
						cap_enable <= 1'b0;
					end
				end else if (nv == 9'd262) begin
					dstat[0][0] <= 1'b0;
					dstat[1][0] <= 1'b0;
				end
				vc <= nv;
				for (int c = 0; c < 2; c++) begin
					if (nv == vmatch[c]) begin
						if (!dstat[c][2]) begin
							dstat[c][2] <= 1'b1;
							if (dstat[c][5]) irq_vcount[c] <= 1'b1;
						end
					end else dstat[c][2] <= 1'b0;
				end
			end
			if (t_line && !(late && vc == 9'd242) || t_hbl && early && vc == 9'd242)
				pl <= pl == 9'd262 ? 9'd0 : pl + 9'd1;
			if (t_hbl) begin
				dstat[0][1] <= 1'b1;
				dstat[1][1] <= 1'b1;
				if (dstat[0][4]) irq_hblank[0] <= 1'b1;
				if (dstat[1][4]) irq_hblank[1] <= 1'b1;
				if (vc < 9'd192) dma_hblank <= 1'b1;
			end

			// ---- I/O writes
			if (wr) begin
				if (w == 5'h01) begin
					// DISPSTAT (bits 0-2, 6 read-only) and VCOUNT (applied at the next line)
					if (io_cpu || !e) begin
						logic        c;
						logic [15:0] ns;
						c  = io_cpu;
						ns = dstat[c];
						if (io_be[0]) ns[7:0] = {io_wdata[7], dstat[c][6], io_wdata[5:3], dstat[c][2:0]};
						if (io_be[1]) ns[15:8] = io_wdata[15:8];
						dstat[c] <= ns;
						if (io_be[2]) begin
							vw   <= 1'b1;
							vw_n <= {io_be[3] && io_wdata[24], io_wdata[23:16]};
						end
					end
				end else if (!io_cpu) begin
					// DISPCNT always; the rest only while the engine is powered
					if (w == 5'h00) begin

						if (io_be[0]) dsh[e][0] <= io_wdata[7];
						if (io_be[1]) dsh[e][7:1] <= io_wdata[14:8];
					end else if (w == 5'h19 && !e) begin
						if (io_be[0]) capcnt[7:0] <= io_wdata[7:0] & 8'h1F;
						if (io_be[1]) capcnt[15:8] <= io_wdata[15:8] & 8'h1F;
						if (io_be[2]) capcnt[23:16] <= io_wdata[23:16] & 8'h3F;
						if (io_be[3]) capcnt[31:24] <= io_wdata[31:24] & 8'hEF;
					end else if (w == 5'h1B) begin
						if (io_be[0] && !AR_RAM) mbright[e][7:0] <= {3'd0, io_wdata[4:0]};
						if (io_be[1] && !AR_RAM) mbright[e][15:8] <= {io_wdata[15:14], 6'd0};
					end else if (eng_en(e))
						case (w)
							5'h02: ;
							5'h03: begin

								if (io_be[0]) bg6[e][0] <= io_wdata[6];
								if (io_be[2]) bg6[e][1] <= io_wdata[22];
							end
							// 0x04-0x07, 0x08/0x09/0x0C/0x0D: u_pr
							// 0x0A/0x0B/0x0E/0x0F: the reference points (u_refs; reload copy: u_pr)
							5'h10: begin
								logic [31:0] m;  // the word as this write leaves it
								m = rb_q;
								for (int b = 0; b < 4; b++) if (io_be[b]) m[b*8+:8] = io_wdata[b*8+:8];
								w0x[e] <= m[15:8] > m[7:0];
								w1x[e] <= m[31:24] > m[23:16];
							end
							5'h11: begin
								if (io_be[0]) win0[e][3] <= io_wdata[7:0];
								if (io_be[1]) win0[e][2] <= io_wdata[15:8];
								if (io_be[2]) win1[e][3] <= io_wdata[23:16];
								if (io_be[3]) win1[e][2] <= io_wdata[31:24];
							end
							5'h12: ;
							5'h13: begin
								if (io_be[0]) begin
									bgmos[e][0] <= io_wdata[3:0];
									bgmos[e][1] <= io_wdata[7:4];
								end
								if (io_be[1]) begin
									objmos[e][0] <= io_wdata[11:8];
									objmos[e][1] <= io_wdata[15:12];
								end
							end
							5'h14: ;
							5'h15:
							if (io_be[0] && !AR_RAM) evy[e] <= io_wdata[4:0] > 5'd16 ? 5'd16 : io_wdata[4:0];
							default: ;
						endcase
				end
			end

			// ---- line sequencer
			if (!(q == Q_PRE || q_postl)) c_n <= 4'd0;  // (pc and pk are 0 outside their states)
			case (q)
				Q_IDLE:
				if (q_pend) begin
					q_pend  <= 1'b0;
					q_line  <= q_pend_line;
					q_reset <= q_pend_line == 9'd262;
					// draw only if the engine is free now; else just update
					q_draw  <= q_pend_draw;
					q_late  <= 1'b0;
					q       <= Q_WAIT;
				end
				Q_WAIT: begin
					if (!bg_busy && !obj_busy && !bg_start && !obj_start) q <= Q_PRE;
					else if (q_pend) begin
						q_draw <= 1'b0;
						q_late <= q_draw;
						q      <= Q_PRE;
					end
				end
				Q_PRE: begin
					// pre-draw updates for both engines; then (pc 1-8) the internal reference points take
					// BGxRef for the BGs chosen now (pc_m), a step waiting while the CPU writes u_pr
					if (c_n != 4'd0) begin
						if (!sq_we || sq_ok) c_n <= c_n + 4'd1;
						if (c_n == 4'd8 && (!sq_we || sq_ok)) begin
							c_n    <= 4'd0;
							q_eng  <= 1'b0;
							q_word <= 5'd0;
							// a late line skips its BG jobs (line n keeps its old pixels) but not the
							// OBJ jobs of line n+1, which would otherwise show no OBJs
							q      <= q_draw ? Q_LOAD : Q_POST;
							if (!q_draw) begin
								jobs_left  <= 2'd0;
								ojobs_left <= q_late && (q_line < 9'd191 || q_line == 9'd262) ? 2'd2 : 2'd0;
							end
						end
					end else begin
						c_n <= 4'd1;
						for (int x = 0; x < 2; x++) begin
							for (int i = 0; i < 2; i++)
							pc_m[{x[0], i[0]}] <= eng_en(x) && (!bgc6(x[0], i[0]) || bgmoslatch[x]);
						end
						for (int x = 0; x < 2; x++)
						if (eng_en(x)) begin
							logic [5:0] l1, l2;
							logic [14:7] dc;
							dc = dc_seq(x[0]);
							l2 = dlatch[x][1];
							l1 = dlatch[x][0];
							dlatch[x][1] <= l1;
							dlatch[x][0] <= dc[12:7];
							// a layer enable shows two lines after the HBlank it was written
							// before; a disable applies at once
							bge[x][1]    <= bge[x][0];

							bge[x][0]    <= dc[12:8];

							layer_en[x]  <= bge[x][1] & dc[12:8];
							obj_en[x]    <= l1[5] & dc[12];
							fblank[x]    <= l2[0] | dc[7];
							if (bgmoslatch[x]) bgmosline[x] <= q_line;
							if (dc[12]) begin
								if (q_reset || objmosy[x] == objmos[x][1]) begin
									objmosy[x]     <= 4'd0;
									objmoslatch[x] <= 1'b1;
									objmosline[x]  <= q_reset ? 9'd0 : q_line_p1;
								end else begin
									objmosy[x]     <= objmosy[x] + 4'd1;
									objmoslatch[x] <= 1'b0;
								end
							end else if (objmoslatch[x]) objmosline[x] <= q_reset ? 9'd0 : q_line_p1;
						end
					end
				end
				Q_LOAD: begin
					// u_pr answers next cycle: the word is written then (ld_*)
					ld_v    <= 1'b1;
					ld_eng  <= q_eng;
					ld_word <= q_word;
					// words 7-10, BGxRefInternal: u_refs, read now (as u_pr's word was)
					ld_d    <= (q_word >= 5'd7 && q_word <= 5'd10) ? ref_sq : sword(q_eng, q_word);
					if (q_word == 5'd21 || (q_word == 5'd19 && q_eng == 1'b0)) begin
						if (q_eng) q <= Q_POST;
						else begin
							q_eng  <= 1'b1;
							q_word <= 5'd0;
						end
					end else q_word <= q_word + 5'd1;
					jobs_left  <= (q_line < 9'd192) ? 2'd2 : 2'd0;
					ojobs_left <= (q_line < 9'd191 || q_line == 9'd262) ? 2'd2 : 2'd0;
				end
				Q_RUN: begin
					// BG of line n: A then B; OBJ of line n+1 (0 at line 262): A then B
					if (!bg_busy && !bg_start && jobs_left != 2'd0) begin
						bg_start  <= 1'b1;
						bg_eng    <= jobs_left == 2'd1;
						bg_line   <= q_line[7:0];
						bg_slot   <= q_line[0];
						jobs_left <= jobs_left - 2'd1;
					end
					// (late: line n-1's BG composite reads and clears the OBJ slot
					// line n+1 writes, so its OBJ jobs wait for that BG to finish)
					if (!obj_busy && !obj_start && ojobs_left != 2'd0 &&
						!(q_late && (bg_busy || bg_start))) begin
						logic [7:0] ol;
						ol = q_line == 9'd262 ? 8'd0 : q_line_p1[7:0];
						obj_start  <= 1'b1;
						obj_eng    <= ojobs_left == 2'd1;
						obj_line   <= ol;
						obj_slot   <= ol[0];
						ojobs_left <= ojobs_left - 2'd1;
					end
					if (jobs_left == 2'd0 && ojobs_left == 2'd0) q <= Q_IDLE;
				end
				default: begin  // Q_POST: post-draw updates, window carry
					// the reference points, one coordinate per cycle {x, i, y}
					// as u_pr gives the word read the cycle before: the
					// reload copy at a frame's start, else {PD, PB}

					// each step takes two clocks: the write on the first (pk_ph 0),
					// the advance on the second
					pk_ph <= !pk_ph;
					if (pk_ph) begin
						pk_b <= c_n[2:0];
						c_n  <= c_n + 4'd1;

						if (c_n == 4'd8) begin
							c_n <= 4'd0;
							q   <= Q_RUN;
						end

					end
					if (c_n == 4'd0 && pk_ph)
						for (int x = 0; x < 2; x++)
						if (eng_en(x)) begin

							if (q_reset || bgmosc[x] == 4'd0) begin

								bgmosc[x]     <= bgmos[x][1];
								bgmoslatch[x] <= 1'b1;
							end else begin
								bgmosc[x]     <= bgmosc[x] - 4'd1;
								bgmoslatch[x] <= 1'b0;
							end
							// the horizontal window state the drawn line leaves behind
							if (q_draw && q_line < 9'd192 && !fblank[x]) begin
								if (dc_bit(x[0], 13)) w0act[x][1] <= w0x[x];
								if (dc_bit(x[0], 14)) w1act[x][1] <= w1x[x];
							end
						end
				end
			endcase

			// how long an HBlank DMA waits
			begin
				hb_run <= q == Q_RUN;

				if (q == Q_RUN && !(hb_run || q_late))
					hb_seen <= 1'b1;  // (a line skipped as late: its own start went at the HBlank)

				if (t_hbl || (hb_seen && q != Q_RUN && !bg_busy && !bg_start)) hb_pend <= 1'b0;

				if (t_hbl && vc < 9'd192) begin
					hb_pend <= 1'b1;
					hb_seen <= 1'b0;
				end
			end
			// queue this HBlank's register work (after the sequencer, so a
			// new HBlank wins over the one Q_IDLE takes this cycle)
			if (t_hbl) begin

				q_pend      <= 1'b1;
				q_pend_line <= vc;
				q_pend_draw <= vc < 9'd192 || vc == 9'd262;
			end
		end
	end
	assign vcount = vc;

	// ---------------------------------------------------------------- 2D engine
	logic out_valid, out_eng;
	logic [ 7:0] out_x;
	logic [17:0] out_rgb;
	logic [ 7:0] mm_raddr;
	logic [15:0] mm_rdata;

	// the 2D engine keeps its VRAM block caches until VRAM or VRAMCNT is written (a 4-bit tile
	// block serves eight lines)
	gpu2d u_gpu2d (
		.clk,
		.rst,
		.w_v,
		.w_arm7,
		.w_view,
		.w_vbl,
		.w_chg,
		.vw_blk,
		.st_we,
		.st_eng,
		.st_addr,
		.st_data,
		.pal_we,
		.pal_waddr     (po_waddr),
		.pal_wdata     (po_wdata),
		.pal_be        (po_be),
		.pal_cq,
		.oam_cre,
		.oam_cra       (po_waddr),
		.oam_cgnt,
		.oam_cq,
		.oam_we,
		.oam_waddr     (po_waddr),
		.oam_wdata     (po_wdata),
		.oam_be        (po_be),
		.bg_start,
		.bg_eng,
		.bg_line,
		.bg_slot,
		.bg_busy,
		.bg_done       (),
		.obj_start,
		.obj_eng,
		.obj_line,
		.obj_slot,
		.obj_busy,
		.vr_req,
		.vr_blk,
		.vr_word,
		.vr_ack,
		.vr_rvalid,
		.vr_rdata,
		.cap_we,
		.cap_addr,
		.cap_data,
		.cap_ready,
		.l3d_raddr,
		.l3d_rdata,
		.mm_raddr,
		.mm_rdata,
		.eng_dark,
		.out_valid,
		.out_eng,
		.out_x,
		.out_rgb,
		.stat_bg_stall (),
		.stat_obj_stall()
	);

	// the line being drawn, for the pixel stream
	logic [7:0] draw_line;
	always_ff @(posedge clk) if (bg_start) draw_line <= bg_line;
	assign l3d_go = bg_start && !bg_eng;
	always_ff @(posedge clk) if (l3d_go) l3d_line <= bg_line;
	assign px_valid = out_valid;
	assign px_eng   = out_eng;
	assign px_line  = draw_line;
	assign px_x     = out_x;
	assign px_rgb   = out_rgb;


	// ---------------------------------------------------------------- main memory display
	// Line n's 128 words come through DISP_MMEM_FIFO during line n, and the engine draws them after its
	// HBlank, when line n+1's may already come: so two lines, by parity.
	//   request k (4 words, 8 pixels) is due at clock 64 + 96k and stays up until its words are here,
	//   so a DMA that was held up catches up; pixels whose words come too late show older ones
	// A DMA that sends nothing in line 0 was started too late: it waits for the next frame, and line 192
	// does not stop it.
	logic        [7:0] mm_n;  // the next word's place: line's parity, word
	logic        [5:0] mm_due;  // requests due in this line so far
	logic signed [7:0] mm_owe;  // requests due and not answered
	logic        [6:0] mm_t;  // clocks to the next one
	wire               mm_wr = wr && !io_cpu && !e && w == 5'h1A;
	wire               mm_next = mm_t == 7'd0 && !mm_due[5];
	always_ff @(posedge clk) begin
		if (mm_wr && io_be[3]) mm_n <= mm_n + 8'd1;
		mm_t   <= mm_t == 7'd0 ? 7'd95 : mm_t - 7'd1;
		mm_due <= mm_due + 6'(mm_next);
		mm_owe <= mm_owe + 8'(mm_next) - 8'(mm_wr && io_be[3] && mm_n[1:0] == 2'd3);
		dma_mm <= mm_on && mm_owe > 0;
		if (line_start) begin
			mm_due <= 6'd0;
			mm_t   <= 7'd63;
			mm_on  <= vc == 9'd0 || (mm_on && vc != 9'd192 && !(vc == 9'd1 && mm_n == 8'd0));
			if (vc == 9'd0) begin
				mm_n   <= 8'd0;
				mm_owe <= 8'd0;
			end
		end
		if (rst) begin
			mm_on  <= 1'b0;
			dma_mm <= 1'b0;
		end
	end
	genvar i;
	generate
		for (i = 0; i < 2; i = i + 1) begin : g_mm
			logic [15:0] q;
			gpu3d_lram #(
				.W (16),
				.AW(8)
			) u_line (
				.clk,
				.we   (mm_wr && io_be[2*i]),
				.waddr(mm_n),
				.wdata(io_wdata[16*i+:16]),
				.raddr({draw_line[0], mm_raddr[7:1]}),
				.rdata(q)
			);
		end
	endgenerate
	assign mm_rdata = mm_raddr[0] ? g_mm[1].q : g_mm[0].q;

	// the BG job's clocks so far, held once they reach HURRY_AT (with 1, a single flip-flop)
	localparam int HZW = 1;
	logic [HZW-1:0] hz_n;
	// a second copy of hurry2d: hurry2d also crosses to clk_mem, and this one is placed at the
	// arbiter (timing)
	(* preserve, dont_merge *)logic           hz_a;
	assign hurry2d_a = hz_a;
	always_ff @(posedge clk) begin
		if (rst || !bg_busy) hz_n <= '0;
		else if (hz_n != HZW'(HURRY_AT)) hz_n <= hz_n + 1'b1;

		hurry2d <= !rst && bg_busy && hz_n == HZW'(HURRY_AT);

		hz_a    <= !rst && bg_busy && hz_n == HZW'(HURRY_AT);

	end

endmodule

// u_pr and u_rb: 32-bit words with byte-lane writes in M10K
module nds_disp_ram #(
	parameter int AW = 6
) (
	input  logic          clk,
	input  logic [   3:0] we,
	input  logic [AW-1:0] wa,
	input  logic [  31:0] wd,
	input  logic [AW-1:0] ra,
	output logic [  31:0] q
);
	(* ramstyle = "M10K" *) logic [3:0][7:0] mem[0:(1<<AW)-1];
	always_ff @(posedge clk) begin
		if (we[0]) mem[wa][0] <= wd[7:0];
		if (we[1]) mem[wa][1] <= wd[15:8];
		if (we[2]) mem[wa][2] <= wd[23:16];
		if (we[3]) mem[wa][3] <= wd[31:24];
		q <= mem[ra];
	end
endmodule
