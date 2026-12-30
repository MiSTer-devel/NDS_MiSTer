
// The finish unit: turns the vertices into screen coordinates and depth, finds a polygon's bounds and sort
// key, and writes its record. Its own vertex store is two M10K, its arithmetic one DSP block and three
// divider rows.
//
// The store takes the vertex words from the register file's second write port (the front's, and the
// microcode's repeated there). Its other port serves
//   - the finisher: per vertex W, X, Y, Z -> FX, FY, z and flags, back into the store, one every 11 clocks;
//   - phase 0: one list entry a clock into the bounds and the key;
//   - phase 1: a record's four words a vertex, straight from the store to the polygon queue.
// A group's lines, {bank, group, line}: 0 X, 1 Y, 2 Z, 3 W and blue, 4 S and red, 5 T and green, 7 results.
// Groups 0-7 change bank with every vertex, so that phase 1 in the background keeps the vertex it reads while
// the next one is written; for clip groups (8-31) the bank is the list's half. hold keeps the writers off the
// vertex after next.
//
// For 0 <= W < 2^24 and |X|, |Y|, |Z| <= W, one product and one division a coordinate give the DS's results:
//   FX = ((X + W) * vp4 / 2W + vp0) & 1FF,  FY = ((W - Y) * vp5 / 2W + vp3) & FF
//   z = (Z + W) * 7FFFh / 2W
// with the operands of FX and FY halved for W > FFFFh. X and Y take 9 quotient bits, three a clock; z 15.
// A clip group brings X + W, Y + W and Z + W in place of X, Y and Z, and W's half in bit 29 of W.
// The viewport words are vp0, vp3 + vp5, vp4 and -vp5.
//
// It also divides for the clip unit (dv_*).
//
// gpu3d_gxf_ram: true dual port 512 x 20, a write enable per 10-bit half.
module gpu3d_gxf_ram (
	input  logic        clk,
	input  logic [ 8:0] a_adr,
	b_adr,
	input  logic [ 1:0] a_we,
	b_we,
	input  logic [19:0] a_d,
	b_d,
	output logic [19:0] b_q
);
`ifdef ALTERA_RESERVED_QIS
	altsyncram #(
		.operation_mode                    ("BIDIR_DUAL_PORT"),
		.ram_block_type                    ("M10K"),
		.intended_device_family            ("Cyclone V"),
		.width_a                           (20),
		.widthad_a                         (9),
		.numwords_a                        (512),
		.width_b                           (20),
		.widthad_b                         (9),
		.numwords_b                        (512),
		.outdata_reg_a                     ("UNREGISTERED"),
		.outdata_reg_b                     ("UNREGISTERED"),
		.address_reg_b                     ("CLOCK0"),
		.indata_reg_b                      ("CLOCK0"),
		.wrcontrol_wraddress_reg_b         ("CLOCK0"),
		.byteena_reg_b                     ("CLOCK0"),
		.width_byteena_a                   (2),
		.width_byteena_b                   (2),
		.byte_size                         (10),
		.read_during_write_mode_port_a     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_port_b     ("NEW_DATA_NO_NBE_READ"),
		.read_during_write_mode_mixed_ports("DONT_CARE"),
		.power_up_uninitialized            ("FALSE"),
		.lpm_type                          ("altsyncram")
	) u_ram (
		.clock0   (clk),
		.address_a(a_adr),
		.data_a   (a_d),
		.byteena_a(a_we),
		.wren_a   (|a_we),
		.q_a      (),
		.address_b(b_adr),
		.data_b   (b_d),
		.byteena_b(b_we),
		.wren_b   (|b_we),
		.q_b      (b_q)
	);
`else
	logic [19:0] mem[0:511];
	initial for (int i = 0; i < 512; i++) mem[i] = 20'h5A5A5;
	always_ff @(posedge clk) begin
		for (int l = 0; l < 2; l++) begin
			if (a_we[l]) mem[a_adr][10*l+:10] <= a_d[10*l+:10];
			if (b_we[l]) mem[b_adr][10*l+:10] <= b_d[10*l+:10];
		end
		b_q <= b_we != 2'b00 ? 20'hA5A5A : mem[b_adr];
	end
`endif
endmodule

// (ay + az) * ax in one 27 x 27 DSP block with input registers (loaded while en_i); p is not registered.
module gpu3d_gxf_mul (
	input  logic  clk,
	en_i,
	input  logic signed [16:0] ax,
	input  logic signed [25:0] ay,
	input  logic signed [24:0] az,
	output logic        [40:0] p
);
`ifdef ALTERA_RESERVED_QIS
	wire [53:0] r;
	cyclonev_mac #(
		.operation_mode     ("m27x27"),
		.ax_width           (17),
		.ay_scan_in_width   (26),
		.az_width           (25),
		.result_a_width     (54),
		.operand_source_may ("preadder"),
		.preadder_subtract_a("false"),
		.signed_max         ("true"),
		.signed_may         ("true"),
		.ax_clock           ("0"),
		.ay_scan_in_clock   ("0"),
		.az_clock           ("0"),
		.output_clock       ("none")
	) u_mul (
		.clk    ({2'b00, clk}),
		.ena    ({2'b11, en_i}),
		.aclr   (2'b00),
		.ax     (ax),
		.ay     (ay),
		.az     (az),
		.resulta(r)
	);
	assign p = r[40:0];
`else
	logic signed [16:0] x_r;
	logic signed [25:0] y_r;
	logic signed [24:0] z_r;
	wire signed  [41:0] sm = 42'(y_r) + 42'(z_r), xm = 42'(x_r);
	assign p = 41'(sm * xm);
	always_ff @(posedge clk)
		if (en_i) begin
			x_r <= ax;
			y_r <= ay;
			z_r <= az;
		end
`endif
endmodule

module gpu3d_gxfin #(
	parameter logic [10:0] A_LA     = 11'd369,
	parameter logic [10:0] A_LN     = 11'd230,
	parameter logic [10:0] A_CS     = 11'd237,
	parameter logic [10:0] A_FATTR  = 11'd221,
	parameter logic [10:0] A_VP     = 11'd359,
	parameter logic [10:0] A_TEXPAL = 11'd214,
	parameter logic [10:0] A_FACING = 11'd234,
	parameter logic [10:0] A_CATTR  = 11'd211,
	parameter logic [10:0] A_TEXP   = 11'd212,
	parameter logic [10:0] A_TRT    = 11'd226,
	parameter logic [10:0] A_KEY    = 11'd96,
	parameter logic [10:0] A_VNIP   = 11'd216,
	parameter bit          FACI     = 1'b1
) (
	input  logic        clk,
	input  logic        rst,
	input  logic [14:0] zdl,  // DISP_1DOT_DEPTH: a vertex is beyond it with W[23:9] > zdl
	input  logic        zdw,  // it is written this clock

	// The register file's first write port (lists, viewport, attributes).
	input  logic        we,
	input  logic [10:0] wa,
	input  logic [31:0] wd,
	input  logic        we_u,  // the microcode's own write and address
	input  logic [10:0] wa_u,
	input  logic        f_u2,  // the front writes on the second port
	input  logic        we_m,  // the microcode writes; if the front does not, its word is on the second port
	input  logic [10:0] wa2,
	input  logic [31:0] wd2,
	input  logic        ev,    // the second port's word is its vertex's last
	input  logic        disp,  // the microcode is at a DISP: no job runs
	output logic        hold,  // keep the front's vertex words and the microcode's stops back

	// The microcode's jc FRUN: run = phase 0 or 1 by xarg; kill drops the job.
	input  logic        run,
	input  logic        xarg,
	input  logic        kill,
	input  logic        can,
	input  logic        fac_i,  // the job's facing from the cull unit, taken as phase 1 starts
	output logic        cond,   // the phase is not done
	output logic        bgb,    // phase 1 runs in the background
	output logic        hcap,   // a header's first word: the polygon index is taken
	output logic        rd,     // register-file reads and writes; kreq: the key waits for the write port
	output logic [10:0] ra,
	input  logic [31:0] qa,
	output logic        cw,
	output logic        kreq,
	output logic [10:0] cwa,
	output logic [31:0] cwd,
	input  logic        wfree,

	// The record's words and pushes to the polygon queue.
	input  logic        po_valid,
	input  logic        po_ready,
	output logic        ow,
	output logic        opush,
	output logic        optype,
	output logic [ 1:0] owk,
	output logic [31:0] owd,

	// Copies of the list words.
	output logic [19:0] l_la,
	output logic [ 3:0] l_ln,
	output logic [ 1:0] l_cs,
	output logic        vdot,  // every vertex on one dot and beyond DISP_1DOT_DEPTH

	// dv_q = floor(n * 2^24 / d), n <= d, d > 0. dv_req reserves the divider rows; dv_busy falls once they are
	// free. Then dv_x is d with dv_gd, and n with dv_go, which starts; dv_busy falls when dv_q is ready. dv_take
	// releases the rows.
	input  logic        dv_req,
	input  logic        dv_take,
	input  logic        dv_gd,
	input  logic        dv_go,
	input  logic [31:0] dv_x,
	output logic        dv_busy,
	output logic [24:0] dv_q
);

	// copies of register-file words
	logic [4:0] la [4];
	logic [3:0] ln;
	logic [1:0] cs;
	logic wbuf, facing, trt, tra;
	logic [12:0] texpal;
	logic [7:0] vp0, cy;
	logic [8:0] vp4, m5;

	// A marked list word (bit 12, the reused pair's copies) is skipped: the list keeps the pair's own groups.
	wire        la_w = we && wa[10:4] == A_LA[10:4] && !wd[12];

	wire        st_we = we_u;

	wire [10:0] st_wa = wa_u;

	wire        cs_w = st_we && st_wa == A_CS;
	wire        go1;
	always_ff @(posedge clk) begin
		if (cs_w) cs <= wd[1:0];
		if (la_w) for (int k = 0; k < 4; k++) if (wa[3:0] == 4'(k + 1)) la[k] <= wd[8:4];
		if (we) begin
			if (wa == A_LN) ln <= wd[3:0];
			if (wa == A_FACING && !FACI) facing <= wd[0];
			if (wa == A_TRT) trt <= wd[0];

			if (wa == A_CATTR) tra <= wd[20:16] != 5'd0 && wd[20:16] != 5'h1F;

			if (wa == A_TEXPAL) texpal <= wd[12:0];
		end
		if (go1) facing <= fac_i;
		if (st_we) begin
			if (st_wa == A_FATTR) wbuf <= wd[1];
			if (st_wa == A_VP) vp0 <= wd[7:0];
			if (st_wa == A_VP + 11'd1) cy <= wd[7:0];
			if (st_wa == A_VP + 11'd2) vp4 <= wd[8:0];
			if (st_wa == A_VP + 11'd3) m5 <= wd[8:0];
		end
	end
	assign l_la = {la[3], la[2], la[1], la[0]};
	assign l_ln = ln;
	assign l_cs = cs;

	logic lh;  // the list half the microcode writes
	logic [7:0] cur;  // bank holding a slot group's last finished vertex
	logic job;
	wire a_col = wa2[2] && !wa2[3];
	wire a_pool = wa2[8:7] != 2'd0;

	// In a slot group the microcode's words count as a vertex's only outside a job. A clip group's sums X + W and
	// Z + W come as words C and E.
	wire a_sum = wa2[3] && wa2[2];
	wire a_we = wa2[10:9] == 2'b01 &&
		(a_sum ? a_pool && !wa2[0] : wa2[3] ? !wa2[1] : wa2[2:0] != 3'd7) && (f_u2 || we_m && (a_pool || !job));

	wire a_bank = a_pool ? lh : !cur[wa2[6:4]];

	wire [8:0] a_adr = {
		a_bank, wa2[8:4], wa2[3] ^ wa2[2] && !(wa2[2] && wa2[1]), wa2[1], wa2[0] || !wa2[3] && wa2[2] && wa2[1]
	};
	logic [8:0] b_adr;
	logic [1:0] b_wl, b_wh;
	logic [19:0] b_dl, b_dh, ql, qh;
	gpu3d_gxf_ram u_lo (
		.clk,
		.a_adr,
		.a_we({2{a_we && !a_col}}),
		.a_d (wd2[19:0]),
		.b_adr,
		.b_we(b_wl),
		.b_d (b_dl),
		.b_q (ql)
	);
	gpu3d_gxf_ram u_hi (
		.clk,
		.a_adr,
		.a_we({a_we && a_col, a_we && !a_col}),
		.a_d ({wd2[11:9], wd2[16:12], wd2[8], 1'b0, wd2[29:20]}),  // a colour, its fraction around it
		.b_adr,
		.b_we(b_wh),
		.b_d (b_dh),
		.b_q (qh)
	);

	// The list: ten {bank, group} entries in each half, written as the microcode writes them.
	logic p1_w;
	logic [3:0] bi, rc;
	wire [5:0] lq;

	wire [4:0] l_ra = p1_w ? {!lh, rc} : {lh, bi};

	gpu3d_lram #(
		.W (6),
		.AW(5)
	) u_list (
		.clk,
		.we   (la_w),
		.waddr({lh, wa[3:0]}),
		.wdata({wd[8:7] != 2'd0 ? lh : cur[wd[6:4]], wd[8:4]}),
		.raddr(l_ra),
		.rdata(lq)
	);

	// The finisher's queue: vertices as they are completed; with it empty, the entry phase 0 waits for.
	logic n0_v, n1_v;
	logic [ 5:0] n0;
	logic [ 3:0] n1;
	logic        odr;
	logic [15:1] t;
	logic        fb;
	logic        d_own;

	// The next vertex needs the rows from its clock 4 on, and the store at 0, 1 and 3.
	wire         t0 = n0_v && !fb && !d_own && (wbuf ? !(|t[15:12]) : !t[12] && !t[14] && !t[15]);

	wire         n0f = !n0_v || t[4];
	always_ff @(posedge clk) begin
		if (n0f) n0 <= n1_v ? {n1[3], 2'd0, n1[2:0]} : ev ? {!cur[wa2[6:4]], 2'd0, wa2[6:4]} : lq;
		if (ev) n1 <= {!cur[wa2[6:4]], wa2[6:4]};
		if (rst) begin
			n0_v <= 1'b0;
			n1_v <= 1'b0;
			t    <= '0;
			fb   <= 1'b0;
			cur  <= '0;
		end else begin
			if (n0f) n0_v <= n1_v || ev || odr;
			n1_v <= n0f ? n1_v && ev : n1_v || ev;
			t    <= {t[14:1], t0};
			fb   <= t0 || fb && !t[10];
			if (ev) cur[wa2[6:4]] <= !cur[wa2[6:4]];
		end
	end

	// A vertex finished before the last write of the viewport, the W-buffer bit or DISP_1DOT_DEPTH is stale:
	// list entries are made anew until eight jobs have passed. A strip's reused pair keeps its FX and FY
	// across a viewport write, so it is remade only for the other two.
	logic [3:0] st;
	wire        stale = !st[3];
	logic       rv;
	wire        vpw = st_we && st_wa[10:4] == A_VP[10:4] && st_wa[3:2] != 2'd0;
	always_ff @(posedge clk) rv <= vpw || rv && stale;
	always_ff @(posedge clk)

		if (rst || zdw || vpw || st_we && st_wa == A_FATTR) st <= 4'd0;

		else if (stale && cs_w) st <= st + 4'd1;

	// The finisher, by clock:
	//    0 W's address      4 X 1, Y into the DSP   8 Y 2                  12 Z 3
	//    1 X's              5 X 2                   9 Y 3, W > zdl         13 Z 4; W-buffer z written
	//    2 X into the DSP   6 X 3, Z's address     10 Z 1, FY written      14 Z 5
	//    3 X * vp4, Y's     7 Y 1, Z into it, FX   11 Z 2                  15 z written
	// W is kept twice: d1 for the DSP, d, with its half below, for the divider rows and results.
	logic [5:0] fg;
	logic       fa;
	localparam int RW = 33, QW = 25;
	logic [  23:0] d1;
	logic [RW-2:0] d;
	logic pc, h1;  // a clip group; its W's half
	wire  [  24:0] c = {qh[4:0], ql};
	wire           big1 = d1[23:16] != 8'd0;
	logic big, wz;
	wire         gb = big1 && !t[7];
	wire         dx = pc ? t[4] && !h1 : d1[0] ^ t[4];
	logic [40:0] p;
	wire         l_y = c[0] && (dx || !gb), l_z = gb ? c[0] && dx : d1[0] && !pc;
	// a clip group has its sums; only Y + W of a large, odd W still loses 1 of the halved ones
	wire         l_m = pc && t[4] && gb && d1[0];

	// the factors of X and Y stand 6 bits higher, so that all three quotients start at the same bit
	wire  [16:0] mx = t[2] ? {2'b00, vp4, 6'd0} : t[4] ? {m5[8], m5, 7'd0} : 17'h07FFF;

	gpu3d_gxf_mul u_mul (
		.clk,
		.en_i(t[2] || t[4] || t[7]),
		.ax  (mx),
		.ay  ({c[24] && !pc, c[24:1], l_y}),
		.az  ({l_m, pc ? {23{l_m}} : d1[23:1], l_z}),
		.p
	);

	// Three non-restoring divider rows a clock: X nine steps, Y eight, Z fifteen. pr holds the top of the
	// product for the first step, and is 0 otherwise; sr feeds the bits below, one a step.
	logic zph;
	logic [RW-1:0] r;
	logic [QW-1:0] q;
	logic dvb;
	logic [40:14] pr;
	logic [14:0] sr;
	wire pl = t[3] || t[6] || t[9];
	wire [RW-1:0] dd = {1'b0, d[RW-2:2], d[1:0] & {2{zph || !big}}};
	wire [RW-1:0] a1 = {r[RW-2:0], sr[14]} | RW'(signed'(pr));
	wire g0 = pr[40] || r[RW-1];
	wire [RW:0] r1 = {a1, 1'b1} + {dd ^ {RW{!g0}}, !g0};
	wire g1 = r1[RW];
	wire [RW:0] r2 = {r1[RW-1:1], sr[13], 1'b1} + {dd ^ {RW{!g1}}, !g1};
	wire g2 = r2[RW];
	wire [RW:0] r3 = {r2[RW-1:1], sr[12], 1'b1} + {dd ^ {RW{!g2}}, !g2};
	wire g3 = r3[RW];

	// The result adder: FX = q + vp0, FY = q / 2 + (vp3 + vp5), z = q or the W-buffer's, FX = FY = 0 for W = 0;
	// also W > zdl.
	logic [3:0] hf;
	wire o_n = wz && (t[7] || t[10]);
	wire o_c = t[9] || t[13] || o_n;
	logic [14:0] oc, oa, ob;
	logic        gt;
	logic [14:0] sum;
	always_comb begin
		oc = {15{t[9]}} & ~zdl;
		if (t[7] && !wz) oc[7:0] = vp0;
		if (t[10] && !wz) oc[8:1] = cy;
		oa        = o_c ? oc : q[14:0];
		ob        = o_c ? d[24:10] : oc;
		{gt, sum} = {1'b0, oa} + {1'b0, ob};
	end

	logic      w15;  // bit 15 of W
	wire [5:1] nb = {d[24:21] != 0, d[20:17] != 0, d[16:13] != 0, d[12:9] != 0, d[8:5] != 0};
	logic      wz1;  // W is 0, but for a half
	wire       dvg;
	always_ff @(posedge clk) begin
		if (t[4]) fg <= n0;
		fa <= !rst && (t[4] || fa && !t[10]);
		if (t[1]) begin
			d1 <= {qh[3:0], ql};
			pc <= n0[4:3] != 2'd0;
			h1 <= qh[9] && n0[4:3] != 2'd0;
		end

		if (t[3] || dv_gd) begin
			d   <= dv_gd ? dv_x : {7'd0, d1, h1};
			big <= big1 && !dv_gd;
			wz1 <= d1 == 24'd0;
			wz  <= d1 == 24'd0 && !h1 && !dv_gd;
		end
		zph <= t[9] || zph && !t[14];
		r   <= pl ? '0 : dvg ? RW'(dv_x[31:3]) : r3[RW:1];

		pr  <= pl ? {p[40], p[39] && !t[3], p[38:14]} : '0;

		sr  <= pl ? {1'b0, p[13:0]} : {sr[11:0], 3'd0} | {{3{dvg}} & dv_x[2:0], 12'd0};

		// for W = 0: FX and FY 0, z 3FFFh
		if (dvg || dvb || t[4] || fa || zph)
			q <= dvg ? QW'(1) : {q[QW-4:0], wz ? zph && !t[10] : !g1, wz ? zph : !g2, wz ? zph : !g3};
		if (t[9]) {hf, w15} <= {nb[3], nb[2], wz1, gt, d[16]};
	end

	// The clip unit's division, 27 steps on the same rows.
	assign dvg = dv_go;

	logic dst, rbz;
	wire take = dst && dv_take;
	assign dv_busy = dst ? dvb : rbz || !d_own;
	assign dv_q    = q;
	always_ff @(posedge clk) begin

		rbz   <= t0 || |t[13:1];

		d_own <= !rst && (dv_go || dv_req || (dst ? !take : d_own));
		dst   <= !rst && (dv_go || dst && !take);
		dvb   <= !rst && (dv_go || dvb && !q[24]);
	end

	// Store port B
	wire f_w = t[7] || t[10] || t[13] && wbuf || t[15] && !wbuf;
	wire f_b = t0 || t[1] || t[3] || t[6] || f_w;
	logic b_is, p_is;
	logic [1:0] rs;
	wire  [2:0] f_l = t0 ? 3'd3 : t[1] ? 3'd0 : t[3] ? 3'd1 : t[6] ? 3'd2 : 3'd7;
	wire  [2:0] p_l = {rs != 2'd0, !rs[1], rs != 2'd2};
	assign b_adr = {t0 || t[1] || t[3] ? n0 : f_b ? fg : lq, f_b ? f_l : p1_w ? p_l : 3'd7};
	assign b_wl  = {t[10], t[7]};

	assign b_wh  = {2{t[10] || t[13] && wbuf || t[15] && !wbuf}};

	assign b_dl  = {nb[5:4], sum[8:1], nb[1], sum[8:0]};
	assign b_dh  = {hf[3:2], sum, hf[1:0], w15};

	// Phase 0: bounds and sort key.
	logic p0, p1, fin, pend, bon, odp, kw;
	logic bqv, bqf, bql;
	logic [3:0] bqi, it, ib;
	logic [7:0] ytop, ybot;
	logic [8:0] xbot;
	logic [5:1] nz;
	logic nzb;  // a W has bit 15
	logic deg, zdr;
	logic ph;
	wire  ofree = !(po_valid && !po_ready);

	wire  go0 = (run && !xarg && can || pend && (can || FACI)) && !p0 && !fin && !kill;

	assign go1 = run && xarg && !p0 && !p1 && !fin && can && ofree;

	wire l_pool = lq[4:3] != 2'd0;
	wire newe = !cs[1] || bi[3] || bi[2] || bi[1] && bi[0];

	wire odn = (newe || !rv) && (l_pool || stale) && !odp;

	wire pnd = n0_v && n0[2:0] == lq[2:0] || n1_v && n1[2:0] == lq[2:0] || fa && fg[2:0] == lq[2:0];
	wire bq = p0 && bon && !p1_w;
	assign odr  = bq && odn && !n0_v && !n1_v && !ev && (l_pool || !p1);

	assign b_is = bq && !odn && !pnd && !f_b;

	wire [ 7:0] qy = ql[17:10];
	wire [ 8:0] qx = ql[8:0];
	wire        y_lt = qy < ytop;
	wire [17:0] m_d = {1'b0, qy, qx} + {1'b0, ~{ybot, xbot}};
	always_ff @(posedge clk) begin
		pend <= !rst && !kill && !go0 && (pend || run && !xarg && !p0 && !fin);
		if (go0) begin
			bi  <= 4'd1;
			bon <= 1'b1;
			odp <= 1'b0;
		end else if (odr) odp <= 1'b1;
		else if (b_is) begin
			bi  <= bi + 4'd1;
			odp <= 1'b0;
			if (bi == ln) bon <= 1'b0;
		end
		bqv <= !rst && !kill && b_is;
		bqf <= bi == 4'd1;
		bql <= bi == ln;
		bqi <= bi - 4'd1;
		if (go0) begin
			ytop <= 8'd192;
			it   <= 4'd0;
			ybot <= 8'd0;
			xbot <= 9'd0;
			ib   <= 4'd0;
			nz   <= '0;
			nzb  <= 1'b0;
			deg  <= 1'b0;
		end else if (bqv) begin
			if (y_lt) begin
				ytop <= qy;
				it   <= bqi;
			end
			if (m_d[17]) begin
				ybot <= qy;
				xbot <= qx;
				ib   <= bqi;
			end
			nz  <= nz | {ql[19:18], qh[19:18], ql[9]};
			nzb <= nzb || qh[0];
			deg <= deg || qh[2];
			zdr <= (bqf || zdr && (&m_d[16:0])) && qh[1];
		end
		kw <= !rst && !kill && (bqv && bql || kw && !wfree);
		if (go0) p0 <= 1'b1;
		else if (cw) p0 <= 1'b0;
		if (cw || ph && rs == 2'd0) fin <= 1'b1;
		else if (run && !p0) fin <= 1'b0;
		if (rst || kill) begin
			p0  <= 1'b0;
			fin <= 1'b0;
		end
	end

	assign cond = !fin;
	assign vdot = zdr;
	assign cw   = kw && wfree;
	assign kreq = kw;
	assign cwa  = A_KEY;
	assign cwd  = {zdr, 14'd0, trt || tra, ybot, ytop};

	// Phase 1: the header and the records.
	logic [3:0] pln;
	logic pwb, m74, m30, sh12, sh8, sh4;
	logic shh, wlow;  // Z-buffer, all W below 8000h: W in halves; W's low 8 bits count
	logic ptn;  // toon or highlight
	logic [3:0] pf;  // red's fraction, for green's place
	logic pcr;  // the vertex read is of a clip group
	logic       jb;

	// A second job, or a BEGIN, since phase 1 began: its vertex groups may be written again.
	logic       jb2;
	logic       pv;
	logic [1:0] ps;

	// A polygon rejected at once counts through kill; a BEGIN (VNIP's write) frees every group without a job.
	logic jb_r, jb_k, jb_v;

	assign jb_r = kill;

	assign jb_k = jb_r;

	assign jb_v = we && wa == A_VNIP;

	assign p1_w = p1 && !ph && ofree;
	assign p_is = p1_w && !f_b;
	always_ff @(posedge clk) begin
		if (go1) begin
			pln  <= ln;
			pwb  <= wbuf;
			m74  <= wbuf && !nz[5];
			m30  <= wbuf && nz[5:4] == 2'd0;
			shh  <= !wbuf && nz[5:4] == 2'd0 && !nzb;
			wlow <= wbuf || nz[5:4] == 2'd0 && !nzb;
			sh12 <= wbuf && nz[5:3] == 3'd0;
			sh8  <= nz[5:3] == 3'b001 || nz[5:1] == 5'd0;
			sh4  <= nz[5:4] == 2'b01 || nz[5:1] == 5'b00001;
		end
		if (rst) begin
			p1  <= 1'b0;
			ph  <= 1'b0;
			lh  <= 1'b0;
			jb  <= 1'b0;
			jb2 <= 1'b0;
			job <= 1'b0;
			pv  <= 1'b0;
		end else begin
			if (go1) begin
				p1 <= 1'b1;
				ph <= 1'b1;
				lh <= !lh;
			end else begin
				if (rs == 2'd3) ph <= 1'b0;
				if (p_is && rs == 2'd3 && rc == pln) p1 <= 1'b0;
			end
			jb  <= !go1 && (jb || cs_w || jb_k || jb_v);
			jb2 <= !go1 && (jb2 || jb_v || jb && (cs_w || jb_k));
			job <= cs_w || job && !disp;
			pv  <= p_is;
		end
		if (go1) begin
			rs <= 2'd0;
			rc <= 4'd0;
		end else if (ph || p_is) begin
			rs <= rs + 2'd1;
			if (rs == 2'd3) rc <= rc + 4'd1;
		end
		ps <= rs;
		if (ph && rs == 2'd1) ptn <= qa[5:4] == 2'd2;
		if (pv && ps == 2'd2) pf <= {qh[19:17], qh[11]};
		pcr <= lq[4:3] != 2'd0;
	end

	assign hold = n1_v || p1 && jb2;

	assign bgb  = p1;

	assign hcap = ph && rs == 2'd0;

	// The header's words: bounds (H2), CATTR, TEXP, H3; then it is pushed.
	assign rd   = ph && !rs[1];
	assign ra   = rs[0] ? A_TEXP : A_CATTR;
	wire [31:0] h2 = {ytop[6:0], ib, it, pln, texpal};

	wire        face = facing;

	wire [31:0] h3 = {20'd0, deg || ybot[7:6] == 2'b11 && ybot[5:0] != 6'd0, pwb, face, ybot, ytop[7]};

	// A record's words, by store line (f: colour, a non-zero one filled with four ones below):
	//   0  {f, blue, zb[8:0], 0, F16}  zb: W-buffer z, else 0. F16: 16 bits of W, shifted alike in all vertices
	//      so that none is cut above. W-buffer: from the highest used nibble. Z-buffer: W in halves, or if a vertex
	//      has 8000h or more, W with its low 8 bits 0
	//   1  the results {z[14:1], FY bit 8, z[0], FX}
	//   2  {f, red, x, S16}
	//   3  {f, green, x, T16}; for toon and highlight {0, 0, red's fraction, x, T16}
	wire [23:0] w = {qh[3:0], ql};
	wire        wh = qh[9] && pcr;
	wire [ 8:0] wl = {w[7:0], wh} & {9{wlow}};
	wire [23:0] u = shh ? {w[14:8], wl, 8'd0} : sh8 ? {w[15:8], wl, 7'd0} : sh4 ? {w[19:8], wl, 3'd0} : w;
	wire [15:0] f = sh12 ? {u[11:0], wh && !sh8 && !sh4, 3'd0} : u[23:8];
	wire [ 8:0] zb = {w[8] && pwb, w[7:4] & {4{m74}}, w[3:0] & {4{m30}}};
	assign ow = ph || pv;
	assign owk = ph ? (rs == 2'd0 ? 2'd2 : rs == 2'd3 ? 2'd3 : {1'b0, rs[1]}) : ps;
	wire [4:0] col = ptn && ps == 2'd3 ? {1'b0, pf} : qh[16:12];
	assign owd = ph ? (rs == 2'd0 ? h2 : rs == 2'd3 ? h3 : qa) :
		ps == 2'd0 ? {|qh[16:12], qh[16:12], zb, 1'b0, f} :
		{ps == 2'd1 ? qh[17] : |qh[16:12] && !(ptn && ps == 2'd3), col, qh[11:4],
		 ql[17:10], ps == 2'd1 ? qh[3] : ql[9], ql[8:0]};

	assign opush = (ph || p_is) && rs == 2'd3;
	assign optype = !ph;

endmodule
