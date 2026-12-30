// Span setup for gpu3d_raster: the polygon stream goes into vertex banks, the edge units set up both slopes
// at line y (gpu3d_edge stage 1 and stage 2 as a pipeline), and the span stage turns them into a span
// descriptor (fill rules, swap, X reciprocal, antialias coverage). The three overlap through queues. Also
// sequences the lines: clears of lines 0-2, end of line, waiting on the final pass.
module gpu3d_front #(
	parameter int CIW = 4
) (
	input  logic        clk,
	input  logic        rst,
	input  logic [15:0] dispcnt,
	// DISP3DCNT bit 4 or 5 as the game wrote them, feature on or off: edges filled
	input  logic       fill_all,
	input  logic [4:0] alpharef,
	input  logic       frame_start,
	// polygon stream
	output logic         ps_line_req,
	output logic   [7:0] ps_line_y,
	input  logic         ps_valid,
	output logic         ps_ready,
	input  logic   [1:0] ps_type,
	input  logic [127:0] ps_data,   // header fields (type 0 beats)
	input  logic [127:0] ps_vdata,  // vertex fields (type 1 beats)
	// span descriptors to the pixel pipeline; fe_wr only while nx_full is low
	output gpu3d_pkg::span_t       fe_desc,
	output logic                   fe_wr,
	input  logic                   nx_full,  // the pipeline's next-span register is full
	input  logic                   pipe_idle,
	input  logic             [1:0] pipe_lp,  // the pipeline holds a span or pixel of a line of this parity
	// line sequencing
	output logic  [7:0] y,
	output logic  [1:0] y3,        // y mod 3, counted with y
	output logic  [8:0] clr_x,
	output logic        clr_we,    // clear line y (lines 0-2) at clr_x
	output logic        st_clr,    // clear the stencil at clr_x
	output logic        rear_go,   // line y's rear bitmap is to be written; the pipeline is empty
	input  logic        rear_end,  // its last pixel is written
	output logic  [7:0] lines_done,
	output logic  [8:0] lines_go,  // lines started this frame (their line buffers cleared)
	output logic        frame_go,  // frame_start accepted
	input  logic  [7:0] fp_done,
	input  logic        fp_run,
	output logic        busy,
	input  logic  [4:0] cv_ra,     // {span number, side (1 right)}
	output logic [19:0] cv_q       // {cstart, cinc} there
);
	typedef gpu3d_pkg::span_t span_t;

	// ==================================================================
	// span setup: input stage -> edge units -> span stage -> pipeline
	// ==================================================================
	// Each hand-over is queued, so the input stage reads the next polygon while the edge units set up one and
	// the span stage finishes another:
	//   input stage  polygon stream -> bank (header, vertex records), coverage test, shadow stencil clears
	//   edge units   both slopes at y, and W, Z, colour and texture coordinates along them span stage
	//   EdgeParams, fill rules, swap, X reciprocal -> span descriptor
	typedef enum logic [3:0] {
		S_IDLE,
		S_CLEAR,
		S_LREQ,
		S_HDR,
		S_VTX,
		S_PCHK,
		S_STCLR,
		S_LDONE,
		S_LWAIT,
		S_REAR
	} state_t;
	// toon/highlight polygon
	state_t st;

	logic   p_mask, p_shadow;
	logic   p_toon;
	logic [3:0] p_nv, p_vtop, p_vbot, p_dvl, p_dvr;
	logic p_covers, p_dummy;  // one-line polygon: the two x extremes are used
	logic p_facing, p_wbuf;
	logic [3:0] vcnt;
	// x of vertices 0, 1 and n-1, all that S_PCHK's single-line case reads (vertices arrive in order)
	logic [8:0] vx0, vx1, vxl;
	// DS: for even and odd lines, the last polygon of the shadow mode was a mask. A mask clears its line of the
	// stencil only if it was not; until a shadow comes masks add up, over lines and frames.
	logic [1:0] prev_mask;
	// A polygon's W values are shifted together to fill 16 bits; the highest nibble its W-buffer depths use tells
	// how far (p_nz: from the second on).
	logic [5:1] p_nz;
	wire [2:0] p_wsh = !p_wbuf || p_nz[5:3] == 3'b001 ? 3'd0 : p_nz[5] ? 3'd2 : p_nz[4] ? 3'd1 :
		p_nz[2] ? 3'd5 : p_nz[1] ? 3'd6 : 3'd7;
	// DS: a polygon is linear, along the edges as along the lines, where all its corners have one W with its low 7
	// bits clear. p_w: the last corner's.
	logic [15:0] p_w;
	logic        p_same;
	wire  [15:0] vd_w = ps_vdata[56:41];
	wire         p_one_w = p_same && p_w[6:0] == 7'd0;

	// EPH: the coverage divider's operands ylen and xlen are held by their registers while it runs, so it
	// keeps no copy of them
	localparam bit EPH = 1'b1;

	// ---------------- banks (input stage -> edge units) ----------------
	// p_* are the header of the bank being loaded.
	logic       bk_full;

	logic       bk_commit;  // input stage: the bank is complete
	logic [3:0] vys_ra;  // vertex y table, read by the edge unit
	logic [7:0] vys_q;
	wire        vm_we = (st == S_VTX) && ps_valid && ps_type == 2'd1;
	// The input stage writes bank vb_w while stage 1 walks bank vb_s (handed over at a_tk), and stage 2 may
	// still read the one before (vertex RAM addresses {bank, vertex}).
	localparam int VBW = 2;
	logic [VBW-1:0] vb_w, vb_s;
	logic           a_tk;  // stage 1 takes the polygon in the bank
	wire  [VBW-1:0] vb_e = (a_tk ? vb_w : vb_s);  // stage 1's bank (this clock)

	gpu3d_lram #(
		.W (8),
		.AW(VBW + 4)
	) u_vys (
		.clk,
		.we   (vm_we),
		.waddr({vb_w, vcnt}),
		.wdata(ps_vdata[16:9]),
		.raddr({vb_s, vys_ra}),
		.rdata(vys_q)
	);

	wire [VBW+3:0] vm_waddr = {vb_w, vcnt};
	// stage 1's polygon header, latched at a_tk (p_* then load the next)
	logic [3:0] q_nv, q_vtop, q_vbot, q_dvr;
	logic q_dummy;
	logic q_facing, q_wbuf, q_one_w, q_toon;
	always_ff @(posedge clk)
		if (a_tk) begin
			q_nv     <= p_nv;
			q_vtop   <= p_vtop;
			q_vbot   <= p_vbot;
			q_dvr    <= p_dvr;
			q_dummy  <= p_dummy;
			q_facing <= p_facing;
			q_wbuf   <= p_wbuf;
			q_one_w  <= p_one_w;
			q_toon   <= p_toon;
		end
	wire [3:0] k_nv = (!a_tk) ? q_nv : p_nv;
	// vtop and dv are sampled only at start, so the start side alone picks the header

	wire       e_start_side;
	wire [3:0] k_vtop = e_start_side ? q_vtop : p_vtop;
	wire [3:0] k_vbot = (!a_tk) ? q_vbot : p_vbot;

	wire       k_dummy = (!a_tk) ? q_dummy : p_dummy;
	wire       k_facing = (!a_tk) ? q_facing : p_facing;
	wire       k_wbuf = (!a_tk) ? q_wbuf : p_wbuf;
	wire       k_one_w = (!a_tk) ? q_one_w : p_one_w;
	wire       k_toon = (!a_tk) ? q_toon : p_toon;

	logic e_res, e_take;
	// Polygon headers: a ring (M10K) written as the input stage loads a header. h_w moves on when stage 1
	// takes the polygon, h_e and h_s as the span stage takes it, which reads it. The write never lands on an
	// entry in use.
	localparam int HRW = 81;  // {attr, texparam, texpal, first line, last line, facing, wbuf}
	localparam int HAW = 3;
	logic [HAW-1:0] h_w, h_e, h_s;
	logic [HRW-1:0] hr_q;

	// one unit, run twice per polygon: left slope, then right
	logic e_start, eu_b;
	logic [1:0] a_ph;  // stage 1's polygon: 0 none, 1 left, 2 left handed over, 3 right
	assign e_start_side = (a_ph == 2'd2 ||  // side of the run being started
		a_ph == 2'd1);
	wire [3:0] e_start_dv = (e_start_side ? q_dvr : p_dvl);
	localparam int EW = 432;  // the stage 1 -> 2 handover (gpu3d_edge HW)
	logic           a_ho_v;
	logic           a_pf_v;
	logic [VBW+7:0] a_pf_idx;
	logic           a_ho_rdy;
	logic [ EW-1:0] a_ho;

	logic [    7:0] e_lr_addr;  // the reciprocal table's edge port
	logic [   37:0] e_lr_q;
	logic           e_rom_take;
	logic [    9:0] e_rom_n;
	logic [   26:0] e_rom_q;  // the (1<<26)/n table's edge port
	// The divider the two edge stages share. These are declared before both instances: some tools make
	// implicit nets of names used ahead of their declaration.
	logic e_dv_start, e_dv_gnt, f_dv_gnt;
	logic [    31:0] e_dv_num;
	logic [    22:0] e_dv_den;
	logic            e_dv_busy;
	logic [    17:0] e_dv_q;
	logic            ea_dv_start;
	logic [    31:0] ea_dv_num;
	logic [    22:0] ea_dv_den;

	gpu3d_edge #(
		.STAGE(1),
		.WL0  (1'b1)
	) u_edge (
		.clk,
		.rst,
		.lr_addr (e_lr_addr),
		.lr_qx   (e_lr_q),
		.rom_take(e_rom_take),
		.rom_n   (e_rom_n),
		.rom_qx  (e_rom_q),
		.vm_we,
		.vm_waddr,
		.vm_wdata(ps_vdata[115:0]),
		.start   (e_start),
		.side    (e_start_side),
		.bank    (vb_e),
		.y,
		.wbuf    (k_wbuf),
		.one_w   (k_one_w),
		.aa      (dispcnt[4]),
		.facing  (k_facing),
		.dummy   (k_dummy),
		.toon    (k_toon),
		.nv      (k_nv),
		.vtop    (k_vtop),
		.vbot    (k_vbot),
		.dv      (e_start_dv),
		.dv_start(ea_dv_start),
		.dv_num  (ea_dv_num),
		.dv_den  (ea_dv_den),
		.dv_gnt  (e_dv_gnt),
		.dv_busy (e_dv_busy),
		.dv_q    (e_dv_q),
		.vys_ra,
		.vys_ra_n(),
		.vys_q,
		.busy    (eu_b),
		.fin     (),
		.ho_valid(a_ho_v),
		.ho_ready(a_ho_rdy),
		.ho      (a_ho),
		.hi_valid(1'b0),
		.hi      ('0),
		.pfo_v   (a_pf_v),
		.pfo_idx (a_pf_idx),
		.pfi_v   (1'b0),
		.pfi_idx ('0),
		.it_we   (),
		.it_k    (),
		.it_v    (),
		.inc     (),
		.neg     (),
		.xmaj    (),
		.dx      (),
		.xval    (),
		.xlen    (),
		.xcovinc (),
		.ylen    (),
		.vbx     (),
		.same    (),
		.w       (),
		.z       ()
	);

	// stage 2 and the shared divider (stage 1 starts a division only when stage 2 can take its edge:
	// ho_ready)

	logic            eb_dv_start;
	logic [    31:0] eb_dv_num;
	logic [    22:0] eb_dv_den;
	logic            eu_bb;
	logic            eu_bf;  // stage 2's edge ends this clock
	logic [    26:0] ub_inc;
	logic ub_neg, ub_xmaj;
	logic [31:0] ub_dx;
	logic [9:0] ub_xval, ub_xlen, ub_xcovinc;
	logic [ 7:0] ub_ylen;
	logic [ 8:0] ub_vbx;
	logic        ub_same;
	logic [15:0] ub_w;
	logic [23:0] ub_z;
	logic        b_it_we;
	logic [ 3:0] b_it_k;
	logic [16:0] b_it_v;  // stage 2's item writes

	gpu3d_edge #(
		.STAGE(2),
		.PFE  (1'b1)
	) u_edgeb (
		.clk,
		.rst,
		.lr_addr (),
		.lr_qx   ('0),
		.rom_take(),
		.rom_n   (),
		.rom_qx  ('0),
		.vm_we,
		.vm_waddr,
		.vm_wdata(ps_vdata[115:0]),
		.start   (1'b0),
		.side    (1'b0),
		.bank    (1'b0),
		.y,
		.wbuf    (1'b0),
		.one_w   (1'b0),
		.aa      (1'b0),
		.facing  (1'b0),
		.dummy   (1'b0),
		.toon    (1'b0),
		.nv      ('0),
		.vtop    ('0),
		.vbot    ('0),
		.dv      ('0),
		.dv_start(eb_dv_start),
		.dv_num  (eb_dv_num),
		.dv_den  (eb_dv_den),
		.dv_gnt  (e_dv_gnt),
		.dv_busy (e_dv_busy),
		.dv_q    (e_dv_q),
		.vys_ra  (),
		.vys_ra_n(),
		.vys_q   ('0),
		.busy    (eu_bb),
		.fin     (eu_bf),
		.ho_valid(),
		.ho_ready(1'b0),
		.ho      (),
		.hi_valid(a_ho_v),
		.hi      (a_ho),
		.pfo_v   (),
		.pfo_idx (),
		.pfi_v   (a_pf_v),
		.pfi_idx (a_pf_idx),
		.it_we   (b_it_we),
		.it_k    (b_it_k),
		.it_v    (b_it_v),
		.inc     (ub_inc),
		.neg     (ub_neg),
		.xmaj    (ub_xmaj),
		.dx      (ub_dx),
		.xval    (ub_xval),
		.xlen    (ub_xlen),
		.xcovinc (ub_xcovinc),
		.ylen    (ub_ylen),
		.vbx     (ub_vbx),
		.same    (ub_same),
		.w       (ub_w),
		.z       (ub_z)
	);

	assign e_dv_start = ea_dv_start || eb_dv_start;
	assign e_dv_num   = ea_dv_start ? ea_dv_num : eb_dv_num;
	assign e_dv_den   = ea_dv_start ? ea_dv_den : eb_dv_den;

	// Stage 1's {inc, neg, dx, xval, vbx} of each edge are kept by stage 2 itself (u_edgeb loads them with
	// the handover it takes) until b_done, the clock after its last.
	logic [78:0] ar_q;
	logic        b_side;

	assign ar_q = {ub_inc, ub_neg, ub_dx, ub_xval, ub_vbx};

	// the results the ring and the take read
	wire [26:0] r_inc = ar_q[78:52];
	wire        r_neg = ar_q[51];
	wire        r_xmaj = ub_xmaj;
	wire [31:0] r_dx = ar_q[50:19];
	wire [ 9:0] r_xval = ar_q[18:9];
	wire [ 9:0] r_xlen = ub_xlen;
	wire [ 9:0] r_xcovinc = ub_xcovinc;
	wire [ 7:0] r_ylen = ub_ylen;
	wire [ 8:0] r_vbx = ar_q[8:0];
	wire [15:0] r_w = ub_w;
	wire [23:0] r_z = ub_z;
	wire [ 8:0] r_rt = {8'd0, ub_same};

	// The right slope's record (all but r g b s t, dx, xlen and ylen) goes into u_er0's spare words as stage
	// 2 finishes it, and is read at the take.
	localparam int RRW = 27 + 1 + 1 + 10 + 10 + 9 + 16 + 24 + 9;
	logic [RRW-1:0] rr_q;
	logic [RRW-1:0] er_rr;  // u_er0's output: the next polygon's right record at the take
	logic [    1:0] rr_wp;  // the right records' entry
	wire            b_done;

	always_ff @(posedge clk)
		if (rst) rr_wp <= 2'd0;
		else if (b_done && b_side) rr_wp <= rr_wp + 2'd1;
	assign rr_q = er_rr;

	wire [26:0] rr_inc = rr_q[RRW-1-:27];
	wire        rr_neg = rr_q[RRW-28];
	wire        rr_xmaj = rr_q[RRW-29];
	wire [ 9:0] rr_xval = rr_q[RRW-30-:10];
	wire [ 9:0] rr_xcovinc = rr_q[RRW-40-:10];
	wire [ 8:0] rr_vbx = rr_q[RRW-50-:9];
	wire [15:0] rr_w = rr_q[RRW-59-:16];
	wire [23:0] rr_z = rr_q[RRW-75-:24];
	wire [ 8:0] rr_rt = {8'd0, rr_q[0]};

	// Stage 1 takes the left slope when the bank is full and the right once the left is handed over, which
	// gives the bank back. A left slope's results go into the ring; a right one's make the polygon's (e_res).
	logic a_wait, bb_q;

	wire a_nx = a_ho_v;
	wire a_new = a_ph == 2'd0 || (a_nx && a_ph == 2'd3);
	wire a_start = !a_wait && !eu_b && ((a_new && bk_full) || a_ph == 2'd2 || (a_nx && a_ph == 2'd1));
	assign b_done = bb_q && !eu_bb;
	// lcn, rcn: slopes finished and not yet taken by the span stage; lp, rp: any
	logic lp, rp;

	assign a_tk = a_start && a_new;
	logic [1:0] lcn, rcn;
	assign lp = lcn != 2'd0;
	assign rp = rcn != 2'd0;

	// a left slope starts a polygon in stage 2 only while fewer than three wait for the span stage (the rings
	// hold four)
	wire fdb_room = a_ph != 2'd1 || lcn != 2'd3;

	assign a_ho_rdy = (!eu_bb || eu_bf) && !a_ho_v && fdb_room;
	wire e_runx = (a_ph != 2'd0 || eu_bb || a_ho_v || b_done ||
				   (lp || rp));  // (b_done: e_res is set next clock)
	always_ff @(posedge clk) begin

		if (rst) begin
			lcn <= 2'd0;
			rcn <= 2'd0;
		end else begin
			lcn <= lcn + 2'(b_done && !b_side) - 2'(e_take);
			rcn <= rcn + 2'(b_done && b_side) - 2'(e_take);

		end
	end
	always_ff @(posedge clk) begin
		bb_q <= eu_bb;
		if (rst) begin
			vb_w <= '0;
			vb_s <= '0;
		end else begin
			if (a_tk) begin
				vb_s <= vb_w;
				vb_w <= vb_w + 1'b1;
			end
		end
		a_wait <= 1'b0;

		if (rst) a_ph <= 2'd0;
		else begin
			if (a_ho_v) begin
				if (a_ph == 2'd1) begin
					a_ph   <= 2'd2;
					b_side <= 1'b0;
				end else begin
					a_ph   <= 2'd0;
					b_side <= 1'b1;
				end
			end
			if (a_start) begin
				a_wait <= 1'b1;
				if (a_new) begin
					a_ph <= 2'd1;
				end else a_ph <= 2'd3;
			end
		end
	end
	// the side is finished

	assign e_start = a_start;
	wire er_we = b_done && !b_side;  // the left slope's record into the ring
	localparam int EQW = 2;
	logic [EQW-1:0] e_wp;
	always_ff @(posedge clk) begin
		if (rst) begin
			e_res <= 1'b0;
			e_wp  <= '0;
			h_w   <= '0;
			h_e   <= '0;
		end else begin
			// polygons finish in order
			if (a_tk) h_w <= h_w + 1'b1;  // the next header loads while stage 1 walks
			if (er_we) e_wp <= e_wp + 1'b1;
			if (rp && !e_res && !e_take) e_res <= 1'b1;
			if (e_take) begin
				e_res <= 1'b0;
				h_e   <= h_e + 1'b1;
			end
		end
	end

	always_ff @(posedge clk) begin

		if (rst) bk_full <= 1'b0;
		else if (bk_commit) bk_full <= 1'b1;

		else if (a_tk) bk_full <= 1'b0;

	end

	// ---------------- span stage ----------------
	typedef enum logic [3:0] {
		SS_IDLE,
		SS_SP0,
		SS_EPS,
		SS_EP,
		SS_EPM,
		SS_EPW,
		SS_FILL,
		SS_ATTR,
		SS_RCP,
		SS_LX,
		SS_OUT
	} sstate_t;
	sstate_t ss;

	// the polygon (from the edge units)
	logic [31:0] s_attr, s_texparam;
	logic [12:0] s_texpal;
	logic s_first, s_last;
	logic s_facing, s_wbuf;
	// the header reads at the entry h_s takes next, so it is out the clock after the take
	wire s_take = ss == SS_IDLE && e_res && !e_take;  // the span stage takes the next polygon
	wire [HAW-1:0] h_sn = s_take ? h_e : h_s;
	// The input, edge and span stages finish the line before y advances; the pixel pipeline, which overlaps,
	// already holds its span descriptor.
	wire [7:0] hdr_top = ps_data[96:89], hdr_bot = ps_data[104:97];
	wire hdr_first = y == hdr_top;

	wire hdr_last = {1'b0, hdr_bot} == lines_go;  // S_LREQ latched y + 1

	wire hdr_dummy = hdr_top == hdr_bot;
	wire [HRW-1:0] hr_wd = {
		ps_data[31:0], ps_data[63:32], ps_data[76:64], hdr_first, hdr_last, ps_data[105], ps_data[106]
	};
	wire hr_we = st == S_HDR && ps_valid && ps_ready && ps_type == 2'd0;

	wire tail = st == S_PCHK;

	logic [39:0] tail_word, q_word, q_hi;
	logic attr_hi;

	// The header is two words: the high one is written after the vertices, with p_one_w and p_wsh in attribute
	// bits 30 and 23-21, which hold nothing.
	always_ff @(posedge clk) begin
		if (hr_we) begin

			tail_word <= hr_wd[79:40];
		end
		if (ss == SS_SP0) q_hi <= q_word;
	end
	// s_take reads the high word; SS_SP0 saves it and reads the low one, both before SS_FILL uses them.

	// bk_full is still 0 here, so h_w is the slot the header went to
	wire [HAW-1:0] tail_wa = h_w;

	gpu3d_ram #(
		.W    (40),
		.AW   (HAW + 1),
		.STYLE("M10K")
	) u_hdr (
		.clk,
		.we   (hr_we || tail),
		.waddr({tail ? tail_wa : h_w, tail}),
		.wdata(tail ? {p_one_w, tail_word[38:33], p_wsh, tail_word[29:0]} : hr_wd[39:0]),
		.raddr({h_sn, s_take}),
		.rdata(q_word)
	);
	gpu3d_lram #(
		.W (1),
		.AW(HAW)
	) u_hdr_high_bit (
		.clk,
		.we   (hr_we),
		.waddr(h_w),
		.wdata(hr_wd[80]),
		.raddr(h_s),
		.rdata(attr_hi)
	);
	assign hr_q                                                              = {attr_hi, q_hi, q_word};

	assign {s_attr, s_texparam, s_texpal, s_first, s_last, s_facing, s_wbuf} = hr_q;
	wire [4:0] s_alpha = s_attr[20:16];
	wire       s_wire = (s_alpha == 0);
	wire       s_ismask = (s_attr & 32'h3F000030) == 32'h00000030;
	// Edges: index 0 is the left slope, 1 the right. The left slope's record waits in an MLAB ring, written
	// at e_wp as the edge finishes and read at e_rp. The right slope's is copied to e1_* at the take.
	localparam int ERW = 242;  // left-slope record width

	logic [EQW-1:0] e_rp;
	wire  [EQW-1:0] e_rn = EQW'(e_rp + 1'b1);  // the entry the next take reads
	logic [ERW-1:0] er_q;
	// The attributes r g b s t of both slopes are not in the ring: they go into u_avlr, entry {polygon, k},
	// written as stage 2 interpolates them and read at {polygon, at_k} by SS_ATTR.

	logic [16:0] avl_q, avr_q;  // attribute at_k of the left, right slope
	// {dx, xlen, ylen} of both slopes, which only SS_EPS reads: u_eps, entry {polygon, side}, written as
	// stage 2 finishes the edge
	logic [     49:0] eps_q;

	// the record without the attributes, dx, xlen and ylen
	logic [ERW-136:0] er_n;
	wire  [ERW-136:0] er_wd = {r_inc, r_neg, r_xmaj, r_xval, r_xcovinc, r_vbx, r_w, r_z, r_rt};

	// The right records are in the same blocks' spare words (one write port: a slope at a time finishes).
	// Read: the left record at e_rp up to SS_ATTR (and {0, e_rn} at the take), the next polygon's right
	// record from SS_RCP on.
	wire              pre = ss == SS_RCP || ss == SS_LX || ss == SS_OUT || ss == SS_IDLE;

	wire  [    EQW:0] ra = s_take ? {1'b0, e_rn} : pre ? {1'b1, e_rn} : {1'b0, e_rp};

	gpu3d_ram #(
		.W    (ERW - 135),
		.AW   (EQW + 1),
		.STYLE("MLAB")
	) u_er0 (
		.clk,
		.we   (b_done),
		.waddr(b_side ? {1'b1, EQW'(rr_wp)} : {1'b0, e_wp}),
		.wdata(er_wd),
		.raddr(ra),
		.rdata(er_n)
	);
	assign er_rr = er_n;

	// er_q: {inc, neg, xmaj} [241:213], dx [212:181], xval [180:171], xlen [170:161], xcovinc [160:151],
	// ylen [150:143], {vbx, w, z} [142:94], av [93:9], rt [8:0]
	assign er_q  = {er_n[106:78], 32'd0, er_n[77:68], 10'd0, er_n[67:58], 8'd0, er_n[57:9], 85'd0, er_n[8:0]};

	logic [26:0] e1_inc;
	logic e1_neg, e1_xmaj;
	logic signed [31:0] e1_dx;
	logic [9:0] e1_xval, e1_xlen, e1_xcovinc;
	logic [ 7:0]       e1_ylen;
	logic [ 8:0]       e1_vbx;
	logic [15:0]       e1_w;
	logic [23:0]       e1_z;
	logic [ 4:0][16:0] e1_av;
	logic [ 8:0]       e1_rt;
	logic [26:0]       e_inc   [0:1];
	logic e_neg[0:1], e_xmaj[0:1];
	logic signed [31:0] e_dx[0:1];
	logic [9:0] e_xval[0:1], e_xlen[0:1], e_xcovinc[0:1];
	logic [ 7:0]       e_ylen[0:1];
	logic [ 8:0]       e_vbx [0:1];
	logic [15:0]       e_w   [0:1];
	logic [23:0]       e_z   [0:1];
	logic [ 4:0][16:0] e_av  [0:1];
	logic [ 8:0]       e_rt  [0:1];
	always_comb begin
		{e_inc[0], e_neg[0], e_xmaj[0], e_dx[0], e_xval[0], e_xlen[0], e_xcovinc[0], e_ylen[0], e_vbx[0],
		 e_w[0], e_z[0], e_av[0], e_rt[0]} = er_q;
		e_inc[1] = e1_inc;
		e_neg[1] = e1_neg;
		e_xmaj[1] = e1_xmaj;
		e_dx[1] = e1_dx;
		e_xval[1] = e1_xval;
		e_xlen[1] = e1_xlen;
		e_xcovinc[1] = e1_xcovinc;
		e_ylen[1] = e1_ylen;
		e_vbx[1] = e1_vbx;
		e_w[1] = e1_w;
		e_z[1] = e1_z;
		e_av[1] = e1_av;
		e_rt[1] = e1_rt;
	end
	// span
	logic sw;
	logic signed [11:0] xs, xe;
	logic signed [11:0] l_len, r_len;
	// AA coverage start: an X-major edge's comes from the division (0x3FF read as 0), a Y-major edge's is its
	// coverage as {cov5, 0} (left) or {~cov5, 0} (right) with a step of 0, so the pixel pipeline has one
	// datapath.

	logic l_fill, r_fill;
	// DS: with blending an edge that the fill rules leave out is drawn all the same where the pixel's own alpha is
	// below 31. Only two texture formats have such pixels; for the others the edge is not walked.
	logic [1:0] s_thin;
	wire        s_blend_tex = dispcnt[0] && dispcnt[3] && !s_wire && !s_ismask &&
		(s_texparam[28:26] == 3'd1 || s_texparam[28:26] == 3'd6);
	logic [1:0] l_kind, r_kind;
	logic             ep_k;  // EdgeParams side being computed
	// per attribute (r g b s t), left/right after the swap: one a clock
	logic [2:0]       at_k;
	logic [4:0]       a_alt;  // left < right
	logic [4:0][15:0] a_base;  // min(left, right), modulo 2^16
	logic [4:0][16:0] a_ad;  // |right - left|
	logic [1:0]       a_snap;  // s, t: linear, and rising from a whole texel
	logic             t_alt;  // the same for the fill-less red
	logic [8:0] t_base, t_ad;
	// SS_SP0: the span's ends and the swap (sp_sw also addresses u_eps's read)
	logic signed [11:0] sp_a, sp_b;
	logic sp_sw;

	always_comb begin
		sp_a = $signed({2'b0, e_xval[0]});
		sp_b = $signed({2'b0, e_xval[1]});
		// DS: right vertical edges are pushed 1px to the left
		if (e_inc[1] == 0 && (e_inc[0] != 0 || sp_a != sp_b) && sp_b != 0) sp_b = sp_b - 12'sd1;
		// swapped if sp_a > sp_b after that push, written beside the compare rather than after it (timing)

		sp_sw = e_xval[0] > e_xval[1] ||
			(e_xval[0] == e_xval[1] && e_inc[1] == 0 && e_inc[0] != 0 && e_xval[1] != 0);

	end

	// Entries by polygon (four): stage 2 writes polygon av_wp's, the span stage reads av_rp's. Polygons are
	// taken in order, so the entry read is the one written for that polygon, whichever runs ahead.

	logic [1:0] av_wp, av_rp;

	assign av_wp = rr_wp;
	assign av_rp = e_rp;

	wire [4:0] av_wa = {av_wp, 3'(b_it_k - 4'd1)};
	wire       av_we = b_it_we && b_it_k >= 4'd1 && b_it_k <= 4'd5;

	// SS_ATTR uses entry {av_rp, at_k} with at_k from 0, +1 a clock: read two clocks ahead into the block's
	// output register. SS_EPS uses {av_rp, ep_k ^ sw}, read the clock before.
	wire [4:0] av_ra2 = {av_rp, ss == SS_FILL ? 3'd1 : ss == SS_ATTR ? 3'(at_k + 3'd2) : 3'd0};
	wire [2:0] ep_ra1 = {av_rp, ss == SS_SP0 ? sp_sw : !sw};

	gpu3d_ram_be2 u_avlr (
		.clk,
		.we0   (av_we && !b_side),
		.we1   (av_we && b_side),
		.waddr (av_wa),
		.wdata (b_it_v),
		.raddr (av_ra2),
		.rdata0(avl_q),
		.rdata1(avr_q)
	);

	gpu3d_ram #(
		.W    (50),
		.AW   (3),
		.STYLE("MLAB")
	) u_eps (
		.clk,
		.we   (b_done),
		.waddr({av_wp, b_side}),
		.wdata({r_dx, r_xlen, r_ylen}),
		.raddr(ep_ra1),
		.rdata(eps_q)
	);

	wire         s_toon = s_attr[5:4] == 2'd2;
	// the span's ends after the swap: e_* and sw hold until the next take
	// the left record's w and z are kept from SS_FILL, as u_er0 reads the next right record from SS_RCP on
	logic [15:0] ew0_q;
	logic [23:0] ez0_q;

	wire  [15:0] ew0 = ew0_q;
	wire  [23:0] ez0 = ez0_q;

	always_ff @(posedge clk)
		if (ss == SS_FILL) begin
			ew0_q <= e_w[0];
			ez0_q <= e_z[0];
		end
	wire  [15:0] wl = sw ? e_w[1] : ew0, wr = sw ? ew0 : e_w[1];
	wire  [23:0] zl = sw ? e_z[1] : ez0, zr = sw ? ez0 : e_z[1];
	logic [ 9:0] xdiffx;  // span width
	logic [22:0] xrecipx;  // the DS's (1<<22)/xdiff
	wire         linx = s_attr[30];  // the polygon has one W: linear interpolation
	// DS: which way a line faces in the depth test is the sign of its width, from the edge that follows the corners
	// (s_facing: the left one) to the other. An upright right edge has no pixel of its own; no width and no height
	// are front, and so are two edges between the same two corners (the right one's record says so).
	logic s_gt, s_none, s_dot;  // left beyond right; no width; a polygon without height
	wire  s_front = s_dot || e1_rt[0] || (s_facing ? !s_gt : s_gt || s_none);
	logic [ 2:0] lin_k;  // linear path: attribute being divided
	// ceil(2^37/xdiff). The descriptor reads the table's registered output itself: xdiffx holds from SS_FILL
	// until the next polygon's, so lr_q is the same word from SS_RCP to SS_OUT.
	logic [37:0] lr_q;

	// The edge unit's port presents the wrapped short divisor in X_L2 and the y length for the long response
	// in X_D.

	wire  [ 9:0] edge_n = e_rom_take ? e_rom_n : {2'b0, e_lr_addr};

	gpu3d_rpack u_recip (
		.clk,
		.addr_a(xdiffx),
		.addr_b(edge_n),
		.q_a   (lr_q),
		.q_b   (e_lr_q)
	);
	assign e_rom_q = e_lr_q[37:11];

	// Slope::EdgeParams (DS) for the left (ep_k = 0), then the right span edge; the slope used is ep_k ^ sw
	// (a swapped span takes the other slope's)
	logic signed [11:0] ep_len_c;
	logic               ep_covx_c;
	logic        [ 4:0] ep_cov5_c;
	// DS: an X-major edge's coverage starts at (x + 1/2) * the slope ylen / xlen, which has 19 fraction bits and
	// is rounded up. x is the span's first pixel, counted from the edge's upper end; on a falling edge that is
	// from the right, so the coverage is the complement.
	logic signed [12:0] ep_sx_c, ep_sx;

	logic               ep_go;  // coverage division needed
	// the slope EdgeParams uses (ep_k ^ sw), registered in SS_EPS
	logic signed [31:0] ps_dx;
	logic        [26:0] ps_inc;
	logic ps_neg, ps_xmaj;
	logic [9:0] ps_xlen;
	logic [7:0] ps_ylen;
	always_comb begin
		begin
			logic sel, sd;
			logic signed [31:0] dx, inc;
			logic signed [12:0] len, startx;
			logic        [ 5:0] cov;
			logic signed [31:0] c;
			logic        [27:0] lsum;
			c         = '0;
			sel       = ep_k ^ sw;  // slope used: the left parameter takes the right one when swapped
			sd        = sel;  // the slope's own side
			dx        = ps_dx;
			inc       = $signed({5'b0, ps_inc});
			len       = 13'sd1;
			startx    = '0;
			cov       = '0;
			ep_len_c  = 12'sd1;
			ep_covx_c = 1'b0;
			ep_cov5_c = 5'd0;
			ep_sx_c   = '0;
			// One adder of inc and dx's low bits L = dx[17:0] for both slope kinds (0 <= inc < 2^27):
			//   X-major length (dx >>> 18) - ((dx - inc) >>> 18) or ((dx + inc) >>> 18) - (dx >>> 18), mod
			//   2^13:
			//     (L + inc) >> 18, or (inc + ~L) >> 18
			//   Y-major coverage test ((dx + inc) >>> 18) != (dx >>> 18): L + inc >= 2^18, L without its 9
			//   lowest bits (DS)

			lsum      = 28'(ps_inc) + 28'({dx[17:9], dx[8:0] & {9{ps_xmaj}}} ^ {18{ps_xmaj && (sd ^ ps_neg)}});

			if (ps_xmaj) begin
				if (!sw || sd) len = 13'(lsum[27:18]);
				startx = 13'(dx >>> 18);
				if (sd) startx = ps_neg ? startx + len - 13'sd1 : startx - len + 13'sd1;
				ep_len_c  = sw ? 12'sd1 : 12'(len);
				ep_sx_c   = ps_neg ? startx - 13'sd1 : startx;
				ep_covx_c = 1'b1;
			end else begin
				// DS: 0 at both ends of a polygon without height (ylen 0), so a single dot is hidden
				if (ps_inc == 0) cov = (sw || ps_ylen == 8'd0) ? 6'd0 : 6'd31;
				else begin
					// DS: full where the edge reaches the next pixel by the end of the line, half (15 of 31) on
					// an edge of exactly 45 degrees (inc is 1.0)
					c = ((dx >>> 9) + (inc >>> 10)) >>> 4;
					if (ps_inc[18]) c = 32'sd15;
					else if (lsum[27:18] != 10'd0) c = 32'sd31;
					cov = {1'b0, c[4:0]};
					if (sw) begin
						if (sd ^ ps_neg) cov = 6'd31 - cov;
					end else begin
						if (!(sd ^ ps_neg)) cov = 6'd31 - cov;
					end
				end
				ep_cov5_c = cov[4:0];
			end
		end
	end

	// ---- dividers: u_div for the edge stages' perspective factor, u_epdiv for the slope of the coverage,
	// only needed with AA
	logic ed_start, ed_busy;

	localparam int SQB = 28;
	logic [SQB-1:0] ed_q;

	// (ylen << 19) + xlen - 1, from registers that hold while it runs
	wire [SQB-1:0] ed_numw = {1'b0, ps_ylen, 9'd0, 10'(ps_xlen - 10'd1)};
	wire [    9:0] ed_dnw = ps_xlen;
	// (2x + 1) * slope, in a DSP block
	(* multstyle = "dsp" *) wire signed [34:0] ep_cov = $signed({ep_sx, 1'b1}) * $signed({1'b0, ed_q[19:0]});

	// a 10-bit quotient: num < den << 10
	localparam int EQB = 10;
	logic [EQB-1:0] e_q10;
	gpu3d_div4 #(
		.NW(32),
		.DW(23),
		.QB(EQB)
	) u_div (
		.clk,
		.rst,
		.start(e_dv_start),
		.num  (e_dv_num),
		.den  (e_dv_den),
		.busy (e_dv_busy),
		.q    (e_q10),
		.r    ()
	);
	assign e_dv_q = 18'(e_q10[9:0]);

	// numerator and divisor hold while it runs; the quotient has at most 20 bits
	gpu3d_div4 #(
		.NW(SQB),
		.DW(10),
		.QB(SQB),
		.MQ(1'b1),
		.DH(EPH),
		.NH(EPH),
		.QL(20)
	) u_epdiv (
		.clk,
		.rst,
		.start(ed_start),
		.num  (ed_numw),
		.den  (ed_dnw),
		.busy (ed_busy),
		.q    (ed_q),
		.r    ()
	);

	assign e_dv_gnt = 1'b1;
	assign f_dv_gnt = 1'b1;

	// The side's {cstart, cinc} goes into u_cv as SS_EPW finishes it, read by the raster with the span
	// number.
	logic [CIW-1:0] cv_n;  // the span number this span gets (fe_desc.ci), counted with fe_wr

	logic [    9:0] cq, cs;
	// ep_cov5_c holds from SS_EP on
	logic [    4:0] cy_r;

	always_ff @(posedge clk) cy_r <= ep_k ? ~ep_cov5_c : ep_cov5_c;

	always_comb begin
		cq = ep_cov[19:10] ^ {10{ps_neg}};
		if (cq == 10'h3FF) cq = 10'd0;

		cs = ep_covx_c ? cq : {cy_r, 5'd0};

	end
	gpu3d_lram #(
		.W (20),
		.AW(CIW + 1)
	) u_cv (
		.clk,
		.we   (ss == SS_EPW && !ed_start && !ed_busy),
		.waddr({cv_n, ep_k}),
		.wdata({cs, (ep_k ^ sw) ? e_xcovinc[1] : e_xcovinc[0]}),
		.raddr(cv_ra[CIW:0]),
		.rdata(cv_q)
	);
	always_ff @(posedge clk)
		if (rst) cv_n <= '0;
		else if (fe_wr) cv_n <= cv_n + 1'b1;

	// X reciprocal

	logic [26:0] sr_q;

	assign sr_q = lr_q[37:11];

	logic signed [11:0] fx_s0, fx_e0;  // span ends after the swap
	logic [9:0] fx_xd;
	always_comb begin
		fx_s0 = sw ? xe : xs;
		fx_e0 = sw ? xs : xe;
		fx_xd = 10'(fx_e0 + 12'sd1 - fx_s0);
	end

	// DS, Z-buffer: along a span the depth goes from the left end in whole steps, |zr - zl| / width without its
	// lowest bit. One multiplier takes the table's 2^37 / width in two halves; it is done as SS_ATTR ends.
	logic signed [24:0] zs_d;  // the difference, also for the W-buffer
	logic [22:0] zs_a, zs_s;
	logic [18:0] zs_b;
	logic [41:0] zs_m, zs_p;
	logic [22:0] zs_l;
	gpu3d_muld #(
		.AW(23),
		.BW(19)
	) u_zstep (
		.a(zs_a),
		.b(zs_b),
		.p(zs_m)
	);
	wire [41:0] zs_sum = zs_p + 42'(zs_l);
	always_ff @(posedge clk) begin
		zs_d <= $signed({1'b0, zr}) - $signed({1'b0, zl});
		zs_a <= 23'((zs_d[24] ? 24'(-zs_d) : zs_d[23:0]) >> 1);
		zs_b <= at_k == 3'd1 ? lr_q[18:0] : lr_q[37:19];
		zs_p <= zs_m;
		zs_l <= zs_p[41:19];
		if (ss == SS_ATTR && at_k == 3'd4) zs_s <= zs_sum[40:18];
	end

	// W at the span ends, after the swap, for the linear test in SS_FILL

	wire s_drop = s_wire && s_attr[5:4] == 2'd3 && !s_ismask;  // DS: a shadow of alpha 0 shows nothing
	// also SS_FILL's fill test (unswapped there: fx_s0 = xs, fx_e0 = xe)
	wire signed [11:0] xs_l1 = xs + l_len, xe_p1 = xe + 12'sd1;

	always_ff @(posedge clk) begin
		ed_start <= 1'b0;

		e_take   <= 1'b0;
		if (rst) begin
			ss   <= SS_IDLE;
			e_rp <= '1;
		end else
			case (ss)
				SS_IDLE:
				if (e_res && !e_take) begin
					e_take <= 1'b1;
					h_s    <= h_e;
					e_rp   <= e_rn;
					begin
						e1_inc     <= rr_inc;
						e1_neg     <= rr_neg;
						e1_xmaj    <= rr_xmaj;
						e1_xval    <= rr_xval;
						e1_xcovinc <= rr_xcovinc;
						e1_vbx     <= rr_vbx;
						e1_w       <= rr_w;
						e1_z       <= rr_z;
						e1_rt      <= rr_rt;

					end
					ss <= SS_SP0;
				end
				SS_SP0: begin
					xs   <= sp_a;
					xe   <= sp_b;
					sw   <= sp_sw;
					s_gt   <= e_xval[0] > e_xval[1];
					s_none <= e_xval[0] == e_xval[1] && e_inc[1] == 0;
					ep_k <= 1'b0;
					ss   <= SS_EPS;
				end
				SS_EPS: begin
					ps_dx   <= eps_q[49:18];
					ps_inc  <= e_inc[ep_k^sw];
					ps_neg  <= e_neg[ep_k^sw];
					ps_xmaj <= e_xmaj[ep_k^sw];
					ps_xlen <= eps_q[17:8];
					ps_ylen <= eps_q[7:0];
					ss      <= SS_EP;
				end
				SS_EP: begin
					if (!ep_k) begin
						l_len <= ep_len_c;

					end else begin
						r_len <= ep_len_c;

					end
					ep_sx  <= ep_sx_c;
					ep_go  <= dispcnt[4] && ep_covx_c;
					ss     <= SS_EPM;
				end
				SS_EPM:
				if (!ep_go || f_dv_gnt) begin
					if (ep_go) begin
						ed_start <= 1'b1;

					end

					ss <= SS_EPW;
				end
				SS_EPW:
				if (!ed_start && !ed_busy) begin

					// DS: an X-major start of 0x3FF is 0

					ep_k <= 1'b1;
					ss   <= ep_k ? SS_FILL : SS_EPS;
				end
				SS_FILL: begin
					// swap, fill rules
					logic forced, ybm, xne, lf, rf;
					forced = fill_all || (s_alpha < 31 && dispcnt[3]) || s_wire;
					ybm    = s_last;
					xne    = e_vbx[0] != e_vbx[1];
					xs <= fx_s0;
					xe <= fx_e0;
					if (forced) begin
						lf = 1'b1;
						rf = 1'b1;
					end else if (sw) begin
						lf = (e_neg[1] || !e_xmaj[1]) || (ybm && e_xmaj[1] && xne);
						rf = (!e_neg[0] && e_xmaj[0]) || (!(e_neg[0] && e_xmaj[0]) && e_inc[1] == 0) ||
							(ybm && e_xmaj[0] && xne);
					end else begin
						lf = ((e_neg[0] || !e_xmaj[0]) || (ybm && e_xmaj[0] && xne)) ||
							(e_inc[0] == e_inc[1] && xs_l1 == xe_p1);

						rf = (!e_neg[1] && e_xmaj[1]) || (e_inc[1] == 0) || (ybm && e_xmaj[1] && xne);
					end
					l_fill <= lf || s_blend_tex;
					r_fill <= rf || s_blend_tex;
					s_thin <= {!rf, !lf};
					l_kind <= {e_xmaj[sw], e_neg[sw]};
					r_kind <= {e_xmaj[!sw], e_xmaj[!sw] ? e_neg[!sw] : e_inc[!sw] == 0};
					s_dot  <= ps_ylen == 8'd0;
					xdiffx <= fx_xd;


					at_k   <= 3'd0;
					ss     <= SS_ATTR;
				end
				// Attribute k: stored without comparing the swapped order (min and |difference| don't depend
				// on it; left < right is the other comparison when swapped).
				SS_ATTR: begin
					logic signed [17:0] a, b;
					a = 18'($signed(avl_q));
					b = 18'($signed(avr_q));
					// constant indices (a variable one becomes a shifter and mask)
					for (int j = 0; j < 5; j++)
					if (at_k == 3'(j)) begin
						begin
							{a_alt[j], a_base[j]} <= sw ? b[16:0] : a[16:0];
							a_ad[j]               <= sw ? a[16:0] : b[16:0];
						end
					end
					if (at_k == 3'd3 || at_k == 3'd4)
						a_snap[at_k[2]] <= linx && (sw ? b < a && b[3:0] == 4'd0 : a < b && a[3:0] == 4'd0);
					if (at_k == 3'd5) begin
						// the fill-less red (toon/highlight spans only)
						logic [8:0] ta, tb;
						ta = e_rt[0];
						tb = e_rt[1];
						t_alt  <= sw ? (tb < ta) : (ta < tb);
						t_base <= (ta < tb) ? ta : tb;
						t_ad   <= (ta < tb) ? tb - ta : ta - tb;
					end
					at_k <= at_k + 3'd1;
					if (at_k == 3'd5 || (at_k == 3'd4)) ss <= SS_RCP;
				end
				SS_RCP: begin
					// (1<<22)/xdiff from the table (presented in SS_FILL); linear spans use ceil(2^37/xdiff)
					if (!s_wbuf) xrecipx <= 23'(sr_q >> 4);
					lin_k <= 3'd0;
					begin
						ss <= SS_OUT;
					end
				end
				// linear path: ad / xdiff and ad % xdiff per attribute (not entered)
				SS_LX:
				if (!ed_start && !ed_busy) begin

					lin_k <= lin_k + 3'd1;
					if (lin_k == 3'd4) ss <= SS_OUT;
					else begin
						ed_start <= 1'b1;
					end
				end
				SS_OUT:  if (s_drop || fe_wr) ss <= SS_IDLE;
				default: ss <= SS_IDLE;
			endcase
	end

	// ---------------- input stage ----------------

	assign ps_ready = (st == S_HDR && !bk_full && !bk_commit) || (st == S_VTX);

	wire        fe_quiet = !bk_full && !e_runx && !e_res && ss == SS_IDLE && pipe_idle;
	// The line's spans are all handed over (its pixels may still drain); one line at most waits for its drain
	// (ld_pend, line ld_y).
	logic       ld_pend;
	logic [7:0] ld_y;
	wire        fe_out = !bk_full && !e_runx && !e_res && ss == SS_IDLE && !ld_pend;
	assign busy = (st != S_IDLE) || fp_run;
	// y + 1, for lines_go (S_LREQ) and the next line (S_LDONE)
	wire [8:0] y_p1 = {1'b0, y} + 9'd1;
	// lines 0 .. lines_go-1 are started
	always_ff @(posedge clk)
		if (rst) lines_go <= 9'd0;
		else if (st == S_IDLE && frame_start && !ld_pend) lines_go <= 9'd0;
		else if (st == S_LREQ) lines_go <= y_p1;
	assign clr_we = (st == S_CLEAR);
	wire rear = dispcnt[14];
	assign rear_go = st == S_REAR && fe_quiet;

	always_ff @(posedge clk) begin
		ps_line_req <= 1'b0;
		bk_commit   <= 1'b0;
		if (rst) begin
			st        <= S_IDLE;
			ld_pend   <= 1'b0;
			prev_mask <= 2'b00;
		end else begin
			// the waiting line has drained
			if (ld_pend && !pipe_lp[ld_y[0]]) begin
				ld_pend    <= 1'b0;
				lines_done <= ld_y + 8'd1;
			end
			case (st)
				S_IDLE:
				if (frame_start && !ld_pend) begin
					y          <= 8'd0;
					y3         <= 2'd0;
					lines_done <= 8'd0;
					clr_x      <= 9'd0;
					st         <= S_CLEAR;
				end
				S_CLEAR: begin
					clr_x <= clr_x + 9'd1;
					if (clr_x == 9'd255) st <= rear ? S_REAR : S_LREQ;
				end
				S_REAR:  if (rear_end) st <= S_LREQ;
				S_LREQ: begin
					ps_line_req <= 1'b1;
					ps_line_y   <= y;
					st          <= S_HDR;
				end
				S_HDR:
				if (ps_valid && ps_ready) begin
					if (ps_type == 2'd3) st <= S_LDONE;
					else if (ps_type == 2'd0) begin
						p_mask   <= (ps_data[31:0] & 32'h3F000030) == 32'h00000030;
						p_shadow <= ps_data[5:4] == 2'd3;
						p_toon   <= ps_data[5:4] == 2'd2;

						p_nv     <= ps_data[80:77];
						p_vtop   <= ps_data[84:81];
						p_vbot   <= ps_data[88:85];
						p_covers <= y >= hdr_top && (y < hdr_bot || (hdr_first && hdr_dummy));
						p_dummy  <= hdr_dummy;
						p_facing <= ps_data[105];
						p_wbuf   <= ps_data[106];
						vcnt     <= 4'd0;
						st       <= S_VTX;
					end
				end
				S_VTX:
				if (ps_valid && ps_type == 2'd1) begin
					if (vcnt == 4'd0) vx0 <= ps_vdata[8:0];
					if (vcnt == 4'd1) vx1 <= ps_vdata[8:0];
					vxl  <= ps_vdata[8:0];
					p_w    <= vd_w;
					p_same <= vcnt == 4'd0 || p_same && vd_w == p_w;
					for (int i = 1; i < 6; i++) p_nz[i] <= vcnt != 4'd0 && p_nz[i] || ps_vdata[17+4*i+:4] != 4'd0;
					vcnt <= vcnt + 4'd1;
					if (vcnt + 4'd1 == p_nv) st <= S_PCHK;
				end
				S_PCHK: begin
					// does the polygon cover this line?
					if (p_covers) begin
						// DS single-line case: leftmost / rightmost of vertices 0, 1 and n-1
						logic [3:0] vl, vr, l;
						logic [8:0] xl, xr;
						logic [9:0] d01;
						vl  = 4'd0;
						vr  = 4'd0;
						l   = p_nv - 4'd1;
						xl  = vx0;
						xr  = vx0;
						// vertex 1 against vertex 0 from one subtract: its borrow is <, nonzero without it is
						// >
						d01 = {1'b0, vx1} - {1'b0, vx0};
						if (d01[9]) begin
							vl = 4'd1;
							xl = vx1;
						end

						if (!d01[9] && d01[8:0] != 9'd0) begin
							vr = 4'd1;
							xr = vx1;
						end

						if (vxl < xl) vl = l;
						if (vxl > xr) vr = l;
						p_dvl     <= vl;
						p_dvr     <= vr;
						if (p_shadow) prev_mask[y[0]] <= p_mask;
						clr_x     <= 9'd0;
						if (p_mask && !prev_mask[y[0]]) st <= S_STCLR;
						else begin
							bk_commit <= 1'b1;
							st        <= S_HDR;
						end
					end else st <= S_HDR;
				end
				S_STCLR:
				if (fe_quiet) begin
					// earlier pixels may still use the stencil: everything drains first
					clr_x <= clr_x + 9'd1;
					if (clr_x == 9'd255) begin
						bk_commit <= 1'b1;
						st        <= S_HDR;
					end
				end
				// ---------------- end of line ----------------
				S_LDONE:
				if (fe_out) begin
					begin
						ld_pend <= 1'b1;
						ld_y    <= y;
					end
					if (y == 8'd191) st <= S_IDLE;
					else begin

						y  <= y_p1[7:0];
						y3 <= (y3 == 2'd2) ? 2'd0 : y3 + 2'd1;

						st <= S_LWAIT;
					end
				end
				S_LWAIT: begin
					logic [9:0] dfp;
					// Lines 0-2 are cleared here; line y >= 3 reuses the slot of line y-4, which the final
					// pass of line y-3 clears.
					clr_x <= 9'd0;
					// fp_done >= y - 2 as one adder: y + ~fp_done is negative or has bits 8:1 clear
					dfp = {2'b0, y} + {2'b11, ~fp_done};
					// a clear has the write port only once the last line has drained
					if (y < 8'd3) begin
						if (!ld_pend) st <= S_CLEAR;
					end else if (dfp[9] || dfp[8:1] == 8'd0) st <= rear ? S_REAR : S_LREQ;

				end
				default: st <= S_IDLE;
			endcase
		end
	end

	// ---------------- span descriptor from the span stage ----------------
	// Three span parts as segments [sb, se): part 1 from xs (skipped unless filled), part 2 from where part 1
	// ended (skipped for wireframe inside), part 3 from where part 2 ended (if filled). The limits are
	// registered in SS_ATTR, the segment starts in SS_RCP.
	logic signed [11:0] g_lim1, g_lim2, g_lim3, g_x1, g_x2;
	logic signed [11:0] r_lim1, r_lim2, r_lim3;
	logic signed [11:0] p_l1, p_l2, p_xe1;  // xs + l_len, xe - r_len + 1, xe + 1
	always_comb begin
		// limits min(p_l1, p_xe1, 256) etc.; the 256 clamp is formed once. The sums are registered in
		// SS_ATTR's first clock, the limits in the later ones (timing).
		g_lim3 = p_xe1;
		if (g_lim3 > 12'sd256) g_lim3 = 12'sd256;
		g_lim1 = p_l1;
		if (g_lim1 > g_lim3) g_lim1 = g_lim3;

		g_lim2 = p_l2;
		if (g_lim2 > g_lim3) g_lim2 = g_lim3;

		g_x1 = (l_fill && xs > r_lim1) ? xs : r_lim1;
		g_x2 = (g_x1 > r_lim2) ? g_x1 : r_lim2;
	end
	// Segment 1's start (xs) and the ends (r_lim*) are the registers themselves: they hold through SS_OUT,
	// the only state the raster takes fe_desc in.
	logic        [1:0]       sg_ye;
	logic        [2:0]       sg_en;
	logic signed [1:0][11:0] sg_sb;
	always_ff @(posedge clk) begin
		if (ss == SS_ATTR) begin
			// xe - r_len + 1 as xe_p1 - r_len

			p_l1  <= xs_l1;
			p_l2  <= xe_p1 - r_len;
			p_xe1 <= xe_p1;

			if (at_k != 3'd0) begin
				r_lim1 <= g_lim1;
				r_lim2 <= g_lim2;
				r_lim3 <= g_lim3;
			end
		end

		if (ss == SS_RCP) begin
			sg_ye <= {s_first, s_first || s_last};
			// (DS: a shadow mask of alpha 0 is no wire frame)
			sg_en <= {r_fill, !s_wire || s_ismask || s_first || s_last, l_fill};
			sg_sb <= {g_x2, g_x1};
		end
	end
	always_comb begin
		fe_desc          = '0;
		fe_desc.attr     = s_attr;
		fe_desc.texparam = s_texparam;
		fe_desc.texpal   = s_texpal;
		fe_desc.facing   = s_front;
		fe_desc.wbuf     = s_wbuf;
		fe_desc.lin      = linx;
		fe_desc.yedge    = sg_ye;
		fe_desc.xs       = xs;
		fe_desc.en       = sg_en;
		fe_desc.thin     = s_thin;
		fe_desc.sb       = {sg_sb, xs};
		fe_desc.se       = {r_lim3, r_lim2, r_lim1};
		fe_desc.wl       = wl;
		fe_desc.wr       = wr;
		fe_desc.xdiff  = xdiffx;
		fe_desc.xrecip = xrecipx;
		fe_desc.alt    = a_alt;
		fe_desc.abase  = a_base;
		fe_desc.ad     = a_ad;
		fe_desc.snap   = a_snap;
		fe_desc.toon   = s_toon;
		fe_desc.talt   = t_alt;
		fe_desc.tbase  = t_base;
		fe_desc.tad    = 10'(t_ad);
		// the reciprocal travels in the quotient fields
		fe_desc.aqs    = 80'(lr_q);
		fe_desc.ars    = '0;
		fe_desc.zbase    = zl;
		fe_desc.zlt      = zs_d[24];
		fe_desc.wsh      = s_attr[23:21];
		fe_desc.dz       = s_wbuf ? zs_d[23:0] : {zs_s, 1'b0};
		fe_desc.ci = 4'(cv_n);
		fe_desc.lp = y[0];
		fe_desc.lk = l_kind;
		fe_desc.rk = r_kind;
	end
	assign fe_wr    = (ss == SS_OUT) && !s_drop && !nx_full;

	assign st_clr   = (st == S_STCLR) && fe_quiet;
	assign frame_go = (st == S_IDLE) && frame_start && !ld_pend;
endmodule
