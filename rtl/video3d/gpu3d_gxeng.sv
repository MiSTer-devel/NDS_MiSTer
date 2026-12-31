// The geometry engine's microcoded core. It pops the GX FIFO entries the timing model has executed and keeps
// all command state (matrices, stacks, lights, vertices, polygon state) in a 2048 x 32 register file. The
// microcode word is described in gpu3d_gxu_pkg.
//
// Around the sequencer:
//   vertex front   pops vertices, colours, texture coordinates and normals itself and queues polygon tokens,
//                  while the microcode runs the other commands
//   vector MAC     transforms (chain of DSP blocks)
//   gpu3d_gxlight  NORMAL and LIGHT_VECTOR
//   gpu3d_gxcull   facing           gpu3d_gxclip  clipping
//   gpu3d_gxfin    screen coordinates, depth, polygon records; the divider
//   polygon unit   vertex groups, strips, outcodes, trivial reject, commit
//   sort tables    the polygon order at a swap
//
// The pipeline is one microinstruction a clock: I (next address, register-file addresses), O (adder -> R, MAC
// factors), M (R -> register file and outputs), A (sums).
module gpu3d_gxeng #(
	parameter int EAW = 10
) (
	input  logic  clk,
	input  logic  clk_2x,  // 2 x clk, edges aligned
	input  logic  rst,

	// The entry RAM: e_data is the entry at the previous clock's e_addr.
	output logic [EAW-1:0] e_addr,
	input  logic [   39:0] e_data,
	input  logic           e_avail,    // an executed entry is ready
	input  logic           e_more,     // executed entries are not all popped
	output logic [EAW-1:0] dp,
	input  logic [   23:0] zerodot,
	input  logic           zdw,        // DISP_1DOT_DEPTH is written
	input  logic           swap_go,    // a VBlank has taken a swap; held until swap_ack
	output logic           swap_ack,
	output logic           oc_valid,   // a polygon's outcome
	output logic           oc_rej,
	output logic           oc_quad,
	output logic           boxres,     // BOX_TEST result
	input  logic           tick,       // one clk: ends a DS cycle
	input  logic           box_on,     // the timing model waits at a BOX_TEST
	output logic           box_end,    // ... which is over
	output logic           test_done,  // a test command's results are in
	output logic [   11:0] ncp,        // RAM_COUNT polygons: every committed one, stored or not
	output logic [   12:0] ncv,
	output logic           ovf_set,    // polygon/vertex RAM overflow

	// Matrix reads: mrd_sel picks the word; the request is held until mrd_ack.
	input  logic        mrd_req,
	input  logic [10:0] mrd_sel,
	output logic        mrd_ack,
	output logic [31:0] mrd_data,
	output logic        mrd_cap,  // mrd_data is valid this clock
	input  logic [ 2:0] tst_ra,   // POS_TEST / VEC_TEST result word
	output logic [31:0] tst_q,    // a clock after tst_ra

	// Polygon records: a header beat, then the vertex beats. po_wv/po_wk/po_wd write word po_wk of the data.
	output logic        po_valid,
	input  logic        po_ready,
	input  logic        s_draw,   // the store draws from its on-chip lists: the sort output waits
	output logic        po_type,  // 0 header, 1 vertex
	output logic [10:0] po_index,
	output logic        po_wv,
	output logic [ 1:0] po_wk,
	output logic [31:0] po_wd,

	// The swap: sort_n polygons, then their draw order as (position, index).
	output logic        sort_go,
	output logic [11:0] sort_n,
	output logic        so_we,
	output logic [10:0] so_pos,
	output logic [10:0] so_idx,
	output logic        so_done,
	output logic        idle  // waiting for an entry, nothing in flight
);
	import gpu3d_gxu_pkg::*;

	// Control store: 1024 words, held as an index ROM plus dictionaries. dx_n, the dictionary indices of the
	// word at upc_n, is selected in parallel with upc_n; dre low keeps the current word.
	logic [10:0] upc, upc_n;
	wire  [   10:0] upc_p1;
	logic [A_W-1:0] ua;
	logic [B_W-1:0] ub;
	logic [B_W-1:0] ub_q, ub_p;

	localparam bit LFX       = 1'b1;

	localparam bit DSCX      = 1'b1;

	localparam bit CUX       = 1'b1;

	localparam bit TVX       = 1'b1;

	localparam bit TVI       = TVX;

	localparam bit M3X       = 1'b1;
	localparam int DXW_UP3MZ = 20;

	// Slice N of the word in stage O and of the next one, and its shared fields laid out as slice B.
	logic [N_W-1:0] nw_q, nw_p;
	function automatic [B_W-1:0] n2b(input [N_W-1:0] n);
		n2b                    = '0;
		n2b[B_ACC_LO+:B_ACC_W] = n[N_ACC_LO+:N_ACC_W];
		n2b[B_MB_LO+:B_MB_W]   = n[N_MB_LO] ? B_MB_W'(MB_MB3) : B_MB_W'(MB_QB);
		n2b[B_XSH_LO+:B_XSH_W] = n[N_XSH_LO+:N_XSH_W];
		n2b[B_OUT_LO+:B_OUT_W] = n[N_OUT_LO+:N_OUT_W];
	endfunction
	wire [ 1:0] n_xl = nw_q[N_XL_LO+:N_XL_W], n_md = nw_q[N_MD_LO+:N_MD_W], n_uh = nw_q[N_UH_LO+:N_UH_W];
	wire [ 3:0] n_ps = nw_q[N_PS_LO+:N_PS_W];
	wire [16:0] n_y = nw_q[N_Y_LO+:N_Y_W];

	assign upc_p1 = {1'b0, upc[9:0] + 10'd1};

	localparam logic [10:0] RESET   = TV_A_RESET;
	localparam logic [10:0] DPARAM  = TV_A_DPARAM;
	localparam logic [10:0] A_SUBPC = TV_A_SUBPC;
	localparam logic [10:0] A_SUBPR = TV_A_SUBPR;
	function automatic [10:0] h_at(input [5:0] h);  // a handler's entry point
		h_at = tv_h(h);
	endfunction
	localparam int DX_W = DXW_UP3MZ;
	wire [DX_W-1:0] dx_n;
	wire            dre;
	logic [DX_W-1:0] dx_s, dx_t, dx_k, dx_h, k_reset, k_dparam, k_subv, k_sv1, k_subp, k_subpc, k_subpr;
	logic       stp_jf;
	logic [5:0] h_in;

	gpu3d_ucode u_rom (
		.clk     (clk),
		.s_addr  (upc_n[9:0]),
		.s_dx    (dx_s),
		.dx      (dx_n),
		.dre,
		.a_q     (ua),
		.a_tdx   (dx_t),
		.b_q     (nw_q),
		.b_p     (nw_p),
		.h       (h_in),
		.h_dx    (dx_h),
		.k_reset (k_reset),
		.k_dparam(k_dparam),
		.k_subpr (k_subpr),
		.k_subpc (k_subpc)
	);
	assign ub_q                    = n2b(nw_q);
	assign ub_p                    = n2b(nw_p);

	assign {k_subv, k_sv1, k_subp} = '0;

	wire [B_W-1:0] ub_n = ub_p;

	assign ub = ub_q;

	function automatic [31:0] fa(input [A_W-1:0] w, input int lo, input int wd);
		fa = 32'((w >> lo) & ((64'd1 << wd) - 1));
	endfunction
	function automatic [31:0] fb(input [B_W-1:0] w, input int lo, input int wd);
		fb = 32'((w >> lo) & ((64'd1 << wd) - 1));
	endfunction

	wire [ 2:0] a_nx = fa(ua, A_NX_LO, A_NX_W);
	wire [10:0] a_tgt = fa(ua, A_TGT_LO, A_TGT_W);
	wire [ 4:0] a_cond = fa(ua, A_COND_LO, A_COND_W);
	wire [10:0] a_ra = fa(ua, A_RA_LO, A_RA_W);
	wire [ 1:0] a_rax = fa(ua, A_RAX_LO, A_RAX_W);
	wire [10:0] a_rb = fa(ua, A_RB_LO, A_RB_W);
	wire [ 1:0] a_rbx = fa(ua, A_RBX_LO, A_RBX_W);
	wire [10:0] a_wa = fa(ua, A_WA_LO, A_WA_W);
	wire [ 1:0] a_wx = fa(ua, A_WX_LO, A_WX_W);
	wire        a_we = fa(ua, A_WE_LO, A_WE_W);
	wire [ 2:0] a_xop = fa(ua, A_XOP_LO, A_XOP_W);
	wire [ 7:0] a_xarg = fa(ua, A_XARG_LO, A_XARG_W);

	wire [ 1:0] b_mb = fb(ub, B_MB_LO, B_MB_W);
	wire [ 2:0] b_acc = fb(ub, B_ACC_LO, B_ACC_W);
	wire [ 2:0] b_xsh = fb(ub, B_XSH_LO, B_XSH_W);
	wire [ 3:0] b_out = fb(ub, B_OUT_LO, B_OUT_W);

	typedef struct packed {
		logic [15:0] xs;
		logic [2:0]  ys;
		logic        sub, rsub, shl, sar, fsh;
		logic        fls;
		logic [9:0]  ro;
		logic [3:0]  lgt;
		logic [4:0]  xa;
		logic [5:0]  xt;
		logic [2:0]  xv;
	} odec_t;

	logic [31:0] P;  // parameter of the last entry popped
	logic [ 4:0] pi;
	logic [10:0] xr1, xr2;  // X1, X2
	logic        [    5:0] lc;  // LC, the loop counter

	logic        [    2:0] ssp;
	logic                  dirty;  // the clip matrix needs updating
	logic        [EAW-1:0] dp_r;
	logic        [   31:0] R;  // the adder's result

	logic        [   62:0] acc;  // the clip unit's product
	logic div_busy;
	logic [31:0] div_q;

	// RAM counts, BOX_TEST result, write address and enable down the pipeline
	logic [11:0] np_r;
	logic [12:0] nv_r;
	logic [13:0] nu_r;  // polygon RAM units in use
	logic        box_r;
	logic [10:0] wa_o, wa_m;
	logic we_o, we_m;
	logic [3:0] out_m;
	logic [2:0] sm_m;
	logic [31:0] qa, qb;

	// TEXIMAGE_PARAM's texture mode, as of the entry last popped
	logic [ 1:0] at_m;
	logic [31:0] vx_q;
	logic [15:0] at_v                                               [3];  // CurVertex (x, y, z)
	logic [ 1:0] ds_k;  // the factor the MAC chain takes this clock
	logic fl_nrm, fl_lv, fl_mat;
	logic f_hs1;
	localparam bit SP = 1'b1;

	// The vertex front pops the head entry
	logic fpop;
	logic fp_tx1, fp_vs;
	logic sp_mf;  // the microcode takes the head, or CLIPUPD, before the tokens
	logic sp_fpm;  // the front collects a matrix command's parameter
	logic sp_creq;  // the front asks for CLIPUPD: a vertex at the head and the matrix dirty
	logic sp_bar;  // the head is the microcode's and the front is drained
	logic q_ne;  // a token waits for the microcode
	logic cu_push, cu_land, cu_job, cu_got, cu_jrej, cu_jfac, cu_mm2;
	logic [ 1:0] cu_mm;
	logic [ 8:0] cu_pg;
	logic        tk_hold;  // tokens wait until the head's matrix work is done
	logic        q_rdy;  // the head token may go (a polygon token once its vertex is in)
	logic        tk_poly;  // the head token is a polygon
	logic [ 5:0] tk_hidx;  // a state token's handler and parameter
	logic [31:0] tk_par;
	logic [11:0] tk_grp;  // a polygon token's vertex groups, 3 bits each
	logic        sp_drained;  // the front has nothing in flight

	// The front's register-file writes. pw_* are its parameter and state words, f_w its vertex words.
	logic        f_w;
	logic [10:0] f_wa;
	logic [31:0] f_wd;
	logic        pw_w;
	logic [10:0] pw_a, f1_a;
	logic [31:0] pw_d, f1_d;
	logic        f_vp;  // a position word, for the outcode unit
	logic        f_w3;  // a position's w word goes next clock
	logic        f_vend;  // a vertex's last word
	logic        f_lo;
	logic [15:0] f_mb;
	logic        lu_fin;
	logic [31:0] Pf;
	logic [43:0] f_rsum;

	// From the polygon unit, for the front
	logic        pu_strip;
	logic        pu_set_ok;  // there is a group for another vertex
	logic [11:0] pu_tok;  // the groups of the polygon this vertex completes
	logic        pu_q4;
	logic        pu_vn0;  // no polygon is open
	logic        pu_bok;  // a BEGIN may be taken: no polygon open, or only a strip's used last pair
	logic [ 7:0] pu_opn;  // that pair's groups, freed with the BEGIN's token
	logic        pu_fst;
	logic        fp_beg;  // the front pops a BEGIN
	logic        lm_we;
	logic [ 3:0] lm_d;
	logic [ 2:0] pu_fg;

	// TEXCOORD transform sequence (texture modes 1, 2 and 3), tx_k 1..7: lane steps in 1..4, results at 6 and
	// 7; pops wait for 1..6.
	//   mode 1  TexCoords = (s T0 + t T4 + T8 + T12) >> 12
	//   mode 2  (tx_n, a NORMAL) Raw + ((N.x T0 + N.y T4 + N.z T8) >> 21)
	//   mode 3  (tx_v, a vertex) Raw + ((V.x T0 + V.y T4 + V.z T8) >> 24), before its own transform
	// Each result stays the current one until the next, also for vertices in another mode.
	logic [ 2:0] tx_k;
	wire         tx_on = tx_k != 3'd0 && tx_k <= 3'd4;
	wire         tx_hold = tx_k != 3'd0 && tx_k != 3'd7;
	logic        tx_n;
	logic tx_v, t3_d, t3_w;
	wire t3_s = tx_v && tx_k == 3'd4;
	localparam logic [2:0] TX_S = 3'd6;
	logic [9:0] tx_nz;

	wire [31:0] tx_mb = tx_n ? (tx_k == 3'd1 ? 32'(signed'(Pf[9:0])) : tx_k == 3'd2 ?
								32'(signed'(Pf[19:10])) : tx_k == 3'd3 ? 32'(signed'(tx_nz)) : 32'd512) :
		tx_k == 3'd1 ? 32'(signed'(Pf[15:0])) : tx_k == 3'd2 ? 32'(signed'(Pf[31:16])) : 32'd1;
	logic [15:0] tx_t0f;
	logic [15:0] tx_t1;
	logic s_m12;
	logic s_seq;
	logic ffw_m, fft_m, ffv_m;
	logic        fft_o;
	logic [31:0] ffd_m;
	logic [15:0] ffv_d [3];
	logic [31:0] s_bl, s_ct, s_nx, s_yb;

	assign dp = dp_r;

	logic [11:0] cnp;
	logic [12:0] cnv;
	logic        cm_ovr;
	assign ncp    = cnp;
	assign ncv    = cnv;
	assign boxres = box_r;
	wire         ev_q = e_avail;
	logic        lu_busy;
	logic        vf_busy;

	logic        pu_done;
	logic        pu_triv;
	logic [10:0] pu_cur;
	logic [10:0] pu_x1, pu_x2;
	logic [31:0] pu_q;
	wire  [ 3:0] pu_sel = {1'b0, n_ps[3], n_ps[1:0]};

	// The commit is in stage O
	logic        cm_o;
	logic [ 3:0] cm_inc;

	// The finish unit (gpu3d_gxfin) runs while the microcode waits at jc FRUN.
	logic        fu_kreq;
	logic fu_cond, fu_rd, fu_cw, fu_ow, fu_push, fu_pt;
	logic fu_hold;
	logic fu_bgb, fu_hcap;
	logic [10:0] fu_ra, fu_cwa;
	logic [9:0] fu_rb;
	logic [31:0] fu_cwd, fu_owd;

	logic [1:0] fu_owk;

	// The clip unit runs while the microcode waits at jc CLW.
	logic       bx_w, bx_vis;  // BOX_TEST's handler is at work; a face left something
	logic       bx_same, bx_last, bx_none;  // the corners so far have one outcode; the last came; all are out
	logic [5:0] bx_and;
	logic cl_fin, cl_none, cl_ovf, cl_rd, cl_cw, cl_cwn, cl_mo, cl_mg, cl_ds, cl_dd, cl_dr, cl_dt;
	logic [10:0] cl_ra, cl_cwa;
	logic [9:0] cl_rb;
	logic [31:0] cl_cwd, cl_ma, cl_mb, cl_dx;
	logic [19:0] fu_lla;
	logic [ 3:0] fu_lln;
	logic [ 1:0] fu_lcs;

	// I: sequencer. COND codes: gpu3d_gxu_pkg.
	logic        cond;

	logic pu_ocmz, fu_zdr, n_zdc, n_pvf, n_simp;
	wire n_sel = a_xarg[4] ? (a_xarg[2] ? |mrd_sel[10:5] : mrd_sel[4]) : mrd_sel[{1'b0, a_xarg[3:2]}];
	always_ff @(posedge clk) n_zdc <= &zerodot;
	always_comb begin
		case (a_cond)
			C_Z:     cond = R[0];
			C_N:     cond = R[12];
			C_C:     cond = R[13];
			C_LT:    cond = bx_w ? bx_none : R[16];
			C_BIT:   cond = n_sel;
			C_A63:   cond = cu_mm[0];
			C_AZ:    cond = cu_mm[1];
			C_NFIT:  cond = s_nx[31];
			C_DBUSY: cond = pu_ocmz;
			C_OBUSY: cond = n_zdc;

			// A matrix read is served only when no entry waits: served earlier it would overtake the commands
			// before it, and games read the clip matrix in mid-stream after polling GXSTAT. !e_more, not
			// !e_avail: executed entries count even before they can be popped.
			C_MREQ:     cond = mrd_req && !mrd_ack && !e_more && !(!sp_drained || q_ne) || sp_creq;
			C_SWAPGO:   cond = swap_go && !fu_bgb;
			C_SORTBUSY: cond = fu_zdr;
			C_DIRTY:    cond = dirty;

			C_DSR: cond = n_pvf;

			C_LBUSY:         cond = n_simp;
			C_SDRAW:         cond = s_draw;
			C_PSTEP:         cond = 1'b1;
			C_PTRIV:         cond = pu_triv;
			C_TEX3:          cond = 1'b1;
			C_VBUSY, C_VARM: cond = 1'b1;
			C_FRUN:          cond = fu_cond;

			C_MFIT: cond = s_seq;

			C_DSC: cond = DSCX;
			C_CLW:
			cond = a_xarg[2] ?
				(&a_xarg[1:0] ? cu_mm2 : cu_job && (a_xarg[1:0] == 2'd0 || cu_got && cu_jrej == a_xarg[0])) :
				(!a_xarg[0] ? !cl_fin : !a_xarg[1] && (cl_none || cl_ovf || bx_w));
			C_PFIT: cond = 1'b1;

			C_PTF: cond = 1'b1;

			default: cond = 1'b1;
		endcase
	end

	// DISP pops the head entry. A parameter of a multi-parameter command goes to PARAM + pi through this
	// word's own write; only the last one reaches the handler. The entry's command byte is gx_ecode:
	// {multi-parameter, vertex, handler}.
	wire [5:0] e_hidx = e_data[37:32];
	wire [5:0] hnp = gx_np(e_hidx);
	wire       mp = e_data[39];
	wire [5:0] hnpm = hnp == 6'd0 ? 6'd0 : hnp - 6'd1;

	wire       mp_last = {1'b0, pi} >= hnpm;

	// The only multi-parameter vertex command is VTX_16, so this alone marks its last word.
	wire       mp_lv = pi != 5'd0;

	// a vertex command
	wire       ff_isv = e_data[38];

	wire       ff_cvb = 1'b0;

	logic lu_pre, lu_pk_q;

	// The microcode pops only an entry the front stopped at, once everything before it is done.
	wire ev = ev_q && sp_bar && !(ff_isv && ff_cvb);
	localparam logic [10:0] PARAM = 11'h080;

	// The return stack, with each return address's dictionary indices. A RET must not directly follow its
	// CALL.
	wire [10:0] stk_top;

	wire [ 2:0] ssp_n = rst ? 3'd0 : ssp + 3'(a_nx == NX_CALL || stp_jf) - 3'(a_nx == NX_RET);

	localparam int KW = 11 + DX_W;
	wire [KW-1:0] stk_rd;
	gpu3d_ram #(
		.W    (KW),
		.AW   (3),
		.STYLE("M10K, no_rw_check")
	) u_stk (
		.clk,
		.we   (!rst && (a_nx == NX_CALL || stp_jf)),
		.waddr(ssp),
		.wdata(stp_jf ? KW'({k_subpr, A_SUBPR}) : KW'({dx_s, upc_p1})),
		.raddr(ssp_n - 3'd1),
		.rdata(stk_rd)
	);
	assign stk_top = stk_rd[10:0];

	assign dx_k    = stk_rd[KW-1:11];

	wire pop = a_nx == NX_DISP && ev;
	wire popu = pop || fpop;

	// The microcode's DISP takes a waiting token before the entry the front stopped at.
	wire tk = a_nx == NX_DISP && q_rdy && !sp_mf && !sp_creq && !tk_hold;

	// TEXIMAGE_PARAM's token is carried out by the front's write path, not by a handler.
	wire tk_hw = tk && !tk_poly && tk_hidx == 6'd24;
	wire tkd = tk && !tk_hw;

	wire ff_tm_busy = 1'b0;

	localparam logic [5:0] LS_HDIF = 6'd26, LS_HSPE = 6'd27, LS_HLV = 6'd28, LS_HLC = 6'd29;

	// COLOR and TEXCOORD go straight to the attribute latches. A DIF_AMB with bit 15 set is also a COLOR.
	wire ff_col = popu && !mp && (e_hidx == FF_HCOLOR || e_hidx == LS_HDIF && e_data[15]);
	wire ff_tex0 = popu && !mp && e_hidx == FF_HTEXC && (at_m == 2'd0 || at_m[1]) && !ff_tm_busy;
	wire ff_tx1 = fp_tx1 && !ff_tm_busy;

	wire ff_tex = ff_tex0 || ff_tx1;
	wire fp_txn;
	always_ff @(posedge clk)
		if (rst) tx_k <= 3'd0;
		else if (ff_tx1 || fp_txn || t3_d) tx_k <= 3'd1;
		else if (tx_k != 3'd0) tx_k <= tx_k == 3'd7 ? 3'd0 : tx_k + 3'd1;

	assign fp_txn = fl_nrm && at_m == 2'd2;
	always_ff @(posedge clk) begin
		if (rst || ff_tx1 || fp_txn || t3_d) begin
			tx_n <= !rst && fp_txn;
			tx_v <= !rst && t3_d;
		end
		if (tx_k == 3'd1) tx_nz <= Pf[29:20];
	end

	// pop of a vertex in mode 3
	wire fp_t3 = fp_vs && at_m == 2'd3;
	always_ff @(posedge clk) begin
		t3_d <= !rst && fp_t3;
		t3_w <= !rst && (fp_t3 || t3_w && !t3_s);
	end

	// the head is a vertex command's last word
	wire ffv_h = ff_isv && (!mp || mp_lv);
	wire ff_vtx = popu && ffv_h;

	wire ff_hw = ff_col || ff_tex || ff_vtx;

	wire pu_fast = 1'b0;
	wire pu_step = 1'b0;
	wire collect = popu && mp;

	wire d_hold = 1'b0;

	always_comb begin
		case (a_nx)
			NX_JMP:  upc_n = a_tgt;
			NX_JC:   upc_n = cond ? a_tgt : upc_p1;
			NX_JNC:  upc_n = cond ? upc_p1 : a_tgt;
			NX_CALL: upc_n = a_tgt;
			NX_RET:  upc_n = stk_top;

			NX_DISP:
			upc_n = tkd ? (tk_poly ? A_SUBPC : h_at(tk_hidx)) : !ev ? a_tgt : ffv_h && !TVI ?
				(pu_fast ? PU_A_SV1 : FF_A_SUBV) : d_hold ? upc : (mp && !mp_last) ? DPARAM : h_at(e_hidx);
			NX_DJNZ: upc_n = (lc != 6'd1) ? a_tgt : upc_p1;
			default: upc_n = upc_p1;
		endcase
		if (rst) upc_n = RESET;
	end

	// The dictionary indices of the word at upc_n, picked as upc_n is, but one-hot.
	wire d_jc = a_nx == NX_JC, d_jnc = a_nx == NX_JNC, d_dj = a_nx == NX_DJNZ, d_ds = a_nx == NX_DISP;
	wire d_dj1 = lc == 6'd1;
	wire d_par = mp && !mp_last;
	wire s_t = a_nx == NX_JMP || a_nx == NX_CALL || (d_jc && cond) || (d_jnc && !cond) || (d_dj && !d_dj1) ||
		(d_ds && !ev && !tkd);
	wire s_tp = tk && tk_poly, s_th = tkd && !tk_poly;
	assign stp_jf = s_tp;
	assign h_in   = (q_ne && !sp_mf) ? tk_hidx : e_data[37:32];
	wire s_s = a_nx == NX_NEXT || (d_jc && !cond) || (d_jnc && cond) || (d_dj && d_dj1);
	wire s_k = a_nx == NX_RET;
	wire s_v = d_ds && ev && ffv_h;
	wire d_nv = !ffv_h || TVI;
	wire s_q = d_ds && ev && d_nv && d_hold;
	wire s_p = d_ds && ev && d_nv && !d_hold && d_par;
	wire s_h = d_ds && ev && d_nv && !d_hold && !d_par;

	assign dx_n = rst ? k_reset : ({DX_W{s_t}} & dx_t) | ({DX_W{s_s}} & dx_s) | ({DX_W{s_k}} & dx_k) |
		({DX_W{s_h || s_th}} & dx_h) | ({DX_W{s_p}} & k_dparam) |
		({DX_W{s_v && !TVI}} & (pu_fast ? k_sv1 : k_subv)) | ({DX_W{s_tp}} & k_subpc);

	assign dre = rst || !s_q;

	logic lu_peek;
	assign e_addr = dp_r + ((popu || lu_peek) ? 9'd1 : 9'd0);

	// register-file addresses: base + index register. The finish and clip units take over the read ports.
	function automatic [10:0] xv(input [1:0] k);
		case (k)
			2'd1:    xv = xr1;
			2'd2:    xv = xr2;
			2'd3:    xv = 11'd0;
			default: xv = 11'd0;
		endcase
	endfunction
	wire        u_rd = fu_rd || cl_rd;
	wire [10:0] u_ra = fu_ra & {11{fu_rd}} | cl_ra & {11{cl_rd}};
	wire [ 9:0] u_rb = fu_rb & {10{fu_rd}} | cl_rb & {10{cl_rd}};

	wire [10:0] rf_ra = (u_rd ? u_ra : a_ra) + (xv(a_rax) & {11{!u_rd}});

	wire [10:0] rf_rb = (u_rd ? {1'b0, u_rb} : a_rb) + (xv(a_rbx) & {11{!u_rd}});
	wire [10:0] i_wa = (collect && pop) ? PARAM + {6'd0, pi} : a_wa + xv(a_wx);
	wire        i_we = (collect && pop) || a_we;

	// SETX, SETXI: see X_* in gpu3d_gxu_pkg
	wire [10:0] x_new = (a_xop == X_SETXI ? rf_ra : a_xarg[0] ? mrd_sel : {2'b10, R[4:0], 4'd0});

	always_ff @(posedge clk) begin
		if (rst) begin
			upc   <= RESET;
			ssp   <= 3'd0;
			dp_r  <= 9'd0;
			P     <= 32'd0;
			pi    <= 5'd0;
			xr1   <= 11'd0;
			xr2   <= 11'd0;
			lc    <= 6'd0;
			dirty <= 1'b1;
			we_o  <= 1'b0;
		end else begin
			upc <= upc_n;

			ssp <= ssp_n;
			if (a_nx == NX_DJNZ) lc <= lc - 6'd1;
			if (popu) begin

				dp_r <= e_addr;

			end
			if (pop) P <= e_data[31:0];
			if (s_th) P <= tk_par;
			if (collect) pi <= mp_last ? 5'd0 : pi + 5'd1;
			case (a_xop)
				X_SETX, X_SETXI, X_ADDX, X_MOVX:
				case (a_xarg[1:0])
					2'd1:    xr1 <= x_new;
					2'd2:    xr2 <= x_new;
					2'd3:    ;
					default: ;
				endcase
				X_LCI: lc <= a_xarg[5:0];
				X_LCR: ;
				X_DIRTY: if (!a_xarg[1]) dirty <= a_xarg[0];
				default: ;
			endcase
			if (ffv_h && pop && !M3X) xr1 <= pu_cur;
			if (s_tp && !M3X) begin
				xr1 <= 11'h200 + {tk_grp[2:0], 4'd0};
				xr2 <= 11'h200 + {tk_grp[5:3], 4'd0};
			end
			if (pu_step && pu_done && !M3X) begin
				xr1 <= pu_x1;
				xr2 <= pu_x2;
			end
			we_o <= i_we;
		end
		wa_o <= i_wa;
	end

	// Waiting for an entry is two words (jc MREQ, DISP); both count as idle, or GXSTAT busy would follow the
	// loop.
	wire idle_w = a_nx == NX_JC && a_cond == C_MREQ && !e_more;

	assign idle = (a_nx == NX_DISP && !e_more || idle_w ||
				   a_nx == NX_JNC && a_cond == C_SWAPGO && !swap_go) && ssp == 3'd0 && !we_o && !we_m &&
		out_m == O_NONE && !lu_busy && !vf_busy && !fu_bgb && !(!sp_drained || q_ne);

	// Lighting unit handshake.
	logic lu_hold;
	logic lu_lvb;

	// Words kept only for save states: a material or light colour parameter as it came, bit 31 set, and a
	// LIGHT_VECTOR's three directions.
	logic sv_v, dv_v, dv_we, sv_go, dv_go;
	logic [10:0] sv_a;
	logic [31:0] sv_d;
	logic [3:0] dv_a, dv_an;
	logic [10:0] dv_d, dv_dn;
	logic lu_rdy, lu_land;
	logic        lu_cw;
	logic [10:0] lu_cwa;
	logic [31:0] lu_cwd;

	localparam bit W2X = 1'b1;
	localparam bit LU2 = W2X;
	localparam bit BGS = 1'b1;

	wire lu_w = lu_cw && !we_m && !LU2;
	localparam bit MPX = 1'b1;

	// Two write ports. The first takes the microcode (M), else the front's parameter words, the clip unit or
	// the finish unit.
	wire f_w1 = pw_w;
	assign f1_a = pw_a;
	assign f1_d = pw_d;
	wire        rf_we = we_m || (lu_cw && !LU2) || fu_cw || f_w1 || cl_cw;
	wire [10:0] rf_wa = we_m ? wa_m : lu_w ? lu_cwa : f_w1 ? f1_a : cl_cw ? cl_cwa : fu_cwa;
	wire [31:0] rf_wd = we_m ? R : lu_w ? lu_cwd : f_w1 ? f1_d : cl_cw ? cl_cwd : fu_cwd;
	wire        lu_w2 = lu_cw;

	// The second takes the front's vertex words. It also serves the pair copy (out PUSHH): the position
	// matrix word on the first port and the vector matrix's from port B here, at the matching address (POS ->
	// VEC, POSST -> VECST).
	localparam int O_PAIR = O_PUSHH;
	wire         pair_o = b_out == 4'(O_PAIR);
	wire         f_u2 = f_w;

	wire         fu_w1f = !we_m && !(lu_cw && !LU2) && !f_w1 && !cl_cw;

	wire         fu_w2f = 1'b0;

	wire         fu_w2 = fu_cw && fu_w2f;

	// When idle it repeats the microcode's address and data, which the outcode, lighting and finish units
	// watch.
	wire         lu_r2 = lu_w2 && !LFX;
	wire         rf_we2 = (f_u2 || lu_r2 || fu_w2);
	wire  [10:0] rf_wa2 = lu_r2 ? lu_cwa : f_u2 ? f_wa : cl_cw ? cl_cwa : fu_w2 ? fu_cwa : wa_m;
	wire  [31:0] rf_wd2 = lu_r2 ? lu_cwd : f_u2 ? f_wd : cl_cw ? cl_cwd : fu_w2 ? fu_cwd : R;

	// The attribute latches (CurColor, TexCoords) and CurVertex. Every register-file write to a latched word
	// also writes its latch; the front's COLOR and TEXCOORD go to the latches alone.
	logic [ 4:0] at_c                                                                           [3];
	logic [ 3:0] at_f;  // red's fraction, from the lighting unit
	logic [15:0] at_t                                                                           [2];
	logic        ffw_o;  // a latch write is in O
	logic [2:0] ffk_o, ffk_m;  // its kind: 0 COLOR, 1 TEXCOORD, 2-7 VTX_16, 10, XY, XZ, YZ, DIFF
	logic [31:0] vp0;  // VTX_16's first word
	wire [2:0] ffk_n = ff_col ? 3'd0 : ff_tex ? 3'd1 : e_hidx == FF_HV16 ? 3'd2 : e_hidx == FF_HV10 ? 3'd3 :
		e_hidx == FF_HVXY ? 3'd4 : e_hidx == FF_HVXZ ? 3'd5 : e_hidx == FF_HVYZ ? 3'd6 : 3'd7;
	logic ftr_o, ftr_m;  // a TEXCOORD in mode 2: only the raw values, the result is the last NORMAL's
	assign fft_m = ffk_m == 3'd1;
	assign fft_o = ffw_o && ffk_o == 3'd1;
	assign ffv_m = ffk_m >= 3'd2;

	wire        vp0_e = pi == 5'd0;

	logic [2:0] ffk_v;
	assign ffk_v = ffk_o;
	wire [31:0] Pp = Pf;
	wire [31:0] ffd_v = Pp;
	wire        ffv_w = ffw_o && ffk_o >= 3'd2;
	always_comb begin
		for (int k = 0; k < 3; k++) ffv_d[k] = at_v[k];
		case (ffk_v)

			3'd2: begin
				ffv_d[0] = vp0[15:0];
				ffv_d[1] = vp0[31:16];
				ffv_d[2] = ffd_v[15:0];
			end

			3'd3: for (int k = 0; k < 3; k++) ffv_d[k] = {ffd_v[10*k+:10], 6'd0};
			3'd4: begin
				ffv_d[0] = ffd_v[15:0];
				ffv_d[1] = ffd_v[31:16];
			end
			3'd5: begin
				ffv_d[0] = ffd_v[15:0];
				ffv_d[2] = ffd_v[31:16];
			end
			3'd6: begin
				ffv_d[1] = ffd_v[15:0];
				ffv_d[2] = ffd_v[31:16];
			end

			3'd7: for (int k = 0; k < 3; k++) ffv_d[k] = at_v[k] + {{6{ffd_v[10*k+9]}}, ffd_v[10*k+:10]};

			default: ;
		endcase
	end
	always_ff @(posedge clk) begin
		ffw_o <= !rst && ff_hw;
		ffk_o <= ffk_n;
		ffw_m <= !rst && ffw_o;
		ffk_m <= ffk_o;
		ftr_o <= at_m == 2'd2;
		ftr_m <= ftr_o;
		ffd_m <= Pp;
		if (vp0_e) vp0 <= e_data[31:0];
		if (rf_we) begin

			for (int k = 0; k < 3; k++) if (rf_wa == FF_A_CURCOL + 11'(k)) at_c[k] <= rf_wd[16:12];
			if (rf_wa == FF_A_CURCOL) at_f <= 4'd0;

		end

		if (we_m) for (int k = 0; k < 3; k++) if (wa_m == FF_A_CURV + 11'(k)) at_v[k] <= R[15:0];

		if (lu_w2) for (int k = 0; k < 3; k++) if (lu_cwa == FF_A_CURCOL + 11'(k)) at_c[k] <= lu_cwd[16:12];
		if (lu_w2 && lu_cwa == FF_A_CURCOL) at_f <= lu_cwd[11:8];

		if (rst) at_m <= 2'd0;
		else if (popu && !mp && e_hidx == 6'd24) at_m <= e_data[31:30];
		if (ffv_w) begin
			for (int k = 0; k < 3; k++) at_v[k] <= ffv_d[k];
		end
		if (tx_k == TX_S) at_t[0] <= tx_t0f;
		if (tx_k == 3'd7) at_t[1] <= tx_t1;

		if (ffw_m && fft_m && !ftr_m) begin

			at_t[0] <= ffd_m[15:0];
			at_t[1] <= ffd_m[31:16];
		end else if (ffw_m && !ffv_m && !fft_m) begin
			at_f    <= 4'd0;
			at_c[0] <= ffd_m[4:0];
			at_c[1] <= ffd_m[9:5];
			at_c[2] <= ffd_m[14:10];
		end
		if (rst) begin
			at_t[0] <= '0;
			at_t[1] <= '0;
		end
	end

	gpu3d_gxrf u_rf (
		.clk,
		.clk_2x,
		.ra (rf_ra),
		.rb ({rf_rb[10], rf_rb[9:0]}),
		.we (rf_we),
		.wa (rf_wa),
		.wd (rf_wd),
		.we2(rf_we2),
		.wa2(rf_wa2),
		.wd2(rf_wd2),
		.qa,
		.qb
	);

	// Early start of the lighting unit. It is never used: the front pops NORMAL itself (lu_vadv is 0).
	logic lu_win, lu_spec, lu_tp;
	logic [29:0] lu_nr;
	wire         lu_hn = ev_q && e_hidx == LU_HNORMAL && !mp;
	wire         lu_vadv = 1'b0;
	assign lu_peek = lu_vadv && ev_q && e_hidx == FF_HTEXC && !mp && !lu_busy && !lu_pre && !lu_spec;
	wire lu_sst = lu_pk_q && e_hidx == LU_HNORMAL && !mp;
	wire lu_chk = lu_spec && lu_tp && ev_q && !lu_pk_q;
	wire lu_conf = lu_chk && lu_hn && e_data[29:0] == lu_nr;
	wire lu_abort = lu_chk && !lu_conf || lu_spec && lu_tp && !e_more;
	wire lu_early = lu_win && lu_hn && !lu_pk_q && !lu_busy && !lu_pre && !lu_spec;
	wire ls_mat = !mp && (e_hidx == LS_HDIF || e_hidx == LS_HSPE || e_hidx == LS_HLC);
	wire lu_slv = fl_lv;
	wire lu_start = fl_nrm;
	wire ls_pop = fl_mat;

	always_ff @(posedge clk) begin
		if (rst) begin
			lu_win  <= 1'b0;
			lu_pre  <= 1'b0;
			lu_spec <= 1'b0;
			lu_tp   <= 1'b0;
			lu_pk_q <= 1'b0;
		end else begin
			lu_pk_q <= lu_peek;
			if (pop && !(e_hidx == FF_HTEXC && !mp)) lu_win <= 1'b0;
			else if (lu_vadv) lu_win <= 1'b1;
			if (pop) lu_pre <= 1'b0;
			else if (lu_early || lu_conf) lu_pre <= 1'b1;
			if (lu_conf || lu_abort) begin
				lu_spec <= 1'b0;
				lu_tp   <= 1'b0;
			end else if (lu_sst) lu_spec <= 1'b1;
			else if (lu_spec && pop) lu_tp <= 1'b1;
		end
	end

	// The light mask is POLYGON_ATTR's bits 3:0 as last popped, taken at each BEGIN's pop.
	wire        pa_hd = ev_q && !mp && e_hidx == 6'd23;

	logic [3:0] f_pa;
	always_ff @(posedge clk)
		if (rst) f_pa <= 4'd0;

		else if (pa_hd) f_pa <= e_data[3:0];

	assign lm_we = popu && !mp && e_hidx == 6'd31;
	assign lm_d  = f_pa;

	gpu3d_gxlight3 u_light (
		.clk,
		.clk_2x,
		.rst,
		.lm_we,
		.lm_d,
		.we      (we_m),
		.wa      (rf_wa2),
		.wd      (rf_wd2),
		.start   (lu_start || lu_slv),
		.nrm     (e_data[29:0]),
		.hold    (lu_hold),
		.start_lv(lu_slv),
		.st_we   (ls_pop),
		.st_k    (2'(e_hidx - LS_HDIF)),
		.st_d    (e_data[31:0]),
		.lvb     (lu_lvb),
		.dv_ok   (!dv_v),
		.dv_we,
		.dv_a    (dv_an),
		.dv_d    (dv_dn),
		.rdy     (lu_rdy),
		.land    (lu_land),
		.busy    (lu_busy),
		.fin     (lu_fin),
		.nr      (lu_nr),
		.cw      (lu_cw),
		.cwa     (lu_cwa),
		.cwd     (lu_cwd)
	);

	assign vf_busy = 1'b0;

	// The finish unit
	wire        fu_run = a_nx == NX_JC && a_cond == C_FRUN;
	wire        fu_kill = fu_run && a_xarg[1];
	wire        fu_ev = f_w && f_vend;

	logic [1:0] pst;
	always_ff @(posedge clk) pst <= rst ? 2'd0 : {pst[0], pu_step};
	gpu3d_gxfin u_fu (
		.clk,
		.rst,
		.zdl    (zerodot[23:9]),
		.zdw,
		.we     (rf_we),
		.wa     (rf_wa),
		.wd     (rf_wd),
		.we_u   (we_m),
		.wa_u   (wa_m),
		.f_u2,
		.we_m   (we_m || cl_cw),
		.wa2    (rf_wa2),
		.wd2    (rf_wd2),
		.ev     (fu_ev || pst[1]),
		.disp   (a_nx == NX_DISP),
		.hold   (fu_hold),
		.run    (fu_run && !fu_kill),
		.xarg   (a_xarg[0]),
		.kill   (fu_kill),
		.can    (!we_o && !we_m),
		.fac_i  (cu_jfac),
		.cond   (fu_cond),
		.bgb    (fu_bgb),
		.hcap   (fu_hcap),
		.rd     (fu_rd),
		.ra     (fu_ra),
		.qa,
		.cw     (fu_cw),
		.kreq   (fu_kreq),
		.cwa    (fu_cwa),
		.cwd    (fu_cwd),
		.wfree  (fu_w1f),
		.po_valid,
		.po_ready,
		.ow     (fu_ow),
		.owk    (fu_owk),
		.owd    (fu_owd),
		.opush  (fu_push),
		.optype (fu_pt),
		.l_la   (fu_lla),
		.l_ln   (fu_lln),
		.l_cs   (fu_lcs),
		.vdot   (fu_zdr),
		.dv_req (cl_dr),
		.dv_take(cl_dt),
		.dv_gd  (cl_dd),
		.dv_go  (cl_ds),
		.dv_x   (cl_dx),
		.dv_busy(div_busy),
		.dv_q   (div_q)
	);
	assign fu_rb = '0;

	// The cull unit decides a polygon token's facing while earlier polygons are at work. The job of a token
	// may end without taking the verdict (rejected early); owe counts the verdicts then to be dropped. A
	// polygon the microcode's own vertex completes has no verdict. pa67: POLYGON_ATTR bits 7:6 as written;
	// ca67: as the last BEGIN took them.
	logic [1:0] pa67, ca67;
	wire rej, fac, cu_vv;
	logic       out;
	logic [2:0] owe;
	logic       jend;
	wire        v_in = cu_vv && owe == 3'd0 && (out || s_tp);
	wire        v_new = v_in && !out;
	assign cu_mm2 = cu_mm == 2'd2;  // MTX_MODE 2, known as the command goes by

	always_ff @(posedge clk)
		if (rst) cu_mm <= 2'd0;
		else if (popu && !mp && e_hidx == 6'd1) cu_mm <= e_data[1:0];

	wire je;
	always_ff @(posedge clk) begin
		if (pa_hd) pa67 <= e_data[7:6];

		if (popu && !mp && e_hidx == 6'd31) ca67 <= pa67;

		if (rst) begin
			pa67 <= 2'd0;
			ca67 <= 2'd0;
		end
		if (rst || pu_step && pu_done) cu_job <= 1'b0;
		else if (s_tp) cu_job <= 1'b1;
		jend <= !rst && !s_tp && (jend || je);
		if (rst) begin
			out    <= 1'b0;
			owe    <= 3'd0;
			cu_got <= 1'b0;
		end else begin
			if (s_tp) begin
				out    <= !v_new;
				cu_got <= v_new;
			end else if (v_in) begin
				out    <= 1'b0;
				cu_got <= 1'b1;
			end

			owe <= owe + 3'(s_tp && out && !v_in) - 3'(cu_vv && owe != 3'd0);

		end
		if (v_in) begin
			cu_jrej <= rej;
			cu_jfac <= fac;
		end
	end

	gpu3d_gxcull u_cu (
		.clk,
		.rst,
		.we  (f_w && f_vp),
		.wa  ({f_wa[6:4], f_wa[1:0]}),
		.wd  (f_wd),
		.push(cu_push),
		.pg  (cu_pg),
		.pa  (st && nc ? {ca67[0], ca67[1]} : ca67),
		.land(cu_land),
		.dead(owe != 3'd0 || out && jend),
		.take(v_in || cu_vv && owe != 3'd0),
		.vv  (cu_vv),
		.rej,
		.fac
	);

	// The clip unit
	wire cl_run = a_nx == NX_JC && a_cond == C_CLW && !a_xarg[0] && !a_xarg[2];

	gpu3d_gxclip1 u_cl (
		.clk,
		.rst,
		.we   (rf_we),
		.wa   (rf_wa),
		.wd   (rf_wd),
		.l_la (fu_lla),
		.l_ln (fu_lln),
		.l_cs (fu_lcs),
		.run  (cl_run),
		.box  (a_xarg[1]),
		.can  (!we_o && !we_m && !cl_cw),
		.tick,
		.bx_on (box_on),
		.bx_and,
		.bx_none(bx_o8),
		.bx_end(box_end),
		.bx_vis,
		.fin  (cl_fin),
		.none (cl_none),
		.ovf  (cl_ovf),
		.rd   (cl_rd),
		.ra   (cl_ra),
		.rb   (cl_rb),
		.qa,
		.qb,
		.cw   (cl_cw),
		.cw_n (cl_cwn),
		.cwa  (cl_cwa),
		.cwd  (cl_cwd),
		.mo   (cl_mo),
		.mg   (cl_mg),
		.mao  (cl_ma),
		.mbo  (cl_mb),
		.acc,
		.dr   (cl_dr),
		.dt   (cl_dt),
		.dd   (cl_dd),
		.ds   (cl_ds),
		.dx   (cl_dx),
		.dbusy(div_busy),
		.dq   (div_q)
	);

	// the MB = 1 factor: CurVertex by row, then 1000h
	wire  [ 1:0] mb3_r = ds_k;

	wire  [15:0] mb3_s = mb3_r == 2'd3 ? 16'h1000 : at_v[mb3_r];

	// O: R[16:0] is one adder of X, R and the immediate y (slice N, md); the upper bits are 0 or copied.
	logic [31:0] n_res;
	logic [ 5:0] vweak;

	logic [16:0] n_x;
	always_comb begin
		case (n_xl)
			2'd0:
			n_x = n_ps[3] != n_ps[2] ? pu_q[16:0] :
				n_ps[3] ? (n_ps[1] ? (n_ps[0] ? s_yb[16:0] : s_nx[16:0]) :
						   n_ps[0] ? {s_bl[31], s_bl[15:0]} : s_ct[16:0]) : {11'd0, vweak & {6{n_ps[0]}}};
			2'd1: n_x = qa[16:0];
			2'd2: n_x = vx_q[16:0];
			default: n_x = P[16:0];
		endcase
	end

	wire [16:0] n_a = n_md[1] ? n_md[0] ? ~R[16:0] : R[16:0] & ~n_x : n_x;

	wire [16:0] n_b = n_md == 2'd1 ? R[16:0] & n_y : n_y;

	wire [16:0] n_r17 = n_a + n_b + 17'(n_md == 2'd3);

	assign n_res[16:0] = n_r17;
	assign n_res[31:17] = n_uh == 2'd1 ? qa[31:17] :
		n_uh == 2'd2 ? vx_q[31:17] : n_uh == 2'd3 ? P[31:17] : 15'd0;

	always_ff @(posedge clk) begin
		R <= n_res;

		if (rst) begin
			we_m  <= 1'b0;
			out_m <= O_NONE;
		end else begin
			we_m  <= we_o;
			out_m <= b_out;
		end
		sm_m <= b_xsh;
		wa_m <= wa_o;
	end

	// Outcodes of a transformed vertex, from its position words as they are written: one adder works through
	// comp - w and comp + w. Per plane (x>w, y>w, z>w, x<-w, y<-w, z<-w) a weak bit (outside at all) and a
	// strong one (outside by at least 7; not for z > w, and only if every coordinate is within +-2^29), for
	// the trivial reject. Ready 8 clocks after the w word.
	logic [31:0] vw;
	logic [ 2:0] vg29;
	logic [ 2:0] vsq;

	wire  [ 3:0] vst = {1'b0, vsq};

	wire  [ 3:0] vst_n;
	wire         vp_m = out_m == O_VPOS || (f_w && f_vp);

	wire  [10:0] vp_wa = rf_wa2;
	wire  [31:0] vp_d = rf_wd2;

	logic [ 4:0] vg;
	logic        vok;
	logic [ 5:0] vstrong;
	function automatic logic g29(input logic [31:0] c);
		g29 = c[31] == c[30] && c[30] == c[29];
	endfunction
	wire [3:0] vi = vst - 4'd1;

	assign vst_n = vp_m && vp_wa[1:0] == 2'd3 ? 4'd1 : vst == 4'd0 || vst == 4'd7 ? 4'd0 : vst + 4'd1;

	// the unit is busy next clock: a position's x word must wait
	wire         vst_b = f_w3 || out_m == O_VPOS && wa_m[1:0] == 2'd3 || vsq != 3'd0 && vsq != 3'd7;

	wire  [31:0] vcomp;
	logic [31:0] vcomp_r;

	wire  [ 3:0] vst1 = vst_n;

	// x, y or z, a clock ahead of the step that uses it
	wire  [ 1:0] vr2 = vst1 == 4'd7 ? 2'd0 : vst1[2:1];

	logic [31:0] vc_q;
	gpu3d_ram #(
		.W    (32),
		.AW   (2),
		.STYLE("M10K, no_rw_check")
	) u_vc (
		.clk,
		.we   (!rst && vp_m && vp_wa[1:0] != 2'd3),
		.waddr(vp_wa[1:0]),
		.wdata(vp_d),
		.raddr(vr2),
		.rdata(vc_q)
	);
	always_ff @(posedge clk) vcomp_r <= vc_q;
	assign vcomp = vcomp_r;

	wire vadd = vi[0];
	wire [32:0] vr = {vcomp[31], vcomp} + (vadd ? {vw[31], vw} : ~{vw[31], vw}) + {32'd0, !vadd};
	wire [32:0] vnr = ~vr;
	wire v_pw = !vr[32] && vr[31:0] != 32'd0;
	wire v_ps = !vr[32] && (vr[31:3] != 29'd0 || vr[2:0] == 3'd7);
	wire v_nw = vr[32];
	wire v_ns = vr[32] && (vnr[31:3] != 29'd0 || vnr[2:1] == 2'd3);
	wire vwe = vst == 4'd7;
	wire [5:0] vweak_n = vweak |
		(vst != 4'd0 && vst != 4'd7 ? (vadd ? 6'(v_nw) << (3 + vi[2:1]) : 6'(v_pw) << vi[2:1]) : 6'd0);
	wire [5:0] vstrong_n = vstrong |
		(vst != 4'd0 && vst != 4'd7 ?
		 (vadd ? 6'(v_ns) << (3 + vi[2:1]) : (vi[2:1] == 2'd2 ? 6'd0 : 6'(v_ps) << vi[2:1])) : 6'd0);

	always_ff @(posedge clk) begin
		if (rst) vsq <= 3'd0;
		else begin
			vsq <= vst_n[2:0];
			if (vst != 4'd0) begin
				vweak   <= vweak_n;
				vstrong <= vstrong_n;
			end
			if (vp_m)
				case (vp_wa[1:0])
					2'd0: begin
						vg29[0] <= g29(vp_d);
					end
					2'd1: begin
						vg29[1] <= g29(vp_d);
					end
					2'd2: begin
						vg29[2] <= g29(vp_d);
					end
					default: begin
						vw      <= vp_d;
						vg      <= vp_wa[8:4];
						vweak   <= 6'd0;
						vstrong <= 6'd0;
						vok     <= (&vg29) && g29(vp_d);
					end
				endcase
		end
	end

	// BOX_TEST's handler. All six faces go to the clip unit, as on a DS, which times them: the jump that leaves after
	// the first one in view (C_CLW) is never taken, and the one for a face inside (C_LT) only if all eight corners
	// (groups 8-15) are beyond the same planes: then no face is cut, nothing is in view, and the unit knows the time.
	// bx_and: the planes that all of a face's corners are beyond, from the outcodes that the handler reads for A_OCM;
	// before that the first corner's outcode.
	wire bx_o8 = bx_last && bx_same && bx_and != 6'd0;
	always_ff @(posedge clk) begin
		bx_w <= !rst && (vwe && vg[4:3] == 2'b01 || bx_w && out_m != O_TDONE);
		if (vwe && vg[4:3] == 2'b01) bx_same <= vg[2:0] == 3'd0 || bx_same && vweak == bx_and;
		bx_last <= !rst && vwe && vg == 5'd15;
		bx_none <= !rst && (bx_o8 || bx_none && out_m != O_TDONE);
		if (vwe && vg == 5'd8) bx_and <= vweak;
		else if (cl_run && cl_fin || bx_last) bx_and <= 6'h3F;
		else if (n_md == 2'd2 && n_xl == 2'd1) bx_and <= bx_and & qa[5:0];
	end

	// POS_TEST and VEC_TEST results are copied into a small RAM as written, for reads that do not stop the
	// engine. Those words lie in vertex group 7, so only writes made while a test's handler runs (or the
	// reset clear) are taken.
	logic t_on;
	logic t_rst;
	always_ff @(posedge clk)
		if (rst) begin
			t_on  <= 1'b0;
			t_rst <= 1'b1;
		end else begin
			if (pop) t_rst <= 1'b0;
			if (popu && (e_hidx == PX_HPOS || e_hidx == PX_HVEC)) t_on <= 1'b1;
			else if (out_m == O_TDONE) t_on <= 1'b0;
		end

	wire tw = rf_we && we_m && (t_on || t_rst) && rf_wa[10:3] == PX_A_POSTEST[10:3] && rf_wa[2:0] < 3'd6;

	gpu3d_lram #(
		.W (32),
		.AW(3),
		.SY(1'b1)
	) u_tst (
		.clk,
		.we   (tw),
		.waddr(rf_wa[2:0]),
		.wdata(rf_wd),
		.raddr(tst_ra),
		.rdata(tst_q)
	);

	// The polygon unit: assembles vertices into polygons. A polygon completes at its third or fourth vertex;
	// strips reuse the last two. It keeps every group's outcodes and gives the polygon's list, its combined
	// outcodes and the trivial reject, which the microcode reads as registers (PS). pm: polygon type; vn:
	// vertices in the open polygon; s: slot -> list position, rotated as a strip moves on; nc: strip parity;
	// lr: the next strip polygon reuses two of this one's vertices; cs: how many this one
	// reuses.
	logic [1:0] pm, vn;
	logic nc, lr, cs;
	logic [1:0]       s     [4];
	logic [2:0]       pl    [4];  // the running job's vertex groups

	// Outcodes per group, {strong, weak}. Registers: as RAM, Quartus made four copies in M10K.
	logic [7:0][11:0] oc;

	// Vertex groups. Separate polygons take any free group, freed when its polygon's job ends; only a
	// completing vertex may take 6 or 7, which BOX_TEST and the other tests overwrite. Strips keep their last
	// two vertices open across commands.
	logic [7:0]       busy;
	logic [7:0]       fmask;
	logic [2:0]       rt;
	logic [3:0]       rn;
	logic [2:0]       sg    [4];
	logic [2:0]       pcq   [4];
	logic [1:0] pqr, pqw;

	logic s_tp_d;
	always_ff @(posedge clk) s_tp_d <= !rst && s_tp;

	// Copies of the words the commit reads, and its decisions
	logic [ 4:0] cm_la    [4];
	logic [ 3:0] cm_ln;
	logic [ 1:0] cm_cs;

	// the clip took new vertices
	logic        cm_pmv;
	logic [12:0] cm_nvln;
	logic [13:0] cm_nu;
	logic        cm_ref;  // the last polygon was refused
	logic        cm_reuse;
	logic [4:0] cm_p0, cm_p1;
	wire         rg = SP;

	// The groups of the strip's reused pair, for a polygon that reuses them.
	logic [ 4:0] r45g    [2];
	logic [10:0] r45     [2];
	always_comb for (int k = 0; k < 2; k++) r45[k] = {2'b01, r45g[k], 4'd0};
	always_ff @(posedge clk)
		if (rst) begin
			r45g[0] <= 5'd4;
			r45g[1] <= 5'd5;
		end else if (cm_o) begin
			if (cm_reuse) begin
				r45g[0] <= cm_p0;
				r45g[1] <= cm_p1;
			end
		end

	// a group's address
	function automatic [10:0] gb(input [2:0] g);
		gb = 11'h200 + {4'd0, g, 4'd0};
	endfunction
	wire q4 = pm[0];
	assign pu_done = vn == (q4 ? 2'd3 : 2'd2);
	assign pu_q4   = q4;
	assign pu_vn0  = vn == 2'd0;

	// The running job's quad and strip flags and whether it is its BEGIN's first: a later BEGIN may change
	// the mode while jobs still wait.
	logic jq4;
	logic jst4;
	logic jfst;
	always_ff @(posedge clk) begin
		if (s_tp) begin
			jq4  <= tk_par[13];
			jst4 <= tk_par[15];
			jfst <= tk_par[14];
		end
		if (pu_step && pu_done) begin
			jq4  <= q4;
			jst4 <= pm[1];
		end
	end

	wire  [1:0] jpm = {jst4, jq4};
	logic       fst;
	assign pu_fst = fst;
	assign pu_bok = pu_vn0 || pm[1] && vn == 2'd2 && !fst;
	assign pu_opn = pm[1] && vn == 2'd2 ? (8'd1 << sg[s[0]]) | (8'd1 << sg[s[1]]) : 8'd0;
	wire jq_t = jq4;

	wire jq = jq_t;

	always_comb begin
		for (int k = 0; k < 4; k++) cm_la[k] = fu_lla[5*k+:5];
		cm_ln = fu_lln;

		cm_cs = {cs, 1'b0};  // fu_lcs is written after the first test for room

	end

	always_ff @(posedge clk) begin
		if (rf_we) begin

			if (rf_wa == PU_A_POOL) cm_pmv <= rf_wd[10:0] > PU_POOL0;

		end

		cm_nvln <= nv_r + 13'(cm_inc);
		cm_nu   <= nu_r + 14'(cm_use) + 14'(cm_more);

	end
	// (POOL is written late for a polygon that needs no clipping)
	wire       cm_clpv = cm_pmv && !pu_ocmz;
	wire [3:0] cm_vlim = jq ? 4'd4 : 4'd3;  // vertices a full polygon has

	// DS: polygon RAM has 10,240 units and vertex RAM 6,144 vertices. A polygon takes 2 units and one a
	// vertex, but a triangle that shares none with the one before must find 6 free, not 5.
	wire [3:0] cm_use = cm_ln + 4'd2;
	wire       cm_more = cm_ln == 4'd3 && (cm_cs == 2'd0 || cm_clpv || cm_ref);

	// NumVertices grows by the list less the reused vertices; the reused pair counts again if the polygon was
	// clipped or its vertex count changed.
	assign cm_inc = cm_ln - {2'd0, cm_cs} + ((cm_ln != cm_vlim || cm_clpv) ? {2'd0, cm_cs} : 4'd0);

	// The vertices the next strip polygon reuses: (3, 2) of a quad strip, (1, 2) of a triangle strip, if this one
	// was not clipped.
	assign cm_p0 = jpm[0] ? cm_la[3] : cm_la[1];
	assign cm_p1 = cm_la[2];

	assign cm_reuse = jpm[1] && !cm_clpv && cm_ln == cm_vlim && {2'b01, cm_p0, 4'd0} < PU_POOL0 &&
		{2'b01, cm_p1, 4'd0} < PU_POOL0;

	assign cm_o = b_out == 4'(O_NPNV) && b_xsh == 3'd1;

	// The DS's vertex order in strips: a triangle's as the vertices came, so every second one runs the other way
	// round (odd); a quad has its last two swapped.
	wire st = pm == 2'd2, sq = pm == 2'd3;
	logic [1:0] pre[4], post[4];
	always_comb begin
		for (int k = 0; k < 4; k++) pre[k] = s[k];
		if (sq) begin
			pre[2] = s[3];
			pre[3] = s[2];
		end
		for (int k = 0; k < 4; k++) post[k] = pre[k];
		if (st) begin
			post[0] = s[1];
			post[1] = s[2];
			post[2] = s[0];
		end
		if (sq) begin
			post[0] = pre[3];
			post[1] = pre[2];
			post[2] = pre[1];
			post[3] = pre[0];
		end
	end

	// The groups the next vertex may take: 0-5, and 6 and 7 for the completing vertex of a separate polygon,
	// which takes the highest free one.
	wire  [7:0] amask = !pm[1] && pu_done ? 8'hFF : 8'h3F;

	wire  [7:0] avail = amask & ~(busy & ~fmask);

	logic [2:0] fg_s;
	always_comb begin
		fg_s = 3'd0;
		if (pu_done) begin
			for (int k = 0; k < 8; k++) if (avail[k]) fg_s = 3'(k);
		end else for (int k = 7; k >= 0; k--) if (avail[k]) fg_s = 3'(k);
	end
	wire  [2:0] g_new = pm[1] && !BGS ? rt : fg_s;
	logic [2:0] eg                                [4];
	always_comb
		for (int k = 0; k < 4; k++) eg[k] = rg ? (pre[k] == s[vn] ? g_new : sg[pre[k]]) : {1'b0, pre[k]};
	assign pu_fg    = rg ? g_new : {1'b0, s[vn]};
	assign pu_cur   = gb(pu_fg);
	assign pu_x1    = gb(eg[0]);
	assign pu_x2    = gb(eg[1]);
	assign pu_strip = pm[1];
	assign pu_tok   = {eg[3], eg[2], eg[1], eg[0]};

	// the microcode's polygon job has ended
	assign je       = a_nx == NX_DISP && upc == A_SUBPR;

	// the groups the running job frees at its end
	logic [7:0] fm_l, fm_q, fm_u;
	always_comb begin
		fm_l = 8'd0;
		for (int k = 0; k < 4; k++)

		if (jst4 ? k == 0 || jq && k == 1 : k < 3 || jq) fm_l[pl[k]] = 1'b1;

	end
	always_ff @(posedge clk) fm_q <= fm_l;

	assign fm_u      = fm_q;

	assign pu_set_ok = pm[1] && !BGS ? rn < 4'd4 : |(amask & ~busy) || (je && |(amask & fm_u));

	wire pu_fs = fp_vs;
	always_comb begin
		fmask = 8'd0;

		if (je) fmask = fm_u;

	end

	// The list's outcodes: OR and AND over its vertices, and whether all are beyond the far plane.
	logic [5:0] ocm, sa;
	logic       fbz;
	logic [7:0] om;
	always_comb begin
		ocm = 6'd0;
		sa  = 6'h3F;
		om  = 8'd0;
		fbz = 1'b1;
		begin
			for (int k = 0; k < 4; k++) if ((k >= 2 || !cs) && (k < 3 || jq)) om[pl[k]] = 1'b1;

			for (int g = 0; g < 8; g++)
			if (om[g]) begin
				ocm = ocm | oc[g][5:0];
				sa  = sa & oc[g][11:6];
				fbz = fbz & oc[g][2];
			end

		end

	end

	// Trivial reject: wholly outside one plane, or wholly beyond the far plane, which the DS drops whatever
	// POLYGON_ATTR bit 12 says.
	assign pu_triv = !cs && ((sa & PU_TRIVM) != 6'd0 || fbz);

	always_ff @(posedge clk) pu_ocmz <= ocm == 6'd0;

	wire nu_full = cm_nu[13] && cm_nu[11];  // 10,240 or more
	assign n_pvf = nu_full && cm_nu[3:0] != 4'd0 || (&cm_nvln[12:11]) && cm_nvln[3:0] != 4'd0;

	always_ff @(posedge clk) n_simp <= ocm == 6'd0 && (&zerodot) && !n_pvf;

	always_comb
		case (pu_sel)
			4'd0:  pu_q = {21'd0, cs ? r45[0] : gb(pl[0])};
			4'd1:  pu_q = {21'd0, cs ? r45[1] : gb(pl[1])};
			4'd2:  pu_q = {21'd0, gb(pl[2])};
			4'd3:  pu_q = {21'd0, gb(pl[3])};
			4'd4:  pu_q = jq ? 32'd4 : 32'd3;
			4'd5:  pu_q = {30'd0, cs, 1'b0};
			4'd6:  pu_q = {26'd0, ocm};
			4'd7:  pu_q = {26'd0, ocm};
			4'd12: pu_q = {31'd0, cu_jfac};
			4'd8:  pu_q = {21'd0, pu_cur};

			4'd10: pu_q = {20'd0, np_r};

			4'd11:   pu_q = {19'd0, cm_nvln};
			default: pu_q = {21'd0, pu_cur};
		endcase
	always_ff @(posedge clk) begin
		if (pu_step || pu_fs) begin
			if (pu_done) begin
				vn <= pm[1] ? 2'd2 : 2'd0;
				if (st) nc <= !nc;
				for (int k = 0; k < 4; k++) s[k] <= post[k];
				if (pu_step) begin
					cs <= lr && !fst;
					for (int k = 0; k < 4; k++) pl[k] <= eg[k];
				end
			end else vn <= vn + 2'd1;
		end
		begin

			// LSREUSE's write can land up to a clock after the job's DISP, so it is sampled a clock later.
			if (s_tp_d) cs <= (rf_we && rf_wa == PU_A_LSREUSE ? rf_wd[0] : lr) && !jfst;

			if (s_tp) begin
				for (int k = 0; k < 4; k++) pl[k] <= tk_grp[3*k+:3];
			end
			begin
				logic al_, fr_, ps_;
				al_ = rg && (pu_step || pu_fs);
				ps_ = al_ && pu_done;
				fr_ = je;
				if (al_) sg[s[vn]] <= g_new;
				if (al_ && pm[1]) rt <= (rt + 3'd1) & 3'd3;

				busy <= (busy & ~fmask & ~(s_th && tk_hidx == 6'd39 ? tk_par[7:0] : 8'd0)) |
					({8{al_}} & (8'd1 << g_new));

				if (ps_) begin
					pcq[pqw] <= st ? 3'd1 : sq ? 3'd2 : {1'b0, vn} + 3'd1;
					pqw      <= pqw + 2'd1;
				end

				if (fr_) pqr <= pqr + 2'd1;
				rn <= rn + 4'(al_) - (fr_ ? {1'b0, pcq[pqr]} : 4'd0);

			end

			if (rst || rf_we && rf_wa == PU_A_VNIP) begin
				rt   <= 3'd0;
				rn   <= 4'd0;
				pqr  <= 2'd0;
				pqw  <= 2'd0;
				busy <= 8'd0;
			end

		end
		if (rst) fst <= 1'b1;
		else if (fp_beg || rf_we && rf_wa == PU_A_VNIP) fst <= 1'b1;
		else if ((pu_step || pu_fs) && pu_done) fst <= 1'b0;

		if (fp_beg) begin
			pm <= e_data[1:0];
			begin
				vn <= 2'd0;
				nc <= 1'b0;
			end
		end
		if (rf_we) begin
			if (rf_wa == PU_A_PMODE) pm <= rf_wd[1:0];
			if (rf_wa == PU_A_VNIP) vn <= 2'd0;
			if (rf_wa == PU_A_NCONS) nc <= rf_wd[0];
			if (rf_wa == PU_A_LSREUSE) lr <= rf_wd[0];
		end

		if (rst) for (int k = 0; k < 4; k++) s[k] <= 2'(k);

		if (cm_o) lr <= cm_reuse;

		if (vwe && vg < (5'd8)) oc[vg[2:0]] <= {vstrong & {6{vok}}, vweak};

		if (rst) oc <= '0;
	end

	// A: the clip unit's 32 x 32 multiply, in two DSP blocks
	logic [31:0] p_hh, p_ll;
	logic [33:0] p_x;

	gpu3d_mul32 u_m (
		.clk,
		.en(cl_mo),
		.eg(cl_mg),
		.d (cl_ma),
		.g (cl_mb),
		.hh(p_hh),
		.ll(p_ll),
		.x (p_x)
	);

	always_ff @(posedge clk) acc <= {{p_hh[30:0], p_ll[31:16]} + {{13{p_x[33]}}, p_x}, p_ll[15:0]};

	// The vertex front: what it does with the head entry.
	wire k_col = !mp && e_hidx == FF_HCOLOR;
	wire k_tex = !mp && e_hidx == FF_HTEXC;
	wire k_nrm = !mp && e_hidx == LU_HNORMAL;
	wire k_vtx = ff_isv;

	// TEXIMAGE_PARAM, PLTT_BASE and POLYGON_ATTR become tokens for the microcode.
	wire k_tok = !mp && (e_hidx == 6'd23 || e_hidx == 6'd24 || e_hidx == 6'd25);
	wire k_nop = !mp && (e_hidx == 6'd0 || e_hidx == 6'd32);

	// Materials and light colours wait for the NORMALs before them.
	wire k_mat = ls_mat;
	wire k_lv = !mp && e_hidx == LS_HLV;

	// A BEGIN of separate polygons after separate polygons with none open is taken by the front (a token for
	// the microcode); any other stops the front.
	wire k_beg = !mp && e_hidx == 6'd31;

	wire b_ok = pu_bok;

	// anything else stops the front
	wire bar = !(k_col || k_tex || k_nrm || k_vtx || k_tok || k_nop || k_beg && b_ok || k_mat || k_lv) ||
		(k_vtx && dirty);

	// matrix commands, 0x10..0x1C
	wire k_m = e_hidx >= 6'd1 && e_hidx <= 6'd13;

	// A vertex that finds the clip matrix dirty waits at the head while the microcode updates it.
	wire v_cup = k_vtx && dirty;

	// a mode 3 vertex first runs the texture sequence
	wire v_t3 = at_m == 2'd3;
	logic hc0_r = 1'b1;

	// The transform, hc: 1 after the vertex's pop, 2-5 the four lane steps (matrix rows times x, y, z,
	// 1000h), 7-10 the results x, y, z, w.
	logic [3:0] hc;
	wire hc0_n = rst || !fp_vs && !t3_w && (hc == 4'd0 || hc == 4'd10);

	always_ff @(posedge clk) hc0_r <= hc0_n;
	wire hc0 = hc0_r;

	// A matrix command's parameters but the last are collected by the front while the last vertex is
	// transformed; the microcode pops the last one.
	wire m_last = e_hidx >= 6'd12 ? pi >= 5'd2 :
		e_hidx == 6'd11 ? pi >= 5'd8 : (e_hidx == 6'd8 || e_hidx == 6'd10) ? pi >= 5'd11 : pi >= 5'd15;
	wire m_more = k_m && mp && !m_last;

	wire pc_ok;

	// The microcode is running a command it popped: the front waits until the next DISP.
	logic mbusy;
	wire fpm = ev_q && m_more && pc_ok && tx_k == 3'd0 && !t3_w && !mbusy;

	logic [1:0] pc_v;

	// The microcode may run a matrix command once the lanes, the lighting unit and the parameters are at
	// rest.
	wire m_go = ev_q && k_m && !m_more && (!mbusy || CUX) && (hc0 || hc >= 4'd7) && tx_k == 3'd0 &&
		!lu_busy && !lu_lvb && pc_v == 2'd0;

	// Registered: the next address and its dictionary words depend on these.
	logic mg_q, cr_q;
	wire creq;
	always_ff @(posedge clk) begin
		mg_q <= !rst && (pop ? mg_q && mp && !mp_last : m_go);
		cr_q <= !rst && creq;
	end
	assign sp_mf   = mg_q;
	assign sp_fpm  = fpm;
	assign sp_creq = cr_q && dirty;
	logic mrun;
	assign creq = ev_q && k_vtx && hc0 && tx_k == 3'd0 && (!mbusy || mrun);

	// Tokens wait while the head is a matrix command, or leads to a vertex that needs the clip matrix
	// updated.
	logic thq;

	always_ff @(posedge clk) mrun <= !rst && (pop ? k_m : mrun && a_nx != NX_DISP);

	always_ff @(posedge clk)
		thq <= !rst && ev_q && (k_m || (dirty || mrun) && (v_cup || !bar && !k_tok && !k_beg));

	assign tk_hold = thq;

	logic [2:0] hg;  // its vertex group
	logic       htag;  // it completes a polygon

	// The write queue: {tag, group, word, data}, 16 deep.
	logic [3:0] wr, wd_p;
	logic [4:0] wc;
	logic tp_b, tp_w;  // tp_w: polygon tokens not ready yet

	// The token queue: {polygon, handler, parameter or groups}, 8 deep.
	logic [2:0] qr, qw;
	logic [ 3:0] qc;
	wire  [38:0] qh;
	assign q_ne    = qc != 4'd0;
	assign tk_poly = qh[38];
	assign tk_hidx = qh[37:32];
	assign tk_par  = qh[31:0];
	assign tk_grp  = qh[11:0];

	// no vertex popped in the last four clocks
	wire        h_far = hc0 || hc >= 4'd5;
	wire        n_tx = at_m != 2'd2 || !tx_hold && (hc0 || hc >= 4'd6);

	logic [2:0] cl_n;
	wire        cl_ok;

	always_ff @(posedge clk)
		if (rst) mbusy <= 1'b0;
		else if (pop && (!mp || mp_last)) mbusy <= 1'b1;

		else if (a_nx == NX_JC && a_cond == C_MREQ && cond && !sp_creq) mbusy <= 1'b1;

		else if (a_nx == NX_DISP) mbusy <= 1'b0;

	// What each kind of head entry waits for, from registers only, for timing.
	wire go_h1 = !mbusy && !(tx_hold && tx_k == 3'd1);
	wire go_col = go_h1 && !lu_busy && cl_n == 3'd0 && h_far;

	wire go_mat = go_col && !sv_v;

	(* keep = 1 *) wire go_tex = !mbusy && !tx_hold && (hc0 || hc >= (at_m == 2'd0 ? 4'd5 : 4'd6));
	wire go_nrm = go_h1 && n_tx && lu_rdy && h_far;
	wire go_vtx = !mbusy && !(tx_hold && (tx_k < 3'd4 || v_t3)) && !dirty && !ff_cvb && pu_set_ok &&
		(hc0 && wc <= 5'd7 || hc == 4'd10 && wc <= 5'd6) && cl_ok;
	(* keep = 1 *) wire go_vl = go_vtx && !(pu_done && (tp_b || qc >= 4'd7));
	wire go_tok = go_h1 && qc < 4'd7;
	wire go_beg = go_tok && pu_bok;
	wire fp_tex = ev_q && k_tex && go_tex;
	wire fp_vtx = ev_q && k_vtx && (!mp && go_vl || mp && mp_lv && pc_ok && go_vl);

	assign fpop = fp_tex || fp_vtx || ev_q &&
		(k_vtx && mp && !mp_lv && pc_ok && go_vtx || k_col && go_col || k_mat && go_mat || k_nrm && go_nrm ||
		 k_lv && go_h1 && lu_rdy || k_tok && go_tok || k_nop && go_h1 || k_beg && go_beg) || fpm;

	assign fl_nrm = ev_q && k_nrm && go_nrm;

	assign fl_lv = ev_q && k_lv && go_h1 && lu_rdy;
	assign fl_mat = ev_q && k_mat && go_mat;
	assign fp_tx1 = fp_tex && at_m == 2'd1;
	assign fp_vs = fp_vtx;
	assign fp_beg = fpop && k_beg;

	wire tw_busy;
	assign sp_drained = hc0 && cl_n == 3'd0 && wc == 5'd0 && !f_w && !pw_w && !sv_v && !dv_v &&
		tx_k == 3'd0 && !lu_busy && !lu_lvb && vst == 4'd0 && !tp_w && !tw_busy && pc_v == 2'd0;

	wire box_w = (e_hidx == PX_HBOX || e_hidx == PX_HPOS || e_hidx == PX_HVEC) && fu_bgb;

	assign sp_bar = ev_q && bar && sp_drained && !q_ne && !box_w && !v_cup && !m_more && !fu_hold ||
		ev_q && mg_q && k_m;

	always_ff @(posedge clk) if (popu) Pf <= e_data[31:0];
	wire hl = hc >= 4'd2 && hc <= 4'd5;

	assign f_hs1 = hc == 4'd1;
	assign f_lo  = hl || tx_on;
	assign f_mb  = tx_on && !tx_v ? tx_mb[15:0] : mb3_s;

	wire cl_ld;
	assign lu_hold = cl_n != 3'd0 && cl_ld;

	// A vertex whose colour the lighting unit is still computing is transformed beside it; its colour words
	// are queued when the colour lands. Up to four wait here (group and tag). lq_n counts NORMALs popped and
	// lq_d colours landed, so each vertex knows its own.
	logic [1:0] cl_w, cl_r, cp_i;
	logic [3:0] cl_m              [0:3];
	logic       hlt;
	wire  [3:0] cl_h = cl_m[cl_r];
	logic [2:0] lq_n, lq_d;
	logic [2:0] cl_q[0:3];
	assign cl_ld = cl_q[cl_r] == lq_d;

	wire cp_s = hc == 4'd2 && (lq_n != lq_d || cl_n != 3'd0);

	wire cp_f = wc <= 5'd6 && (hc <= 4'd1 || (hc == 4'd2 ? cp_s : hc <= 4'd4 && hlt));
	wire cp_go = cl_n != 3'd0 && cl_ld && cp_f;
	wire cp_e = cp_go && cp_i == 2'd2;

	assign cl_ok = !cl_n[2];

	always_ff @(posedge clk) begin

		lq_n <= rst ? 3'd0 : lq_n + 3'(lu_start);
		lq_d <= rst ? 3'd0 : lq_d + 3'(lu_land);
		if (hc == 4'd2) hlt <= cp_s;
		if (cp_s) begin
			cl_m[cl_w] <= {htag, hg};
			cl_q[cl_w] <= lq_n;
		end
		if (rst) begin
			cl_n <= 3'd0;
			cl_w <= 2'd0;
			cl_r <= 2'd0;
			cp_i <= 2'd0;
		end else begin
			cl_n <= cl_n + 3'(cp_s) - 3'(cp_e);
			cl_w <= cl_w + 2'(cp_s);
			cl_r <= cl_r + 2'(cp_e);
			if (cp_go) cp_i <= cp_e ? 2'd0 : cp_i + 2'd1;
		end
	end

	// What the transform queues, one word a clock: colour, texcoords, position.
	logic        wq_we;
	wire         cw_l = cp_go;
	wire  [ 1:0] cw_i = cw_l ? cp_i : {hc[2], hc[0]};
	logic [39:0] wq_d;
	function automatic [10:0] ga(input [2:0] g, input int w);
		return 11'h200 + {4'd0, g, 4'(w)};
	endfunction
	always_comb begin
		wq_we = hc >= 4'd5 && hc <= 4'd10 || hc >= 4'd2 && hc <= 4'd4 && !(hc == 4'd2 ? cp_s : hlt) || cp_go;
		wq_d  = '0;
		case (hc)
			4'd0, 4'd1, 4'd2, 4'd3, 4'd4:
			wq_d = {
				cw_l && cl_h[3] && cp_i == 2'd2,
				cw_l ? cl_h[2:0] : hg,
				2'b01,
				cw_i,
				{15'd0, at_c[cw_i], at_f, 8'hFF}
			};
			4'd5: wq_d = {1'b0, hg, 4'd8, {{16{at_t[0][15]}}, at_t[0]}};
			4'd6: wq_d = {1'b0, hg, 4'd9, {{16{at_t[1][15]}}, at_t[1]}};
			4'd10: wq_d = {htag && !hlt, hg, 4'(hc - 4'd7), f_rsum[43:12]};
			default: wq_d = {1'b0, hg, 4'(hc - 4'd7), f_rsum[43:12]};
		endcase
	end
	wire [39:0] wq_h;
	wire        wq_ve = hc == 4'd10 ? !hlt : cp_e;
	wire        wq_vh;

	gpu3d_lram #(
		.W (41),
		.AW(4)
	) u_wq (
		.clk,
		.we   (wq_we),
		.waddr(wr),
		.wdata({wq_ve, wq_d}),
		.raddr(wd_p),
		.rdata({wq_vh, wq_h})
	);

	wire [2:0] wq_g = wq_h[38:36];
	wire [3:0] wq_w = wq_h[35:32];

	wire wq_p = wq_w[3:2] == 2'd0;

	wire yv_o = wa_o[10:4] == LU_A_VEC[10:4];

	// A queued word goes to the register file when nothing else needs the port or watches it; a position x
	// word also waits for the outcode unit.
	wire fgo = wc != 5'd0 && !pair_o && (!fu_hold && !(we_o && (wa_o[10:9] == 2'b01 || yv_o) || cl_cwn)) &&
		!(wq_p && wq_w[1:0] == 2'd0 && vst_b) && !tw_busy;

	// VTX_16's and matrix parameters the front collects wait here (two, by index) for a free write slot.
	logic [4:0] pc_i[2];
	logic [31:0] pc_q;
	wire pc_k = !pc_v[0];

	// the finish unit's key goes first
	wire k_wait = fu_kreq;

	wire pc_kw = k_wait;

	wire twgo;
	wire pcgo = pc_v != 2'd0 && !we_o && !cl_cwn && !twgo && !fft_o && !pc_kw;

	assign sv_go = sv_v && !we_o && !cl_cwn && !twgo && !pcgo && !k_wait;

	assign dv_go = dv_v && !we_o && !cl_cwn && !twgo && !pcgo && !sv_go && !k_wait;

	wire pc_m0 = pc_v[0] && pc_i[0] == pi, pc_m1 = pc_v[1] && pc_i[1] == pi;
	wire pc_s = pc_m0 ? 1'b0 : pc_m1 ? 1'b1 : pc_v[0];
	assign pc_ok = pc_m0 || pc_m1 || !pc_v[0] || !pc_v[1];

	gpu3d_lram #(
		.W (32),
		.AW(1)
	) u_pcd (
		.clk,
		.we   (fpop && collect),
		.waddr(pc_s),
		.wdata(e_data[31:0]),
		.raddr(pc_k),
		.rdata(pc_q)
	);

	logic        f_tag;

	wire         pw_tw = tw_busy && !lu_fin;

	wire         pw_pc = pc_v != 2'd0 && !fft_o;

	wire         pw_sv = sv_v;

	logic [10:0] tw_a;
	logic [31:0] tw_d;
	always_ff @(posedge clk) begin
		f_w <= !rst && (fgo || pair_o);

		pw_w <= !rst && (twgo || pcgo || sv_go || dv_go);

		pw_a <= pw_tw ? tw_a :
			pw_pc ? PARAM + 11'(pc_i[pc_k]) : pw_sv ? sv_a : {LU_A_LIGHT[10:6], dv_a[3:2], 2'd0, dv_a[1:0]};
		pw_d <= pw_tw ? tw_d : pw_pc ? pc_q : pw_sv ? sv_d : {{21{dv_d[10]}}, dv_d};
		if (rst) begin
			sv_v <= 1'b0;
			dv_v <= 1'b0;
		end else begin
			sv_v <= ls_pop || sv_v && !sv_go;
			dv_v <= dv_we || dv_v && !dv_go;
		end
		if (ls_pop) begin
			sv_a <= e_hidx == LS_HLC ? {LU_A_LIGHT[10:6], e_data[31:30], 4'd4} :
				e_hidx == LS_HDIF ? 11'h158 : 11'h15E;
			sv_d <= {1'b1, e_data[30:0]};
		end
		if (dv_we) begin
			dv_a <= dv_an;
			dv_d <= dv_dn;
		end

		f_w3 <= !rst && fgo && wq_p && wq_w[1:0] == 2'd3;
		if (pair_o) begin
			f_tag  <= 1'b0;
			f_vp   <= 1'b0;
			f_vend <= 1'b0;
			f_wa   <= wa_o[10] ? {2'b11, wa_o[8:0]} : {wa_o[10:6], 2'b10, wa_o[3:0]};

			f_wd   <= qb;

		end else if (twgo && !MPX) begin
			f_tag  <= 1'b0;
			f_vp   <= 1'b0;
			f_vend <= 1'b0;
			f_wa   <= tw_a;
			f_wd   <= tw_d;
		end else if (fgo) begin
			f_tag  <= wq_h[39];
			f_vp   <= wq_p;
			f_vend <= wq_vh;
			f_wa   <= ga(wq_g, int'(wq_w));
			f_wd   <= wq_h[31:0];
		end else if (pcgo && !MPX) begin
			f_tag  <= 1'b0;
			f_vp   <= 1'b0;
			f_vend <= 1'b0;
			f_wa   <= PARAM + 11'(pc_i[pc_k]);
			f_wd   <= pc_q;
		end else begin
			f_tag  <= wq_h[39];
			f_vp   <= wq_p;
			f_vend <= wq_vh;
			f_wa   <= ga(wq_g, int'(wq_w));
			f_wd   <= wq_h[31:0];
		end
		if (rst) pc_v <= 2'd0;
		else begin
			if (pcgo) pc_v[pc_k] <= 1'b0;

			if (fpop && collect) begin
				pc_v[pc_s] <= 1'b1;
				pc_i[pc_s] <= pi;
			end

		end
		if (rst) begin
			wr   <= 4'd0;
			wd_p <= 4'd0;
			wc   <= 5'd0;
		end else begin
			if (wq_we) wr <= wr + 4'd1;
			if (fgo) wd_p <= wd_p + 4'd1;
			wc <= wc + 5'(wq_we) - 5'(fgo);
		end
	end
	always_ff @(posedge clk) begin
		if (rst) hc <= 4'd0;
		else if (fp_vs && !v_t3 || t3_s) hc <= 4'd1;
		else if (hc != 4'd0) hc <= hc == 4'd10 ? 4'd0 : hc + 4'd1;
		if (fpop && ffv_h) begin
			hg   <= pu_fg;
			htag <= pu_done;
		end
	end
	wire tp_q = fpop && ffv_h && pu_done;

	// Polygon tokens: queued at the completing vertex's pop, ready once its w word is written.
	logic [3:0] tp_r, tp_n;
	always_ff @(posedge clk)
		if (rst) begin
			tp_r <= 4'd0;
			tp_n <= 4'd0;
		end else begin
			tp_r <= tp_r + 4'(f_w && f_tag) - 4'(tk && tk_poly);
			tp_n <= tp_n + 4'(tp_q) - 4'(f_w && f_tag);
		end
	assign tp_b = 1'b0;
	assign tp_w = tp_n != 4'd0;

	// TEXIMAGE_PARAM's token writes TEXP, TEXM and TRT through the front's write slot, reading the token
	// queue's head meanwhile.
	logic [ 2:0] tw_n;
	wire  [31:0] tw_p = qh[31:0];
	assign tw_busy = tw_n != 3'd0;

	assign twgo    = tw_busy && !we_o && !lu_fin && !cl_cwn;

	wire  [2:0] tw_f = tw_p[28:26];

	logic [2:0] tw_i;

	assign tw_i = tw_n != 3'd1 ? tw_n + 3'd2 : tw_n;

	always_comb
		case (tw_i)

			3'd5: begin
				tw_a = FU_A_TEXP;
				tw_d = tw_p;
			end

			3'd4: begin
				tw_a = FF_A_TEXM;
				tw_d = {30'd0, tw_p[31:30]};
			end
			3'd3: begin
				tw_a = FU_A_T;
				tw_d = {29'd0, tw_f ^ 3'd1};
			end
			3'd2: begin
				tw_a = FU_A_T + 11'd1;
				tw_d = {31'd0, tw_f == 3'd6};
			end
			default: begin
				tw_a = FU_A_TRT;
				tw_d = {31'd0, tw_f == 3'd1 || tw_f == 3'd6};
			end
		endcase
	always_ff @(posedge clk)
		if (rst) tw_n <= 3'd0;
		else if (tk_hw) tw_n <= 3'd3;
		else if (twgo) tw_n <= tw_n - 3'd1;

	assign q_rdy = q_ne && (!(tk_poly && tp_r == 4'd0)) && !tw_busy;

	wire q_we = tp_q || (fpop && (k_tok || k_beg));
	wire [5:0] q_h = k_beg ? 6'd39 : e_hidx;

	wire [38:0] q_d = {
		tp_q,
		q_h,
		e_data[31:16],
		tp_q ? {pu_strip, pu_fst} : e_data[15:14],
		tp_q ? {pu_q4, 1'b0, pu_tok} : k_beg ? {5'd0, pu_strip, pu_opn} : e_data[13:0]
	};

	assign cu_push = tp_q;
	assign cu_pg   = pu_tok[8:0];
	assign cu_land = f_w && f_tag;
	gpu3d_lram #(
		.W (39),
		.AW(3)
	) u_tq (
		.clk,
		.we   (q_we),
		.waddr(qw),
		.wdata(q_d),
		.raddr(qr),
		.rdata(qh)
	);
	always_ff @(posedge clk) begin
		if (rst) begin
			qr <= 3'd0;
			qw <= 3'd0;
			qc <= 4'd0;
		end else begin
			if (q_we) qw <= qw + 3'd1;

			if (tk && !tk_hw || twgo && tw_n == 3'd1) qr <= qr + 3'd1;

			qc <= qc + 4'(q_we) - 4'(tk);
		end
	end

	// The vector MAC: results x, y, z, w = sum over four steps of a matrix row times a common factor
	// (CurVertex and 1000h, a register-file word, or a parameter).
	generate
		if (1) begin : g_vx

			wire [10:0] sm_wa;

			// Where a matrix command's parameters lie in the parameter matrix (three words a row for 4x3 and
			// 3x3).
			wire        sm_we = (we_m || f_w1) && sm_wa[10:4] == PARAM[10:4];
			assign sm_wa = we_m ? wa_m : f1_a;

			logic [1:0] sm_r, sm_c;

			always_comb
				if (s_m12)
					case (sm_wa[3:0])
						4'd0, 4'd1, 4'd2: begin
							sm_r = 2'd0;
							sm_c = sm_wa[1:0];
						end
						4'd3, 4'd4, 4'd5: begin
							sm_r = 2'd1;
							sm_c = 2'(sm_wa[3:0] - 4'd3);
						end
						4'd6, 4'd7, 4'd8: begin
							sm_r = 2'd2;
							sm_c = 2'(sm_wa[3:0] - 4'd6);
						end
						default: begin
							sm_r = 2'd3;
							sm_c = 2'(sm_wa[3:0] - 4'd9);
						end
					endcase
				else {sm_r, sm_c} = sm_wa[3:0];

			wire sm_12 = e_data[37:32] == 6'd8 || e_data[37:32] == 6'd10 || e_data[37:32] == 6'd11;
			wire sm_ch = e_data[37:32] == 6'd9 || e_data[37:32] == 6'd10 || e_data[37:32] == 6'd11,
				sm_33 = e_data[37:32] == 6'd11;
			logic s_ch, s_33;
			wire sm_eq = sm_12 == s_m12 && (sm_ch == s_ch && sm_33 == s_33);
			always_ff @(posedge clk)
				if (collect && (pop || sp_fpm)) begin
					s_ch <= sm_ch;
					s_33 <= sm_33;
				end

			always_ff @(posedge clk) begin
				if (collect && (pop || sp_fpm)) s_m12 <= sm_12;

				if (collect) s_seq <= (pop || sp_fpm) && (pi == 5'd0 || s_seq && sm_eq);

			end

			wire [31:0] lw = (f_lo || b_mb == 2'(MB_MB3)) ? {{16{f_mb[15]}}, f_mb} : qb;

			assign tx_t1 = tx_t0f;
			genvar vc;

			wire        ln_we = we_m || (lu_cw && !LU2) || f_w1;
			wire [10:0] ln_wa = we_m ? wa_m : lu_w ? lu_cwa : f1_a;

			localparam int NLN = 0;

			for (vc = NLN; vc < 4; vc++) begin : g_nolane

			end

			wire  [ 2:0] xsh_n = fb(ub_n, B_XSH_LO, B_XSH_W);

			// A chain of DSP blocks, block k holding factor k and reading its words from its own RAM, so
			// results 0..3 leave one a clock, the first 5 clocks after the first step. Sums are kept modulo
			// 2^44. RAM words, {row group, result}:
			//   0 clip matrix    1 texture matrix    2 position matrix
			//   3 4x4 or 4x3 parameters (factor k in RAM k)
			//   4 3x3 parameters (factor k in RAM k + 1: a chain from block 1)
			// and in RAM 3 alone, as steps of the last block:
			//   4 parameter words 0-3    5 raw texture coordinates
			//   6 words 060, 064, 068    7 words 06C-06F
			// Blocks 0-2 add every clock; past a chain's last result they read group 7, which holds 0.
			logic [43:0] vs_d;

			wire         tx_s = (ff_tx1 || fp_txn || t3_d);
			(* preserve, dont_merge *) logic c0_r = 1'b0, tx1_r = 1'b0;

			wire c0_n = f_hs1 || tx_s;

			always_ff @(posedge clk) begin
				c0_r  <= !rst && c0_n;
				tx1_r <= !rst && tx_s;
			end
			wire        tx1 = tx1_r;
			wire        c0_f = c0_r;

			wire        o_c = b_acc == 3'(ACC_LD), o_v = b_acc == 3'(ACC_VLD), o_p = b_acc == 3'(ACC_VLDT);
			wire        o_t = b_acc == 3'(ACC_ADD), o_n = b_acc == 3'(ACC_ADDM), o_a = b_acc == 3'(ACC_VADD);
			wire        c0 = c0_f || o_c || o_v || o_p && s_ch && !s_33;
			wire        c1 = o_p && s_33;
			wire        s0 = o_p && !s_ch || o_t;
			logic       sg;
			wire        s1 = s0 || o_n || o_a && sg;
			wire  [1:0] cg = {o_v && b_mb == 2'(MB_QB) || o_p, tx1 || o_p};

			wire        cx = tx1 ? tx_n || tx_v : o_p && s_m12;

			logic [5:0] a0_q, a1_q, a2_q;
			logic [2:0] sa;
			wire ae = &a0_q[1:0];
			wire [5:0] a0 = c0 ? {cx, 1'b0, cg, 2'd0} :
				c1 ? {4'b0100, 2'd1} : {a0_q[5], a0_q[4:2] | {3{ae}}, a0_q[1:0] + 2'd1};
			wire [5:0] a1 = c1 ? {4'b0100, 2'd0} : a0_q;
			wire [2:0] sn = s0 ? {o_t, 2'd0} : sa;
			wire [4:0] ra[4];
			assign ra[0] = a0[4:0],
				ra[1] = a1[4:0],
				ra[2] = a1_q[4:0],
				ra[3] = s1 ? {1'b1, sn[2], 1'b0, sn[1:0]} : a2_q[4:0];
			assign ds_k = a0[1:0];
			logic c0_q, e1_q, e2_q, en, ac;
			wire e1 = c1 || c0_q;
			always_ff @(posedge clk) begin
				a0_q <= a0;
				a1_q <= a1;
				a2_q <= {!(a1_q[4] && a1_q[2]), a1_q[4] || a1_q[5], a1_q[3:0]};
				c0_q <= c0;
				e1_q <= e1;
				e2_q <= e1_q;
				if (s1) sa <= {sn[2], sn[1:0] + 2'd1};
				if (s0 || c0 || c1) sg <= s0;
				en <= s1 || a2_q[5];
				ac <= o_a && sg;
			end

			// The RAMs' copies of register-file words, one a clock.
			wire         hs = ffw_m && fft_m;
			logic        tp;
			logic [15:0] tr;  // a TEXCOORD's T, written after its S
			wire  [ 3:0] wn = ln_wa[3:0];
			wire         w_ct = ln_we && (ln_wa[10:4] == FF_A_CLIP[10:4] || ln_wa[10:4] == FF_A_TEX[10:4]);
			wire         w_p = ln_we && ln_wa[10:4] == FF_A_POS[10:4];
			wire         w_t = ln_we && ln_wa[10:4] == FU_A_T[10:4] && (wn[1:0] == 2'd0 || wn[3:2] == 2'd3);
			wire         w_r = ln_we && ln_wa[10:1] == FF_A_RAWTC[10:1];
			wire         w_m = sm_we && (!s_ch ? sm_wa[3:2] == 2'd0 : !s_33 || sm_r != 2'd3);
			wire         wl = w_ct || w_p || w_t || w_r || w_m;
			wire         tg = tp && !hs && !wl;
			wire  [15:0] wh = hs ? ffd_m[15:0] : tr;
			wire  [31:0] wd = hs || tg ? {{4{wh[15]}}, wh, 12'd0} : rf_wd;
			logic [ 1:0] wk;
			logic [ 4:0] wa;
			always_comb begin
				wk = 2'd3;
				wa = {3'd5, 1'b0, !hs && (!w_r || wn[0])};
				if (w_ct) begin
					wk = wn[3:2];
					wa = {2'b00, ln_wa[4], wn[1:0]};
				end
				if (w_p) begin
					wk = wn[1:0];
					wa = {3'd2, wn[3:2]};
				end
				if (w_t) wa = wn[3:2] == 2'd3 ? {3'd7, wn[1:0]} : {3'd6, wn[3:2]};
				if (w_m) begin
					wk = !s_ch ? 2'd3 : sm_c + 2'(s_33);
					wa = !s_ch ? {3'd4, sm_wa[1:0]} : {s_33 ? 3'd4 : 3'd3, sm_r};
				end
			end
			always_ff @(posedge clk) begin
				tp <= !rst && (hs || tp && !tg);
				if (hs) tr <= ffd_m[31:16];
			end
			wire [3:0][31:0] dv;
			genvar k;
			for (k = 0; k < 4; k++) begin : g_m
				gpu3d_lram #(
					.W (32),
					.AW(5),
					.FE(1'b1),
					.Z (1'b1)
				) u_dm (
					.clk,
					.we   ((hs || tg || wl) && wk == 2'(k)),
					.waddr(wa),
					.wdata(wd),
					.raddr(ra[k]),
					.rdata(dv[k])
				);
			end
			logic [43:0] dm;
			logic [16:0] dx;
			gpu3d_lchain u_c (
				.clk,
				.v (dv),
				.w (lw),
				.ew({s1 || e2_q, e1_q, e1, c0}),
				.en,
				.ac,
				.m (dm),
				.x (dx)
			);
			assign vs_d = {dm[43:27] + dx, dm[26:0]};

			wire [43:0] vs = vs_d;
			assign f_rsum = vs;
			assign tx_t0f = tx_v ? vs[39:24] : tx_n ? vs[36:21] : vs[27:12];

			logic [31:0] vx_l;
			always_ff @(posedge clk) vx_l <= xsh_n[2] ? {{16{vs[39]}}, vs[39:24]} : vs[43:12];
			assign vx_q = vx_l;

		end
	endgenerate

	// The sort tables, operated by out KEY in stage M (SM_* in gpu3d_gxu_pkg): a read is addressed by R, a
	// write goes to the entry last read (or polygon np). BL: list head per bucket; CT: count per bucket; NX,
	// YB: per polygon. stag marks BL and CT entries of the current frame, so they need no clearing.
	wire  smo = !rst && out_m == O_KEY;
	wire  s_rb = smo && sm_m == 3'(SM_RB);
	wire  s_rp = smo && sm_m == 3'(SM_RP);
	wire  s_cm = smo && sm_m == 3'(SM_COMMIT);
	wire  s_so = smo && sm_m == 3'(SM_SOW);
	wire  s_wc = smo && (sm_m == 3'(SM_WCT) || sm_m == 3'(SM_SOW));
	wire  s_wb = smo && (sm_m == 3'(SM_WBL) || sm_m == 3'(SM_COMMIT));
	wire  s_sd = smo && sm_m == 3'(SM_SOD);
	logic stag;
	logic [8:0] ab, ac;
	logic [10:0] ap;
	logic [11:0] bl_q;
	logic [12:0] ct_q;
	logic [10:0] nx_q;
	logic [ 8:0] yb_q;
	wire         bl_ok = bl_q[11] == stag;
	wire  [10:0] head = bl_ok ? bl_q[10:0] : 11'h7FF;
	gpu3d_ram_re #(
		.W (12),
		.AW(9)
	) u_bl (
		.clk,
		.we   (s_wb),
		.waddr(ab),
		.wdata({stag, np_r[10:0]}),
		.re   (s_rb),
		.raddr({R[16], R[7:0]}),
		.rdata(bl_q)
	);
	gpu3d_ram_re #(
		.W (13),
		.AW(9)
	) u_ct (
		.clk,
		.we   (s_wc),
		.waddr(ac),
		.wdata({stag, R[11:0]}),
		.re   (s_rb),
		.raddr({R[16], R[15:8]}),
		.rdata(ct_q)
	);

	gpu3d_ram_re #(
		.W (20),
		.AW(11)
	) u_ny (
		.clk,
		.we   (s_cm),
		.waddr(np_r[10:0]),
		.wdata({ac, head}),

		.re   (s_rp),
		.raddr(R[10:0]),
		.rdata({yb_q, nx_q})
	);

	// Read data for the adder: s_bl's bit 31 marks another tag's bucket, s_nx's the end of a list.
	assign s_bl = {!bl_ok, 20'd0, head};
	assign s_ct = ct_q[12] == stag ? {20'd0, ct_q[11:0]} : 32'd0;
	logic [11:0] s_nx_r;

	always_ff @(posedge clk) s_nx_r <= {&nx_q, nx_q};

	assign s_nx = {s_nx_r[11], 20'd0, s_nx_r[10:0]};
	assign s_yb = {yb_q[8], 14'd0, yb_q[8], yb_q[7:0], 8'd0};
	always_ff @(posedge clk) begin
		so_we   <= s_so;
		so_done <= s_sd && R[0];
		if (s_so) begin
			so_pos <= R[10:0];
			so_idx <= ap;
		end
		if (s_rb) begin
			ab <= {R[16], R[7:0]};
			ac <= {R[16], R[15:8]};
		end
		if (s_rp) ap <= R[10:0];
		if (rst) stag <= 1'b0;
		else if (s_sd) stag <= !stag;
	end

	// M: outputs
	assign po_wv    = !rst && fu_ow;
	assign po_wk    = fu_owk;
	assign po_wd    = fu_owd;
	assign mrd_data = R;
	assign mrd_cap  = out_m == O_MRES;

	// a record's polygon index, taken at its header: the commit may run beside its beats
	logic [10:0] pidx;
	always_ff @(posedge clk) if (fu_hcap) pidx <= np_r[10:0];

	assign po_index = pidx;

	assign sort_n   = np_r;
	always_ff @(posedge clk) begin
		oc_valid  <= 1'b0;
		ovf_set   <= 1'b0;
		swap_ack  <= 1'b0;
		sort_go   <= 1'b0;
		test_done <= 1'b0;
		mrd_ack   <= 1'b0;
		if (rst) begin
			po_valid <= 1'b0;
			np_r     <= 12'd0;
			nv_r     <= 13'd0;
			nu_r     <= 14'd0;
			cnp      <= 12'd0;
			cnv      <= 13'd0;
			cm_ovr   <= 1'b0;
			cm_ref   <= 1'b0;
			box_r    <= 1'b0;
		end else begin
			if (po_valid && po_ready) po_valid <= 1'b0;
			case (out_m)
				O_O0:    ;
				O_O1:    ;
				O_O2:    ;
				O_O3:    ;
				O_PUSHH: ;
				O_PUSHV: ;
				O_KEY:   ;

				O_NPNV:
				if (!(sm_m == 3'd1)) begin
					np_r <= 12'd0;
					nv_r <= 13'd0;
					nu_r <= 14'd0;
				end

				O_OC: begin
					oc_valid <= 1'b1;
					oc_rej   <= R[4];
					oc_quad  <= R[3:0] == 4'd4;
				end
				O_SWAP: begin
					swap_ack <= 1'b1;
					sort_go  <= 1'b1;
				end
				O_BOX:   box_r <= bx_vis;
				O_TDONE: test_done <= 1'b1;
				O_MRES:  mrd_ack <= 1'b1;
				O_OVF:   ovf_set <= 1'b1;
				default: ;
			endcase

			if (fu_push) begin
				po_valid <= 1'b1;
				po_type  <= fu_pt;
			end
			if (cm_o && !cm_ovr) begin
				np_r <= np_r + 12'd1;
				nv_r <= nv_r + 13'(cm_inc);
				nu_r <= nu_r + 14'(cm_use);
			end
			begin
				if (cm_o) begin
					cnp <= cnp + 12'd1;
					cnv <= cnv + 13'(cm_inc);
				end else if (out_m == O_NPNV && sm_m != 3'd1) begin
					cnp <= 12'd0;
					cnv <= 13'd0;
				end
				cm_ovr <= out_m == O_OVF || cm_ovr && !cm_o;

				if (cm_o) cm_ref <= cm_ovr;
				if (cm_o && !cm_ovr && nu_full && !cm_more) ovf_set <= 1'b1;

			end
		end
	end

endmodule
