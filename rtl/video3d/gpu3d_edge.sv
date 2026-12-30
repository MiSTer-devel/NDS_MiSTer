// One polygon edge at line y, as the DS sets it up: the slope (X-major or Y-major, x at y) and W, Z, colour
// and texture coordinates interpolated along the edge. gpu3d_front uses two instances as a pipeline: STAGE 1
// walks the vertices and forms the slope, x and the perspective factor's operands, and hands over (ho) to
// STAGE 2, which interpolates. STAGE 0 is both in one. A polygon takes the left slope (side 0) and the right
// one (side 1). One 27x27 multiplier, a reciprocal ROM for (1<<18)/ylen and (1<<22)/ylen, and a divider
// shared with the span stage for the perspective factor and the antialias coverage step.
module gpu3d_edge #(
	parameter bit DS_LIN17 = 1'b1,
	parameter int STAGE    = 0,
	parameter bit WL0      = 0,
	parameter bit PFE      = 0,
	parameter int HW       = 432,
	parameter int BKW      = 2,
	parameter bit TOONR    = 1'b1,
	parameter bit YNW      = 1'b1
) (
	input  logic            clk,
	input  logic            rst,
	output logic [     7:0] lr_addr,   // the reciprocal table address (ylen), read registered
	output logic            rom_take,  // the (1<<26)/n table address, read registered
	output logic [     9:0] rom_n,
	input  logic [    26:0] rom_qx,
	input  logic [    37:0] lr_qx,
	// vertex records of the polygon banks, written by the input stage
	input  logic            vm_we,
	input  logic [ BKW+3:0] vm_waddr,
	input  logic [   115:0] vm_wdata,
	// polygon to set up
	input  logic            start,
	input  logic            side,   // 0 left slope, 1 right slope
	input  logic [ BKW-1:0] bank,
	input  logic [     7:0] y,
	input  logic            wbuf,
	input  logic            aa,     // coverage step needed (DISP3DCNT antialiasing)
	input  logic            facing,
	input  logic            dummy,  // single-line polygon: vertex dv only
	input  logic            toon,   // toon/highlight polygon: item 7 too
	input  logic [     3:0] nv,
	input  logic [     3:0] vtop,
	input  logic [     3:0] vbot,
	// The divider, owned by gpu3d_front and shared with the span stage: ask with dv_start once dv_gnt, and
	// the result is read while dv_busy is low.
	input  logic [     3:0] dv,
	output logic            dv_start,
	output logic [31+YNW:0] dv_num,    // STAGE 1: a wire, taken by the divider at dv_start
	output logic [    24:0] dv_den,
	input  logic            dv_gnt,
	input  logic            dv_busy,
	input  logic [    17:0] dv_q,
	output logic [     3:0] vys_ra,    // vertex y table (MLAB in the input stage)
	input  logic [     7:0] vys_q,     // read combinationally at vys_ra
	output logic [     3:0] vys_ra_n,  // vys_ra as the next clock has it
	output logic            busy,
	output logic            fin,       // STAGE 2: the edge's last clock (ready for hi_valid the next)
	// slope state at y
	output logic        [    26:0] inc,
	output logic                   neg,
	output logic                   xmaj,
	output logic signed [    31:0] dx,
	output logic        [     9:0] xval,
	output logic        [     9:0] xlen,
	output logic        [     9:0] xcovinc,
	output logic        [     7:0] ylen,
	output logic        [     8:0] vbx,  // x of the edge's lower vertex
	// interpolated at y
	output logic [    15:0] w,
	output logic [    23:0] z,
	// STAGE 1 -> 2: the edge's state once stage 1 is done
	output logic            ho_valid,
	input  logic            ho_ready,
	output logic [  HW-1:0] ho,
	// STAGE 1 -> 2 for prefetch: the edge's vertices {bank, cur, nxt} once the walk is done
	input  logic            hi_valid,
	input  logic [  HW-1:0] hi,
	output logic            pfo_v,
	// the item written this clock (k 1-5: r g b s t)
	output logic [ BKW+7:0] pfo_idx,
	output logic            it_we,
	output logic [     3:0] it_k,
	output logic [    16:0] it_v,
	input  logic            pfi_v,
	input  logic [ BKW+7:0] pfi_idx
);
	function automatic [8:0] v_x(input [115:0] v);
		v_x = v[8:0];
	endfunction
	function automatic [7:0] v_y(input [115:0] v);
		v_y = v[16:9];
	endfunction
	function automatic [23:0] v_z(input [115:0] v);
		v_z = v[40:17];
	endfunction
	function automatic [15:0] v_w(input [115:0] v);
		v_w = v[56:41];
	endfunction
	// attribute k (0-2 colour, 3 s, 4 t) as a 17-bit signed value
	function automatic signed [16:0] v_a(input [115:0] v, input [2:0] k);
		case (k)
			3'd0:    v_a = {8'b0, v[65:57]};
			3'd1:    v_a = {8'b0, v[74:66]};
			3'd2:    v_a = {8'b0, v[83:75]};
			3'd3:    v_a = {v[99], v[99:84]};
			default: v_a = {v[115], v[115:100]};
		endcase
	endfunction

	function automatic [3:0] vstep(input [3:0] i, input plus, input [3:0] n);
		if (plus) vstep = (i + 4'd1 >= n) ? 4'd0 : i + 4'd1;
		else vstep = (i == 0) ? n - 4'd1 : i - 4'd1;
	endfunction

	// vertex records (a copy per edge unit). Stage 2 stores them packed to 74 bits.
	logic [BKW+3:0] vm_raddr;
	logic [  115:0] vm_rdata;
	logic [115:0] vm_ram, vm_q;
	localparam bit PACK_VTX = STAGE == 2;
	localparam int VW = PACK_VTX ? 74 : 116;
	logic [VW-1:0] vm_write, vm_read;
	generate
		if (PACK_VTX) begin : g_vtx_pack
			assign vm_write = {
				vm_wdata[115:84],
				vm_wdata[83:79],
				vm_wdata[75],
				vm_wdata[74:70],
				vm_wdata[66],
				vm_wdata[65:61],
				vm_wdata[57],
				vm_wdata[40:17]
			};
			assign vm_ram = {
				vm_read[73:42],
				vm_read[41:37],
				{4{vm_read[36]}},
				vm_read[35:31],
				{4{vm_read[30]}},
				vm_read[29:25],
				{4{vm_read[24]}},
				16'd0,
				vm_read[23:0],
				17'd0
			};

		end else begin : g_vtx_full
			assign vm_write = vm_wdata;
			assign vm_ram   = vm_read;
		end
	endgenerate
	gpu3d_ram #(
		.W    (VW),
		.AW   (BKW + 4),
		.STYLE("M10K")
	) u_vtx (
		.clk,
		.we   (vm_we),
		.waddr(vm_waddr),
		.wdata(vm_write),
		.raddr(vm_raddr),
		.rdata(vm_read)
	);
	always_ff @(posedge clk) vm_q <= vm_ram;
	assign vm_rdata = vm_q;

	// ylen - 1, presented in X_L2
	logic [26:0] rom_q;

	assign rom_q = rom_qx;

	// ceil(2^37/ylen) for the linear factor, read from X_C on and registered
	logic [37:0] lr_q;
	logic [37:0] lr_qr;
	always_ff @(posedge clk) lr_qr <= lr_q;
	assign lr_addr = ylen;

	assign lr_q    = lr_qx;

	// States that add or compare on a product wait a clock (mw) and use it registered (m_pr), so no path runs
	// multiplier -> adder -> register.
	logic [26:0] m_a, m_b;
	wire  [53:0] m_p;
	logic [53:0] m_pr;
	logic        mw;

	typedef enum logic [4:0] {
		X_IDLE,
		X_WALK,
		X_L0,
		X_LW,
		X_L1,
		X_L2,
		X_C,
		X_D,
		X_E,
		X_F,
		X_G,
		X_H,
		X_Z,
		X_Z1,
		X_Z2,
		X_Z3,
		X_YF,
		X_IP,
		X_IL,
		X_FIN,
		X_HO,
		X_BW,
		X_BL0,
		X_BLW,
		X_BL1,
		X_BL2    // STAGE 2: its vertices (prefetch wait, reads)
	} xstate_t;
	xstate_t         xs;

	logic    [  8:0] y_delta;
	logic    [115:0] va;
	assign y_delta  = 9'(v_y(vm_rdata)) - 9'(v_y(va));
	assign rom_n    = {y_delta == 0, y_delta};
	assign rom_take = xs == X_L2;
	// STAGE 1 never reaches X_Z .. X_IL, X_FIN or X_BW .. X_BL2, and STAGE 2 never reaches X_WALK .. X_H or
	// X_HO: those case arms are gated by STAGE so synthesis drops the datapath from the half that never runs
	// it.

	logic           sd;  // side, latched at start
	logic [BKW-1:0] sbank;  // STAGE 1: bank, latched at start
	// STAGE 2: the vertices it reads ({bank, cur, nxt}), prefetched or at the start. While pf_ok is set,
	// va/vb hold the vertices of ld_idx.
	logic [BKW+7:0] ld_idx, b_idx;
	logic [2:0] pf_st;
	logic       pf_ok;
	// STAGE 2: the polygon's flags as handed over (the inputs move on)
	logic l_wbuf, l_aa, l_toon;
	// WL0: stage 1 may start the next edge in the clock stage 2 reads this one's handover, when the front's
	// polygon inputs are already the next polygon's: wbuf, aa and toon are latched at the start.
	logic s1_wbuf, s1_aa, s1_toon;
	wire wbuf_i = WL0 ? s1_wbuf : wbuf;
	wire aa_i = WL0 ? s1_aa : aa;
	wire toon_i = WL0 ? s1_toon : toon;
	wire wbuf_e = STAGE == 2 ? l_wbuf : wbuf_i;
	wire aa_e = STAGE == 2 ? l_aa : aa_i;
	wire toon_e = STAGE == 2 ? l_toon : toon_i;
	wire plus = sd ? ~facing : facing;
	logic [3:0] cur, nxt;
	// vb is the vertex RAM's registered output itself, not a copy. The address stays on nxt until the next
	// start (stage 1) or the next prefetch (stage 2), and every read of vb comes before the data can change.

	wire [115:0] vb = vm_rdata;

	logic [9:0] t_xmin, t_xmax, ix_q;
	logic       xv_go;  // X_E done: xval is formed next clock
	logic [9:0] ixp;  // ix, formed in X_D (the factor's multiply starts from it)
	// STAGE 1 reads ixp itself: its readers come before the next edge's X_D

	wire  [9:0] ix = (STAGE == 1) ? ixp : ix_q;

	logic       sp;  // inc is a special case (no multiply)
	logic       inc_sp1;  // the special inc: 0x40000 (else 0)
	logic       x_coincident;
	logic lin, yf_pend;
	logic        need_lf_q;  // the linear factor still to divide

	// The linear factor comes from the table (X_E), so its division is tied off.
	wire         need_lf = 1'b0;

	wire         lf_pend = 1'b0;

	logic [17:0] lf;  // floor((ix << 17) / ylen)

	logic [31:0] t_den1;
	logic [ 9:0] yf;
	logic [22:0] xrecip;
	logic [26:0] r26;

	// |z1 - z0|, normalised in X_Z1
	logic        cov_pend;
	// interpolation loop: item k issued this clock, item k-1 collected
	logic [ 3:0] k;
	logic c_v, c_direct, c2_v, c2_direct, c_lsh;
	logic [1:0] c_tb, c2_tb;  // a texcoord item's rounding
	logic c2_lsh;  // the item's shift, one stage on
	logic [3:0] c_k, c2_k;
	logic [24:0] c_base, c2_base;

	// Item k along Y: 0 W, 1-5 r g b s t, 6 Z (W-buffer only), 7 red from the vertex colours without their
	// 0xF fill (toon polygons: the DS takes the toon index from it). it_a, it_b are item k's end values,
	// loaded into iab by every assignment to k (timing).
	logic signed [24:0] it_a, it_b;
	logic [49:0] iab;
	logic [15:0] hand_w0, hand_w1;
	wire [15:0] edge_w0 = PACK_VTX ? hand_w0 : v_w(va);
	wire [15:0] edge_w1 = PACK_VTX ? hand_w1 : v_w(vb);
	function automatic [49:0] sel_ab(input [3:0] kv);
		if (kv == 4'd0) sel_ab = {25'(edge_w0), 25'(edge_w1)};
		else if (kv == 4'd6) sel_ab = {25'(v_z(va)), 25'(v_z(vb))};
		else if (kv == 4'd7 || (kv == 4'd1 && toon_e))
			sel_ab = {25'(v_a(va, 3'd0) & ~17'hF), 25'(v_a(vb, 3'd0) & ~17'hF)};
		else sel_ab = {25'(v_a(va, 3'(kv - 4'd1))), 25'(v_a(vb, 3'(kv - 4'd1)))};
	endfunction
	// in stage 2 every iab load is sel_ab of the k being loaded, so one selector serves all
	wire [3:0] k_ip_n = (k == 4'd5 && !wbuf_e) ? 4'd7 : k + 4'd1;

	wire [3:0] k_ld = (xs == X_IP) ? k_ip_n : (lin ? ((wbuf_e && !DS_LIN17) ? 4'd6 : 4'd1) : 4'd0);

	assign it_a = iab[49:25];
	assign it_b = iab[24:0];
	// Stage 2's multiplier subtracts the left value in the DSP pre-adder: it is used only for depth and item
	// interpolation, and the left endpoint already travels with the product in c_base.
	localparam bit STAGE2_PRE_SUB = STAGE == 2;
	generate
		if (STAGE2_PRE_SUB) begin : g_pre_sub
`ifdef ALTERA_RESERVED_QIS
			cyclonev_mac #(
				.operation_mode     ("m27x27"),
				.ax_width           (19),
				.ay_scan_in_width   (26),
				.az_width           (26),
				.result_a_width     (54),
				.operand_source_may ("preadder"),
				.preadder_subtract_a("true"),
				.signed_max         ("true"),
				.signed_may         ("true")
			) u_mul (
				.ax     (m_b[18:0]),
				.ay     (m_a[25:0]),
				.az     ({c_base[24], c_base}),
				.resulta(m_p)
			);
`else
			wire signed [26:0] delta = $signed(m_a) - 27'($signed(c_base));
			assign m_p = delta * $signed(m_b[18:0]);
`endif
		end else begin : g_plain_mul
			assign m_p = m_a * m_b;
		end
	endgenerate
	wire it_lt = it_a < it_b;
	wire [24:0] it_d = it_lt ? 25'(it_b - it_a) : 25'(it_a - it_b);
	wire it_lsh = lin && k != 4'd6;
	wire [17:0]
		it_pf = it_lsh ? (it_lt ? lf : 18'h20000 - lf) : 18'(it_lt ? {1'b0, yf} : 11'd512 - {1'b0, yf});
	// With delta = right - left the ascending fraction works for both orientations. A signed weight covers a
	// fraction outside the edge, where an 18-bit complement would wrap.
	wire [17:0] it_asc = it_lsh ? lf : {8'd0, yf};
	wire it_over = it_lsh ? lf[17] && (|lf[16:0]) : yf[9] && (|yf[8:0]);
	wire [18:0] it_signed = {it_b < it_a && it_over, it_asc};

	wire it_dir = (ylen == 0) || (it_a == it_b);

	// STAGE 1 -> 2 handover: {bank, cur, nxt (stage 2 reads the vertices), ix, ylen, xlen, xmaj, lin,
	// need_lf, yf_pend, yf, lf, xrecip, r26, inc, neg, dx, xval, vbx, wbuf, aa, toon}, then the two vertex Ws
	localparam int HU = BKW + 8 + 10 + 8 + 10 + 1 + 1 + 1 + 1 + 10 + 18 + 23 + 27 + 27 + 1 + 32 + 10 + 9 + 3;
	wire [HU-1:0] ho_control = {
		sbank,
		cur,
		nxt,
		ix,
		ylen,
		xlen,
		xmaj,
		lin,
		need_lf,
		yf_pend,
		yf,
		lf,
		xrecip,
		r26,
		inc,
		neg,
		dx,
		xval,
		vbx,
		wbuf_i,
		aa_i,
		toon_i
	};
	assign ho      = HW'({ho_control, v_w(va), v_w(vb)});

	assign pfo_v   = STAGE == 1 && busy && xs != X_IDLE && xs != X_WALK;
	assign pfo_idx = {sbank, cur, nxt};

	always_comb begin

		if (STAGE == 2)
			vm_raddr = {
				ld_idx[BKW+7:8], (pf_st == 3'd1 || (!PFE && xs == X_BL0)) ? ld_idx[7:4] : ld_idx[3:0]
			};

		else vm_raddr = {bank, (xs == X_L0 || (WL0 && xs == X_WALK)) ? cur : nxt};

	end
	wire dv_idle = !dv_busy && !dv_start;
	assign fin = STAGE == 2 && xs == X_FIN && (!cov_pend || dv_idle);
	wire  [  HU-1:0] hi_u = HU'(hi >> 32);
	// the handed-over edge's vertices ({bank, cur, nxt})
	// DS, W-buffer: in the factor x * w0 / (x * w0 + (ylen - x) * w1), w counts without bit 0; if only w0 is odd,
	// the divisor's w0 is rounded up instead
	wire             w_odd = wbuf_e && va[41] && !vb[41];
	wire  [    31:0] h_den = t_den1 + m_pr[31:0] + (w_odd ? {21'd0, ix, 1'b0} : 32'd0);  // X_H's denominator
	wire  [31+YNW:0] h_num = (32 + YNW)'({t_den1, 9'b0});
	// STAGE 1: the divider's numerator is h_num itself: it is taken only at dv_start, the clock after X_H,
	// and t_den1 changes only in X_F
	logic [31+YNW:0] dv_num_q;

	assign dv_num = (STAGE == 1) ? h_num : dv_num_q;

	// X_F's and X_G's W operands (the factor's denominator weights), from va, vb and wbuf, which hold from
	// X_E to X_G
	wire         w_big = !wbuf_e && (va[56] || vb[56]);  // w bit 15 of either vertex
	logic [15:0] w1x;
	always_comb begin
		logic [15:0] a1;
		a1 = v_w(vb);
		if (w_big) begin

			w1x = a1 >> 8;

		end else begin

			w1x = {a1[15:1], a1[0] && !wbuf_e};
		end
	end

	assign vys_ra = nxt;
	// nxt after this clock (the start, the walk's step)
	always_comb begin
		vys_ra_n = nxt;
		if (!rst && STAGE != 2) begin
			if (xs == X_IDLE && start) vys_ra_n = dummy ? dv : vstep(vtop, side ? ~facing : facing, nv);
			else if (xs == X_WALK && !dummy && y >= vys_q && cur != vbot) vys_ra_n = vstep(nxt, plus, nv);
		end
	end

	// The interpolated item written this clock: item pk = pv (pw), also the it_* outputs
	logic        pw;
	logic [ 3:0] pk;
	logic [24:0] pv;
	always_comb begin
		pw = 1'b0;
		pk = '0;
		pv = '0;
		if (!rst)
			case (xs)
				// item k-2 of X_IP: its product is m_pr, shifted by 17 (linear) or 9
				X_IP:
				if (STAGE != 1 && c2_v) begin
					logic [24:0] p9;
					logic [25:0] ps;
					p9 = c2_lsh ? 25'(m_pr >> 17) : 25'(m_pr >> 9);
					pw = 1'b1;
					pk = c2_k;
					// base + p9 + the texcoord rounding bit (+ 2000h with far ends, else + B00h, before the
					// shift) as one two-operand adder: the bit is the carry in

					ps = {c2_base, 1'b1} + {p9, c2_tb[0] && (&m_pr[16:13]) &&
						(c2_tb[1] || m_pr[12] && (m_pr[11] || m_pr[10] && |m_pr[9:8]))};

					pv = c2_direct ? c2_base : ps[25:1];
				end
				X_IL:    ;
				default: ;
			endcase
	end
	assign it_we = pw;
	assign it_k  = pk;
	assign it_v  = pv[16:0];

	always_ff @(posedge clk) begin
		dv_start <= 1'b0;
		m_pr     <= m_p;
		// The x at y, a clock after X_E from its registered dx: nothing reads xval before the edge is done,
		// and dx, va, neg and the limits hold until the next edge.
		xv_go    <= 1'b0;
		if (xv_go) begin
			logic signed [12:0] xv;
			logic        [13:0] xsum;
			// x0 -+ (dx >>> 18) as one adder: the shifted dx inverted when neg, with neg as the carry in
			xsum = {4'b0, v_x(va), 1'b1} + {13'(dx >>> 18) ^ {13{neg}}, neg};

			xv   = $signed(xsum[13:1]);

			if (xv < $signed({3'b0, t_xmin})) xval <= t_xmin;
			else if (xv > $signed({3'b0, t_xmax})) xval <= t_xmax;
			else xval <= xv[9:0];
		end
		ho_valid <= 1'b0;
		if (rst) begin
			xs   <= X_IDLE;
			busy <= 1'b0;
		end else
			case (xs)
				X_IDLE:
				if (STAGE == 2) begin
					if (hi_valid) begin
						busy <= 1'b1;
						mw   <= 1'b0;

						if (PACK_VTX) begin

							{hand_w0, hand_w1} <= hi[31:0];

						end
						// inc, neg, dx, xval, vbx are kept here until the next edge is taken (gpu3d_front
						// reads them)
						{b_idx, ix_q, ylen, xlen, xmaj, lin, need_lf_q, yf_pend, yf, lf, xrecip, r26, inc,
						 neg, dx, xval, vbx, l_wbuf, l_aa, l_toon} <= hi_u;
						// PFE: the edge arrives prefetched and goes straight on. Stage 1 presents an edge
						// (pfo_v) from its vertex reads on, and stage 2 starts the prefetch in its first free
						// clock, which ends before the take.
						if (PFE) begin
							pf_ok <= 1'b0;
							xs    <= X_Z;
						end else xs <= X_BW;
					end
				end else if (start) begin
					busy    <= 1'b1;
					mw      <= 1'b0;

					sd      <= side;
					sbank   <= bank;
					s1_wbuf <= wbuf;
					s1_aa   <= aa;
					s1_toon <= toon;
					cur     <= dummy ? dv : vtop;
					xs      <= X_WALK;  // (nxt: vys_ra_n, below)
				end
				// STAGE 2 without PFE would read the vertices here; only PFE is built
				X_BW:    ;
				X_BL0:   ;
				X_BLW:   ;
				X_BL1:   ;
				X_BL2:   ;
				X_WALK:
				if (STAGE != 2) begin
					if (!dummy && y >= vys_q && cur != vbot) cur <= nxt;  // (nxt: vys_ra_n, below)
					else xs <= !WL0 ? X_L0 : X_LW;
				end
				X_L0:    if (STAGE != 2) xs <= X_LW;
				X_LW:    if (STAGE != 2) xs <= X_L1;
				X_L1:
				if (STAGE != 2) begin
					va <= vm_rdata;
					xs <= X_L2;
				end
				X_L2:
				if (STAGE != 2) begin
					logic [8:0] x0, x1, lo, hi, distance;
					logic descending, coincident;

					x0         = v_x(va);
					x1         = v_x(vm_rdata);
					descending = x1 < x0;
					coincident = x1 == x0;
					lo         = descending ? x1 : x0;
					hi         = descending ? x0 : x1;
					distance   = hi - lo;
					t_xmin       <= {1'b0, lo};
					t_xmax       <= {1'b0, hi} - 10'(!coincident);
					neg          <= descending;
					x_coincident <= coincident;
					xlen         <= coincident ? 10'd1 : 10'(distance);
					// (y_delta's subtract: rom_n's, the same two y)

					ylen         <= y_delta[7:0];

					vbx          <= x1;

					xs           <= X_C;
				end
				X_C:
				if (STAGE != 2) begin
					// special cases: 0 (ylen 0) or 0x40000 (ylen == xlen != 1), from the registered lengths
					// (timing)
					sp      <= ylen == 0 || ({2'b0, ylen} == xlen && xlen != 10'd1);
					inc_sp1 <= ylen != 0;
					// (1<<18)/ylen and (1<<22)/ylen from the table
					r26     <= rom_q;
					xrecip  <= (ylen != 0 && !wbuf_e) ? 23'(rom_q >> 4) : 23'd0;
					// xlen is 1 for a coincident edge, but its distance is zero in the slope

					m_a     <= x_coincident ? 27'd0 : 27'(xlen);

					m_b     <= 27'(rom_q >> 8);
					xs      <= X_D;
				end
				X_D:
				if (STAGE != 2) begin
					logic [26:0] in;
					logic        xm;
					logic [ 9:0] dy;
					if (!mw) mw <= 1'b1;
					else begin
						mw <= 1'b0;
						in = sp ? (inc_sp1 ? 27'h40000 : 27'd0) : m_pr[26:0];
						inc <= in;
						xm = in > 27'h40000;
						xmaj <= xm;
						// y - y0 once (10 bits, signed) for m_a and ixp
						dy = 10'(y) - 10'(v_y(va));

						m_a <= 27'($signed(dy));

						m_b <= in;
						ixp <= dy + {9'b0, (in >= 27'h40000) && (sd ^ neg)};
						xs  <= X_E;
					end
				end
				X_E:
				if (STAGE != 2) begin
					logic signed [31:0] d;
					logic ln, ny;
					logic [9:0] ixc;
					logic [15:0] a0, a1, n0;
					logic               dinc;
					logic        [14:0] dk;
					logic signed [31:0] di;
					// The slope's initial dx. An X-major edge adds inc when its side and direction differ (sd
					// ^ neg), and the rest is a constant with bits 16:0 clear (dk: bits 31:17; 0x7FFF is
					// -0x20000), so one adder forms it:
					//   sd, X-major:   neg ? 0x60000 : inc - 0x20000 !sd, X-major:  neg ? inc + 0x20000 :
					//   0x20000 Y-major:       neg && inc != 0 ? 0x40000 : 0
					dinc = xmaj && (sd ^ neg);

					if (xmaj) dk = sd ? (neg ? 15'd3 : 15'h7FFF) : 15'd1;

					else dk = (neg && inc != 0) ? 15'd2 : 15'd0;
					di = dinc ? $signed({5'b0, inc}) + $signed({dk, 17'd0}) : $signed({dk, 17'd0});
					if (!mw) mw <= 1'b1;
					else begin
						mw <= 1'b0;
						// DS: an X-major span's start loses its 9 lowest bits before inc is added for the other
						// end, so some lines are a pixel shorter
						d = di + $signed({1'b0, m_pr[30:9], m_pr[8:0] & {9{!xmaj}}});
						dx    <= d;
						xv_go <= 1'b1;  // xval from dx next clock (timing)
						ixc = ixp;  // (y - y0) + io, formed in X_D
						ix_q <= ixc;

						a0 = v_w(va);
						a1 = v_w(vb);
						if (w_big) begin
							// DS: Z-buffer with max(w) >= 0x8000 uses w >> 8, and is linear when those are
							// equal

							ln = a0[15:8] == a1[15:8];

							n0 = a0 >> 8;
						end else begin
							// DS: linear when w bits 0-5 are clear and both are equal; the full w goes into
							// the factor, with the W-buffer without bit 0 (w_odd)
							ln = (a0 == a1) && ((a0 & 16'h3F) == 0);
							n0 = {a0[15:1], a0[0] && !wbuf_e};
						end
						lin <= ln;

						ny = (ylen != 0) && (!ln || wbuf_e);

						yf_pend   <= 1'b0;
						need_lf_q <= 1'b0;
						// floor((ix << 17) / ylen) from the table, every edge
						lf        <= 18'((48'(ixp) * 48'(lr_qr)) >> 20);

						m_a       <= 27'(ixc);
						m_b       <= 27'(n0);
						xs        <= ny ? X_F : (STAGE == 1) ? X_HO : X_Z;
					end
				end
				// perspective factor: num = (x * w0n) << 9, den = x * w0x + (xdiff - x) * w1x
				X_F:
				if (STAGE != 2) begin
					// w0n and w0x are identical, so their product serves den and X_H's numerator
					t_den1 <= m_p[31:0];
					xs     <= X_G;
				end
				X_G:
				if (STAGE != 2) begin

					m_a <= 27'({2'b0, ylen} - ix);
					m_b <= 27'(w1x);
					xs  <= X_H;
				end
				X_H:
				if (STAGE != 2) begin
					logic [31:0] den;
					den = h_den;
					if (!mw) mw <= 1'b1;
					else if ((den == 0 || dv_gnt) && (STAGE != 1 || ho_ready)
						) begin  // waits while the span stage has the divider; STAGE 1: for stage 2
						mw <= 1'b0;
						if (den == 0) yf <= '0;
						else begin
							dv_start <= 1'b1;
							dv_num_q <= h_num;
							dv_den   <= den[24:0];
							yf_pend  <= 1'b1;
						end
						if (STAGE == 1) begin
							// the edge goes to stage 2 (ho is read the next clock, when yf / yf_pend are set)
							ho_valid <= 1'b1;
							busy     <= 1'b0;
							xs       <= X_IDLE;
						end else xs <= X_Z;
					end
				end
				// Z along Y. DS, Z-buffer: whole steps from the upper vertex, the difference times 2^17 / ylen, >> 17
				// and without the lowest 3 bits
				X_Z:
				if (STAGE != 1) begin
					logic [23:0] z0, z1, dz;

					z0 = v_z(va);
					z1 = v_z(vb);
					if (STAGE2_PRE_SUB) begin
						m_a    <= 27'(z1);
						m_b    <= 27'(r26 >> 9);
						c_base <= 25'(z0);
					end else begin
						dz = (z0 < z1) ? z1 - z0 : z0 - z1;

						m_b <= 27'((z0 < z1) ? ix : 10'({2'b0, ylen} - ix));
						begin
							m_a <= 27'(dz);
							m_b <= 27'((z0 < z1) ? lf : 18'h20000 - lf);
						end
					end
					if (wbuf_e) xs <= X_YF;  // W-buffer: Z is perspective
					else if (ylen == 0 || z0 == z1) begin
						z  <= z0;
						xs <= X_YF;
					end else xs <= X_Z3;
				end
				X_Z1:    xs <= X_Z2;
				X_Z2:
				if (STAGE != 1) begin
					z  <= v_z(va) + {m_pr[20:0], 3'd0};
					xs <= X_YF;
				end
				X_Z3:
				if (STAGE != 1) begin
					if (!mw) mw <= 1'b1;
					else begin
						mw <= 1'b0;
						if (STAGE2_PRE_SUB) begin
							// the step / 8, cut toward 0, times the lines
							m_a    <= 27'($signed(m_pr[44:20]) + $signed({1'b0, m_pr[44] && (|m_pr[19:0])}));
							m_b    <= 27'(ix);
							c_base <= '0;
							xs     <= X_Z1;
						end else begin
							z  <= 24'((v_z(va) < v_z(vb) ? v_z(va) : v_z(vb)) + 24'(m_pr >> 17));
							xs <= X_YF;
						end
					end
				end
				X_YF:
				if (STAGE != 1 && (!yf_pend || dv_idle) && (!((aa_e && xmaj) || need_lf) || dv_gnt)) begin
					if (yf_pend) begin
						if (lf_pend) lf <= dv_q;
						else yf <= dv_q[9:0];
					end
					yf_pend <= 1'b0;

					if (need_lf) begin
						// linear factor floor((ix << 17) / ylen), after the perspective one
						need_lf_q <= 1'b0;
						dv_start  <= 1'b1;
						dv_num_q  <= 32'({ix, 17'b0});
						dv_den    <= 25'(ylen);
						yf_pend   <= 1'b1;
					end else begin
						// antialias coverage step (ylen << 10) / xlen, X-major edges only
						cov_pend <= aa_e && xmaj;
						if (aa_e && xmaj) begin
							dv_start <= 1'b1;
							dv_num_q <= {14'b0, ylen, 10'b0};
							dv_den   <= 25'(xlen);
						end
						k    <= 4'd0;
						c_v  <= 1'b0;
						c2_v <= 1'b0;
						if (!STAGE2_PRE_SUB) iab <= sel_ab(4'd0);
						if (lin) begin
							// W is constant on a linear edge; Z (W-buffer) is the one perspective item
							w <= edge_w0;
							k <= (wbuf_e && !DS_LIN17) ? 4'd6 : 4'd1;
							if (!STAGE2_PRE_SUB) iab <= sel_ab((wbuf_e && !DS_LIN17) ? 4'd6 : 4'd1);
						end
						if (STAGE2_PRE_SUB) iab <= sel_ab(k_ld);
						xs <= (lin && !DS_LIN17) ? X_IL : X_IP;
					end
				end
				// perspective: base + ((d * factor) >> 9), one item a clock: item k issued, item k-1's
				// product registered, item k-2 written (pw, above)
				X_IP:
				if (STAGE != 1) begin
					c2_lsh    <= c_lsh;
					c2_tb     <= c_tb;
					c2_v      <= c_v;
					c2_k      <= c_k;
					c2_direct <= c_direct;
					c2_base   <= c_base;
					c_v       <= 1'b0;
					if (k <= 4'd5 || (k == 4'd6 && wbuf_e) || (k == 4'd7 && toon_e && !TOONR)) begin
						m_a      <= STAGE2_PRE_SUB ? 27'(it_b) : 27'(it_d);
						m_b      <= STAGE2_PRE_SUB ? 27'(it_signed) : 27'(it_pf);
						c_v      <= 1'b1;
						c_k      <= k;
						c_lsh    <= it_lsh;
						c_tb     <= gpu3d_pkg::tex_round(it_a[16:0], it_b[16:0], {2'd0, ylen[7:2]}) &
							{2{it_lsh && (k == 4'd4 || k == 4'd5)}};
						c_direct <= STAGE2_PRE_SUB ? (ylen == 0) : it_dir;
						c_base   <= STAGE2_PRE_SUB || it_dir ? it_a : (it_lt ? it_a : it_b);
						k        <= (k == 4'd5 && !wbuf_e) ? 4'd7 : k + 4'd1;
						iab      <= sel_ab(STAGE2_PRE_SUB ? k_ld : (k == 4'd5 && !wbuf_e) ? 4'd7 : k + 4'd1);
					end else if (!c_v) xs <= X_FIN;
				end
				X_IL:    ;
				// STAGE 1, an edge without the perspective division: handed over as from X_H
				X_HO:
				if (STAGE != 2 && ho_ready) begin
					ho_valid <= 1'b1;
					busy     <= 1'b0;
					xs       <= X_IDLE;
				end
				X_FIN:
				if (STAGE != 1 && (!cov_pend || dv_idle)) begin
					// A Y-major side's step is never read (gpu3d_front folds its coverage into the start), so
					// it is not cleared.

					if (cov_pend) xcovinc <= 10'(dv_q);

					cov_pend <= 1'b0;
					busy     <= 1'b0;
					xs       <= X_IDLE;
				end
				default: xs <= X_IDLE;
			endcase

		if (STAGE != 2) nxt <= vys_ra_n;

		// STAGE 2's prefetch: stage 1's edge's vertices into va, vb once this edge no longer reads them (its
		// last item issued, or idle)
		if (STAGE == 2) begin
			logic bfree;
			bfree = xs == X_IDLE || xs == X_FIN ||
				(xs == X_IP && !(k <= 4'd5 || (k == 4'd6 && wbuf_e) || (k == 4'd7 && toon_e && !TOONR)));
			// PFE: items 0-5, [6: W-buffer Z], [7: toon red]. The last one's operands are latched the clock
			// before it is issued, so va/vb are free from two clocks before that.

			if (PFE && xs == X_IP)
				bfree = bfree || k >= ((toon_e && !TOONR) ? (wbuf_e ? 4'd5 : 4'd4) : (wbuf_e ? 4'd4 : 4'd3));

			if (rst) begin
				pf_st <= 3'd0;
				pf_ok <= 1'b0;
			end else
				case (pf_st)

					3'd0:
					if (bfree && pfi_v && !(pf_ok && ld_idx == pfi_idx)) begin

						ld_idx <= pfi_idx;
						pf_ok  <= 1'b0;
						pf_st  <= 3'd1;
					end
					3'd1: pf_st <= 3'd2;  // cur's address out
					3'd2: pf_st <= 3'd3;
					3'd3: begin
						va    <= vm_rdata;
						pf_st <= 3'd4;
					end
					default: begin
						pf_ok <= 1'b1;
						pf_st <= 3'd0;
					end
				endcase
		end

		if (pw)
			case (pk)
				4'd0:    w <= pv[15:0];
				4'd6:    z <= pv[23:0];
				4'd7:    ;
				4'd1:    ;
				4'd2:    ;
				4'd3:    ;
				4'd4:    ;
				default: ;
			endcase
	end
endmodule
