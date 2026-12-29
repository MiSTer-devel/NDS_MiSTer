// Line tag store of a direct-mapped cache: each line's tag word and valid bit
// in one M10K word. The client keeps the data RAM and the fill engine. rst
// sweeps every entry to invalid, one per cycle; lookups miss meanwhile.
// l_tag holds WAYS tags side by side (TW / WAYS bits each).
//
//   - lookup: l_idx this cycle; l_v and l_tag the next (both as before this
//     edge's writes);
//   - check: c_idx this cycle; the next, c_v is the valid state after this
//     edge's writes, and c_hit that one of the tags read matches inv_tag,
//     which the caller holds then;
//   - fill: while f_busy, lookups and checks of f_idx miss; f_end writes f_tag
//     and makes the line valid;
//   - inv: line inv_idx (the one checked last cycle) is invalid from the next
//     edge. There is one write port: an invalidation that meets a fill end
//     waits in a CQ-entry queue, seen as invalid meanwhile; a fill end drops
//     queued invalidations of its line.
//
// Lookup and check share one true dual-port M10K, double-pumped on clk2
// (2 x clk, phase 0, same PLL). Port A, on clk, is the lookup's read. Port B
// reads c_idx at the clk edge E and writes at E + 1/2 what edge E decided, so
// both reads at E see every earlier write and not this one. ph (on clk2) is 1
// before the middle edge.
module nds_lcache #(
	parameter int LB   = 7,
	parameter int TW   = 16,
	parameter int CQ   = 1,
	parameter int WAYS = 2
) (
	input  logic          clk,
	input  logic          clk2,  // 2 x clk, phase 0
	input  logic          rst,
	input  logic [LB-1:0] l_idx,
	output logic          l_v,   // valid as before the edge that read it
	output logic          l_m,   // masked (fill, queued inv, sweep): l_v = 0 says nothing about the line
	output logic [TW-1:0] l_tag,
	// check
	input  logic [LB-1:0] c_idx,
	output logic          c_v,
	output logic          c_hit,  // valid, and a tag matches inv_tag
	// fill
	input  logic          f_busy,
	input  logic [LB-1:0] f_idx,
	input  logic          f_end,
	input  logic [TW-1:0] f_tag,
	// invalidate one line
	input  logic          inv,
	input  logic [LB-1:0] inv_idx,
	input  logic [TW-1:0] inv_tag
);

	localparam int VW = 1;
	localparam int N  = 1 << LB;

	// ---- RAM (powers up 0: every line invalid)
	localparam int EW = VW + TW;

	logic          we;  // the write: {wv, wt} at wa
	logic [LB-1:0] wa;
	logic [TW-1:0] wt;
	logic [VW-1:0] wv;
	logic [LB-1:0] ra;
	logic [EW-1:0] rq, rq2, mq, mq2;
	// the write port B makes this edge: the one decided at the last edge
	logic          ww;
	logic [LB-1:0] wwa;
	logic [EW-1:0] wwd;
	logic f1, f2;
	logic [EW-1:0] fd;
	// the last edge's write (also forwarded to the check)
	logic          lw_v = 1'b0;
	logic [LB-1:0] lw_a;
	logic [VW-1:0] lw_d;
	logic [TW-1:0] lw_t;

	assign ww  = lw_v;
	assign wwa = lw_a;
	assign wwd = {lw_d, lw_t};

	always_ff @(posedge clk) begin
		// Pumped WLATE writes committed on the preceding middle edge:
		// the read already sees the word that the plain store forwards.
		f1 <= 1'b0;
		f2 <= 1'b0;
		fd <= '0;
	end

	logic check_match;
	function automatic logic way_match(input logic [TW-1:0] a, input logic [TW-1:0] b);
		logic m;
		m = 1'b0;
		for (int w = 0; w < WAYS; w++) if (a[w*(TW/WAYS)+:TW/WAYS] == b[w*(TW/WAYS)+:TW/WAYS]) m = 1'b1;
		return m;
	endfunction

	logic tg = 1'b0, tq = 1'b0, ph = 1'b0;

	logic [EW-1:0] qb, hb;
	logic hm;
	logic tn = 1'b0;
	always_ff @(posedge clk) tg <= !tg;

	always_ff @(negedge clk2) tn <= tg;

	wire td = tn;  // the toggle as clk2's registers take it
	always_ff @(posedge clk2) begin
		tq <= td;
		ph <= td == tq;

		if (ph) begin
			begin
				// Read issued at the preceding coincident edge. Only the tag
				// compare's result crosses the second half cycle, not the wide tag.
				hb <= {qb[EW-1:TW], {TW{1'b0}}};
				hm <= way_match(qb[TW-1:0], inv_tag);
			end
		end
	end
	gpu3d_tdp2c u_m (
		.clk_a (clk),
		.a_addr(ra),
		.a_q   (mq),
		.clk_b (clk2),
		.b_addr(ph ? wwa : c_idx),
		.b_we  (ph && ww),
		.b_d   (wwd),
		.b_q   (qb)
	);
	assign mq2         = hb;
	assign check_match = hm;

	assign rq          = f1 ? fd : mq;

	assign rq2         = f2 ? fd : mq2;

	wire  [VW-1:0] rq_v = rq[EW-1:TW];
	wire  [TW-1:0] rq_t = rq[TW-1:0];
	wire  [VW-1:0] rq2_v = rq2[EW-1:TW];

	// ---- state
	logic [VW-1:0] cur = VW'(1);  // the valid code
	logic          sw_on = 1'b0;  // sweep reading
	logic          sw_wv = 1'b0;  // sweep writing back the entry read last cycle
	logic [LB-1:0] sw_wa;
	logic [LB-1:0] sp = '0;  // sweep pointer
	logic          pend = 1'b0;
	// the invalidation queue
	logic [CQ-1:0] qv = '0;
	logic [LB-1:0] qa                                                            [CQ];
	logic [TW-1:0] qt                                                            [CQ];

	function automatic logic queued(input logic [LB-1:0] a);
		for (int i = 0; i < CQ; i++) if (qv[i] && qa[i] == a) return 1'b1;
		return 1'b0;
	endfunction

	// ---- the write port: fill end, then the queue's head, then a new
	// invalidation, then the sweep
	logic qh_v;
	int   qh;
	always_comb begin
		qh_v = 1'b0;
		qh   = 0;
		for (int i = CQ - 1; i >= 0; i--)
		if (qv[i]) begin
			qh_v = 1'b1;
			qh   = i;
		end
	end

	logic [LB-1:0] cq_a;
	wire  [TW-1:0] c_tnow = (lw_v && lw_a == cq_a) ? lw_t : inv_tag;
	always_comb begin
		we = 1'b0;
		wa = f_idx;
		wt = f_tag;
		wv = '0;
		if (f_end) begin
			we = 1'b1;
			wv = cur;
		end else if (qh_v) begin
			we = 1'b1;
			wa = qa[qh];
			wt = qt[qh];
		end else begin
			if (sw_wv) begin
				we = 1'b1;
				wa = sw_wa;
				wt = rq_t;
			end else begin
				we = inv;
				wa = inv_idx;
				wt = c_tnow;
			end
		end
		// every write takes f_tag: an invalid entry's contents do not matter
		wt = f_tag;

	end
	assign ra = (sw_on ? sp : l_idx);

	// ---- lookup: masks as they were before the edge
	logic          lm_q;
	logic [VW-1:0] lc_q;
	always_ff @(posedge clk) begin
		lm_q <= (f_busy && f_idx == l_idx) || queued(l_idx) || sw_on || sw_wv || pend;
		lc_q <= cur;
	end
	assign l_v   = !lm_q && rq_v == lc_q && lc_q != '0;
	assign l_m   = lm_q;

	assign l_tag = rq_t;

	// ---- check: the valid state now, the tag as read
	always_ff @(posedge clk) cq_a <= c_idx;
	wire [VW-1:0] cvs = (lw_v && lw_a == cq_a) ? lw_d : rq2_v;
	assign c_v   = cvs == cur && !(f_busy && f_idx == cq_a) && !queued(cq_a) && !sw_on && !sw_wv && !pend;

	assign c_hit = c_v && check_match;

	logic [CQ-1:0] inv_alloc, qv_base;
	always_comb begin
		logic picked;
		picked    = 1'b0;
		inv_alloc = '0;
		qv_base   = qv;
		for (int i = 0; i < CQ; i++) begin
			if (f_end && qa[i] == f_idx) qv_base[i] = 1'b0;
			if (!f_end && qh_v && qh == i) qv_base[i] = 1'b0;
			if (!picked && !qv[i]) begin
				picked       = 1'b1;
				inv_alloc[i] = (f_end || qh_v) && !(f_end && inv_idx == f_idx);
			end
		end
	end
	always_ff @(posedge clk) begin
		lw_v <= we;
		lw_a <= wa;
		lw_d <= wv;
		lw_t <= wt;

		begin
			qv <= qv_base | ({CQ{inv}} & inv_alloc);
			// (the payload of an entry not marked valid does not matter)
			for (int i = 0; i < CQ; i++)
			if (inv_alloc[i]) begin
				qa[i] <= inv_idx;
				qt[i] <= c_tnow;
			end
		end
		begin
			// the sweep reads entry sp and writes it back invalid the next cycle
			sw_wv <= sw_on;
			sw_wa <= sp;
			if (sw_on) begin
				sp <= sp + 1'b1;
				if (sp == LB'(N - 1)) sw_on <= 1'b0;
			end
			if (rst) begin
				sw_on <= 1'b1;
				sp    <= '0;
			end
		end
		if (rst) for (int i = 0; i < CQ; i++) qv[i] <= 1'b0;
	end

endmodule
