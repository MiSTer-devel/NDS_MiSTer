// The ring of finished 3D lines in external memory. It lets the raster run far ahead of the line the display
// composes (as the DS's 48-line buffer does) with only a few lines on chip.
//  - Write: the final pass fills a 4-line staging RAM; each line then goes out as 32 blocks of 8 words (one
//    pixel a word), line y at BASEW + y * 256 words.
//  - Read: the 2D engine composes line d from a 2-line read buffer (slot d[0]) while line d + 1 is brought
//    into the other slot, from staging if it is still there, else from memory. A line that is not there in
//    time is late.
// A block once requested always completes, also across a frame start.
module nds_g3d_ring #(
	parameter int          YLAG  = 2,
	parameter bit          LLR   = 1'b0,
	parameter int          LC_AT = 3600,
	parameter int          RH_AT = 2800,
	parameter logic [23:0] BASEW = 24'h80000
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        frame_go,   // a frame starts: the last one's lines are dropped
	input  logic        l3d_go,     // the 2D engine starts composing l3d_line
	input  logic [ 7:0] l3d_line,
	input  logic [ 7:0] l3d_raddr,  // the pixel it reads (registered RAM: data next clock)
	output logic [22:0] l3d_rdata,
	output logic [ 8:0] y_lim,      // the last line the store may stream now
	// the read buffer holds line l3d_line (else nds_gpu3d shows the rear plane)
	output logic        l3d_have,
	output logic [ 3:0] st_busy,  // staging slot holds a line not yet written out
	// the raster's final pass: the line it is on, and the line-buffer copy port (ll_*, unused: lc_ok is tied
	// low)
	input  logic [ 7:0] fp_line,
	input  logic        fp_act,
	output logic [ 1:0] ll_slot,
	input  logic        ll_ack,
	input  logic [22:0] ll_q,
	// the final pass: each line's 256 pixels, x ascending
	input  logic        px_valid,
	input  logic [ 7:0] px_x,
	input  logic [ 7:0] px_y,
	input  logic [22:0] px_color,
	// memory port: a block write is 8 consecutive words, one per rg_wack; a block read is held until rg_rack,
	// then 8 rg_rvalid words
	output logic        rg_wreq,
	output logic [23:0] rg_waddr,
	output logic [31:0] rg_wdata,
	input  logic        rg_wack,
	output logic        rg_rreq,
	output logic        rg_hurry,  // the read in progress is the needed line, late in its composition
	output logic [23:0] rg_raddr,
	input  logic        rg_rack,
	input  logic        rg_rvalid,
	input  logic [31:0] rg_rdata,
	// The write FIFO behind the memory port: words written and not popped, and words popped, mod 512. Both
	// come from one view of the pops, so their sum is the words written. The FIFO holds 256.
	input  logic [ 8:0] rg_wfill,
	input  logic [ 8:0] rg_wpcnt,
	// every word written so far has reached memory (lags; drops after a write)
	input  logic  rg_wdrained
);
	// ---- the display side: d is the line being composed (l3d_line is valid the clock after l3d_go)
	logic [7:0] dline;
	logic       d_on;
	logic       go_q;
	always_ff @(posedge clk) begin
		go_q <= !rst && l3d_go;
		if (rst || frame_go) begin
			dline <= 8'd0;
			d_on  <= 1'b0;
		end else if (go_q) begin
			dline <= l3d_line;
			d_on  <= 1'b1;
		end
	end

	// ---- write side
	logic [8:0] wdone;  // lines below wdone are written (into the write FIFO)
	// A fence is out: lines below fn_l are in memory once the FIFO's pop count reaches fn_t.
	logic       fn_v;
	logic [8:0] fn_l, fn_t;
	wire [8:0] fn_rem = fn_t - rg_wpcnt;  // pops still due: at most 256; 0, or 480 and up once passed
	wire       fn_done = fn_rem == 9'd0 || fn_rem[8:5] == 4'b1111;
	logic [8:0] wdone_q, wsafe;  // lines below wsafe have reached memory
	// Staging holds 4 lines (slot = y[1:0]). The raster holds about three lines between the store and its
	// final pass, so the store may stream that far past the last line written.
	logic [3:0] st_full;  // staging slot holds a finished line
	logic [5:0] st_t[4];  // slot s holds line {st_t[s], s}
	logic [3:0] st_pres;  // ... still holds it (finished, not yet overwritten), written out or not

	assign y_lim   = wdone + 9'(3 + YLAG);

	assign st_busy = st_full;
	// the block engine's state
	typedef enum logic [2:0] {
		E_IDLE,
		E_WREQ,
		E_WDAT,
		E_RREQ,
		E_RDAT,
		E_COPY,
		E_LCOPY
	} est_t;
	est_t est;
	logic [4:0] blk;  // the write's block
	logic w_mid;  // the oldest staged line's write paused at block blk
	logic [9:0] sr_a;  // the write's next word {slot, x}
	logic [22:0] st_q;
	// The staging RAM's read is registered and rg_wack may come in E_WDAT's first clock, so the first word of
	// the next block to write is read while the engine is idle.

	wire [9:0] st_ra = rg_wack ? sr_a + 10'd1 : est == E_IDLE ? {wdone[1:0], w_mid ? blk : 5'd0, 3'd0} : sr_a;

	gpu3d_ram #(
		.W (23),
		.AW(10)
	) u_stage (
		.clk,
		.we   (px_valid),
		.waddr({px_y[1:0], px_x}),
		.wdata(px_color),
		.raddr(st_ra),
		.rdata(st_q)
	);

	// ---- read side: slot = line[0] (the arrays keep three entries, two are used)
	logic [2:0] rb_v;  // slot holds rb_y's line, complete
	logic [2:0] rb_p;  // ... as drawn so far (a complete one may replace it)
	logic [7:0] rb_y                                                         [3];
	logic       rd_on;  // a line is being read into slot rd_y[0]
	logic [7:0] rd_y;
	logic [2:0] rk;  // word within the block
	// the next block is asked for and not yet taken / taken, its words due after this block's
	logic ah_q, ah_o;
	logic [4:0] rqb_r;  // the next request's block
	// the next line the display needs: d + 1 while composing d, 0 before the frame's first

	wire  [7:0] need;

	logic [7:0] need_r = 8'd0;
	always_ff @(posedge clk)
		if (rst || frame_go) need_r <= 8'd0;

		else if (go_q) need_r <= l3d_line + 8'd1;

	assign need = need_r;

	// Direct: when the raster's line is the one needed next (and not being read), its pixels also go into the
	// read buffer, so a line finished just in time does not wait for the memory round trip.
	logic       dir;  // the line being written goes in directly
	wire        dir_now = (px_x == 8'd0) ? (px_y == need && !(rd_on && rd_y == need)) : dir;
	wire        rb_we_px = px_valid && dir_now;
	// Copy: a needed line still in staging goes into the read buffer from there, one word a clock. A memory
	// read would first wait for the writes to drain.
	logic [7:0] cp_y;
	logic [1:0] cp_s;

	// the word written this clock (0-255; 256: done). A copy starts sr_a at {its slot, 0} and counts it up.

	wire  [8:0] cp_x = {sr_a[9:8] != cp_s, sr_a[7:0]};

	logic       cp_ab;
	wire        cp_we = est == E_COPY && cp_x != 9'd0 && !cp_ab;
	// lc_*: copy from the raster's line buffer (the word asked for last clock is written now)

	wire  [7:0] lc_y = cp_y;

	wire  [8:0] lc_x = cp_x;
	logic lc_pv, lc_ab, lc_pend;
	logic [ 7:0] lc_px;
	logic [11:0] lc_cnt;  // clocks since the last line's composition began
	wire         lc_we = est == E_LCOPY && lc_pv && !lc_ab && !rb_we_px;

	// v mod 3 (4 = 1 mod 3)
	function automatic [1:0] m3(input [7:0] v);
		logic [3:0] a;
		a  = 4'(v[7:6]) + 4'(v[5:4]) + 4'(v[3:2]) + 4'(v[1:0]);
		a  = 4'(a[3:2]) + 4'(a[1:0]);
		m3 = (a >= 4'd3) ? 2'(a - 4'd3) : a[1:0];
	endfunction

	// the read buffer slot of line v
	function automatic [1:0] rs(input [7:0] v);
		rs = {1'b0, v[0]};
	endfunction
	localparam int RAW = 9;
	wire [1:0] cp_rs = {1'b0, cp_y[0]};
	wire [1:0] lc_rs = {1'b0, lc_y[0]};
	wire [1:0] rd_rs = {1'b0, rd_y[0]};
	wire [1:0] l3_s = rs(l3d_line);

	wire [1:0] lc_y3 = cp_s;
	assign ll_slot = lc_y3;

	// the copy writes word cp_x - 1, read the clock before
	logic [7:0] cp_xq;

	always_ff @(posedge clk) cp_xq <= cp_x[7:0];

	logic [4:0] rblk;
	wire [9:0] rb_wa = rb_we_px ? {rs(
		px_y
	), px_x} : cp_we ? {cp_rs, cp_xq} : lc_we ? {lc_rs, lc_px} : {rd_rs, rblk, rk};
	wire [9:0] rb_ra = {l3_s, l3d_raddr};
	logic drop;
	gpu3d_ram #(
		.W (23),
		.AW(RAW)
	) u_rbuf (
		.clk,
		.we   (rb_we_px || (rg_rvalid && rd_on && !drop) || cp_we || lc_we),
		.waddr(rb_wa[RAW-1:0]),
		.wdata(rb_we_px ? px_color : cp_we ? st_q : lc_we ? ll_q : rg_rdata[22:0]),
		.raddr(rb_ra[RAW-1:0]),
		.rdata(l3d_rdata)
	);
	assign l3d_have = rb_v[l3_s] && rb_y[l3_s] == l3d_line;

	wire [1:0] need_s = rs(need);

	// the line to read or copy next: the needed one (nx2_on and r3_on are tied low)

	wire [7:0] need2 = dline + 8'd2;
	wire nx2_on = 1'b0;
	wire r3_on = 1'b0;
	wire [7:0] tgt = r3_on ? need + 8'd1 : nx2_on ? need2 : need;
	wire [1:0] tgt_s = rs(tgt);
	wire rb_full_tgt = rb_v[tgt_s] && rb_y[tgt_s] == tgt && !rb_p[tgt_s];
	wire rd_ok = tgt < 8'd192 && {1'b0, tgt} < wsafe && !rb_full_tgt && !(dir && px_y == tgt);
	wire cp_ok = tgt < 8'd192 && st_pres[tgt[1:0]] && st_t[tgt[1:0]] == tgt[7:2] && !rb_full_tgt &&
		!(dir && px_y == tgt);
	// The final pass waiting for its staging slot (nds_gpu3d fp_hold): only the ring's writes free it, and a
	// line-buffer copy waiting on the lines it holds would never end.
	wire fp_wait = fp_act && st_full[fp_line[1:0]];

	wire lc_ok = 1'b0;

	// the line-buffer copy's trigger, LC_AT clocks into the composition of the line before the needed one (a
	// line takes 4,260 clocks)
	always_ff @(posedge clk)
		if (rst || !LLR) begin
			lc_cnt  <= 12'd0;
			lc_pend <= 1'b0;
		end else begin
			if (l3d_go) lc_cnt <= 12'd0;
			else if (lc_cnt != 12'hFFF) lc_cnt <= lc_cnt + 12'd1;
			if (l3d_go || frame_go || (est == E_IDLE && lc_pend && lc_ok)) lc_pend <= 1'b0;
			else if (lc_cnt == 12'(LC_AT)) lc_pend <= 1'b1;
		end

	// ---- the block engine

	wire [1:0] w_slot = sr_a[9:8];

	wire [2:0] w = sr_a[2:0];
	wire [9:0] sr_a1 = sr_a + 10'd1;
	// a read of the needed line waits or runs
	wire       r_pend = ((rd_on && !drop) || cp_ok || rd_ok);
	assign rg_wreq  = est == E_WDAT;
	assign rg_waddr = BASEW + {8'd0, st_t[w_slot], w_slot, blk, w};
	assign rg_wdata = {9'd0, st_q};
	assign rg_rreq  = est == E_RREQ || ah_q;
	logic [11:0] rh_n;  // clocks since the last line's composition began
	// rh_n >= RH_AT, as logic without a carry chain
	function automatic logic rh_late(input logic [11:0] v);
		logic [11:0] k;
		logic        r;
		k = 12'(RH_AT);
		r = 1'b1;
		for (int i = 0; i < 12; i++) r = k[i] ? v[i] && r : v[i] || r;

		return r;
	endfunction
	always_ff @(posedge clk) begin
		if (rst || l3d_go) rh_n <= 12'd0;
		// stops at RH_AT
		else if (!rh_late(rh_n)) rh_n <= rh_n + 12'd1;

		rg_hurry <= !rst && d_on && rd_on && rd_y == need && rh_late(rh_n);

	end

	wire [4:0] rqb = rqb_r;

	wire       ah_go = r_pend && rqb != 5'd0 && !drop && !lc_pend && !frame_go;
	assign rg_raddr = BASEW + {8'd0, rd_y, rqb, 3'd0};

	always_ff @(posedge clk) begin
		if (rst) begin
			wdone   <= 9'd0;
			wdone_q <= 9'd0;
			wsafe   <= 9'd0;
			st_full <= 4'b0000;
			rb_v    <= 3'b000;
			rd_on   <= 1'b0;
			est     <= E_IDLE;
			drop    <= 1'b0;
			dir     <= 1'b0;
			rb_p    <= 3'b000;
			st_pres <= 4'b0000;
			w_mid   <= 1'b0;
			fn_v    <= 1'b0;
			ah_q    <= 1'b0;
			ah_o    <= 1'b0;
		end else begin
			wdone_q <= wdone;
			if (rg_wdrained) wsafe <= wdone_q;
			else if (fn_v && fn_done) wsafe <= fn_l;
			// wdone_q: a clock after the line's last word was taken, which the write count then holds
			if (fn_v && (fn_done || rg_wdrained)) fn_v <= 1'b0;
			else if (!fn_v && wdone_q == wdone && wdone_q != wsafe) begin
				fn_v <= 1'b1;
				fn_l <= wdone_q;

				fn_t <= rg_wpcnt + rg_wfill;

			end
			if (px_valid && px_x == 8'd0) dir <= dir_now;
			if (px_valid && px_x == 8'd0) st_pres[px_y[1:0]] <= 1'b0;  // the slot's new line begins
			if (px_valid && px_x == 8'hFF) begin
				st_full[px_y[1:0]] <= 1'b1;
				st_t[px_y[1:0]]    <= px_y[7:2];
				st_pres[px_y[1:0]] <= 1'b1;
				if (dir_now) begin
					rb_v[rs(px_y)] <= 1'b1;
					rb_y[rs(px_y)] <= px_y;
					rb_p[rs(px_y)] <= 1'b0;
				end
			end
			case (est)
				// The read gives way after each block, so a full staging RAM (which stops the raster) can
				// drain.
				E_IDLE: begin

					sr_a <= cp_ok ? {tgt[1:0], 8'd0} : {wdone[1:0], w_mid ? blk : 5'd0, 3'd0};

					// a late line's line-buffer copy first
					if (lc_pend && lc_ok) begin

						// E_COPY and E_LCOPY cannot overlap; each sets up the shared state before its first
						// RAM access.
						begin
							cp_y <= need;
							cp_s <= m3(need);
						end
						lc_pv        <= 1'b0;
						lc_ab        <= 1'b0;
						rb_v[need_s] <= 1'b0;
						est          <= E_LCOPY;
						// lines finish in order: the oldest staged line is wdone's
					end else if (st_full[wdone[1:0]] && !r_pend) begin
						// a paused write resumes at its block
						w_mid <= 1'b0;
						blk   <= w_mid ? blk : 5'd0;

						est   <= E_WDAT;
					end else if (rd_on && !drop) begin
						est <= E_RREQ;  // the line being read: its next block
					end else if (cp_ok) begin
						cp_y        <= tgt;
						cp_s        <= tgt[1:0];
						cp_ab       <= 1'b0;
						rb_v[tgt_s] <= 1'b0;

						est         <= E_COPY;
					end else if (rd_ok) begin
						rd_y        <= tgt;
						rd_on       <= 1'b1;
						rb_v[tgt_s] <= 1'b0;
						rblk        <= 5'd0;
						rqb_r       <= 5'd0;
						est         <= E_RREQ;
					end
				end
				E_WDAT:
				if (rg_wack) begin
					sr_a <= sr_a1;
					if (w == 3'd7) begin
						blk <= sr_a1[7:3];
						if (drop) begin
							drop <= 1'b0;
							est  <= E_IDLE;
						end else if (blk == 5'd31) begin
							st_full[w_slot] <= 1'b0;
							wdone           <= {1'b0, st_t[w_slot], w_slot} + 9'd1;
							est             <= E_IDLE;
						end else if (r_pend) begin
							est   <= E_IDLE;
							w_mid <= 1'b1;
						end
					end
				end
				E_RREQ:
				if (rg_rack) begin
					rk    <= 3'd0;
					est   <= E_RDAT;
					rqb_r <= rqb_r + 5'd1;
				end
				E_LCOPY: begin
					lc_pv <= ll_ack;
					lc_px <= lc_x[7:0];

					if (rb_we_px) lc_ab <= 1'b1;  // a direct line takes the port: void
					if (fp_wait) est <= E_IDLE;  // the final pass waits for a write: void at once
					else if (lc_x[8] && !lc_pv) begin
						if (!lc_ab && !rb_we_px) begin
							rb_v[lc_rs] <= 1'b1;
							rb_y[lc_rs] <= lc_y;
							rb_p[lc_rs] <= 1'b1;
						end
						est <= E_IDLE;
					end
				end
				E_COPY: begin
					// raddr is sr_a: word cp_x arrives (st_q) the clock after, written at cp_x + 1
					sr_a <= sr_a + 10'd1;
					// void if the raster starts overwriting the slot, or a direct line takes the read
					// buffer's write port
					if ((px_valid && px_x == 8'd0 && px_y[1:0] == cp_s) || rb_we_px) cp_ab <= 1'b1;
					if (cp_x == 9'd256) begin
						if (!cp_ab && !(px_valid && px_x == 8'd0 && px_y[1:0] == cp_s) && !rb_we_px) begin
							rb_v[cp_rs] <= 1'b1;
							rb_y[cp_rs] <= cp_y;
							rb_p[cp_rs] <= 1'b0;
						end
						est <= E_IDLE;
					end
				end
				default: begin
					if (ah_q && rg_rack) begin
						ah_q  <= 1'b0;
						ah_o  <= 1'b1;
						rqb_r <= rqb_r + 5'd1;
					end else if (ah_go && !ah_q && !ah_o && !(rg_rvalid && rk == 3'd7)) ah_q <= 1'b1;
					if (rg_rvalid) begin
						rk <= rk + 3'd1;
						if (rk == 3'd7) begin
							rblk <= rblk + 5'd1;

							if (drop) begin
								if (!(ah_q || ah_o)) begin
									drop  <= 1'b0;
									rd_on <= 1'b0;
								end
							end else if (rblk == 5'd31) begin
								begin
									rb_v[rd_rs] <= 1'b1;
									rb_y[rd_rs] <= rd_y;
									rb_p[rd_rs] <= 1'b0;
								end
								rd_on <= 1'b0;
							end
							// on with the block already asked for: its words come next, or its request still
							// waits

							if ((ah_o || (ah_q && rg_rack))) ah_o <= 1'b0;
							else if (ah_q) begin
								ah_q <= 1'b0;
								est  <= E_RREQ;
							end else est <= E_IDLE;
						end
					end
				end
			endcase
			if (frame_go) begin
				wdone   <= 9'd0;
				wdone_q <= 9'd0;
				wsafe   <= 9'd0;
				st_full <= 4'b0000;
				rb_v    <= 3'b000;
				rb_p    <= 3'b000;
				dir     <= 1'b0;
				if (est == E_LCOPY) est <= E_IDLE;  // a line-buffer copy is dropped
				st_pres <= 4'b0000;
				w_mid   <= 1'b0;
				fn_v    <= 1'b0;
				if (est == E_COPY) begin
					cp_ab <= 1'b1;  // the copy is void
				end else if (est != E_IDLE) drop <= 1'b1;  // a request once out completes
				else begin
					rd_on <= 1'b0;  // a read between its blocks is dropped

					// ... and whatever this clock was about to begin
					est   <= E_IDLE;

				end
			end
		end
	end

endmodule
