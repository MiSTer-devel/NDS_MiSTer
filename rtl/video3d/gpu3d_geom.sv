// The DS geometry engine behind the ARM9's register port, 4000400h..40007FFh (word address bits 9:2):
// the GX FIFO, GXSTAT and command timing (gpu3d_gxfront) and the microcoded engine that runs the commands
// and sorts the polygons at a swap (gpu3d_gxeng).
// Writes: 400h-43Fh packed commands, 440h-5CBh command ports (32-bit only), 600h GXSTAT, 610h
// DISP_1DOT_DEPTH. io_wait is held while the GX FIFO is full.
// Reads: 600h GXSTAT, 604h RAM counts, 620h POS_TEST, 630h VEC_TEST, 640h clip and 680h vector matrix.
// io_ack follows the request by a clock; matrix and test reads wait for the engine.
// Polygon records leave in submission order on po_*; at a swap the draw order follows on so_*.
module gpu3d_geom #(
	parameter int EAW = 10
) (
	input  logic [ 6:0] ss_gxpage,   // save states: register-file page read through 640h-67Fh
	input  logic        clk,
	input  logic        clk_2x,      // 2 x clk, edges aligned
	input  logic        rst,
	input  logic        tick,        // one clk: ends a 33.51 MHz system cycle
	input  logic        geom_en,     // POWCNT1 bit 3
	input  logic        vblank,
	input  logic        io_req,
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [ 9:2] io_addr,
	input  logic [31:0] io_wdata,
	input  logic [20:0] io_wpre,     // gpu3d_gxpre(io_wdata), registered with it
	output logic [31:0] io_rdata,
	output logic        io_ack,
	output logic        io_wait,
	output logic        io_wngo,     // gpu3d_gxfront wr_ngo
	output logic [ 2:0] io_wents,    // gpu3d_gxfront wr_ents
	output logic        irq_gxfifo,  // GX FIFO IRQ condition
	output logic        dma_gx_low,  // FIFO under half full (DMA mode 7)
	output logic        ovf_set,     // DISP3DCNT bit 13 (polygon/vertex RAM overflow)
	output logic        po_valid,
	input  logic        po_ready,
	input  logic        s_draw,      // the store still draws from its on-chip lists: the sort output waits

	// Polygon records; po_wv/po_wk/po_wd write word po_wk of the record's output data.
	output logic        po_type,
	output logic [10:0] po_index,
	output logic        po_wv,
	output logic [ 1:0] po_wk,
	output logic [31:0] po_wd,
	output logic        so_we,    // draw order at a swap
	output logic [10:0] so_pos,
	output logic [10:0] so_idx,
	output logic        so_done,
	output logic [11:0] so_count,
	output logic        sw_busy,  // from a swap taken at VBlank until its sort output ends
	output logic        sw_take,  // a swap is taken at this VBlank (the engine may sort it later)
	output logic        dbg_idle
);
	logic [3:0] tpend;
	logic [EAW-1:0] e_addr, dp;
	logic        dg_exec, work;
	logic [39:0] e_data;
	logic oc_valid, oc_rej, oc_quad, flush_req, test_exec, box_on, box_end;
	logic [31:0] gxstat;
	logic [23:0] zerodot;
	logic        zdw;
	wire         wr_req = io_req && io_we;
	logic [20:0] wr_pre;

	assign wr_pre = io_wpre;

	logic e_avail, e_more;

	gpu3d_gxfront u_front (
		.clk,
		.rst,
		.tick,
		.geom_en,
		.vblank,
		.wr_req,
		.wr_be  (io_be),
		.wr_addr(io_addr),
		.wr_data(io_wdata),
		.wr_pre,
		.wr_wait(io_wait),
		.wr_ngo (io_wngo),
		.wr_ents(io_wents),
		.gxstat,
		.zerodot,
		.zdw,
		.flush_req,
		.irq    (irq_gxfifo),
		.dma_low(dma_gx_low),
		.e_addr,
		.e_data,
		.mx     (),
		.dp,
		.oc_valid,
		.oc_rej,
		.oc_quad,
		.test_exec,
		.box_on,
		.box_end,
		.dg_exec(dg_exec),
		.work,
		.e_avail,
		.e_more
	);

	// Swaps taken at a VBlank and not yet done by the engine. They are counted: the engine can trail far
	// enough for a second SWAP_BUFFERS and VBlank to come, and a lost take would cost it a frame.
	localparam int SNW = $clog2((0) + 512 + 2);
	logic swap_go, swap_ack;

	logic [SNW-1:0] swap_n;

	wire            swap_in_v = vblank && geom_en && flush_req;
	assign sw_take = swap_in_v;
	wire swap_in;

	assign swap_in = swap_in_v;

	always_ff @(posedge clk) begin
		if (rst) swap_n <= '0;

		else swap_n <= swap_n + {{(SNW - 1) {swap_ack && !swap_in}}, swap_in ^ swap_ack};

	end
	assign swap_go = swap_n != '0;

	logic sw_sort;
	always_ff @(posedge clk) sw_sort <= !rst && (swap_ack || (sw_sort && !so_done));
	assign sw_busy = swap_go || sw_sort;

	logic boxres, test_done, mrd_req, mrd_ack, mrd_cap;
	logic [31:0] tst_q;  // POS_TEST/VEC_TEST result word tst_ra, a clock after the address
	logic [ 2:0] tst_ra;
	wire  [ 9:0] ra = {io_addr, 2'b00};
	logic [ 4:0] mrd_sel;

	// The engine reads register-file word 278h + mrd_selx - 25 (mod 2048). With ss_gxpage set, save states
	// read any page through 640h-67Fh.
	wire  [10:0] mrd_selx = ss_gxpage != 7'd0 ? {ss_gxpage, ra[5:2]} : {6'd0, mrd_sel};
	logic [31:0] mrd_data;

	logic [11:0] ncp;
	logic [12:0] ncv;
	logic        sort_go;

	logic [11:0] sort_n;
	logic e_so_we, e_so_done;
	logic [10:0] e_so_pos, e_so_idx;
	gpu3d_gxeng u_eng (
		.clk,
		.clk_2x,
		.rst,
		.e_addr,
		.e_data,
		.e_avail,
		.e_more,
		.dp,
		.zerodot,
		.zdw,
		.swap_go,
		.swap_ack,
		.oc_valid,
		.oc_rej,
		.oc_quad,
		.boxres,
		.tick,
		.box_on,
		.box_end,
		.test_done,
		.ncp,
		.ncv,
		.ovf_set,
		.mrd_req,
		.mrd_sel(mrd_selx),
		.mrd_ack,
		.mrd_data,
		.mrd_cap,
		.tst_ra,
		.tst_q,
		.po_valid,
		.po_ready,
		.s_draw,
		.po_type,
		.po_index,
		.po_wv,
		.po_wk,
		.po_wd,
		.sort_go,
		.sort_n,
		.so_we  (e_so_we),
		.so_pos (e_so_pos),
		.so_idx (e_so_idx),
		.so_done(e_so_done),
		.idle   (dbg_idle)
	);

	assign {so_we, so_pos, so_idx, so_done} = {e_so_we, e_so_pos, e_so_idx, e_so_done};

	always_ff @(posedge clk) if (sort_go) so_count <= sort_n;

	// GXSTAT busy also shows work the engine still owes for commands the timing model has finished, so that a
	// program which waits for it reads finished counts and matrices. A SWAP waiting for VBlank does not count
	// here (the model is busy then). After the VBlank that takes a swap the engine's sort and backlog are
	// hidden until the model runs a list with vertices or tests, or the engine has been idle: on the DS busy
	// ends a fixed time after that VBlank, whatever the list held (measured: the same for 0 to 2000 triangles),
	// and games treat a VBlank handler that still sees it as a frame not finished. Matrix commands alone
	// change no counts, and matrix reads wait for the engine themselves.
	logic       eng_bsy;

	logic [1:0] mb;
	logic ei, swq;

	wire swq_x = dg_exec && work;

	wire swq_n = swap_in_v || swq && !swq_x && (sw_busy || !dbg_idle);

	// Tests in flight: from the model's execution to the engine's result.
	always_ff @(posedge clk) begin
		mb  <= rst ? 2'd0 : {mb[0], gxstat[27]};
		ei  <= !rst && !dbg_idle;
		swq <= !rst && swq_n;
	end

	assign eng_bsy = ei && !swq || mb != 2'd0;

	always_ff @(posedge clk) begin
		if (rst) tpend <= 4'd0;
		else tpend <= tpend + {{3{test_done && !test_exec}}, test_exec ^ test_done};
	end

	// Reads. Test results come from the engine's shadow copy once no test is in flight; matrices are fetched
	// by the engine.
	wire  rd_req = io_req && !io_we;
	logic mrd_pend;
	always_comb begin
		if (ra >= 10'h240 && ra < 10'h280) mrd_sel = 5'(ra[5:2]);
		else if (ra >= 10'h280 && ra < 10'h2A4) mrd_sel = 5'd16 + 5'(ra[5:2]);
		else if (ra >= 10'h220 && ra < 10'h230) mrd_sel = 5'd25 + 5'(ra[3:2]);
		else mrd_sel = 5'd29 + 5'(ra[2]);
	end
	wire  is_mrd = ra >= 10'h220 && ra < 10'h2A4 && !(ra >= 10'h238 && ra < 10'h240);
	logic mrd_tst;
	assign mrd_req = mrd_pend && !mrd_tst;
	assign tst_ra  = 3'(mrd_sel - 5'd25);

	always_ff @(posedge clk) begin
		io_ack <= 1'b0;
		if (rst) mrd_pend <= 1'b0;
		else if (mrd_pend && mrd_tst) begin
			if (tpend == 4'd0) begin
				io_rdata <= tst_q;
				mrd_pend <= 1'b0;
				io_ack   <= 1'b1;
			end
		end else if (mrd_pend) begin
			if (mrd_cap) io_rdata <= mrd_data;
			if (mrd_ack) begin
				mrd_pend <= 1'b0;
				io_ack   <= 1'b1;
			end
		end else if (rd_req) begin
			if (geom_en && is_mrd) begin
				mrd_pend <= 1'b1;
				mrd_tst  <= mrd_sel >= 5'd25 && ss_gxpage == 7'd0;
			end else begin
				io_ack <= 1'b1;
				case (ra)
					10'h200:
					io_rdata <= {
						gxstat[31:28], gxstat[27] || eng_bsy, gxstat[26:2], boxres, gxstat[0] || tpend != 4'd0
					};
					10'h204: io_rdata <= {3'd0, ncv, 4'd0, ncp};
					default: io_rdata <= 32'd0;
				endcase
			end
		end else if (io_req && io_we && !io_wait) io_ack <= 1'b1;
	end

endmodule
