// The geometry engine's front: the GX FIFO, GXSTAT and the command timing, stepped once per DS system cycle.
//
// Writes to the packed port (400h-43Fh) and the command ports (440h-5CBh) are 32-bit. A write becomes up to
// four entries, staged, put in the entry RAM, then counted into the DS's 4-entry PIPE and 256-entry FIFO.
// While they do not fit, wr_wait holds the writer, who must keep wr_data until the write completes.
//
// The timing model executes one entry per step, at most two per system cycle, at a fixed cost per entry; only
// a BOX_TEST's depends on its result. It does not model the polygon pipeline. The engine (gpu3d_gxeng) runs
// the same entries behind it, up to mx.
module gpu3d_gxfront #(
	parameter int EAW = 10
) (
	input  logic  clk,
	input  logic  rst,
	input  logic  tick,     // one clk: ends a 33.51 MHz system cycle
	input  logic  geom_en,  // POWCNT1 bit 3
	input  logic  vblank,

	// Writes; wr_addr is the word address within 4000400h..40007FFh.
	input  logic        wr_req,
	input  logic [ 3:0] wr_be,
	input  logic [ 9:2] wr_addr,
	input  logic [31:0] wr_data,
	input  logic [20:0] wr_pre,   // gpu3d_gxpre(wr_data)
	output logic        wr_wait,
	output logic        wr_ngo,   // a staged write completes this clock; not gated by wr_req or the address
	output logic [ 2:0] wr_ents,  // entries the write made, valid in its completing clock

	// GXSTAT without the engine's bits 0 and 1; DISP_1DOT_DEPTH
	output logic [   31:0] gxstat,
	output logic [   23:0] zerodot,
	output logic           zdw,        // DISP_1DOT_DEPTH is written this clock
	output logic           flush_req,  // a SWAP_BUFFERS waits for VBlank
	output logic           irq,        // GX FIFO IRQ condition (GXSTAT 31:30)
	output logic           dma_low,    // FIFO under half full (DMA mode 7)
	input  logic [EAW-1:0] e_addr,
	output logic [   39:0] e_data,     // {cmd, param}, the clock after e_addr
	output logic [EAW-1:0] mx,         // next entry the model executes
	input  logic [EAW-1:0] dp,         // next entry the engine pops

	// Polygon outcomes from the engine (unused by the fixed-cost model).
	input  logic  oc_valid,
	input  logic  oc_rej,
	input  logic  oc_quad,
	output logic  test_exec,  // a BOX/POS/VEC_TEST completed in the model
	input  logic  box_out,    // the last test executed is a BOX_TEST wholly outside
	output logic  dg_exec,    // the model executes an entry
	output logic  work,       // a vertex or a test was written since the last SWAP_BUFFERS
	output logic  e_avail,    // an entry the model has executed is ready for the engine
	output logic  e_more
);

	// Parameter words of each command.
	function automatic [5:0] nparams(input [7:0] c);
		case (c)
			8'h10, 8'h12, 8'h13, 8'h14, 8'h20, 8'h21, 8'h22, 8'h24, 8'h25, 8'h26, 8'h27, 8'h28, 8'h29, 8'h2A,
				8'h2B, 8'h30, 8'h31, 8'h32, 8'h33, 8'h40, 8'h50, 8'h60, 8'h72:
			nparams = 6'd1;
			8'h16, 8'h18: nparams = 6'd16;
			8'h17, 8'h19: nparams = 6'd12;
			8'h1A: nparams = 6'd9;
			8'h1B, 8'h1C, 8'h70: nparams = 6'd3;
			8'h23, 8'h71: nparams = 6'd2;
			8'h34: nparams = 6'd32;
			default: nparams = 6'd0;
		endcase
	endfunction

	// Cycles per entry, by {command, it was the command's last word}: an index into cheap_val, so that the
	// entry RAM need only keep 4 bits. Unlisted entries cost 1.
	function automatic [3:0] cheap_idx(input [8:0] key);
		case (key)
			9'd35:  cheap_idx = 4'd7;
			9'd37:  cheap_idx = 4'd10;
			9'd39:  cheap_idx = 4'd7;
			9'd41:  cheap_idx = 4'd10;
			9'd43:  cheap_idx = 4'd7;
			9'd45:  cheap_idx = 4'd7;
			9'd47:  cheap_idx = 4'd8;
			9'd51:  cheap_idx = 4'd11;
			9'd53:  cheap_idx = 4'd12;
			9'd55:  cheap_idx = 4'd9;
			9'd57:  cheap_idx = 4'd13;
			9'd65:  cheap_idx = 4'd1;
			9'd67:  cheap_idx = 4'd1;
			9'd70:  cheap_idx = 4'd2;
			9'd71:  cheap_idx = 4'd4;
			9'd73:  cheap_idx = 4'd5;
			9'd75:  cheap_idx = 4'd6;
			9'd77:  cheap_idx = 4'd6;
			9'd79:  cheap_idx = 4'd6;
			9'd81:  cheap_idx = 4'd6;
			9'd97:  cheap_idx = 4'd3;
			9'd99:  cheap_idx = 4'd3;
			9'd101: cheap_idx = 4'd5;
			9'd103: cheap_idx = 4'd1;
			9'd129: cheap_idx = 4'd4;
			9'd131: cheap_idx = 4'd4;
			9'd161: cheap_idx = 4'd15;
			9'd225: cheap_idx = 4'd14;

			default: cheap_idx = 4'd0;
		endcase
	endfunction

	// For matrix commands, vertices and tests the cost also depends on the matrix mode. MTX_MULT_4x4,
	// POS_TEST and VEC_TEST add up to what a DS takes (about 35 cycles for MULT_4x4, 65 in mode 2; 7; 5).
	function automatic [3:0] cost_idx(input [7:0] c, input last, input [1:0] m);
		cost_idx = cheap_idx({c, last});
		if (last)
			case (c)
				8'h15, 8'h16, 8'h17: cost_idx = m == 2'd3 ? 4'd0 : 4'd8;
				8'h18:               cost_idx = m == 2'd2 ? 4'd6 : 4'd13;

				8'h23, 8'h24, 8'h25, 8'h26, 8'h27, 8'h28: cost_idx = 4'd3;

				8'h1C:   cost_idx = m == 2'd2 ? 4'd13 : 4'd9;
				8'h71:   cost_idx = 4'd5;
				8'h72:   cost_idx = 4'd4;
				default: ;
			endcase
		else if (c == 8'h23) cost_idx = 4'd0;
	endfunction
	function automatic [8:0] cost_val(input [4:0] i, input [1:0] m);
		cost_val = cheap_val(i);
		case (i[3:0])
			4'd6:  cost_val = 9'd50 + (i[4] ? 9'd7 : 9'd0);
			4'd8:  cost_val = 9'd19 + (i[4] ? 9'd7 : 9'd0);
			4'd9:  if (m == 2'd3) cost_val = 9'd31 + (i[4] ? 9'd7 : 9'd0);
			4'd10: if (m == 2'd3) cost_val = 9'd18 + (i[4] ? 9'd7 : 9'd0);

			4'd11: cost_val = (m == 2'd3 ? 9'd22 : m == 2'd2 ? 9'd54 : 9'd24) + (i[4] ? 9'd7 : 9'd0);

			4'd12:   cost_val = (m == 2'd3 ? 9'd25 : m == 2'd2 ? 9'd57 : 9'd27) + (i[4] ? 9'd7 : 9'd0);
			4'd13:   cost_val = (m == 2'd3 ? 9'd18 : m == 2'd2 ? 9'd63 : 9'd20) + (i[4] ? 9'd7 : 9'd0);
			default: ;
		endcase
	endfunction

	// Index bit 4: add 7, the NORMAL pipeline left by a NORMAL just before.
	function automatic [8:0] cheap_val(input [4:0] i);
		case (i)
			5'd0:    cheap_val = 9'd1;
			5'd1:    cheap_val = 9'd2;
			5'd2:    cheap_val = 9'd3;
			5'd3:    cheap_val = 9'd4;
			5'd4:    cheap_val = 9'd5;
			5'd5:    cheap_val = 9'd6;
			5'd6:    cheap_val = 9'd8;
			5'd7:    cheap_val = 9'd17;
			5'd8:    cheap_val = 9'd21;
			5'd9:    cheap_val = 9'd33;
			5'd10:   cheap_val = 9'd36;
			5'd11:   cheap_val = 9'd50;
			5'd12:   cheap_val = 9'd57;
			5'd13:   cheap_val = 9'd62;
			5'd14:   cheap_val = 9'd255;
			5'd15:   cheap_val = 9'd388;
			5'd16:   cheap_val = 9'd8;
			5'd17:   cheap_val = 9'd9;
			5'd18:   cheap_val = 9'd10;
			5'd19:   cheap_val = 9'd11;
			5'd20:   cheap_val = 9'd12;
			5'd21:   cheap_val = 9'd13;
			5'd22:   cheap_val = 9'd15;
			5'd23:   cheap_val = 9'd24;
			5'd24:   cheap_val = 9'd28;
			5'd25:   cheap_val = 9'd40;
			5'd26:   cheap_val = 9'd43;
			5'd27:   cheap_val = 9'd57;
			5'd28:   cheap_val = 9'd64;
			5'd29:   cheap_val = 9'd69;
			5'd30:   cheap_val = 9'd262;
			5'd31:   cheap_val = 9'd395;
			default: cheap_val = 9'd1;
		endcase
	endfunction

	// Staging. pk_w is the packed command word as written and pk_p the byte of its current command (4: past
	// the word).
	logic [31:0] pk_w;
	logic [ 2:0] pk_p;
	wire         pk_empty = pk_p[2];

	logic [2:0] st_w, st_a;  // entries written to RAM, counted

	logic       st_direct;
	logic [6:0] st_direct_cmd;
	logic       st_first_test;
	logic [5:0] pk_c;  // number, from 1, of the current command's next parameter word
	logic       st_v;  // the current command's entry is still to be written
	wire  [7:0] pk_cur =  // the current command (0 for an all-zero word)
 pk_w[8*pk_p[1:0]+:8];
	wire  [7:0] st_opcode = st_direct ? {1'b0, st_direct_cmd} : pk_cur;
	function automatic logic test_opcode(input [7:0] c);
		test_opcode = c == 8'h70 || c == 8'h71 || c == 8'h72;
	endfunction

	// All entries of one write carry its word.
	wire [31:0] st_param = wr_data;
	logic act;  // a write is being staged
	logic up;  // its packed command word is being unpacked
	wire st_busy = act;

	wire w_fifo = wr_req && wr_be == 4'hF && !wr_addr[9] && wr_addr[8:2] < 7'h73 && geom_en;
	wire w_pack = wr_addr[8:6] == 3'b000;

	// A packed word whose first command takes parameters stages nothing.
	wire w_none = w_pack && pk_empty && wr_pre[19];

	// The next command in the word after byte pk_p (4: none). Zero bytes are NOPs and are skipped; a next
	// command that takes no parameters is one more entry of this write.
	wire [3:1] s1_nz = {pk_w[31:24] != 8'h00, pk_w[23:16] != 8'h00, pk_w[15:8] != 8'h00};
	wire [3:1] s1_tk = {
		nparams(pk_w[31:24]) != 6'd0, nparams(pk_w[23:16]) != 6'd0, nparams(pk_w[15:8]) != 6'd0
	};
	wire [3:1] s1_c = {pk_p < 3'd3, pk_p < 3'd2, pk_p == 3'd0} & s1_nz;
	wire [2:0] s1_nx = s1_c[1] ? 3'd1 : s1_c[2] ? 3'd2 : s1_c[3] ? 3'd3 : 3'd4;

	wire s1_on = s1_c[1] ? !s1_tk[1] : s1_c[2] ? !s1_tk[2] : s1_c[3] && !s1_tk[3];

	// A FIFO write completes once its entries are counted, so that a following GXSTAT read sees them.
	wire st_done = act && !st_v && st_a == st_w;
	assign wr_wait = w_fifo && !st_done && !(!act && w_none);
	assign wr_ents = act ? st_w : 3'd0;
	assign wr_ngo  = act && (st_done || !geom_en);

	// Entry RAM: {cmd, param} for the engine, and a narrow copy of what the timing model needs.
	logic [EAW-1:0] wr;
	logic [EAW-1:0] mx_n;
	wire  [EAW-1:0] used = wr - dp;
	wire            e_full = &used;
	wire            ram_we = st_v && (!e_full);
	wire  [   39:0] ram_wd = {gpu3d_gxu_pkg::gx_ecode(st_opcode), st_param};

	// No read-during-write logic (it costs timing): the engine reads an entry only after mx has passed it, a
	// clock or more after it was written.
	gpu3d_ram #(
		.W    (40),
		.AW   (EAW),
		.STYLE("M10K, no_rw_check")
	) u_ent (
		.clk,
		.we   (ram_we),
		.waddr(wr),
		.wdata(ram_wd),
		.raddr(e_addr),
		.rdata(e_data)
	);

	assign e_avail = dp != mx;
	assign e_more  = dp != mx;

	// Each entry is decoded as it is written, in stream order, as far as that depends on the entry and on
	// state that only entries change. Of this, the model uses k, flush, ntest, stk, mmode and hp.
	typedef struct packed {
		logic [8:0] k;
		logic [1:0] bsel;
		logic       stall;
		logic [3:0] delay;
		logic       needpp;
		logic       vsc;
		logic       vp4;
		logic       sub;
		logic       strip;
		logic [1:0] npm;
		logic       flush;
		logic       pushpop;
		logic [1:0] ntest;
		logic [2:0] stk;
		logic [1:0] mmode;
		logic [5:0] hp;
	} dec_t;
	dec_t wd, hd;
	logic [1:0] ws_mmode, ws_pmode;
	logic [3:0] ws_pattr, ws_cattr;
	logic [2:0] ws_vnip;
	logic       ws_ncons;
	logic [5:0] ws_xpc;
	logic ws_nrm, wn_nrm, wd_np7;  // the entry before was a NORMAL; this one pays its pipeline
	logic [1:0] wn_mmode, wn_pmode;
	logic [3:0] wn_pattr, wn_cattr;
	logic [ 2:0] wn_vnip;
	logic        wn_ncons;
	logic [ 5:0] wn_xpc;

	logic [19:0] nq;
	gpu3d_ram #(
		.W (20),
		.AW(9)
	) u_nar (
		.clk,
		.we   (ram_we),
		.waddr(wr[8:0]),
		.wdata({wd_np7, wd.k[3:0], wd.flush, wd.pushpop, wd.ntest, wd.stk, wd.mmode, wd.hp}),
		.raddr(mx_n[8:0]),
		.rdata(nq)
	);
	always_comb begin
		hd         = '0;
		hd.k       = cost_val(nq[19:15], nq[7:6]);
		hd.flush   = nq[14];
		hd.pushpop = nq[13];
		hd.ntest   = nq[12:11];
		hd.stk     = nq[10:8];
		hd.mmode   = nq[7:6];
		hd.hp      = nq[5:0];
	end

	always_comb begin
		logic [7:0] c;
		logic [5:0] np_, hp;
		logic [3:0] lights;
		logic       submit;
		c        = st_opcode;
		hp       = st_param[5:0];
		np_      = nparams(c);
		lights   = 4'(ws_cattr[0]) + 4'(ws_cattr[1]) + 4'(ws_cattr[2]) + 4'(ws_cattr[3]);
		wd       = '0;
		wd.mmode = ws_mmode;
		wd.hp    = hp;
		wn_mmode = ws_mmode;
		wn_pmode = ws_pmode;
		wn_pattr = ws_pattr;
		wn_cattr = ws_cattr;
		wn_vnip  = ws_vnip;
		wn_ncons = ws_ncons;
		wn_xpc   = ws_xpc;
		wn_nrm   = c == 8'h21 && np_ <= 6'd1;
		wd_np7   = 1'b0;
		submit   = 1'b0;
		if (np_ <= 6'd1) begin
			case (c)
				8'h10: begin
					wd.bsel  = 2'd1;
					wn_mmode = hp[1:0];
				end
				8'h11: begin
					wd.bsel    = 2'd1;
					wd.k       = 9'd16;
					wd.pushpop = 1'b1;
					wd.stk     = 3'd1;
				end
				8'h12: begin
					wd.bsel    = 2'd1;
					wd.k       = (ws_mmode == 2'd3) ? 9'd17 : 9'd35;
					wd.pushpop = 1'b1;
					wd.stk     = 3'd2;
				end
				8'h13: begin
					wd.bsel = 2'd1;
					wd.k    = 9'd16;
					wd.stk  = 3'd3;
				end
				8'h14: begin
					wd.bsel = 2'd1;
					wd.k    = (ws_mmode == 2'd3) ? 9'd17 : 9'd35;
					wd.stk  = 3'd4;
				end
				8'h15: begin
					wd.bsel = 2'd1;
					wd.k    = (ws_mmode == 2'd3) ? 9'd0 : 9'd18;
				end
				8'h20:                      wd.bsel = 2'd2;
				8'h30, 8'h31: begin
					wd.bsel = 2'd2;
					wd.k    = 9'd3;
				end
				8'h72: begin
					wd.bsel  = 2'd2;
					wd.k     = 9'd4;
					wd.ntest = 2'd1;
				end
				8'h21: begin
					wd.bsel = 2'd1;
					wd.k    = (lights == 4'd0) ? 9'd1 : 9'(lights);
					wd.npm  = 2'd1;
				end
				8'h24, 8'h25, 8'h26, 8'h27, 8'h28: begin
					wd.needpp = 1'b1;
					wd.vsc    = 1'b1;
					submit    = 1'b1;
				end
				8'h29: begin
					wd.bsel  = 2'd3;
					wn_pattr = hp[3:0];
				end
				8'h2A, 8'h2B, 8'h41, 8'h60: wd.bsel = 2'd3;
				8'h33: begin
					wd.bsel = 2'd3;
					wd.k    = 9'd1;
				end
				8'h32: begin
					wd.needpp = 1'b1;
					wd.stall  = 1'b1;
					wd.delay  = 4'd9;
					wd.bsel   = 2'd2;
					wd.k      = 9'd5;
				end
				8'h40: begin
					wd.needpp = 1'b1;
					wd.stall  = 1'b1;
					wd.delay  = 4'd1;
					wd.bsel   = 2'd3;
					wn_pmode  = hp[1:0];
					wn_vnip   = 3'd0;
					wn_ncons  = 1'b0;
					wn_cattr  = ws_pattr;
				end
				8'h50:                      wd.flush = 1'b1;
				default:                    wd.bsel = 2'd1;
			endcase
		end else begin
			wn_xpc = ws_xpc + 6'd1;
			if (wn_xpc == 6'd1) begin
				case (c)
					8'h23: begin
						wd.needpp = 1'b1;
						wd.vsc    = 1'b1;
					end
					8'h34, 8'h71: wd.bsel = 2'd3;
					8'h70: begin
						wd.needpp = 1'b1;
						wd.stall  = 1'b1;
						wd.delay  = 4'd11;
						wd.bsel   = 2'd3;
					end
					default:      wd.bsel = 2'd1;
				endcase
			end else begin
				wd.k   = 9'd1;
				wd.npm = 2'd2;
				if (wn_xpc >= np_) begin
					wn_xpc = 6'd0;
					case (c)
						8'h16: wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd10 : 9'd18);
						8'h17: wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd7 : 9'd18);
						8'h18:
						wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd17 : (ws_mmode == 2'd2) ? 9'd49 : 9'd19);
						8'h19:
						wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd21 : (ws_mmode == 2'd2) ? 9'd53 : 9'd23);
						8'h1A:
						wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd24 : (ws_mmode == 2'd2) ? 9'd56 : 9'd26);
						8'h1B: wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd30 : 9'd32);
						8'h1C:
						wd.k = 9'd1 + ((ws_mmode == 2'd3) ? 9'd30 : (ws_mmode == 2'd2) ? 9'd62 : 9'd32);
						8'h23: begin
							submit = 1'b1;
							wd.npm = 2'd0;
						end
						8'h71: begin
							wd.k     = 9'd6;
							wd.ntest = 2'd2;
						end
						8'h70: begin
							wd.k     = 9'd255;
							wd.ntest = 2'd3;
						end
						default: ;
					endcase
				end
			end
		end
		if (submit) begin
			wd.k    = wd.k + 9'd3;
			wd.vp4  = 1'b1;
			wn_vnip = ws_vnip + 3'd1;
			case (ws_pmode)
				2'd0:
				if (wn_vnip == 3'd3) begin
					wn_vnip = 3'd0;
					wd.sub  = 1'b1;
				end
				2'd1:
				if (wn_vnip == 3'd4) begin
					wn_vnip = 3'd0;
					wd.sub  = 1'b1;
				end
				2'd2:
				if (ws_ncons || wn_vnip == 3'd3) begin
					wn_vnip = 3'd2;
					wd.sub  = 1'b1;
				end
				default:
				if (wn_vnip == 3'd4) begin
					wn_vnip = 3'd2;
					wd.sub  = 1'b1;
				end
			endcase
			if (wd.sub) wn_ncons = ~ws_ncons;
			wd.strip = ws_pmode[1];
		end
		begin
			wd.k = 9'(cost_idx(c, wn_xpc == 6'd0, ws_mmode));
			if (c == 8'h21 && np_ <= 6'd1 && ws_nrm) wd.k = (lights == 4'd0) ? 9'd1 : 9'(lights);
			wd_np7    = ws_nrm && !(c >= 8'h23 && c <= 8'h28);
			wd.bsel   = 2'd0;
			wd.stall  = 1'b0;
			wd.delay  = 4'd0;
			wd.needpp = 1'b0;
			wd.vsc    = 1'b0;
			wd.vp4    = 1'b0;
			wd.sub    = 1'b0;
			wd.strip  = 1'b0;
			wd.npm    = 2'd0;
		end
	end

	// CycleCount stays within -1..395.
	localparam int CW = 10;
	typedef struct packed {
		logic signed [CW-1:0] cyc;
		logic [2:0]           vp,     np;
		logic [5:0]           pp;
		logic [3:0]           vsc;
		logic [4:0]           vsf;
		logic                 pend;
		logic [5:0]           pend_e;
	} tm_t;
	tm_t        tm;

	logic [1:0] oc_skip;
	logic [8:0] f;
	logic [2:0] p;
	logic       flush;
	logic busy, b0, b15;

	// GXSTAT bit 0 is b0 | b0s: b0s says a test command entered the FIFO in the last clock.
	// GXSTAT bit 14 (matrix stack busy) always reads 0, unlike the DS.
	logic       b0s;

	// Tests counted into the FIFO minus tests executed; only its zero test matters.
	logic [8:0] ntest;
	logic [1:0] ntest_x;

	// Tests counted in the last clock (staged entries st_aq..st_a) are added a clock later.
	logic [2:0] ntest_d;
	logic [2:0] st_aq;
	logic [5:0] psp;
	logic jsp, tsp;
	logic [ 1:0] irqm;
	logic [23:0] zdot;
	logic        phase;  // second step: the cycle after tick
	logic        flush_t;
	assign flush_req = flush;
	assign zerodot   = zdot;
	assign zdw       = wr_req && geom_en && wr_addr[9] && wr_addr[8:2] == 7'h04 && wr_be[1:0] == 2'b11;

	// Add num cycles to the model.
	function automatic tm_t addc(input tm_t s, input [9:0] num);
		tm_t        r;
		logic [6:0] v;
		r     = s;
		r.cyc = s.cyc + $signed({6'd0, num});
		r.vp  = ({7'd0, s.vp} > num) ? s.vp - num[2:0] : 3'd0;
		if (s.pend) r.pend_e = ({4'd0, s.pend_e} + num > 10'd63) ? 6'd63 : s.pend_e + num[5:0];
		else if (s.pp != 6'd0) begin
			if ({4'd0, s.pp} > num) begin
				r.pp = s.pp - num[5:0];
				v    = {3'd0, s.vsc} + num[6:0];
				if (v > 7'd36) begin
					r.vsc = 4'(v - 7'd36);
					r.vsf = s.vsf >> 4;
				end else if (v > 7'd27) begin
					r.vsc = 4'(v - 7'd27);
					r.vsf = s.vsf >> 3;
				end else if (v > 7'd18) begin
					r.vsc = 4'(v - 7'd18);
					r.vsf = s.vsf >> 2;
				end else if (v > 7'd9) begin
					r.vsc = 4'(v - 7'd9);
					r.vsf = s.vsf >> 1;
				end else r.vsc = v[3:0];
			end else begin
				r.pp  = 6'd0;
				r.vsc = 4'd0;
				r.vsf = 5'd1;
			end
		end
		addc = r;
	endfunction

	// Advance to the next free vertex slot of the polygon pipeline.
	function automatic tm_t nvs(input tm_t s);
		tm_t        r;
		logic [5:0] t  [1:5];
		logic [2:0] k;
		logic       ex;
		logic [5:0] fr;
		r  = s;
		fr = {1'b0, s.vsf};
		for (int i = 1; i <= 5; i++) t[i] = 6'(10 - s.vsc) + 6'(9 * (i - 1));
		k  = 3'd5;
		ex = 1'b1;
		for (int i = 5; i >= 1; i--) begin
			if (s.pp <= t[i]) begin
				k  = 3'(i);
				ex = 1'b1;
			end else if (fr[i]) begin
				k  = 3'(i);
				ex = 1'b0;
			end
		end
		r.cyc = s.cyc + $signed({10'd0, t[k]});
		r.vp  = ({3'd0, s.vp} > t[k]) ? s.vp - t[k][2:0] : 3'd0;
		if (ex) begin
			r.pp  = 6'd0;
			r.vsc = 4'd0;
			r.vsf = 5'd1;
		end else begin
			r.pp  = s.pp - t[k];
			r.vsc = 4'd1;
			r.vsf = (s.vsf >> k) & 5'b11110;
		end
		nvs = r;
	endfunction

	// Execution of the PIPE head.
	tm_t s0, s_ex;
	typedef struct packed {
		logic [5:0] pp;
		logic [3:0] vsc;
		logic [4:0] vsf;
	} pl_t;
	pl_t        sh                   [3];
	wire        h_needpp = hd.needpp;
	wire        x_sub = hd.sub;
	logic       x_b15;
	logic [5:0] x_psp;
	logic x_jsp, x_tsp;
	logic [9:0] x_num;
	logic       x_pre_pp;
	logic       x_nvs;
	always_comb begin
		logic [9:0] f4, f6, f8, fv_;
		f4 = {7'd0, s0.np} + 10'd1;
		f6 = (s0.vp > 3'd2) ? {7'd0, s0.vp} - 10'd1 : f4;
		f8 = (s0.vp > 3'd0) ? {7'd0, s0.vp} + 10'd1 : f4;
		case (hd.bsel)
			2'd1:    fv_ = f4;
			2'd2:    fv_ = f6;
			2'd3:    fv_ = f8;
			default: fv_ = 10'd0;
		endcase
		x_pre_pp = hd.stall && s0.pp != 6'd0;
		x_nvs    = hd.vsc && !s0.vsf[0];
		case ({
			x_pre_pp, hd.vsc && s0.vsf[0]
		})
			2'b00:   x_num = fv_ + {1'b0, hd.k};
			2'b01:   x_num = fv_ + {1'b0, hd.k} + 10'd1;
			2'b10:   x_num = {1'b0, hd.k};
			default: x_num = {1'b0, hd.k} + 10'd1;
		endcase
		x_b15 = b15;
		x_psp = psp;
		x_jsp = jsp;
		x_tsp = tsp;
		case (hd.stk)
			3'd1:
			if (hd.mmode == 2'd0) begin
				if (jsp) x_b15 = 1'b1;
				x_jsp = ~jsp;
			end else if (hd.mmode == 2'd3) begin
				if (tsp) x_b15 = 1'b1;
				x_tsp = ~tsp;
			end else begin
				if (psp > 6'd30) x_b15 = 1'b1;
				x_psp = psp + 6'd1;
			end
			3'd2:
			if (hd.mmode == 2'd0) begin
				if (!jsp) x_b15 = 1'b1;
				x_jsp = ~jsp;
			end else if (hd.mmode == 2'd3) begin
				if (!tsp) x_b15 = 1'b1;
				x_tsp = ~tsp;
			end else begin
				x_psp = psp - hd.hp;
				if (x_psp > 6'd30) x_b15 = 1'b1;
			end
			3'd3, 3'd4: if ((hd.mmode == 2'd1 || hd.mmode == 2'd2) && hd.hp[4:0] == 5'd31) x_b15 = 1'b1;
			default:    ;
		endcase
	end

	// The step of this cycle. An entry executes while CycleCount <= 0, in the tick cycle and, if it left
	// CycleCount <= 0, once more in the next; every entry costs a cycle or more.
	logic run_skip, do_exec, do_fin;
	logic s0_le0;
	tm_t s_fin, s_next;
	always_comb begin
		tm_t  t;
		logic dec;
		t = tm;
		if (oc_valid && t.pend && oc_skip == 2'd0) begin
			t.pend = 1'b0;
			t.pp   = oc_rej ? sh[0].pp : oc_quad ? sh[2].pp : sh[1].pp;
			t.vsc  = oc_rej ? sh[0].vsc : oc_quad ? sh[2].vsc : sh[1].vsc;
			t.vsf  = oc_rej ? sh[0].vsf : oc_quad ? sh[2].vsf : sh[1].vsf;
		end
		run_skip = !geom_en || (phase ? flush_t : flush) || (p == 3'd0 && !busy);
		dec      = tick && !run_skip && !(t.cyc <= 16'sd1 && p != 3'd0 && h_needpp && t.pend);
		s0_le0   = dec ? tm.cyc <= 16'sd1 : tm.cyc <= 16'sd0;

		t.cyc    = t.cyc + {CW{dec}};

		s0       = t;
	end
	tm_t s_pre, s_add;
	always_comb begin
		logic [9:0] c, n;
		do_exec = !run_skip && (tick || phase) && s0_le0 && p != 3'd0 && !(h_needpp && s0.pend);
		do_fin  = !run_skip && (tick || phase) && s0_le0 && p == 3'd0;
		c       = 10'(-s0.cyc);
		s_pre   = s0;
		if (x_nvs) s_pre = nvs(s0);
		else if (x_pre_pp) begin
			s_pre.cyc = s0.cyc + $signed({10'd0, s0.pp}) + $signed({12'd0, hd.delay});
			s_pre.vp  = 3'd0;
			s_pre.np  = 3'd0;
			s_pre.pp  = 6'd0;
			s_pre.vsc = 4'd0;
			s_pre.vsf = 5'd1;
		end
		n       = do_exec ? x_num : c;
		s_add   = addc(do_exec ? s_pre : s0, n);
		s_ex    = s_add;
		s_ex.np = (hd.vsc || x_pre_pp || hd.npm == 2'd0) ? 3'd0 : (hd.npm == 2'd1) ? 3'd7 : s0.np;
		if (hd.vp4) s_ex.vp = 3'd4;
		if (x_sub) begin
			s_ex.pend   = 1'b1;
			s_ex.pend_e = 6'd3;
			s_ex.cyc    = s_pre.cyc + $signed({6'd0, x_num});
		end
		if (hd.flush) begin
			s_ex     = s0;
			s_ex.cyc = s0.cyc + $signed({7'd0, hd.k});
			s_ex.vp  = 3'd0;
			s_ex.np  = 3'd0;
			s_ex.pp  = 6'd0;
			s_ex.vsc = 4'd0;
			s_ex.vsf = 5'd1;
		end
		s_fin      = s_add;
		s_fin.np   = (s0.np > c[2:0]) ? s0.np - c[2:0] : 3'd0;
		s_fin.cyc  = 16'sd0;
		s_next     = do_exec ? s_ex : do_fin ? s_fin : s0;

		s_next.cyc = do_fin ? '0 : s0.cyc + $signed({6'd0, do_exec ? x_num : 10'd0});

	end

	// A BOX_TEST counts 257 cycles, a DS's time for a box wholly inside, but 103 for one wholly outside: the
	// engine tells while the model counts the last word's 255, and at 101 of them the rest is dropped.
	localparam logic signed [CW-1:0] BOX_REST = 10'sd255 - 10'sd101;
	logic bx, bx_o, bx_cut;  // a BOX_TEST is counted; it is outside; drop the rest

	// Counting staged entries into the PIPE (while the FIFO is empty) and then the FIFO, as far as there is
	// room.
	assign mx_n = mx + (do_exec ? 9'd1 : 9'd0);

	typedef struct packed {
		logic [8:0] f;
		logic [2:0] p, cnt, tests;
	} cnt_t;
	function automatic cnt_t fifo_count(input [8:0] fv, input [2:0] pv, input en, input [2:0] sa,
										input [2:0] sw, input [3:0] istest);
		cnt_t r;
		logic [2:0] kk, tpp, tff, rest;
		logic [2:0] room;
		kk      = en ? sw - sa : 3'd0;
		tpp     = (fv == 9'd0) ? ((kk < 3'd4 - pv) ? kk : 3'd4 - pv) : 3'd0;
		rest    = kk - tpp;
		room    = fv[8] ? 3'd0 : (&fv[7:2]) ? 3'd4 - {1'b0, fv[1:0]} : 3'd4;
		tff     = (rest > room) ? room : rest;
		r.cnt   = tpp + tff;
		r.p     = pv + tpp;
		r.f     = fv + {6'd0, tff};
		r.tests = 3'd0;
		for (int k = 0; k < 4; k++) if (3'(k) >= sa && 3'(k) < sa + r.cnt) r.tests = r.tests + 3'(istest[k]);
		fifo_count = r;
	endfunction

	// A pop from the PIPE refills it from the FIFO when 2 or fewer are left.
	logic [8:0] f_pop;
	logic [2:0] p_pop;
	always_comb begin
		p_pop = p - 3'd1;
		f_pop = f;
		if (p_pop <= 3'd2 && f != 9'd0) begin
			if (f == 9'd1) begin
				p_pop = p_pop + 3'd1;
				f_pop = 9'd0;
			end else begin
				p_pop = p_pop + 3'd2;
				f_pop = f - 9'd2;
			end
		end
	end
	wire [3:0] st_test = {3'd0, st_first_test};
	always_comb begin
		b0s     = st_first_test && st_aq == 3'd0 && st_a != 3'd0;
		ntest_d = {2'd0, b0s};
	end
	wire  [8:0] ntest_s = ntest + 9'(ntest_d) - 9'(ntest_x);
	wire        cnt_en = st_busy && st_a != st_w;
	cnt_t       cn_1;
	assign cn_1 = fifo_count(
		do_exec ? f_pop : f,
		do_exec ? p_pop : p,
		do_exec ? cnt_en && (phase || f == 9'd256) : cnt_en && phase,
		st_a,
		st_w,
		st_test
	);

	always_ff @(posedge clk) begin
		if (rst) begin
			tm            <= '0;
			tm.vsf        <= 5'd1;
			oc_skip       <= 2'd0;
			work          <= 1'b0;
			bx            <= 1'b0;
			bx_o          <= 1'b0;
			bx_cut        <= 1'b0;
			f             <= 9'd0;
			p             <= 3'd0;
			ws_mmode      <= 2'd0;
			ws_pattr      <= 4'd0;
			ws_cattr      <= 4'd0;
			ws_pmode      <= 2'd0;
			ws_vnip       <= 3'd0;
			ws_ncons      <= 1'b0;
			ws_xpc        <= 6'd0;
			ws_nrm        <= 1'b0;
			flush         <= 1'b0;
			busy          <= 1'b0;
			b0            <= 1'b0;
			b15           <= 1'b0;
			ntest         <= 9'd0;
			ntest_x       <= 2'd0;
			st_aq         <= 3'd0;
			psp           <= 6'd0;
			jsp           <= 1'b0;
			tsp           <= 1'b0;
			irqm          <= 2'd0;
			zdot          <= 24'hFFFFFF;
			phase         <= 1'b0;
			flush_t       <= 1'b0;
			mx            <= 9'd0;
			wr            <= 9'd0;
			pk_w          <= 32'd0;
			pk_p          <= 3'd4;
			st_w          <= 3'd0;
			st_a          <= 3'd0;
			act           <= 1'b0;
			up            <= 1'b0;
			st_direct     <= 1'b0;
			st_direct_cmd <= 7'd0;
			st_first_test <= 1'b0;
			pk_c          <= 6'd1;
			st_v          <= 1'b0;
		end else begin
			cnt_t cn;
			logic bz, c0;
			phase <= tick;
			if (tick) flush_t <= flush;
			tm <= s_next;
			begin
				tm.vp     <= 3'd0;
				tm.np     <= 3'd0;
				tm.pp     <= 6'd0;
				tm.vsc    <= 4'd0;
				tm.vsf    <= 5'd1;
				tm.pend   <= 1'b0;
				tm.pend_e <= 6'd0;
			end
			oc_skip <= 2'd0;
			if (do_exec || do_fin) {bx, bx_o, bx_cut} <= {do_exec && hd.ntest == 2'd3, 2'b00};
			else begin
				bx_o   <= bx && (bx_o || box_out);
				bx_cut <= bx_o && tm.cyc <= BOX_REST;
				if (bx_cut) tm.cyc <= 10'sd1;
			end
			cn = cn_1;
			bz = busy;
			c0 = b0 || b0s;
			if ((do_exec || do_fin) && ntest_s == 9'd0) c0 = 1'b0;

			// VBlank takes the flush; a SWAP_BUFFERS executed in this same clock waits for the next one.
			if (vblank && geom_en) flush <= 1'b0;

			if (do_exec) begin
				if (hd.flush) flush <= 1'b1;
				b15 <= x_b15;
				psp <= x_psp;
				jsp <= x_jsp;
				tsp <= x_tsp;

			end
			mx <= mx_n;
			if (do_fin && s_fin.vp == 3'd0 && s_fin.np == 3'd0 && s_fin.pp == 6'd0 && !s_fin.pend) bz = 1'b0;
			if (cn.cnt != 3'd0) bz = 1'b1;
			f       <= cn.f;
			p       <= cn.p;
			busy    <= bz;
			b0      <= c0;
			ntest   <= ntest_s;
			ntest_x <= do_exec ? hd.ntest : 2'd0;
			st_a    <= st_a + cn.cnt;
			st_aq   <= st_a;

			begin
				if (!act && w_fifo) begin
					st_w <= 3'd0;
					st_a <= 3'd0;
					st_aq <= 3'd0;
					act <= !w_none;
					st_v <= !w_none;
					st_direct <= !w_pack;
					st_direct_cmd <= wr_addr[8:2];
					st_first_test <= !w_pack ? test_opcode(
						{1'b0, wr_addr[8:2]}
					) : !pk_empty && test_opcode(
						pk_cur
					);
					if (w_pack && pk_empty) begin
						pk_w <= wr_data;
						pk_p <= wr_pre[2:0];
						pk_c <= 6'd1;
						up   <= !wr_pre[19];
					end else if (w_pack) begin
						pk_c <= pk_c + 6'd1;

						up   <= pk_c == nparams(pk_cur);

					end
				end else if (st_done) act <= 1'b0;
				if (up && ram_we) begin
					pk_p <= s1_nx;
					up   <= s1_on;

					pk_c <= 6'd1;

				end
				if (ram_we) begin

					st_v <= up && s1_on;

				end
			end
			if (ram_we) begin

				st_w     <= st_w + 3'd1;
				wr       <= wr + 9'd1;
				ws_mmode <= wn_mmode;
				ws_pmode <= wn_pmode;
				ws_pattr <= wn_pattr;
				ws_cattr <= wn_cattr;
				ws_vnip  <= wn_vnip;
				ws_ncons <= wn_ncons;
				ws_xpc   <= wn_xpc;
				ws_nrm   <= wn_nrm;
				if (st_opcode == 8'h50) work <= 1'b0;
				else if (st_opcode >= 8'h23 && st_opcode <= 8'h28 || test_opcode(st_opcode)) work <= 1'b1;
			end

			// GXSTAT and DISP_1DOT_DEPTH writes
			if (wr_req && geom_en && wr_addr[9] && wr_addr[8:2] == 7'h00) begin
				if (wr_be[1] && wr_data[15]) begin
					b15 <= 1'b0;
					jsp <= 1'b0;
					tsp <= 1'b0;
				end
				if (wr_be[3]) irqm <= wr_data[31:30];
			end
			if (wr_req && geom_en && wr_addr[9] && wr_addr[8:2] == 7'h04 && wr_be[1:0] == 2'b11)
				zdot <= {wr_data[14:0], 9'h1FF};

		end
	end

	assign gxstat = {
		irqm, 2'b00, busy, f == 9'd0, f < 9'd128, f, b15, 1'b0, jsp, psp[4:0], 6'd0, 1'b0, b0 || b0s
	};

	assign irq = (irqm == 2'd1 && f < 9'd128) || (irqm == 2'd2 && f == 9'd0);
	assign dma_low = f < 9'd128;

	assign dg_exec = do_exec;

	assign test_exec = do_exec && hd.ntest != 2'd0;
endmodule

// For a new packed command word, registered beside the write data: bit 19, its first command takes
// parameters; bits 2:0, the byte of that command (4: the word is zero).
module gpu3d_gxpre (
	input  logic [31:0] d,
	output logic [20:0] pre
);
	function automatic [5:0] nparams(input [7:0] c);
		case (c)
			8'h10, 8'h12, 8'h13, 8'h14, 8'h20, 8'h21, 8'h22, 8'h24, 8'h25, 8'h26, 8'h27, 8'h28, 8'h29, 8'h2A,
				8'h2B, 8'h30, 8'h31, 8'h32, 8'h33, 8'h40, 8'h50, 8'h60, 8'h72:
			nparams = 6'd1;
			8'h16, 8'h18: nparams = 6'd16;
			8'h17, 8'h19: nparams = 6'd12;
			8'h1A: nparams = 6'd9;
			8'h1B, 8'h1C, 8'h70: nparams = 6'd3;
			8'h23, 8'h71: nparams = 6'd2;
			8'h34: nparams = 6'd32;
			default: nparams = 6'd0;
		endcase
	endfunction
	wire [3:0] nz = {d[31:24] != 0, d[23:16] != 0, d[15:8] != 0, d[7:0] != 0};
	wire [3:0] first_sel = {nz[3] && !(|nz[2:0]), nz[2] && !(|nz[1:0]), nz[1] && !nz[0], nz[0]};

	wire [2:0] z = {!(|nz), |first_sel[3:2], first_sel[3] || first_sel[1]};

	wire [3:0] tk = {
		nparams(d[31:24]) != 0, nparams(d[23:16]) != 0, nparams(d[15:8]) != 0, nparams(d[7:0]) != 0
	};
	wire t1 = nz[0] ? tk[0] : nz[1] ? tk[1] : nz[2] ? tk[2] : tk[3];
	assign pre = {1'b0, t1, 16'd0, z};
endmodule
