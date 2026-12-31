// ARM9 (ARM946E-S) memory system: CP15, MPU, ITCM, DTCM, I-cache, D-cache,
// write buffer and the ARM9's bus.
//
// Core ports: a fetch address arrives in F and is answered in F2; a data or CP15
// request arrives in E3 and is answered in WB. The RAMs are read in the request
// cycle, at the core's address, and checked in the answer cycle. An access that
// needs the bus answers not ok: the core replays it while the state machine does
// the work (d_hold says when not to yet). The machine takes the eviction buffer,
// then the write buffer, the pending data request (line fill, uncached read,
// cache maintenance) and the pending fetch, except that a read or fill of
// another line goes ahead of an eviction.
//
// Caches: 32-byte lines, round-robin replacement, read allocate; the D-cache is
// write-back or write-through by region (c3). Sizes are twice the DS's: I 16 KB
// 4-way, D 8 KB 2-way. They need the MPU and their own enable bits on.
// Not modelled: MPU aborts and access permissions; only main RAM (and for code
// the BIOS) is cached.
module arm9_mem
	import arm_pkg::*;
#(
	parameter logic [31:0] RESET_CTRL = 120,
	parameter int          WAYS       = 2,
	parameter int          IWAYS      = 4,
	parameter int          XD         = 1,
	parameter int          XI         = 1
) (
	input  logic  clk,
	input  logic  clk_it,  // clk 1 ns early (I-tag RAM port B)
	input  logic  rst,
	input  logic  dsi,     // main RAM has 16 MB, all of it cached
	// fetch: request in F, answer in F2
	input  logic        i_req,
	input  logic [31:0] i_addr,
	input  logic [31:0] i_addr_s,  // i_addr = i_rdr ? i_addr_r : i_addr_s; the ITCM match uses both
	input  logic [31:0] i_addr_r,
	input  logic        i_rdr,
	output logic [31:0] i_rdata,
	output logic [31:2] i_fa,      // the registered fetch address: the core's F2 PC
	input  logic        i_hsel,    // which halfword of the answer i_rhw carries (PC bit 1)
	output logic [15:0] i_rhw,     // that halfword of i_rdata
	output logic [ 4:0] i_rcls,
	// thumb_class / thumb_top of i_rhw, decoded per way
	output logic [ 6:0] i_rtop,
	output logic        i_ok,
	output logic        i_abort,
	// data and CP15: request in E3, answer in WB
	input  logic        d_req,
	input  logic        d_we,
	input  logic [ 3:0] d_be,
	input  logic [31:0] d_addr,
	input  logic [31:0] d_wdata,
	input  logic        d_seq,   // an LDM's word with the next one's request right behind it
	input  logic [ 3:0] d_cnt,   // an LDM's first word: words it reads (8 = 8 or more), else 0
	input  logic        d_more,  // a word of an LDM, STM, LDRD or STRD that has another one after it
	input  logic        d_lock,  // a SWP's load or store
	output logic        d_hold,  // don't send the refused access again yet
	input  logic        d_kill,  // the uop in WB is squashed
	input  logic        d_ld,    // the W registers take the request; d_ldw: and its data
	input  logic        d_ldw,
	output logic [31:0] d_wa,    // the waiting access's address and data, as registered
	output logic [31:0] d_wd,
	input  logic        cp_req,
	input  logic        cp_we,
	input  logic [15:0] cp_op,
	// The load word's sources. The core's formatter selects the TCM words last, for
	// timing: d_ls_it ? d_lw_it : d_ls_dt ? d_lw_dt : d_lw_rs
	output logic [31:0] d_lw_it,
	output logic [31:0] d_lw_dt,
	output logic [31:0] d_lw_rs,
	output logic        d_ls_it,
	output logic        d_ls_dt,
	output logic        d_ok,
	output logic        d_ok_e,
	output logic        d_ok_t,  // d_ok = d_ok_e || d_ok_t
	output logic        d_abort,
	output logic        hivecs,  // exception vectors at 0xFFFF0000 (c1 bit 13)
	// ARM9 bus: one word per transfer, b_req held until b_ack (read data with it).
	// b_n8 marks a block read in a 32-byte line: a b_ack for each word.
	output logic        b_n8,
	output logic        b_req,
	output logic        b_we,
	output logic [31:0] b_addr,
	output logic [31:0] b_wdata,
	output logic [ 3:0] b_be,
	output logic        b_gx,   // the request writes 0x04000400-0x040005FF (geometry ports)
	// [5:1] the system cycles a DS takes for the request, 0 where that isn't kept; [0] it isn't a later
	// word of the same instruction or line
	output logic [ 5:0] b_cost,
	output logic        b_lock,  // a SWP's read or write
	input  logic        b_ack,
	input  logic        b_pre,  // b_ack comes with the next clock (reads; may be missed, never wrong), or an
	                            // I/O write is done
	input  logic [31:0] b_rdata
);

	// ---------------------------------------------------------------- CP15
	logic [31:0] ctrl;  // c1
	logic [7:0] dcb, wbb;  // c2 (data cacheable), c3 (bufferable)
	wire [ 7:0] icb = 8'h0;  // the I cacheable bits read 0
	wire [31:0] dap = 32'h0, iap = 32'h0;  // c5 extended access permissions

	// Data cacheability is matched in main RAM only (0x02000000-0x023FFFFF, of a DSi's game
	// 0x02000000-0x02FFFFFF), the one cached range. Set at each region's c6 write: its base and
	// mask in address bits 23:12. Matched in WB (w_rm).
	logic [7:0] w_rm;

	// per region and pair of address bits {23:22} .. {13:12}: compare both bits
	// {1, base}, the upper one {0, 1, base} or none {0, 0, 0}; the first pair's {0, 0, 1}
	// never matches: the region is off or lies elsewhere
	logic [17:0] mr_p[0:7];
	function automatic logic [2:0] rg_code(input logic [1:0] b, input logic [1:0] m);
		return m[0] ? {1'b1, b} : m[1] ? {2'b01, b[1]} : 3'b000;
	endfunction
	genvar g6n, g6q;

	logic [19:0] dtcm_base, dtcm_mask, itcm_mask;
	// CP15 registers that are only read back (MRC) live in a RAM, in {CRn, CRm}
	// order: 0-7 the c6 regions, 8/9 c9 DTCM/ITCM region, 10/11 c9 lockdown D/I,
	// 12 c13. An entry reads 0 until written; 8 and 9 also after a reset.
	(* ramstyle = "M10K, no_rw_check" *)logic [31:0] cprb           [0:15];
	logic [12:0] cprb_v = 13'h0;
	logic [3:0] cprb_ra, cprb_wa;
	// the RAM's read address, from cp_op as W takes it (timing)
	logic [3:0] w_cprb_ra;
	function automatic logic [3:0] cprb_ra_of(input logic [15:0] op);
		return (op[10:7] == 4'd6) ?
			{1'b0, op[5:3]} : (op[10:7] == 4'd9) ? {2'b10, op[6:3] != 4'd1, op[0]} : 4'd12;
	endfunction
	logic [31:0] cprb_wd, cprb_q;
	logic cprb_we;

	// I-cacheable ranges (there is no I-side MPU lookup): main RAM, 0x02000000-
	// 0x023FFFFF, and the BIOS, 0xFFFF0000-0xFFFF7FFF, which the NitroSDK's c2 bits
	// make cacheable on the DS. Main RAM's mirrors stay uncached. Address bits 23:22
	// tell the two apart, so a tag compare of bits 23 down stays exact. For that a DSi's
	// main RAM is cached for fetches only up to 0x02BFFFFF.
	function automatic logic icr(input logic [31:0] a, input logic big);
		return a[31:24] == 8'h02 && (a[23:22] == 2'b00 || big && a[23:22] != 2'b11) || a[31:15] == 17'h1FFFE;
	endfunction

	wire mpu_en = ctrl[0];
	wire dc_en = ctrl[2];

	wire dtcm_en = ctrl[16];
	wire dtcm_ld = ctrl[17];  // load mode: reads ignore the DTCM
	wire itcm_en = ctrl[18];
	wire itcm_ld = ctrl[19];
	assign hivecs = ctrl[13];

	// size mask over address bits 31:12 for a region of 2**(n+1) bytes
	function automatic logic [19:0] rmask_of(input logic [4:0] n);
		for (int i = 0; i < 20; i++) rmask_of[i] = n <= 5'(i + 11);
	endfunction
	// TCM virtual size 512 << n bytes
	function automatic logic [19:0] tmask_of(input logic [4:0] n);
		for (int i = 0; i < 20; i++) tmask_of[i] = n <= 5'(i + 3);
	endfunction

	// ---------------------------------------------------------------- RAMs
	// ITCM 32 KB: port B = data reads (E3), port A = fetch reads (F) and data
	// writes (WB)
	logic [12:0] itcm_aa;
	logic [ 3:0] itcm_we;
	logic [31:0] itcm_aq, itcm_bq;
	logic        itcm_steal = 1'b0;  // last cycle's ITCM write used port A, so the fetch missed its read
	// DTCM 16 KB: port B = reads (E3), port A = writes (WB)
	logic [ 3:0] dtcm_we;
	logic [31:0] dtcm_bq;
	// Cache geometry. XD and XI add set bits: each doubles that cache.
	localparam int WB = 1;  // way index bits (D)
	localparam int IWB = 2;  // way index bits (I)
	localparam int VWB = IWB;  // the victim way, shared by both fills (each side uses its low bits)
	localparam int DSB = 7 - WB + XD, ISB = 8 - IWB + XI;  // set index bits
	localparam int DTW = 27 - DSB, ITW = 27 - ISB;  // tag bits (address 31 down)
	localparam int DLW = DTW + 2, ILW = ITW + 2;  // tag lane: (D) valid, dirty, tag; (I) main, valid, tag
	// D-cache: 4 KB a way; tag row: 2^DSB sets x WAYS+1 lanes (a way each, and the
	// round-robin counter), written per lane
	logic [DSB+2:0] dc_aa;
	logic [    3:0] dc_we [0:WAYS-1];
	logic [   31:0] dc_ad;
	logic [31:0] dc_aq[0:WAYS-1], dc_bq[0:WAYS-1];
	logic [DSB-1:0] dt_aa;
	logic [ WAYS:0] dt_we;
	logic [(WAYS+1)*DLW-1:0] dt_ad, dt_aq, dt_bq;
	// I-cache: the same with ISB set bits
	logic [  ISB+2:0] ic_aa;
	logic [IWAYS-1:0] ic_we;  // one bit per way (whole word)
	logic [     31:0] ic_ad;
	logic [     31:0] ic_bq                                  [0:IWAYS-1];
	logic [      7:0] ic_hint                                [0:IWAYS-1];

	logic [  ISB-1:0] it_aa;
	logic [  IWAYS:0] it_we;
	logic [(IWAYS+1)*ILW-1:0] it_ad, it_aq, it_bq;
	// way w's D tag lane of a row (a mux: an indexed select would infer a multiplier)
	function automatic logic [DLW-1:0] dlane(input logic [WAYS*DLW-1:0] row, input logic [WB-1:0] w);
		dlane = row[DLW-1:0];
		for (int x = 1; x < WAYS; x++) if (w == x[WB-1:0]) dlane = row[x*DLW+:DLW];
	endfunction
	// a set/way operand's way and set (MCR c7, opc2 2)
	function automatic logic [IWB-1:0] sw_wayi(input logic [31:0] v);
		return v[30+:IWB];
	endfunction
	function automatic logic [WB-1:0] sw_way(input logic [31:0] v);
		return v[30+:WB];
	endfunction
	// A set/way operand covers the DS's 128 (D) / 256 (I) lines. The extra sets are
	// swept by the alias counters (swa_d, swa_i): each operation visits all aliases,
	// so a clean loop over the DS's ways and sets still reaches every line.
	localparam int SAD = XD, SAI = XI;  // the alias counters' widths
	function automatic logic [DSB-1:0] sw_dset(input logic [31:0] v, input logic [SAD-1:0] al);
		logic [DSB-1:0] base;
		base = DSB'({v[31], v[DSB-XD+3:5]});
		return base | (DSB'(al) << (DSB - XD));
	endfunction
	function automatic logic [ISB-1:0] sw_iset(input logic [31:0] v, input logic [SAI-1:0] al);
		logic [ISB-1:0] base;
		base = ISB'(v[ISB-XI+4:5]);
		return base | (ISB'(al) << (ISB - XI));
	endfunction
	// alias sets done by the running set/way operation
	logic [SAD-1:0] swa_d;
	logic [SAI-1:0] swa_i;

	wire  [   15:0] cmo_op;
	wire            sw_more_d = cmo_op[2:0] == 3'd2 && swa_d != SAD'((1 << XD) - 1);

	wire            sw_more_i = cmo_op[2:0] == 3'd2 && swa_i != SAI'((1 << XI) - 1);

	logic [31:0] w_addr, w_wdata;  // registered data request (WB)
	assign d_wa = w_addr;
	assign d_wd = w_wdata;
	// w_addr's bits 23:12 again for the region match alone (timing)
	(* preserve, dont_merge *)logic [11:0] w_pg;
	// and again for the read data's selects: TCM matches, read buffer hit (timing)
	(* preserve, dont_merge *)logic [31:2] w_ra;

	// the writes made this cycle
	logic xw_itcm, xw_dtcm, xw_dc, xw_tag;
	logic [31:0] xw_a, xw_d;
	logic [   3:0] xw_be;
	logic [WB-1:0] xw_way;

	arm9_ram #(
		.AW(13)
	) u_itcm (
		.clk   (clk),
		.a_addr(itcm_aa),
		.a_we  (itcm_we),
		.a_d   (xw_d),
		.a_q   (itcm_aq),
		.b_addr(d_addr[14:2]),
		.b_q   (itcm_bq)
	);
	arm9_ram #(
		.AW(12)
	) u_dtcm (
		.clk   (clk),
		.a_addr(xw_a[13:2]),
		.a_we  (dtcm_we),
		.a_d   (xw_d),
		.a_q   (),
		.b_addr(d_addr[13:2]),
		.b_q   (dtcm_bq)
	);
	genvar gw;
	generate
		for (gw = 0; gw < WAYS; gw = gw + 1) begin : dway
			arm9_ram #(
				.AW(DSB + 3)
			) u_d (
				.clk   (clk),
				.a_addr(dc_aa),
				.a_we  (dc_we[gw]),
				.a_d   (dc_ad),
				.a_q   (dc_aq[gw]),
				.b_addr(d_addr[DSB+4:2]),
				.b_q   (dc_bq[gw])
			);
		end
	endgenerate
	genvar gi;
	generate
		for (gi = 0; gi < IWAYS; gi = gi + 1) begin : iway

			// An I word's two spare bits per byte hold its Thumb cache hints
			wire [ 7:0] hint_d = {thumb_cache_hint(ic_ad[31:16]), thumb_cache_hint(ic_ad[15:0])};
			wire [39:0] packed_q;
			arm9_ram #(
				.AW    (ISB + 3),
				.LANE_W(10)
			) u_i (
				.clk(clk),
				.a_addr(ic_aa),
				.a_we({4{ic_we[gi]}}),
				.a_d({
					hint_d[7:6],
					ic_ad[31:24],
					hint_d[5:4],
					ic_ad[23:16],
					hint_d[3:2],
					ic_ad[15:8],
					hint_d[1:0],
					ic_ad[7:0]
				}),
				.a_q(),
				.b_addr(i_addr[ISB+4:2]),
				.b_q(packed_q)
			);
			assign ic_bq[gi]   = {packed_q[37:30], packed_q[27:20], packed_q[17:10], packed_q[7:0]};
			assign ic_hint[gi] = {packed_q[39:38], packed_q[29:28], packed_q[19:18], packed_q[9:8]};

		end
	endgenerate
	// A D tag lane stores only {valid, tag bits 23:DSB+5}. Only main RAM is data
	// cached, so a valid lane's bits 31:24 are 0x02; they are put back on the read,
	// and every use of a tag is gated by its valid bit. The dirty bits are in their
	// own RAM (below).
	localparam int DSW = DTW - 7;  // stored D lane
	logic [(WAYS+1)*DSW-1:0] dts_ad, dts_aq, dts_bq;

	always_comb
		for (int x = 0; x <= WAYS; x++) begin
			if (x == WAYS) begin  // the counter lane
				dts_ad[x*DSW+:DSW] = dt_ad[x*DLW+:DSW];
				dt_aq[x*DLW+:DLW]  = DLW'(dts_aq[x*DSW+:DSW]);
				dt_bq[x*DLW+:DLW]  = DLW'(dts_bq[x*DSW+:DSW]);
			end else begin
				dts_ad[x*DSW+:DSW] = {dt_ad[x*DLW+DTW+1], dt_ad[x*DLW+:DTW-8]};

				dt_aq[x*DLW+:DLW]  = {dts_aq[x*DSW+DSW-1], 1'b0, 8'h02, dts_aq[x*DSW+:DTW-8]};
				dt_bq[x*DLW+:DLW]  = {dts_bq[x*DSW+DSW-1], 1'b0, 8'h02, dts_bq[x*DSW+:DTW-8]};
			end
		end

	arm9_ram #(
		.AW        (DSB),
		.LANES     (WAYS + 1),
		.LANE_W    (DSW),
		.FOLD      (1'b1),
		.FOLD_CNT_W(WB)
	) u_dtag (
		.clk   (clk),
		.a_addr(dt_aa),
		.a_we  (dt_we),
		.a_d   (dts_ad),
		.a_q   (dts_aq),
		.b_addr(d_addr[DSB+4:5]),
		.b_q   (dts_bq)
	);
	// An I tag lane stores only {valid, tag bits 23:ISB+5}. A valid line is main
	// RAM or BIOS (icr), so its main flag is 1 and bits 31:24 follow from bits 23:22
	// (11: 0xFF, else 0x02); they are put back on the read.
	localparam int ISW = ITW - 7;  // stored I lane
	logic [(IWAYS+1)*ISW-1:0] its_ad, its_aq, its_bq;
	function automatic logic [7:0] ihi(input logic [23:22] b);
		return &b ? 8'hFF : 8'h02;
	endfunction  // tag bits 31:24
	generate
		if (1) begin : g_itrim
			always_comb
				for (int x = 0; x <= IWAYS; x++) begin
					if (x == IWAYS) begin  // the counter lane
						its_ad[x*ISW+:ISW] = it_ad[x*ILW+:ISW];
						it_aq[x*ILW+:ILW]  = ILW'(its_aq[x*ISW+:ISW]);
						it_bq[x*ILW+:ILW]  = ILW'(its_bq[x*ISW+:ISW]);
					end else begin
						its_ad[x*ISW+:ISW] = {it_ad[x*ILW+ITW], it_ad[x*ILW+:ITW-8]};

						it_aq[x*ILW+:ILW] = {
							{2{its_aq[x*ISW+ISW-1]}}, ihi(its_aq[x*ISW+ITW-10+:2]), its_aq[x*ISW+:ITW-8]
						};
						it_bq[x*ILW+:ILW] = {
							{2{its_bq[x*ISW+ISW-1]}}, ihi(its_bq[x*ISW+ITW-10+:2]), its_bq[x*ISW+:ITW-8]
						};
					end
				end

		end
	endgenerate

	arm9_itag3 u_itag (
		.clk   (clk),
		.clk_b (clk_it),
		.a_addr(it_aa),
		.a_we  (it_we),
		.a_d   (its_ad),
		.a_q   (its_aq),
		.b_addr(i_addr[ISB+4:5]),
		.b_q   (its_bq)
	);

	// ---------------------------------------------------------------- state machine state
	typedef enum logic [3:0] {
		S_IDLE,
		S_WDRAIN,
		S_RD1,
		S_IRD1,
		S_TAG,
		S_EVRD,
		S_EVWR,
		S_FILL,
		S_TAGW,
		S_ITAG,
		S_IFILL,
		S_ITAGW,
		S_INV,
		S_EVRD2,
		S_EVDRN,
		S_PFCHK
	} st_t;
	st_t st;
	// the states that always request the bus, as a flip-flop beside st (every st
	// write sets it), so that b_req comes straight from registers
	function automatic logic sbr_of(input st_t x);

		return x == S_WDRAIN || x == S_RD1 || x == S_IRD1 || x == S_FILL || x == S_IFILL;

	endfunction
	logic sbr;
	logic busy_d, busy_i;  // the machine owns the D / I RAMs
	// busy_i and (st == S_FILL) as flip-flops
	logic ibz, stf;
	// b_n8 as a flip-flop: held from a block read's first clock to its last word
	logic n8q;
	logic [7:0] darr, iarr;  // words of the filling line an early restart can read
	wire bsy_i;
	// The cycle after the machine owned the RAMs, a lookup answered now read its
	// tags while port A could write them, and a mixed-port read of a written row is
	// undefined. It is refused once and starts nothing: otherwise a fetch landing
	// on its set's tag write could miss on the stale row and refill for ever.
	logic col_d = 1'b0, col_i = 1'b0;
	logic       ev_v;  // the eviction buffer holds a line to write back
	// A drain begun on an idle bus yields after any word to a read or fill of
	// another line (ev_pass) and resumes at ev_k; one a fill waits for runs on.
	logic [2:0] ev_k;
	logic [1:0] vdh, ev_dh;  // the victim's / the eviction buffer's dirty halves {upper, lower}
	// a write-back skips a clean half's words, so main RAM keeps what a DMA put there
	logic [ 2:0] k;
	wire         ev_skip = st == S_EVDRN && !ev_dh[k[2]];
	wire         wr_skip = st == S_EVWR && !vdh[k[2]];

	logic        ev_idle;
	logic [26:0] ev_a;  // its line address {tag, set}
	(* ramstyle = "M10K, no_rw_check" *)
	logic [31:0] ev_d                                    [0:7];  // read a clock ahead
	logic [31:0] ev_rd;  // the drain's word
	// write buffer: a FIFO, so that an STM to uncached memory does not replay on
	// every word (a replay flushes the pipeline)
	localparam int WBD = 8;
	logic [ 3:0] wb_n;  // entries used
	// {b_lock, b_cost, address, data, ARM9 timer one-hot (0x04000100-0x0400010F), byte enables}
	// head read a clock ahead
	(* ramstyle = "M10K, no_rw_check" *)logic [78:0] wb_m                  [0:WBD-1];
	logic [2:0] wb_rp, wb_wp;
	wire         wbuf_v = wb_n != 4'd0;
	// the drain goes on while a second word was there before this clock
	wire         wb_go = st == S_WDRAIN && wb_n > 4'd1;

	wire  [ 2:0] wb_ra = st == S_WDRAIN && b_ack ? wb_rp + 3'd1 : wb_rp;

	// wb_n never exceeds WBD (a push needs !wb_full)
	wire         wb_full = wb_n[3];

	// The head, read a clock ahead. A push into the next head is not bypassed:
	// S_WDRAIN, the head's only reader, cannot start in the clock after such a push.
	logic [78:0] wb_rd;
	wire  [78:0] wb_q = wb_rd;
	wire  [31:0] wbuf_a = wb_q[71:40], wbuf_d = wb_q[39:8];
	wire  [ 3:0] wbuf_be = wb_q[3:0];
	logic        rbuf_v;  // uncached data read result
	logic [31:0] rbuf_a, rbuf_d;
	// the read is a line burst and the LDM is still taking its words (str)
	logic dp_seq, rd_blk, str, w_seq;
	localparam bit LDMB = 1'b1;

	logic rd_bx;  // the read is a block outside main RAM, from its word to word 7
	logic [3:0] w_cnt, dp_cnt;
	logic rd_sq, sq_n;  // this read goes on word by word; the current word has one behind it
	wire [2:0] rb_nx = rbuf_a[4:2] + 3'd1;  // the burst's next word
	// W's access lies in the read buffer's line. The buffer only ever meets the load
	// that filled it or that LDM's next words.
	logic rb_same;
	wire rb_line = rb_same;
	wire rd_m = (rd_blk || rd_sq);  // more than one word from this read
	wire wq_e;
	logic w_we;
	// the LDM's next word, waiting in W for the read under way
	wire sq_w = (rd_sq || rd_bx) && str && st == S_RD1 && wq_e && !w_we && rb_line && rb_nx == w_ra[4:2];
	logic nbp;  // the last access taken was an LDM's word with more to come (always 0)
	logic w_more, go_on;  // d_more of W's access, and of the one before it
	logic w_lock;

	logic ibuf_v;  // uncached fetch result
	logic [31:0] ibuf_a, ibuf_d;
	logic        dp_v;  // pending data request
	logic [ 2:0] dp_kind;
	// its address, or a CP15 operand
	logic [31:0] dp_a;
	logic [5:0] dp_cost;  // b_cost of its uncached read
	logic       dp_lock;
	logic        ip_v;  // pending instruction request
	logic        iline;  // I-cache line maintenance in progress
	logic        ip_cach;
	logic [31:0] ip_a;
	logic        ip_m;  // in main RAM

	assign bsy_i = ibz;
	// Early restart: a demand fill writes its words in order, and a fetch or load
	// of that line takes a word from the cache RAM once it was written at least a
	// clock before the read (port B never reads the word port A is writing).
	// Hit under miss: while a D fill writes its line, a load that hits another set
	// is answered as usual.

	// Critical word first: a demand fill asks for its line from the missed word (the
	// burst wraps at the line's end), so beat k carries word fsd_f / fsi + k.
	wire [2:0] fsi, fsd_f;
	// Accesses may follow each other every cycle: a store writes the RAMs in its own
	// WB cycle, and arm9_core keeps a load from following it in the next one.
	localparam bit MEM1 = 1'b1;
	logic pf_run;
	logic ier, der;  // the fetch / load is answered from the line being filled
	logic [26:0] pf_a;
	wire  [31:0] ia = pf_run ? {pf_a, 5'b0} : ip_a;
	localparam logic [2:0] DK_FILL = 3'd0,
		DK_RD1 = 3'd1, DK_INV_D = 3'd2, DK_INV_I = 3'd3, DK_LINE = 3'd4, DK_DRAIN = 3'd5;
	// a read or fill of another line goes ahead of the eviction drain when no store
	// waits
	wire ev_pass = ev_v && !wbuf_v && ((dp_v && (dp_kind == DK_FILL || dp_kind == DK_RD1) && dp_a[21:5] !=
										ev_a[16:0]) || (!dp_v && ip_v && ip_a[21:5] != ev_a[16:0]));
	logic cmo_done;  // maintenance op finished (the replayed MCR answers ready)
	// the op's CP15 operand fields: CRn is 7
	logic [15:0] w_cpop;
	wire [15:11] cmo_hi = w_cpop[15:11];
	wire [6:0] cmo_lo = w_cpop[6:0];

	assign cmo_op = {cmo_hi, 4'd7, cmo_lo};

	wire  [    31:0] cmo_val = w_wdata;

	// ---------------------------------------------------------------- F2: fetch answer
	logic            f_req;
	logic [    31:0] f_addr;
	// f_addr's tag bits again for the ways' compares alone (timing)
	(* preserve, dont_merge *)logic [23:ISB+5] f_tg;

	always_ff @(posedge clk) f_tg <= i_addr[23:ISB+5];

	wire [23:ISB+5] f_tga = f_tg;
	assign i_fa = f_addr[31:2];
	logic           f_cach;  // the fetch is cacheable
	logic           f_ic;  // registered with f_addr: MPU and I-cache on, cacheable range
	// (a c1 write in WB this cycle is forwarded), and the ITCM match likewise
	logic           f_tm;

	logic [VWB-1:0] vway;
	always_comb begin
		logic hit, cach, itcm;

		logic [     15:0] ihw                                                        [0:IWAYS-1];
		logic [     15:0] ohw;

		logic [      3:0] hint_sel;
		logic [     11:0] hint_decoded;
		logic [     15:0] cache_hw;
		logic [IWAYS-1:0] hv;  // each way's hit
		logic [IWAYS-1:0] sel;  // the way whose word is the answer (one-hot or none)
		logic             ifl;  // an I fill of the fetch side runs
		cach   = f_ic;
		f_cach = cach;
		// the registered match (timing)
		itcm   = itcm_en && !itcm_ld && f_tm;
		hit    = 1'b0;
		hv     = '0;
		for (int w = 0; w < IWAYS; w++)
		// Compares valid, main flag and tag bits 23:ISB+5 only: the hit counts only
		// for a cacheable fetch, whose bits 31:24 follow from 23:22.
		if (it_bq[w*ILW+ITW] && it_bq[w*ILW+ITW+1] && it_bq[w*ILW+:19-ISB] == f_tga) begin

			hit   = 1'b1;
			hv[w] = 1'b1;
		end
		i_abort = 1'b0;  // no MPU fetch aborts
		// The answer is a one-hot AND-OR of the ways. During a fetch fill (ifl) it is
		// the fill's way, used only with ier (the line missed, so no other way can
		// hit). Outside ifl an answer without a hit is refused and reads 0.
		ifl     = (st == S_IFILL || st == S_ITAGW) && !pf_run && !iline;
		for (int w = 0; w < IWAYS; w++)

		sel[w] = !itcm && cach && (ifl ? (w[IWB-1:0] == vway[IWB-1:0]) : hv[w]);

		i_rdata = (!itcm && cach) ? 32'h0 : itcm ? itcm_aq : ibuf_d;
		for (int w = 0; w < IWAYS; w++) i_rdata = i_rdata | (ic_bq[w] & {32{sel[w]}});
		// the halfword is selected per way, ahead of the way select (timing)
		for (int w = 0; w < IWAYS; w++) ihw[w] = i_hsel ? ic_bq[w][31:16] : ic_bq[w][15:0];

		ohw      = itcm ? (i_hsel ? itcm_aq[31:16] : itcm_aq[15:0]) : (i_hsel ? ibuf_d[31:16] : ibuf_d[15:0]);
		cache_hw = '0;
		hint_sel = '0;
		for (int w = 0; w < IWAYS; w++) begin
			cache_hw |= ihw[w] & {16{sel[w]}};
			hint_sel |= (i_hsel ? ic_hint[w][7:4] : ic_hint[w][3:0]) & {4{sel[w]}};
		end
		i_rhw        = ((!itcm && cach) ? 16'h0 : ohw) | cache_hw;

		hint_decoded = thumb_cache_decode(hint_sel, cache_hw);

		begin
			{i_rcls, i_rtop} = ((!itcm && cach) ? 12'h0 : {thumb_class(ohw), thumb_top(ohw)}) |
				(hint_decoded & {12{|sel}});
		end

		if (!f_req || i_abort) i_ok = 1'b1;
		else if (itcm) i_ok = !itcm_steal;  // a data write to the ITCM took port A: fetch again
		else if (cach)
			i_ok = (hit && !bsy_i && !col_i &&
					!(pf_run && st == S_IFILL && f_addr[ISB+4:5] == pf_a[ISB-1:0])) || ier;
		else i_ok = ibuf_v && ibuf_a[31:2] == f_addr[31:2];
	end

	// ---------------------------------------------------------------- WB: data answer
	logic w_req, w_cp, w_cpwe;
	// a uop squashed by a redirect out of WB2 must not perform anything here
	assign wq_e = w_req && !d_kill;
	wire        wcp_e = w_cp && !d_kill;
	logic [3:0] w_be;

	logic wd_itcm, wd_dtcm, wd_cach, wd_buf, wd_hit, wd_abort;
	// TCM region matches, for both the request's decisions (wd_*) and the read
	// data's selects (rd_*); each compare is split in two kept halves for timing
	(* keep = 1 *)wire             tm_il = (w_ra[21:12] & itcm_mask[9:0]) == 10'h0;
	(* keep = 1 *)wire             tm_ih = (w_ra[31:22] & itcm_mask[19:10]) == 10'h0;
	wire             tm_i = itcm_en && tm_il && tm_ih && (w_we || !itcm_ld);
	wire             tm_d = dtcm_en && ((w_ra[31:12] & dtcm_mask) == dtcm_base) && (w_we || !dtcm_ld);
	// a request to the cached range
	wire             w_ram = w_addr[31:24] == 8'h02 && (dsi || w_addr[23:22] == 2'b00);
	// the D ways' tag hits (valid, bits 23:DSB+5)
	logic [WAYS-1:0] hsv;
	always_comb
		for (int w = 0; w < WAYS; w++)
			hsv[w] = dt_bq[w*DLW+DTW+1] && dt_bq[w*DLW+:19-DSB] == w_addr[23:DSB+5];

	logic [WB-1:0] wd_way;
	logic          wd_thit;  // the tag compare alone (without der)
	logic wd_store_cache, wd_push, wd_need;  // need: a request for the machine
	logic        wd_tcmw;  // store into a TCM
	logic [ 2:0] wd_kind;
	logic [31:0] cp_rd;
	logic cp_write, cp_isop, cp_ok;
	logic [2:0] cp_kind;

	wire  [3:0] w_crn = w_cpop[10:7];
	wire  [3:0] w_crm = w_cpop[6:3];
	wire  [2:0] w_opc2 = w_cpop[2:0];

	// the highest matching MPU region
	wire  [7:0] w_region;
	assign w_region[7] = w_rm[7];
	genvar gn_dregion;
	generate
		for (gn_dregion = 0; gn_dregion < 7; gn_dregion = gn_dregion + 1) begin : g_data_region
			assign w_region[gn_dregion] = w_rm[gn_dregion] && !(|w_rm[7:gn_dregion+1]);
		end
	endgenerate

	always_comb begin
		// cacheable / bufferable only in main RAM, by the highest matching region's C
		// and B bits; no permission checks
		logic found;
		found    = w_ram;
		wd_abort = 1'b0;  // no MPU data aborts
		wd_itcm  = tm_i;
		wd_dtcm  = !tm_i && tm_d;
		wd_cach  = mpu_en && dc_en && found && |(w_region & dcb);
		wd_buf   = found && |(w_region & wbb);
		wd_hit   = 1'b0;
		wd_way   = '0;
		for (int w = 0; w < WAYS; w++)
		if ((hsv[w] && found)) begin
			wd_hit = 1'b1;
			wd_way = w[WB-1:0];
		end
		wd_thit = wd_hit;
		// der: the word comes from the fill's way (the line missed, so no tag hit)
		if (der) begin
			wd_hit = 1'b1;
			wd_way = vway[WB-1:0];
		end
	end

	// read-back registers: written by MCR (as MRC returns them), read in WB
	always_comb begin
		cprb_ra = w_cprb_ra;
		cprb_wa = cprb_ra;
		cprb_we = cp_write && (w_crn == 4'd6 || w_crn == 4'd9 || w_crn == 4'd13);
		cprb_wd = w_wdata;
		if (w_crn == 4'd9 && w_crm == 4'd1)
			cprb_wd = w_opc2[0] ?
				{20'h0, 6'h0, w_wdata[5:1], 1'b0} : {w_wdata[31:12], 6'h0, w_wdata[5:1], 1'b0};
	end
	// read with the request, bypassing an MCR write of the same entry
	logic [31:0] cprb_rd, cprb_bd;
	logic cprb_byp;
	assign cprb_q = cprb_v[cprb_ra] ? (cprb_byp ? cprb_bd : cprb_rd) : 32'h0;

	always_ff @(posedge clk) begin
		if (cprb_we) cprb[cprb_wa] <= cprb_wd;
		cprb_rd  <= cprb[cprb_ra_of(cp_op)];
		cprb_byp <= cprb_we && cprb_wa == cprb_ra_of(cp_op);
		cprb_bd  <= cprb_wd;
		if (rst) cprb_v[9:8] <= 2'b00;
		else if (cprb_we) cprb_v[cprb_wa] <= 1'b1;
	end

	// CP15 register reads and the maintenance operations
	always_comb begin
		logic [31:0] ap;
		ap      = w_opc2[0] ? iap : dap;
		cp_rd   = 32'h0;
		cp_isop = 1'b0;
		cp_kind = DK_DRAIN;
		case (w_crn)
			4'd0: cp_rd = (w_opc2 == 3'd1) ? 32'h0F0D2112 : (w_opc2 == 3'd2) ? 32'h00140180 : 32'h41059461;
			4'd1: cp_rd = ctrl;
			4'd2: cp_rd = {24'h0, w_opc2[0] ? icb : dcb};
			4'd3: cp_rd = {24'h0, wbb};
			4'd5: begin
				if (w_opc2[1]) cp_rd = ap;
				else for (int n = 0; n < 8; n++) cp_rd[n*2+:2] = ap[n*4+:2];
			end
			4'd6, 4'd9, 4'd13: cp_rd = cprb_q;
			4'd7: begin
				case ({
					w_crm, w_opc2
				})
					{
						4'd5, 3'd0
					} : begin
						cp_isop = 1'b1;
						cp_kind = DK_INV_I;
					end
					{
						4'd6, 3'd0
					} : begin
						cp_isop = 1'b1;
						cp_kind = DK_INV_D;
					end
					{
						4'd5, 3'd1
					}, {
						4'd5, 3'd2
					}, {
						4'd6, 3'd1
					}, {
						4'd6, 3'd2
					}, {
						4'd10, 3'd1
					}, {
						4'd10, 3'd2
					}, {
						4'd14, 3'd1
					}, {
						4'd14, 3'd2
					} : begin
						cp_isop = 1'b1;
						cp_kind = DK_LINE;
					end
					{
						4'd10, 3'd4
					} : begin
						cp_isop = 1'b1;
						cp_kind = DK_DRAIN;
					end
					default: ;  // WFI (the core halts), prefetch: nothing to do
				endcase
			end
			default: ;
		endcase
		cp_write = wcp_e && w_cpwe && !cp_isop;
	end

	wire [19:0] c6_msk = rmask_of(w_wdata[5:1]);  // a c6 write's region mask
	// The data request's region matches, in WB from the registered address (timing),
	// ahead of the tag compare. A c6 write the request's E saw in WB is in by now.
	generate
		for (g6n = 0; g6n < 8; g6n = g6n + 1) begin : g_n
			(* keep = 1 *) wire [5:0] pm;
			for (g6q = 0; g6q < 5; g6q = g6q + 1) begin : g_q

				assign pm[g6q] = mr_p[g6n][3*g6q+2] ? w_pg[2*g6q+:2] == mr_p[g6n][3*g6q+:2] :
					!mr_p[g6n][3*g6q+1] || w_pg[2*g6q+1] == mr_p[g6n][3*g6q];

			end
			assign pm[5] = mr_p[g6n][17] ? w_pg[11:10] == mr_p[g6n][16:15] :
				mr_p[g6n][16] ? w_pg[11] == mr_p[g6n][15] : !mr_p[g6n][15];
			assign w_rm[g6n] = &pm;
		end
	endgenerate
	always_ff @(posedge clk) begin
		logic        w9i;
		logic [19:0] tm;

		w9i = !rst && cp_write && w_crn == 4'd9 && w_crm == 4'd1 && w_opc2[0];

		tm  = rst ? 20'hFFFFF : w9i ? tmask_of(w_wdata[5:1]) : itcm_mask;
		// (i_rdr is late: it picks between two finished compares)
		f_tm <= i_rdr ? (i_addr_r[31:12] & tm) == 20'h0 : (i_addr_s[31:12] & tm) == 20'h0;
		// cacheability likewise, from ctrl as it will be next cycle
		begin
			logic [31:0] nc;

			nc = rst ?
				RESET_CTRL : (cp_write && w_crn == 4'd1) ? (w_wdata & 32'h000FF085) | 32'h00000078 : ctrl;

			f_ic <= nc[0] && nc[12] && (i_rdr ? icr(i_addr_r, dsi) : icr(i_addr_s, dsi));
		end
	end

	// The read data, chosen without the busy checks: the core uses it only when the
	// answer is ok.
	logic [31:0] d_rdata_h;  // the cache-hit candidate

	wire rb_hit = rbuf_v && rb_line && rbuf_a[4:2] == w_ra[4:2];  // the uncached read buffer has this word

	// the read data's TCM selects
	wire rd_itcm = tm_i;

	wire rd_dtcm_r = tm_d;

	// the cache word
	always_comb begin

		// a one-hot AND-OR of the ways' tag hits, over the fill's way when none hits
		// (timing). Lines are only filled from main RAM, so where the word is used the
		// short hits are the full ones.
		begin
			logic [WAYS-1:0] hs;
			hs        = hsv;

			d_rdata_h = |hs ? 32'h0 : dc_bq[vway[WB-1:0]];
			for (int w = 0; w < WAYS; w++) d_rdata_h = d_rdata_h | (dc_bq[w] & {32{hs[w]}});

		end
		// (Not gated by the region match, for timing: the read buffer never hits for
		// a cacheable access, and a hit in an uncacheable region is refused.)
	end

	// busy_d implies dp_v
	wire d_port_free = !(dp_v || col_d);

	wire d_hum_hit = stf && w_addr[DSB+4:5] != dp_a[DSB+4:5];

	// An I/O store holds the core until it is written, as on a DS: otherwise an interrupt could still come
	// some instructions behind "IME = 0". Of an STM only the last word does. The geometry ports' stores
	// don't, because games rely on their speed.
	logic io_w, io_d;  // the store in W is in the write buffer; it is written
	wire  w_ios = w_addr[31:24] == 8'h04 && w_addr[23:9] != 15'h0002 && !w_more;

	wire pc_nbs = 1'b0;

	wire pc_dok = 1'b1;

	// d_ok in two parts for timing: ok_e, whatever the region, and ok_t, which
	// depends on the region's C and B bits
	wire ok_e = wcp_e ? cp_ok : !wq_e || wd_abort || tm_i || tm_d || der;  // whatever the region
	wire ok_mm = mpu_en && dc_en && w_ram;  // the C bits count

	wire ok_t, sc_w, sc_d;
	generate
		if (1) begin : g_top
			// vx: a load's C, a store's C and B (sc_d); vw: does a hit store write the
			// way (sc_w). The regions are reduced in two halves; ok_1 / ok_0 are the
			// answers with and without that bit.
			wire [7:0] vx = dcb & (wbb | {8{!w_we}}), vw = dcb & (wbb | {8{!wb_full}});
			wire [3:0] a, x, y;
			for (g6q = 0; g6q < 4; g6q = g6q + 1) begin : g_p
				assign a[g6q] = w_rm[2*g6q+1] | w_rm[2*g6q];
				assign x[g6q] = w_rm[2*g6q+1] ? vx[2*g6q+1] : w_rm[2*g6q] & vx[2*g6q];
				assign y[g6q] = w_rm[2*g6q+1] ? vw[2*g6q+1] : w_rm[2*g6q] & vw[2*g6q];
			end
			(* keep = 1 *) wire a_hi = a[3] | a[2];
			(* keep = 1 *) wire x_hi = x[3] | (~a[3] & x[2]), x_lo = x[1] | (~a[1] & x[0]);
			(* keep = 1 *) wire y_hi = y[3] | (~a[3] & y[2]), y_lo = y[1] | (~a[1] & y[0]);
			wire ok0 = d_port_free && (w_we ? !wb_full && (!w_ios || io_d) : rb_hit && pc_dok);
			(* keep = 1 *) wire ok_0 = !wcp_e && ok0;
			(* keep = 1 *) wire ok_1 = !wcp_e && (!ok_mm ? ok0 : w_we ? d_port_free && (!wb_full || wd_thit) :
												  wd_thit && (d_port_free || d_hum_hit) && pc_dok);
			assign ok_t = (x_hi | (~a_hi & x_lo)) ? ok_1 : ok_0;
			assign sc_d = x_hi | (~a_hi & x_lo);
			assign sc_w = y_hi | (~a_hi & y_lo);
		end
	endgenerate

	assign d_ok_t = !wcp_e && ok_t;
	assign d_ok_e = ok_e;
	assign d_ok   = d_ok_t || d_ok_e;

	// (a finished maintenance op's value is compared with the replayed request's in
	// two halves, for timing)

	// the answer
	always_comb begin
		d_abort        = 1'b0;
		wd_store_cache = 1'b0;
		wd_push        = 1'b0;
		wd_need        = 1'b0;
		wd_kind        = DK_FILL;
		wd_tcmw        = 1'b0;
		cp_ok          = 1'b1;
		if (wcp_e) begin
			if (cp_isop) begin

				if (cmo_done) cp_ok = 1'b1;

				else begin
					cp_ok   = 1'b0;
					wd_need = 1'b1;
					wd_kind = cp_kind;
				end
			end
		end else if (wq_e) begin
			if (wd_abort) begin
				d_abort = 1'b1;
			end else if (wd_itcm) begin
				wd_tcmw = w_we;
			end else if (wd_dtcm) begin
				wd_tcmw = w_we;
			end else if (!der)
				if (!(d_hum_hit && !w_we && wd_cach && wd_hit))
					if (!(!d_port_free))
						if (!w_we) begin
							// (an LDM's word that is the burst's next one waits for it)
							if (!(wd_cach ? wd_hit : rb_hit) &&
								!(str && st == S_RD1 && rb_line && rb_nx == w_ra[4:2])) begin
								wd_need = 1'b1;
								wd_kind = wd_cach ? DK_FILL : DK_RD1;
							end
						end else begin
							// store: a write-back hit stays in the cache; everything else goes
							// through the write buffer
							if (wd_cach && wd_hit && wd_buf) begin
								wd_store_cache = 1'b1;
							end else if (!wb_full && !(w_ios && (io_w || io_d)) && !(pc_nbs && !wd_cach && nbp)) begin
								wd_push        = 1'b1;
								wd_store_cache = wd_cach && wd_hit;
							end
						end
		end
	end

	always_comb begin
		begin
			// the ITCM store, without the DTCM match in front of its address (timing)
			xw_itcm = itcm_en && tm_il && tm_ih && w_we && wq_e && !wcp_e;

			xw_dtcm = wd_tcmw && wd_dtcm;
			xw_dc   = wd_store_cache;
			xw_tag  = wd_store_cache && wd_buf;
			xw_a    = w_addr;
			xw_d    = w_wdata;
			xw_be   = w_be;
			xw_way  = wd_way;
		end
	end

	// The store's cache write, reduced like d_ok. sc_w: a hit store writes the way
	// (C, and B or room in the write buffer); sc_d: it makes the line dirty (C and B).
	wire sc_e = mpu_en && dc_en && w_ram && wq_e && !wcp_e && w_we && !tm_i && !tm_d &&
		d_port_free;
	logic [WAYS-1:0] sc_h;  // the way the store hits (the last one, as wd_way)
	always_comb begin
		logic hi;
		hi   = 1'b0;
		sc_h = '0;
		for (int w = WAYS - 1; w >= 0; w--) begin
			sc_h[w] = !hi && hsv[w];
			hi      = hi | sc_h[w];
		end
	end
	logic [31:0] ld_rest;  // the word without a TCM match (d_lw_rs)
	always_comb begin

		ld_rest = 32'h0;
		begin
			// The word without the TCMs, which the core's formatter selects last.
			logic [31:0] rest;
			logic        use_cache;
			// Where the read buffer misses, the answer logic has already established that
			// the cache or fill word is the right one (or the load is not answered).
			use_cache = !rb_hit;

			rest      = wcp_e ? cp_rd : use_cache ? d_rdata_h : rbuf_d;
			ld_rest   = rest;

		end
		// No store forwarding: arm9_core never requests a load in the clock after a
		// store it does not kill.

	end
	assign d_lw_it = itcm_bq;
	assign d_lw_dt = dtcm_bq;
	assign d_lw_rs = ld_rest;
	assign d_ls_it = !wcp_e && rd_itcm;
	assign d_ls_dt = !wcp_e && rd_dtcm_r;

	// The ITCM address is picked straight from the two fetch candidates and the
	// store (timing).
	wire it_fetch_s = !xw_itcm && !i_rdr;
	wire it_fetch_r = !xw_itcm && i_rdr;
	// Port A address and write muxes
	always_comb begin
		itcm_aa = ({13{xw_itcm}} & xw_a[14:2]) | ({13{it_fetch_s}} & i_addr_s[14:2]) |
			({13{it_fetch_r}} & i_addr_r[14:2]);
		itcm_we = xw_itcm ? xw_be : 4'h0;
		dtcm_we = xw_dtcm ? xw_be : 4'h0;
	end

	// ---------------------------------------------------------------- state machine
	// ends a state's bus request (with b_ack), from registers alone (timing)
	wire sb_rd = rd_sq ? k != 3'd0 && (rb_nx == 3'd7 || !(sq_w ? w_seq : sq_n)) :
		!rd_blk || k == 3'd7 || (rd_bx && k != 3'd0 && rb_nx == 3'd7);

	wire sb_end = st == S_RD1 ? sb_rd : st == S_FILL || st == S_IFILL ? k == 3'd7 : !wb_go;

	// victim way (D uses bits WB-1:0, I bits IWB-1:0)
	// (bits 23:5 name the line: main RAM and the BIOS differ in bits 23:22)
	assign ier   = f_req && f_ic && !pf_run && !iline && f_addr[23:5] == ip_a[23:5] && iarr[f_addr[4:2]];
	// der asks for a fill itself, so it takes the missed word without fsd's select
	assign fsd_f = dp_a[4:2];

	// the load is of the line being filled, and its word is there
	(* keep = 1 *) wire [4:0] c;
	generate
		for (g6q = 0; g6q < 5; g6q = g6q + 1) begin : g_c
			assign c[g6q] = w_addr[7+3*g6q+:3] == dp_a[7+3*g6q+:3];
		end
	endgenerate

	(* keep = 1 *)wire c_l = w_addr[6:5] == dp_a[6:5] && w_req && !w_we;

	(* keep = 1 *)wire c_a = &c && c_l;
	(* keep = 1 *)wire m_h = w_addr[31:26] == 6'h00;
	(* keep = 1 *)wire m_l = w_addr[25:24] == 2'b10 && w_addr[23:22] == dp_a[23:22] && !d_kill;
	(* keep = 1 *)wire g_l = darr[{1'b0, w_addr[3:2]}], g_h = darr[{1'b1, w_addr[3:2]}];
	assign der = c_a && m_h && m_l && (w_addr[4] ? g_h : g_l);

	// A BIOS line (ip_a[31]) fills from word 0: only main RAM's burst wraps at the
	// line's end; the fabric reads other targets word by word up to word 7.
	assign fsi = !pf_run && !ip_a[31] ? ip_a[4:2] : 3'd0;

	logic [DLW-1:0] tlane;  // the chosen way's lane
	// the set's round-robin counter, read in S_TAG / S_ITAG: the fill's way
	wire  [ WB-1:0] tlru = vway[WB-1:0];

	wire  [IWB-1:0] ilru = vway[IWB-1:0];
	// the chosen way's lane, registered in S_TAG: the eviction's address and
	// S_TAGW's write take it
	logic [DLW-1:0] ev_lane;
	assign tlane = ev_lane;
	logic [IWAYS-1:0] imask;  // I line op: the ways to invalidate
	localparam int IVW = ISB;
	logic [IVW-1:0] inv_n;  // the set S_INV clears
	// the D set the machine works on: the line's, or a set/way operand's
	wire logic [DSB-1:0] dset = dp_kind == DK_LINE ? (cmo_op[2:0] == 3'd2 ? sw_dset(
		cmo_val, swa_d
	) : cmo_val[DSB+4:5]) : dp_a[DSB+4:5];
	// Dirty bits, in one RAM: two a line, one per half-line (words 0-3, 4-7), as on
	// the ARM946E-S, so a write-back never writes a stale clean half over main RAM
	// that a DMA has filled since (a game does this: a store in a line's lower half,
	// then a card DMA into its upper half). Lane 2w + h holds way w's half h. A
	// write in the read's clock must read OLD_DATA: with DONT_CARE the other ways'
	// bits would be undefined, and a dirty line could read clean.
	logic [WAYS-1:0] dirt_q;  // the way's line is dirty (either half)
	logic [2*WAYS-1:0] dirt_h;  // per way {upper, lower}
	wire dirt_c = st == S_TAGW;  // a new line clears both
	wire dirt_d = !dirt_c;  // else a store hit sets its way's half
	wire [DSB-1:0] dirt_wa = dirt_d ? w_addr[DSB+4:5] : dset;
	logic [2*WAYS-1:0] dirt_we;
	wire dirt_en = dirt_c || sc_e;
	always_comb
		for (int g = 0; g < 2 * WAYS; g++)
			dirt_we[g] = (dirt_c ? vway[WB-1:0] == $clog2(WAYS)'(g / 2) :
						  sc_e && sc_h[g/2] && w_addr[4] == 1'(g % 2) && sc_d);
	// dirt_h is taken in S_TAG, the clock after S_TAG with k = 0: no write can fall
	// there, so the read needs no bypass
	logic [2*WAYS-1:0] dirt_rq;

	assign dirt_h = dirt_rq;

	always_comb for (int g = 0; g < WAYS; g++) dirt_q[g] = dirt_h[2*g] | dirt_h[2*g+1];
	generate
		if (1) begin : g_dirt
`ifdef ALTERA_RESERVED_QIS
			logic [16*WAYS-1:0] d_in, d_out;
			always_comb begin
				d_in = '0;
				for (int g = 0; g < 2 * WAYS; g++) d_in[8*g] = dirt_d;
			end
			altsyncram #(
				.operation_mode                    ("DUAL_PORT"),
				.width_a                           (16 * WAYS),
				.widthad_a                         (DSB),
				.numwords_a                        (1 << DSB),
				.width_byteena_a                   (2 * WAYS),
				.byte_size                         (8),
				.width_b                           (16 * WAYS),
				.widthad_b                         (DSB),
				.numwords_b                        (1 << DSB),
				.address_reg_b                     ("CLOCK0"),
				.outdata_reg_b                     ("UNREGISTERED"),
				.read_during_write_mode_mixed_ports("OLD_DATA"),
				.power_up_uninitialized            ("FALSE"),
				.ram_block_type                    ("M10K"),
				.intended_device_family            ("Cyclone V"),
				.lpm_type                          ("altsyncram")
			) u_ram (
				.clock0   (clk),
				.address_a(dirt_wa),
				.data_a   (d_in),
				.wren_a   (dirt_en),
				.byteena_a(dirt_we),
				.address_b(dt_aa),
				.q_b      (d_out)
			);
			always_comb for (int g = 0; g < 2 * WAYS; g++) dirt_rq[g] = d_out[8*g];
`else
			logic [2*WAYS-1:0] m[0:(1<<DSB)-1];
			initial for (int i = 0; i < (1 << DSB); i++) m[i] = '0;
			always_ff @(posedge clk) begin
				for (int g = 0; g < 2 * WAYS; g++) if (dirt_en && dirt_we[g]) m[dirt_wa][g] <= dirt_d;
				dirt_rq <= m[dt_aa];
			end
`endif
		end
	endgenerate

	logic dline;  // line op: 1 = D cache, 0 = I cache

	always_comb begin
		// port A defaults: a store's write
		dc_aa = xw_a[DSB+4:2];
		dc_ad = xw_d;
		for (int w = 0; w < WAYS; w++) dc_we[w] = (xw_dc && xw_way == w[WB-1:0]) ? xw_be : 4'h0;
		// the tag row
		dt_aa  = xw_a[DSB+4:5];
		// the only writes are S_TAGW's and S_INV's, so the default lanes are S_TAGW's
		// new line
		dt_ad  = {{(DLW - WB) {1'b0}}, tlru + 1'b1, {WAYS{1'b1, 1'b0, dp_a[31:DSB+5]}}};
		dt_we  = (xw_tag && !MEM1) ? ((WAYS + 1)'(1) << xw_way) : '0;
		ic_aa  = ip_a[ISB+4:2];
		ic_ad  = b_rdata;
		ic_we  = '0;
		it_aa  = ip_a[ISB+4:5];

		it_ad  = {{(ILW - IWB) {1'b0}}, ilru + 1'b1, {IWAYS{icr(ia, dsi), 1'b1, ia[31:ISB+5]}}};

		it_we  = '0;
		busy_d = 1'b0;
		busy_i = 1'b0;
		case (st)
			S_TAG, S_EVRD, S_EVRD2, S_EVWR, S_FILL, S_TAGW: begin
				busy_d = 1'b1;
				dc_aa  = {dset, st == S_FILL ? 3'(k + fsd_f) : k};  // (S_FILL only runs a fill)
				dt_aa  = dset;
				for (int w = 0; w < WAYS; w++) dc_we[w] = 4'h0;
				dt_we = '0;
				dc_ad = b_rdata;
				if (st == S_FILL && b_ack) dc_we[vway[WB-1:0]] = 4'hF;
				if (st == S_TAGW) begin
					if (dp_kind == DK_LINE) begin
						logic [DLW-1:0] t;
						t      = tlane;
						t[DTW] = 1'b0;  // clean
						if (cmo_op[6:3] != 4'd10) t[DTW+1] = 1'b0;  // invalidate
						dt_ad[WAYS*DLW-1:0] = {WAYS{t}};
						dt_we               = (WAYS + 1)'(1) << vway[WB-1:0];
					end else begin
						// the new line (the default lanes)
						dt_we = ((WAYS + 1)'(1) << vway[WB-1:0]) |
							((WAYS + 1)'(1) << WAYS);  // and the counter
					end
				end
			end
			S_PFCHK: begin
				it_aa = ia[ISB+4:5];
			end
			S_ITAG, S_IFILL, S_ITAGW: begin
				busy_i = !(pf_run && st != S_ITAGW);
				if (iline) busy_d = 1'b1;
				ic_aa = {ia[ISB+4:5], 3'(k + fsi)};
				it_aa = !iline ?
					ia[ISB+4:5] : (cmo_op[2:0] == 3'd2) ? sw_iset(cmo_val, swa_i) : cmo_val[ISB+4:5];
				if (st == S_IFILL && b_ack) ic_we[vway[IWB-1:0]] = 1'b1;
				if (st == S_ITAGW) begin
					if (iline) begin
						for (int x = 0; x < IWAYS; x++) it_ad[x*ILW+ITW+:2] = 2'b00;
						it_we = {1'b0, imask};
					end else
						it_we = ((IWAYS + 1)'(1) << vway[IWB-1:0]) |
							((IWAYS + 1)'(1) << IWAYS);  // new line, counter
				end
			end
			S_INV: begin
				if (dline) begin
					busy_d = 1'b1;
					dt_aa  = inv_n[DSB-1:0];
					begin  // valid, dirty and the counter cleared

						for (int x = 0; x < WAYS; x++) dt_ad[x*DLW+DTW+:2] = 2'b00;

						dt_ad[WAYS*DLW+:DLW] = '0;
					end
					dt_we = '1;
					for (int w = 0; w < WAYS; w++) dc_we[w] = 4'h0;
				end else begin
					busy_i = 1'b1;
					it_aa  = inv_n[ISB-1:0];
					begin
						for (int x = 0; x < IWAYS; x++) it_ad[x*ILW+ITW+:2] = 2'b00;
						it_ad[IWAYS*ILW+:ILW] = '0;
					end
					it_we = '1;
				end
			end
			default: ;
		endcase

		// a store writes only when no D op is there, so the fill's writes need no state
		for (int w = 0; w < WAYS; w++)
		dc_we[w] = ({4{st == S_FILL && b_ack && vway[WB-1:0] == w[WB-1:0]}}) |
			(w_be & {4{sc_e && sc_h[w] && sc_w}});
	end

	// bus
	function automatic logic gx_port(input logic [31:9] a);
		return a[27:24] == 4'h4 && a[23:12] == 12'h000 && a[11:9] == 3'b010;
	endfunction

	assign b_gx = st == S_WDRAIN && gx_port(
		wbuf_a[31:9]
	) || (st == S_EVDRN || st == S_EVWR) && gx_port(
		ev_a[26:4]
	);

	// System cycles on a DS: main RAM takes 7 and one more for each halfword. Palette and VRAM take 4 for
	// the first halfword and one for each further one, OAM and I/O the same by words. The later words of
	// one instruction or line go on without the first cost and don't wait ([0]).
	localparam logic [5:0] C_WORD = {5'd9, 1'b1}, C_HALF = {5'd8, 1'b1}, C_NEXT = {5'd2, 1'b0};
	// less what a fetch's and a fill's way through this module takes longer than a load's
	localparam logic [5:0] C_CODE = {5'd9 - 5'd1, 1'b1}, C_LINE = {5'd23 - 5'd2, 1'b1};
	logic ev_on;  // the line's first word is written back
	wire  w_main = w_addr[31:24] == 8'h02;
	wire  w_b16 = w_addr[31:24] == 8'h05 || w_addr[31:24] == 8'h06;  // palette, VRAM
	wire  w_b32 = w_addr[31:24] == 8'h04 || w_addr[31:24] == 8'h07;  // I/O, OAM
	wire  w_word = &w_be;
	wire [5:0] wr_cost = w_main ? (go_on ? C_NEXT : w_word ? C_WORD : C_HALF) :
		w_b16 ? (go_on ? C_NEXT : w_word ? {5'd5, 1'b1} : {5'd4, 1'b1}) :
		w_b32 ? (go_on ? {5'd1, 1'b0} : {5'd4, 1'b1}) : 6'd0;
	// An uncached read: a byte or halfword, or as many words of an LDM as lie in the line. Elsewhere than
	// in main RAM only those that are sooner here than on a DS wait: a palette word, and an LDM to the
	// line's end from palette and VRAM (less 1 and 3 cycles that the block takes longer here).
	wire [3:0] rd_room = 4'd8 - {1'b0, w_addr[4:2]};
	wire [3:0] rd_n = w_cnt == 4'd0 ? 4'd1 : w_cnt < rd_room ? w_cnt : rd_room;
	wire       rd_blk_w = w_cnt >= rd_room && rd_room != 4'd1;
	wire [5:0] rd_cost = go_on ? C_NEXT :
		w_main ? (w_word ? {5'd7 + {rd_n, 1'b0}, 1'b1} : C_HALF) :
		w_b16 && rd_blk_w ? {{rd_n, 1'b0} + (w_addr[25] ? 5'd0 : 5'd2), 1'b1} :
		w_b16 && !w_addr[25] && w_word && w_cnt == 4'd0 ? {5'd5, 1'b1} : 6'd0;

	assign b_lock = st == S_RD1 ? dp_lock : st == S_WDRAIN && wb_q[78];

	always_comb
		case (st)
			S_WDRAIN: b_cost = wb_q[77:72];
			S_EVDRN, S_EVWR: b_cost = ev_on ? C_NEXT : C_WORD;
			S_RD1: b_cost = dp_cost;
			S_IRD1: b_cost = ip_m ? C_CODE : 6'd0;
			S_FILL: b_cost = C_LINE;
			S_IFILL: b_cost = ip_m ? C_LINE : 6'd0;
			default: b_cost = 6'd0;
		endcase

	always_comb begin
		b_req   = sbr || (st == S_EVDRN && !ev_skip) || (st == S_EVWR && !wr_skip);
		b_we    = 1'b0;

		b_addr  = 32'h0;
		b_wdata = wbuf_d;
		b_be    = 4'hF;
		b_n8    = n8q;
		case (st)
			S_WDRAIN: begin
				b_we   = 1'b1;
				b_addr = wbuf_a;
				b_be   = wbuf_be;
			end
			S_EVDRN: begin
				b_we    = 1'b1;
				b_addr  = {ev_a, k[2:0], 2'b00};
				b_wdata = ev_rd;
			end
			// (the GBA slot's save, 0x0A/0x0B, is an 8-bit chip and needs the byte's own
			// address; other targets answer with the whole word)
			S_RD1: begin
				b_addr = rd_sq && k != 3'd0 ?
					{rbuf_a[31:5], rb_nx, 2'b00} : {dp_a[31:2], dp_a[27:25] == 3'b101 ? dp_a[1:0] : 2'b00};
			end

			S_IRD1: begin
				b_addr = {ip_a[31:2], 2'b00};
			end
			S_EVWR: begin
				b_we    = 1'b1;
				b_wdata = dc_aq[vway[WB-1:0]];
				b_addr  = {ev_a, k, 2'b00};
			end  // ev_a: {ev_lane, dset}, loaded in S_EVRD
			S_FILL: begin
				b_addr = {dp_a[31:5], 3'(k + fsd_f), 2'b00};
			end
			S_IFILL: begin
				b_addr = {ia[31:5], 3'(k + fsi), 2'b00};
			end
			default: ;
		endcase
	end

	always_ff @(posedge clk) begin
		// request registers
		f_req  <= i_req;

		f_addr <= i_addr;
		w_req  <= d_req;

		if (d_ld) begin

			w_we      <= d_we;

			w_be      <= d_be;
			w_addr    <= d_addr;
			w_pg      <= d_addr[23:12];

			w_ra      <= d_addr[31:2];

			w_seq     <= d_seq;
			w_cnt     <= d_cnt;
			w_more    <= d_more;
			w_lock    <= d_lock;
			w_cpwe    <= cp_we;
			w_cpop    <= cp_op;
			w_cprb_ra <= cprb_ra_of(cp_op);
		end
		// a CP15 op's data comes through d_wdata too
		if (d_ldw) w_wdata <= d_wdata;

		w_cp <= cp_req;

		if (rst) begin
			ctrl      <= RESET_CTRL;
			dcb       <= 8'h0;
			wbb       <= 8'h0;

			for (int n = 0; n < 8; n++) mr_p[n][17:15] <= 3'b001;
			dtcm_base <= 20'h0;
			dtcm_mask <= 20'hFFFFF;
			itcm_mask <= 20'hFFFFF;
			begin
				st  <= S_IDLE;
				sbr <= sbr_of(S_IDLE);
			end
			nbp      <= 1'b0;
			go_on    <= 1'b0;
			io_w     <= 1'b0;
			io_d     <= 1'b0;
			ev_on    <= 1'b0;
			wb_n     <= 4'd0;
			wb_rp    <= 3'd0;
			wb_wp    <= 3'd0;
			rbuf_v   <= 1'b0;
			ibuf_v   <= 1'b0;
			ev_v     <= 1'b0;
			dp_v     <= 1'b0;
			ip_v     <= 1'b0;
			pf_run   <= 1'b0;
			cmo_done <= 1'b0;
			ibz      <= 1'b0;
			stf      <= 1'b0;
			n8q      <= 1'b0;
			darr     <= 8'h0;
			iarr     <= 8'h0;

		end else begin
			// ---- CP15 register writes (MCR in WB)
			if (cp_write) begin
				case (w_crn)
					4'd1:    ctrl <= (w_wdata & 32'h000FF085) | 32'h00000078;
					4'd2:    if (!w_opc2[0]) dcb <= w_wdata[7:0];
					4'd3:    wbb <= w_wdata[7:0];
					4'd5:    ;
					4'd6: begin

						for (int q = 0; q < 6; q++)
						mr_p[w_crm[2:0]][3*q+:3] <= rg_code(w_wdata[12+2*q+:2], c6_msk[2*q+:2]);
						if (!w_wdata[0] || ((w_wdata[31:24] ^ 8'h02) & c6_msk[19:12]) != 8'h0)
							mr_p[w_crm[2:0]][17:15] <= 3'b001;

					end
					4'd9: begin
						if (w_crm == 4'd1) begin
							if (w_opc2[0]) begin
								itcm_mask <= tmask_of(w_wdata[5:1]);
							end else begin
								dtcm_base <= w_wdata[31:12] & tmask_of(w_wdata[5:1]);
								dtcm_mask <= tmask_of(w_wdata[5:1]);
							end
						end
					end
					default: ;
				endcase
			end
			if (wcp_e && cp_isop && cp_ok) cmo_done <= 1'b0;

			// ---- the ITCM write port was taken
			itcm_steal <= wd_tcmw && wd_itcm;

			// ---- requests from the answers
			begin
				logic wpop;
				wpop = (st == S_WDRAIN) && b_ack;
				if (wpop) wb_rp <= wb_rp + 3'd1;
				if (wd_push && w_ios) io_w <= 1'b1;
				else if (io_w && st == S_WDRAIN && wb_n == 4'd1 && (b_pre || b_ack)) begin
					io_w <= 1'b0;
					io_d <= 1'b1;
				end
				if (wd_push) begin
					wb_wp <= wb_wp + 3'd1;
				end
				wb_n <= wb_n + (wd_push ? 4'd1 : 4'd0) - (wpop ? 4'd1 : 4'd0);
			end
			// an uncached read result serves only the next completed access (the
			// replayed load); anything else completing first drops it
			if ((wq_e || wcp_e) && d_ok) begin
				rbuf_v <= 1'b0;
				go_on  <= w_more;
				io_d   <= 1'b0;
				if (!w_seq) str <= 1'b0;
				if (w_ra[4:2] == 3'd7) rb_same <= 1'b0;  // an LDM goes on in the next line
			end

			// The request registers load whenever no request is pending, so that their
			// enables do not wait for the MPU and tag compare. A finished maintenance
			// op's value stays for its replay to match (cmo_done).
			if (wd_need && !dp_v) begin
				dp_v    <= 1'b1;
				dp_kind <= wd_kind;
				dp_seq  <= w_seq;
				dp_cnt  <= w_cnt;
				str     <= 1'b0;
			end
			// dp_a is a line op's operand too: it holds while dp_v or busy_d (iline)
			if (!dp_v) begin
				dp_a    <= w_addr;
				dp_cost <= rd_cost;
				dp_lock <= w_lock;
			end

			if (f_req && !i_abort && !i_ok && !ip_v && !bsy_i && !col_i) begin
				logic itcm;

				itcm = itcm_en && !itcm_ld && f_tm;

				if (!itcm) ip_v <= 1'b1;
			end
			if (!ip_v && !bsy_i) begin
				ip_a <= f_addr;
				ip_m <= f_addr[31:24] == 8'h02;
			end
			// an uncached fetch result serves fetches from the same word (both Thumb
			// halfwords, and a refetch); another word or any store drops it
			if ((f_req && i_ok && f_addr[31:2] != ibuf_a[31:2]) || (wq_e && w_we)) ibuf_v <= 1'b0;

			// ---- the machine
			if (sbr) sbr <= !(b_ack && sb_end);  // (the five states with sbr set leave it only here)
			// with answer k (1 on) the word before it can be read from the next clock;
			// the last one only once the line is tagged
			stf <= st == S_FILL && !(b_ack && k == 3'd7);
			n8q <= n8q && !(b_ack && sb_end);
			if (st == S_EVRD && k == 3'd0) ev_on <= 1'b0;
			else if (b_ack && (st == S_EVDRN || st == S_EVWR)) ev_on <= 1'b1;
			if (st != S_FILL) darr <= 8'h0;

			else if (b_ack && k != 3'd0) darr[3'(fsd_f+k-3'd1)] <= 1'b1;

			if (st != S_IFILL) iarr <= 8'h0;
			else if (b_ack && k != 3'd0) iarr[3'(fsi+k-3'd1)] <= 1'b1;
			case (st)
				S_IDLE: begin
					k <= 3'd0;
					if (ev_v && !ev_pass) begin
						begin
							st  <= S_EVDRN;
							sbr <= sbr_of(S_EVDRN);
						end
						k       <= ev_k;
						ev_idle <= 1'b1;
					end else if (wbuf_v) begin
						st  <= S_WDRAIN;
						sbr <= sbr_of(S_WDRAIN);

					end else if (dp_v) begin
						case (dp_kind)
							DK_RD1: begin
								st <= S_RD1;
								sbr <= sbr_of(S_RD1);
								rd_blk <= dp_seq && dp_a[31:24] == 8'h02 && dp_a[4:2] != 3'd7;
								n8q <= dp_seq && dp_a[31:24] == 8'h02 && dp_a[4:2] != 3'd7;
								rd_sq <= dp_seq && dp_a[31:26] == 6'd1 && dp_a[25:24] != 2'd0 &&
									dp_a[4:2] != 3'd7;
								sq_n <= 1'b0;
								rd_bx <= 1'b0;
								if (dp_seq && dp_a[31:26] == 6'd1 && dp_a[25:24] != 2'd0 &&
									dp_a[4:2] != 3'd7 && {1'b0, dp_cnt} + {2'd0, dp_a[4:2]} >= 5'd8) begin
									rd_blk <= 1'b1;
									rd_bx  <= 1'b1;
									rd_sq  <= 1'b0;

									n8q    <= LDMB;

								end
							end
							DK_FILL: begin
								st  <= S_TAG;
								sbr <= sbr_of(S_TAG);
							end
							DK_INV_D: begin
								begin
									st  <= S_INV;
									sbr <= sbr_of(S_INV);
								end
								dline <= 1'b1;
								inv_n <= '0;
							end
							DK_INV_I: begin
								begin
									st  <= S_INV;
									sbr <= sbr_of(S_INV);
								end
								ibz   <= 1'b1;
								dline <= 1'b0;
								inv_n <= '0;
							end
							DK_LINE: begin
								swa_d <= '0;
								swa_i <= '0;
								// I-cache line ops
								if (cmo_op[6:3] == 4'd5) begin
									begin
										st  <= S_ITAG;
										sbr <= sbr_of(S_ITAG);
									end
									ibz   <= 1'b1;
									iline <= 1'b1;
								end else begin
									st  <= S_TAG;
									sbr <= sbr_of(S_TAG);
								end
							end
							default: begin
								dp_v     <= 1'b0;
								cmo_done <= 1'b1;
							end
						endcase
					end else if (ip_v) begin
						iline <= 1'b0;
						if (ip_cach) begin
							st  <= S_ITAG;
							sbr <= sbr_of(S_ITAG);
							ibz <= 1'b1;
						end else begin
							st  <= S_IRD1;
							sbr <= sbr_of(S_IRD1);
						end
					end
				end
				S_WDRAIN:
				if (b_ack && !wb_go) begin
					begin
						st <= S_IDLE;
					end
				end
				S_RD1: begin
					if (sq_w) sq_n <= w_seq;
					if (b_ack) begin
						rbuf_d <= b_rdata;
						if (!(rd_m && k != 3'd0)) begin
							rbuf_v  <= 1'b1;
							rbuf_a  <= dp_a;
							rb_same <= 1'b1;
							dp_v    <= 1'b0;
							str     <= rd_m;
						end else begin

							rbuf_v      <= str && !((wq_e || wcp_e) && d_ok && !w_seq) && !(wd_need && !dp_v);

							rbuf_a[4:2] <= rb_nx;

						end
						k <= k + 3'd1;
						if (rd_sq
							) begin  // on to the next word (it is behind this one, in the line), else done
							sq_n <= 1'b0;

							if (k != 3'd0 && (rb_nx == 3'd7 || !(sq_w ? w_seq : sq_n))) begin
								st <= S_IDLE;
							end

						end else if (!rd_blk || k == 3'd7 || (rd_bx && k != 3'd0 && rb_nx == 3'd7)) begin
							st <= S_IDLE;
						end

					end
				end
				S_IRD1:
				if (b_ack) begin
					ibuf_v <= 1'b1;
					ibuf_a <= ip_a;
					ibuf_d <= b_rdata;
					ip_v   <= 1'b0;
					begin
						st <= S_IDLE;
					end
				end
				S_TAG: begin
					// dt_aq holds the set's tag row (read last cycle)
					if (k == 3'd0) begin
						k <= 3'd1;  // wait one cycle for the read
					end else begin
						logic [ WB-1:0] w;
						logic           hit;
						logic [DLW-1:0] lw;
						hit = 1'b0;
						w   = dt_aq[WAYS*DLW+:WB];
						if (dp_kind == DK_LINE) begin
							if (cmo_op[2:0] == 3'd2) begin  // by set/way
								lw  = dlane(dt_aq[WAYS*DLW-1:0], sw_way(cmo_val));
								hit = lw[DTW+1];
								w   = sw_way(cmo_val);
							end else begin
								for (int x = 0; x < WAYS; x++)
								if (dt_aq[x*DLW+DTW+1] && dt_aq[x*DLW+:DTW] == cmo_val[31:DSB+5]) begin
									hit = 1'b1;
									w   = x[WB-1:0];
								end
							end
						end
						lw      = dlane(dt_aq[WAYS*DLW-1:0], w);
						lw[DTW] = dirt_q[w];
						vway    <= VWB'(w);

						vdh     <= {dirt_h[2*w+1], dirt_h[2*w]};
						ev_lane <= lw;
						k       <= 3'd0;
						if (dp_kind == DK_LINE) begin
							if (hit && lw[DTW] && cmo_op[6:3] != 4'd6) begin
								st  <= S_EVRD;
								sbr <= sbr_of(S_EVRD);
							end  // clean
							else begin
								st  <= S_TAGW;
								sbr <= sbr_of(S_TAGW);
							end
							if (!hit) begin  // nothing cached: done (or on to the next alias set)
								if (sw_more_d) begin
									swa_d <= swa_d + 1'b1;
									begin
										st  <= S_TAG;
										sbr <= sbr_of(S_TAG);
									end
								end else begin
									begin
										st  <= S_IDLE;
										sbr <= sbr_of(S_IDLE);
									end
									dp_v     <= 1'b0;
									cmo_done <= 1'b1;
								end
							end
						end else begin
							// fill: evict the round-robin victim first if it is dirty
							if (lw[DTW+1] && lw[DTW]) begin
								begin
									st  <= ev_v ? S_EVDRN : S_EVRD;
									sbr <= sbr_of(ev_v ? S_EVDRN : S_EVRD);
								end
								ev_idle <= 1'b0;
								k       <= ev_v ? ev_k : 3'd0;
							end  // one eviction buffer: it drains first
							else begin
								st  <= S_FILL;
								sbr <= sbr_of(S_FILL);
								stf <= 1'b1;
								n8q <= 1'b1;
							end
						end
					end
				end
				S_EVRD: begin

					// (ev_v is 0 here, so ev_a is free; S_EVWR's address reads it)
					ev_a <= {ev_lane[DTW-1:0], dset};

					if (dp_kind != DK_LINE) begin
						// copy the victim line: word k-1 is on the data port, word k's address is up
						if (k == 3'd7) begin
							st  <= S_EVRD2;
							sbr <= sbr_of(S_EVRD2);
						end else k <= k + 3'd1;
					end else begin
						st  <= S_EVWR;
						sbr <= sbr_of(S_EVWR);
					end  // data word k is read this cycle
				end
				S_EVRD2: begin  // the last word; the fill starts, the buffer drains later
					ev_dh <= vdh;
					ev_v  <= 1'b1;
					ev_k  <= 3'd0;
					k     <= 3'd0;
					begin
						st  <= S_FILL;
						sbr <= sbr_of(S_FILL);
						stf <= 1'b1;
						n8q <= 1'b1;
					end
				end
				S_EVDRN:
				if (b_ack || ev_skip) begin
					k    <= k + 3'd1;
					ev_k <= k + 3'd1;
					if (k == 3'd7) begin
						ev_v <= 1'b0;
						ev_k <= 3'd0;
						begin
							st  <= S_IDLE;
							sbr <= sbr_of(S_IDLE);
						end
					end else if (ev_idle && ev_pass) begin
						st  <= S_IDLE;
						sbr <= sbr_of(S_IDLE);
					end  // yield to the pending request; the rest drains later
				end
				S_EVWR:
				if (b_ack || wr_skip) begin
					k <= k + 3'd1;
					if (k != 3'd7) begin
						st  <= S_EVRD;
						sbr <= sbr_of(S_EVRD);
					end else if (dp_kind == DK_LINE) begin
						st  <= S_TAGW;
						sbr <= sbr_of(S_TAGW);
					end else begin
						st  <= S_FILL;
						sbr <= sbr_of(S_FILL);
						stf <= 1'b1;
						n8q <= 1'b1;
					end
				end
				S_FILL:
				if (b_ack) begin
					k <= k + 3'd1;
					if (k == 3'd7) begin
						st <= S_TAGW;
					end
				end
				S_TAGW: begin  // the row is written by port A this cycle
					if (dp_kind == DK_LINE && sw_more_d) begin
						swa_d <= swa_d + 1'b1;
						k     <= 3'd0;
						begin
							st  <= S_TAG;
							sbr <= sbr_of(S_TAG);
						end
					end else begin
						if (dp_kind == DK_LINE) cmo_done <= 1'b1;
						dp_v <= 1'b0;
						begin
							st  <= S_IDLE;
							sbr <= sbr_of(S_IDLE);
						end
					end
				end
				S_ITAG: begin
					if (k == 3'd0) k <= 3'd1;
					else begin
						k <= 3'd0;
						if (iline) begin
							// I-cache line invalidate: clear the matching way
							for (int x = 0; x < IWAYS; x++)

							imask[x] <= it_aq[x*ILW+ITW] && (cmo_op[2:0] == 3'd2 ? (sw_wayi(
								cmo_val
							) == x[IWB-1:0]) : (it_aq[x*ILW+:ITW] == cmo_val[31:ISB+5]));

							begin
								st  <= S_ITAGW;
								sbr <= sbr_of(S_ITAGW);
							end
						end else begin
							vway <= VWB'(it_aq[IWAYS*ILW+:IWB]);

							begin
								st  <= S_IFILL;
								sbr <= sbr_of(S_IFILL);
								n8q <= 1'b1;
							end
						end
					end
				end
				S_IFILL:
				if (b_ack) begin
					k <= k + 3'd1;
					if (k == 3'd7) begin
						st <= S_ITAGW;
					end
				end
				S_ITAGW: begin
					if (iline && sw_more_i) begin
						swa_i <= swa_i + 1'b1;
						k     <= 3'd0;
						begin
							st  <= S_ITAG;
							sbr <= sbr_of(S_ITAG);
						end
					end else if (iline) begin
						dp_v     <= 1'b0;
						cmo_done <= 1'b1;
					end else if (pf_run) begin
						pf_run <= 1'b0;
					end else begin
						ip_v <= 1'b0;
					end
					iline <= 1'b0;
					ibz   <= 1'b0;
					begin
						st  <= S_IDLE;
						sbr <= sbr_of(S_IDLE);
					end

				end
				S_PFCHK: ;
				S_INV: begin
					inv_n <= inv_n + 1'b1;

					if ((dline && inv_n == IVW'((1 << DSB) - 1)) ||
						(!dline && inv_n == IVW'((1 << ISB) - 1))) begin

						ibz      <= 1'b0;
						dp_v     <= 1'b0;
						cmo_done <= 1'b1;
						begin
							st  <= S_IDLE;
							sbr <= sbr_of(S_IDLE);
						end
					end
				end
				default: begin
					st  <= S_IDLE;
					sbr <= sbr_of(S_IDLE);
				end
			endcase
		end
	end

	// d_hold: from an uncached read's refusal until its first word comes. A missed
	// b_pre only costs a clock: the hold ends with b_ack.
	always_ff @(posedge clk)
		d_hold <= !rst && ((wd_need && !dp_v && wd_kind == DK_RD1) || (dp_v && dp_kind == DK_RD1) ||
						   (sq_w && !d_ok) || ((rd_sq || rd_bx) && st == S_RD1 && d_hold)) &&
			!(st == S_RD1 && (b_pre || b_ack));

	always_ff @(posedge clk) begin
		col_d <= !rst && busy_d;
		col_i <= !rst && bsy_i;
	end

	// whether the pending fetch is cacheable (MPU state at the time of the miss)
	always_ff @(posedge clk) if (!ip_v && !busy_i) ip_cach <= f_cach;

	// the eviction buffer: the victim line, word k-1 on the data port in S_EVRD and
	// the last in S_EVRD2
	always_ff @(posedge clk)
		if ((st == S_EVRD && dp_kind != DK_LINE && k != 3'd0) || st == S_EVRD2)
			ev_d[st == S_EVRD2 ? 3'd7 : k - 3'd1] <= dc_aq[vway[WB-1:0]];
	// the drain's word, read a clock ahead: in S_EVDRN k + 1 once a word is taken,
	// else k; on entry ev_k
	wire [2:0] ev_ra = st != S_EVDRN ? ev_k : (b_ack || ev_skip) ? k + 3'd1 : k;
	always_ff @(posedge clk) ev_rd <= ev_d[ev_ra];
	// the write buffer's RAM: the push at wp; the next head is read for the next clock
	wire [78:0] wb_new = {
		w_lock,
		wr_cost,
		w_addr,
		w_wdata,
		w_addr[31:12] == 20'h04000 && w_addr[11:4] == 8'h10 ? 4'd1 << w_addr[3:2] : 4'd0,
		w_be
	};
	always_ff @(posedge clk) begin
		if (!rst && wd_push) wb_m[wb_wp&3'(WBD-1)] <= wb_new;

		wb_rd <= wb_m[wb_ra&3'(WBD-1)];

	end

endmodule
