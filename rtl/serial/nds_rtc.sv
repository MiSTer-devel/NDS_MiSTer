// The ARM7's real-time clock: register 0x04000138 and the Seiko S-35180 behind it.
// While CS (bit 2) stays high, each write with SCK (bit 1) low moves one bit, LSB first: with bit 4 set,
// bit 0 goes to the chip; else the chip's next output bit lands in bit 0. A write that raises CS starts a
// transfer. Only byte 0 is writable; the high byte reads 0.
// The first byte is the command: 0110 and the register number bit-reversed, or `rrrr0110` (bit 7 = read).
// Registers: status 1 and 2, date and time (7 bytes), time (3), INT1 (1 or 3 bytes by status 2 bit 2),
// INT2 (3), clock adjust, free.
// Written date and time fields are cleaned as a DS does: a bad BCD digit or out-of-range value becomes the
// field's minimum, except that the second keeps any valid BCD value (60 reads back), and a day past the
// month's end becomes 01 and carries into the month. The hour is kept as 24-hour; status 1 bit 1 converts
// on writes and reads, and the PM bit reads as hour >= 12 in both modes.
// The second is not counted while CS is high, so a read sees one time; up to two seconds are held. Accesses
// must be at least 3 clocks apart.
// The /INT pin: status 2 bits 3:0 choose what INT1 does, bit 6 lets alarm 2 in. An alarm is looked at when a
// minute begins, and lasts until one begins that doesn't match. The 32 kHz output is left out.
// The clock starts at 2000-01-01 00:00:00; the boot program sets it through this register. It can also have it
// moved forward by a number of seconds (add), without alarms: whole days first, then second by second, 10 ms
// at most. After 2099 comes 2000, a century less, and the day of week is put right for that.
// SEC_TICKS: ticks a second
module nds_rtc #(
	parameter int SEC_TICKS = 33513982
) (
	input  logic        clk,
	input  logic        rst,
	input  logic        tick,  // 33.51 MHz enable
	input  logic        io_req,
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [31:0] io_wdata,
	output logic [31:0] io_rdata,
	output logic        int_n,  // the interrupt pin
	input  logic        add_we,
	input  logic [31:0] add,    // seconds
	input  logic [31:0] since,  // and the age of the time it was set to, in seconds
	output logic        adding  // from the clock after add_we until it is done
);
	// ---- BCD helpers
	function automatic logic [7:0] binc(input logic [7:0] v);
		if (v[3:0] != 4'h9) return {v[7:4], v[3:0] + 4'd1};
		return {v[7:4] == 4'h9 ? 4'h0 : v[7:4] + 4'd1, 4'h0};
	endfunction
	function automatic logic leap(input logic [7:0] y);  // 2000-2099
		return y[4] ?
			(y[3:0] == 4'h2 || y[3:0] == 4'h6) : (y[3:0] == 4'h0 || y[3:0] == 4'h4 || y[3:0] == 4'h8);
	endfunction
	function automatic logic [7:0] dim(input logic [4:0] m, input logic lp);
		case (m)
			5'h01, 5'h03, 5'h05, 5'h07, 5'h08, 5'h10, 5'h12: return 8'h31;
			5'h04, 5'h06, 5'h09, 5'h11:                      return 8'h30;
			5'h02:                                           return lp ? 8'h29 : 8'h28;
			default:                                         return 8'h00;
		endcase
	endfunction

	// A bad BCD digit or a value outside lo..hi gives lo
	function automatic logic insane(input logic [7:0] v, input logic [7:0] lo, input logic [7:0] hi);
		return v[3:0] > 4'd9 || v[7:4] > 4'd9 || v < lo || v > hi;
	endfunction
	function automatic logic [7:0] sanitize(input logic [7:0] v, input logic [7:0] lo, input logic [7:0] hi);
		return insane(v, lo, hi) ? lo : v;
	endfunction
	// A written hour to the 24-hour BCD hour: in 12-hour mode the PM bit adds 12. An invalid hour is 00.
	function automatic logic [5:0] hour24(input logic [7:0] v, input logic mode24);
		logic [7:0] h;
		logic       bad;
		h   = v & 8'h3f;
		bad = h[3:0] > 4'd9 || h > (mode24 ? 8'h23 : 8'h11);

		if (bad) h = 8'h00;
		else if (!mode24 && v[6]) h = h + (h[3:0] >= 4'd8 ? 8'h18 : 8'h12);

		return h[5:0];
	endfunction
	// the hour as a 12-hour read shows it
	function automatic logic [5:0] hour12(input logic [5:0] h);
		return h >= 6'h12 ? h - (h[3:0] < 4'd2 ? 6'h18 : 6'h12) : h;
	endfunction

	// ---- state
	logic [7:0] io;
	logic [4:0] mo_l;  // month and leap year, latched for the end-of-month test
	logic       lp;
	logic       poc;  // status 1 bit 7 (power on), cleared after a status 1 read
	logic [3:1] s1;  // status 1 bits 3:1 (bit 1: 24-hour mode)
	logic [6:0] s2;  // status 2, a copy of the RAM's; bit 2 also sets INT1's layout
	logic [4:0] freq;  // INT1's lowest five bits, a copy of the RAM's: 1, 2, 4, 8 and 16 Hz
	logic       int1, int2;  // the pin is pulled by INT1's minute and alarm modes, by alarm 2
	logic [1:0] fl;  // status 1 bits 5:4: alarm 2, alarm 1 has come, until read
	// RAM bytes: the registers and the date and time fields
	localparam logic [3:0] R_SE = 4'd0, R_MI = 4'd1, R_DY = 4'd2, R_DW = 4'd3, R_S2 = 4'd4, R_ADJ = 4'd5,
		R_FRE = 4'd6, R_YR = 4'd7, R_AL1 = 4'd8, R_MO = 4'd11, R_AL2 = 4'd12, R_HR = 4'd15;
	logic rm_we;
	logic [3:0] rm_ab, rm_ra;
	logic [7:0] rm_b, rq;
	(* ramstyle = "MLAB" *) logic [7:0] rm[0:15];
	// Sequences on the RAM. The second count reads and writes one field a clock: second, minute, hour, and on
	// a new day the month and year (for the month's length), day of week, day, month, year. K_DCR carries a
	// written day past the month's end. K_CLR is the reset command. K_AL compares the alarms with a new minute.
	// K_DAY starts a day's step, K_DWX moves the day of week once more.
	typedef enum logic [3:0] {
		K_IDLE,
		K_SE,
		K_SEW,
		K_MIW,
		K_DWW,
		K_DYW,
		K_CLR,
		K_HRW,
		K_MOR,
		K_YRR,
		K_MOW,
		K_YRW,
		K_DCR,
		K_AL,
		K_DAY,
		K_DWX
	} kst_t;
	kst_t       ks;
	logic [3:0] kc;  // step of K_CLR and K_AL
	logic [6:0] in_b;
	logic [2:0] in_bit, out_bit, out_pos;
	logic [3:0] in_pos;  // bytes received, saturates at 8
	logic c_ok, c_rd;  // command received; it is a read
	logic [ 2:0] c_reg;
	// A second is 32 parts, the last one shorter by what the division leaves; ph's bits are the 16 to 1 Hz outputs
	localparam int PART = (SEC_TICKS + 31) / 32;
	logic [19:0] div;
	logic [ 4:0] ph;
	logic       pend;

	// ---- register write decode
	wire        wr = io_req && io_we && io_be[0];
	wire  [7:0] val = io_wdata[7:0];
	wire        start = wr && val[2] && !io[2];
	wire        stop = wr && !val[2] && io[2];
	wire        clk_lo = wr && val[2] && io[2] && !val[1];
	wire        ibit = clk_lo && val[4];
	wire        rbit = clk_lo && !val[4];
	wire  [7:0] ib = {1'b0, in_b} | ({7'd0, val[0]} << in_bit);

	// The byte once its eighth bit is in; everything but the shift register waits for that
	wire  [7:0] bv = {val[0], in_b};

	wire        byte_in = ibit && in_bit == 3'd7;
	wire        cmd_in = byte_in && in_pos == 4'd0;
	wire        dat_in = byte_in && in_pos != 4'd0 && c_ok;
	wire  [7:0] cmd_b = bv[7:4] == 4'h6 ? {bv[0], bv[1], bv[2], bv[3], 4'h6} : bv;
	wire        p1 = in_pos == 4'd1;
	wire        xfer = c_ok && c_rd;

	// The date or time field this byte writes: 1 year .. 7 second. fld_r leaves out dat_in, so only the RAM's
	// write enable waits for the I/O request (timing).
	logic [2:0] fld_r;
	always_comb begin
		fld_r = 3'd0;
		if (c_reg == 3'd2 && in_pos <= 4'd7) fld_r = in_pos[2:0];
		if (c_reg == 3'd6 && in_pos <= 4'd3) fld_r = in_pos[2:0] + 3'd4;
	end
	wire [2:0] fld = dat_in ? fld_r : 3'd0;

	// ---- output byte: a flip-flop value, or the RAM byte at ob_a
	logic [7:0] ob0, obf;
	// the hour with its PM bit (bit 6), as 00-11 in 12-hour mode
	wire  [7:0] hr_b = {1'b0, rq[5:0] >= 6'h12, s1[1] ? rq[5:0] : hour12(rq[5:0])};
	logic [3:0] ob_a;
	logic       ob_ram;
	always_comb begin
		obf    = 8'h00;
		ob_a   = R_SE;
		ob_ram = 1'b0;
		if (xfer)
			case (c_reg)
				3'd0: if (out_pos == 3'd0) obf = {poc, 1'b0, fl, s1, 1'b0};
				3'd4:
				if (out_pos == 3'd0) begin
					ob_ram = 1'b1;
					ob_a   = R_S2;
				end
				3'd2:
				case (out_pos)
					3'd0: begin
						ob_ram = 1'b1;
						ob_a   = R_YR;
					end
					3'd1: begin
						ob_ram = 1'b1;
						ob_a   = R_MO;
					end
					3'd2: begin
						ob_ram = 1'b1;
						ob_a   = R_DY;
					end
					3'd3: begin
						ob_ram = 1'b1;
						ob_a   = R_DW;
					end
					3'd4: begin
						ob_ram = 1'b1;
						ob_a   = R_HR;
					end
					3'd5: begin
						ob_ram = 1'b1;
						ob_a   = R_MI;
					end
					3'd6: begin
						ob_ram = 1'b1;
						ob_a   = R_SE;
					end
					default: ;
				endcase
				3'd6:
				case (out_pos)
					3'd0: begin
						ob_ram = 1'b1;
						ob_a   = R_HR;
					end
					3'd1: begin
						ob_ram = 1'b1;
						ob_a   = R_MI;
					end
					3'd2: begin
						ob_ram = 1'b1;
						ob_a   = R_SE;
					end
					default: ;
				endcase
				3'd1:
				if (s2[2]) begin
					if (out_pos < 3'd3) begin
						ob_ram = 1'b1;
						ob_a   = R_AL1 + {2'd0, out_pos[1:0]};
					end
				end else if (out_pos == 3'd0) begin
					ob_ram = 1'b1;
					ob_a   = R_AL1 + 4'd2;
				end
				3'd5:
				if (out_pos < 3'd3) begin
					ob_ram = 1'b1;
					ob_a   = R_AL2 + {2'd0, out_pos[1:0]};
				end
				3'd3:
				if (out_pos == 3'd0) begin
					ob_ram = 1'b1;
					ob_a   = R_ADJ;
				end
				3'd7:
				if (out_pos == 3'd0) begin
					ob_ram = 1'b1;
					ob_a   = R_FRE;
				end
			endcase

		ob0 = ob_ram ? (ob_a == R_HR ? hr_b : rq) : obf;
	end

	// ---- one second later: each step writes the field read in the step before (rq) and reads the next
	wire  [7:0] k_inc = binc(rq);
	wire        n_day = k_inc == 8'h24;  // the hour wraps the day
	wire        eom = k_inc > dim(mo_l, lp);  // past the end of the month
	wire        yr_inc = k_inc == 8'h13;

	wire  [7:0] ob = ob0;

	// ---- RAM ports: the second count and the clear, else a command's field writes; reads follow the output
	// byte while idle
	logic [3:0] dat_ab;  // RAM byte a command's data byte writes
	logic [7:0] dat_b;
	logic       dat_wr;  // the byte would write
	// the written date's cleaned fields, and the day against its month's end
	wire  [7:0] yr_b = sanitize(bv, 8'h00, 8'h99);
	wire  [7:0] mo_b = sanitize(bv & 8'h1f, 8'h01, 8'h12);
	wire  [7:0] dy_b = sanitize(bv & 8'h3f, 8'h01, 8'h31);
	wire        dy_cy = dy_b > dim(mo_l, lp);
	// The written byte under the field's mask, or the field's minimum when the test fails
	logic       f_bad;
	logic [7:0] f_mask;
	always_comb begin
		f_bad  = 1'b0;
		f_mask = 8'hFF;
		case (fld_r)
			3'd1: f_bad = insane(bv, 8'h00, 8'h99);
			3'd2: begin
				f_mask = 8'h1F;
				f_bad  = insane(bv & 8'h1f, 8'h01, 8'h12);
			end

			3'd3: begin
				f_mask = 8'h3F;
				f_bad  = insane(bv & 8'h3f, 8'h01, 8'h31) || dy_cy;
			end

			3'd4: begin
				f_mask = 8'h07;
				f_bad  = insane(bv & 8'h07, 8'h00, 8'h06);
			end
			3'd6: begin
				f_mask = 8'h7F;
				f_bad  = insane(bv & 8'h7f, 8'h00, 8'h59);
			end

			3'd7: begin
				f_mask = 8'h7F;
				f_bad  = insane(bv & 8'h7f, 8'h00, 8'h79);
			end

			default: ;
		endcase
	end
	always_comb begin
		dat_wr = 1'b0;
		dat_ab = R_SE;
		dat_b = fld_r == 3'd5 ? {2'd0, hour24(bv, s1[1])} :
			f_bad ? {7'd0, fld_r == 3'd2 || fld_r == 3'd3} : bv & f_mask;
		case (c_reg)
			3'd4: begin
				dat_wr = p1;
				dat_ab = R_S2;
			end
			3'd1: begin
				dat_wr = s2[2] ? in_pos <= 4'd3 : p1;
				dat_ab = R_AL1 | {2'd0, s2[2] ? in_pos[1:0] - 2'd1 : 2'd2};
			end
			3'd5: begin
				dat_wr = in_pos <= 4'd3;
				dat_ab = R_AL2 | {2'd0, in_pos[1:0] - 2'd1};
			end
			3'd3: begin
				dat_wr = p1;
				dat_ab = R_ADJ;
			end
			3'd7: begin
				dat_wr = p1;
				dat_ab = R_FRE;
			end
			default: ;
		endcase
		case (fld_r)
			3'd1: begin
				dat_wr = 1'b1;
				dat_ab = R_YR;
			end
			3'd2: begin
				dat_wr = 1'b1;
				dat_ab = R_MO;
			end
			3'd5: begin
				dat_wr = 1'b1;
				dat_ab = R_HR;
			end
			3'd3: begin
				dat_wr = 1'b1;
				dat_ab = R_DY;
			end
			3'd4: begin
				dat_wr = 1'b1;
				dat_ab = R_DW;
			end
			3'd6: begin
				dat_wr = 1'b1;
				dat_ab = R_MI;
			end
			3'd7: begin
				dat_wr = 1'b1;
				dat_ab = R_SE;
			end
			default: ;
		endcase
	end
	wire        dat_w = dat_in && dat_wr;
	// A second that falls due while CS is high is committed when CS is low and counted once the sequencer is
	// free; k_n holds up to two
	logic [1:0] k_n;
	wire        k_rel = pend && !io[2];
	logic [31:0] left;  // seconds still to add
	wire        k_start = (k_n != 2'd0 || k_rel) && ks == K_IDLE && !adding;
	always_comb begin
		rm_we = 1'b0;
		rm_ab = dat_ab;
		rm_b  = dat_b;
		rm_ra = ob_a;
		case (ks)
			K_SE:    rm_ra = R_SE;
			K_SEW: begin
				rm_we = 1'b1;
				rm_ab = R_SE;
				rm_b  = k_inc == 8'h60 ? 8'h00 : k_inc;
				rm_ra = R_MI;
			end
			K_MIW: begin
				rm_we = 1'b1;
				rm_ab = R_MI;
				rm_b  = k_inc == 8'h60 ? 8'h00 : k_inc;
				rm_ra = R_HR;
			end
			K_HRW: begin
				rm_we = 1'b1;
				rm_ab = R_HR;
				rm_b  = n_day ? 8'h00 : k_inc;
				rm_ra = R_MO;
			end
			K_MOR:   rm_ra = R_YR;
			K_YRR:   rm_ra = R_DW;
			K_DWW, K_DWX: begin
				rm_we = 1'b1;
				rm_ab = R_DW;
				rm_b  = {5'd0, rq[2:0] >= 3'd6 ? 3'd0 : rq[2:0] + 3'd1};
				rm_ra = R_DY;
			end
			K_DYW: begin
				rm_we = 1'b1;
				rm_ab = R_DY;
				rm_b  = eom ? 8'h01 : k_inc;
				rm_ra = R_MO;
			end
			K_MOW: begin
				rm_we = 1'b1;
				rm_ab = R_MO;
				rm_b  = yr_inc ? 8'h01 : {3'd0, k_inc[4:0]};
				rm_ra = R_YR;
			end
			K_YRW: begin
				rm_we = 1'b1;
				rm_ab = R_YR;
				rm_b  = k_inc;
				rm_ra = R_DW;
			end
			K_DCR, K_DAY: rm_ra = R_MO;
			K_CLR: begin
				rm_we = 1'b1;
				rm_ab = kc;
				rm_b  = (kc == R_DY || kc == R_MO) ? 8'h01 : 8'h00;
			end
			K_AL:    rm_ra = al_ra;
			default: rm_we = dat_w;
		endcase
	end

	// ---- alarms: day of week, hour and minute, each against both alarms' byte. A byte counts only with its
	// bit 7 set, and an alarm without any never comes.
	logic [3:0] al_ra;
	logic [6:0] al_v;  // the time's byte
	logic [2:1] al_on, al_ok;  // some byte counts; those that do are equal
	wire  [2:1] al_hit = al_on & al_ok;
	logic       minute;  // this second begins a minute
	wire        al_eq = kc < 4'd4 ? rq[2:0] == al_v[2:0] : rq[6:0] == al_v;
	always_comb
		case (kc)
			4'd0:    al_ra = R_DW;
			4'd1:    al_ra = R_AL1;
			4'd2:    al_ra = R_AL2;
			4'd3:    al_ra = R_HR;
			4'd4:    al_ra = R_AL1 + 4'd1;
			4'd5:    al_ra = R_AL2 + 4'd1;
			4'd6:    al_ra = R_MI;
			4'd7:    al_ra = R_AL1 + 4'd2;
			default: al_ra = R_AL2 + 4'd2;
		endcase

	// The pin. A frequency output is low in the first half of its period.
	wire        int_f = s2[1:0] == 2'b01 && !s2[3] && (freq & ~{ph[0], ph[1], ph[2], ph[3], ph[4]}) != 5'd0;
	assign int_n = !(int_f || int1 || int2);

	// Writes land a clock late, for timing. Nothing reads a byte in the clock after it is written.
	logic       rw_v;
	logic [3:0] rw_ab;
	logic [7:0] rw_b;
	always_ff @(posedge clk) begin
		rw_v  <= rm_we;
		rw_ab <= rm_ab;
		rw_b  <= rm_b;
		if (rw_v) rm[rw_ab] <= rw_b;
		rq <= rm[rm_ra];
	end

	assign io_rdata = {24'd0, io};  // a read does not change io

	always_ff @(posedge clk) begin
		if (rst) begin
			io      <= '0;
			poc     <= 1'b1;
			s1      <= 3'b001;
			s2      <= '0;
			freq    <= '0;
			fl      <= '0;
			int1    <= 1'b0;
			int2    <= 1'b0;
			in_b    <= '0;
			in_bit  <= '0;
			out_bit <= '0;
			out_pos <= '0;
			in_pos  <= '0;
			c_ok    <= 1'b0;
			c_rd    <= 1'b0;
			c_reg   <= '0;
			div     <= 20'(PART - 1);
			ph      <= '0;
			pend    <= 1'b0;
			k_n     <= '0;
			minute  <= 1'b0;
			adding  <= 1'b0;
			ks      <= K_CLR;
			kc      <= '0;
		end else begin
			// the second count
			case (ks)
				K_IDLE:
				if (k_start) ks <= K_SE;
				else if (adding) begin
					if (left == 32'd0) adding <= 1'b0;
					else if (left >= 32'd86400) begin
						left <= left - 32'd86400;
						ks   <= K_DAY;
					end else begin
						left <= left - 32'd1;
						ks   <= K_SE;
					end
				end
				K_DAY:   ks <= K_MOR;
				K_SE:    ks <= K_SEW;
				K_SEW: begin
					ks     <= k_inc == 8'h60 ? K_MIW : K_IDLE;
					minute <= k_inc == 8'h60;
					if (k_inc == 8'h30 && s2[3:0] == 4'h3) int1 <= 1'b0;
				end
				K_MIW:   ks <= k_inc == 8'h60 ? K_HRW : K_AL;
				K_HRW:   ks <= n_day ? K_MOR : K_AL;
				K_MOR: begin
					mo_l <= rq[4:0];
					ks   <= K_YRR;
				end
				K_YRR: begin
					lp <= leap(rq);
					ks <= K_DWW;
				end
				K_DWW:   ks <= K_DYW;
				K_DYW:   ks <= eom ? K_MOW : K_AL;
				K_MOW:   ks <= yr_inc ? K_YRW : minute ? K_AL : K_IDLE;
				K_YRW:   ks <= adding && k_inc == 8'h00 ? K_DWX : minute ? K_AL : K_IDLE;
				K_DCR:   ks <= K_MOW;
				K_CLR: begin
					kc <= kc + 4'd1;
					if (kc == 4'd15) ks <= K_IDLE;
				end
				K_AL: if (adding) ks <= K_IDLE;
				else begin
					kc <= kc + 4'd1;
					case (kc)
						4'd0: begin
							al_on <= 2'b00;
							al_ok <= 2'b11;
						end
						4'd4:       al_v <= hr_b[6:0];
						4'd1, 4'd7: al_v <= rq[6:0];
						4'd2, 4'd5, 4'd8: if (rq[7]) begin
							al_on[1] <= 1'b1;
							if (!al_eq) al_ok[1] <= 1'b0;
						end
						4'd3, 4'd6, 4'd9: if (rq[7]) begin
							al_on[2] <= 1'b1;
							if (!al_eq) al_ok[2] <= 1'b0;
						end
						default: begin
							kc     <= '0;
							ks     <= K_IDLE;
							minute <= 1'b0;
							if (s2[3:0] == 4'h4) begin
								int1  <= al_hit[1];
								fl[0] <= fl[0] || al_hit[1];
							end else if (s2[1]) int1 <= 1'b1;
							if (s2[6]) begin
								int2  <= al_hit[2];
								fl[1] <= fl[1] || al_hit[2];
							end
						end
					endcase
				end
				default: ks <= K_IDLE;
			endcase
			if (rm_we && rm_ab == R_S2) s2 <= rm_b[6:0];
			if (rm_we && rm_ab == R_AL1 + 4'd2) freq <= rm_b[4:0];
			if (s2[3:0] == 4'd0 || s2[1:0] == 2'b01 || s2[3]) int1 <= 1'b0;
			if (!s2[6]) int2 <= 1'b0;
			if (s2[3:0] == 4'h7 && tick && ph == 5'd0 && div == 20'(PART * 3 / 4)) int1 <= 1'b0;  // after 1/128 s
			if (add_we) begin
				left   <= add + since;
				adding <= 1'b1;
			end
			if (k_rel) pend <= 1'b0;
			k_n <= k_n + {1'b0, k_rel} - {1'b0, k_start};
			if (tick) begin
				div <= div - 20'd1;
				if (div == '0) begin
					div <= ph == 5'd30 ? 20'(SEC_TICKS - 31 * PART - 1) : 20'(PART - 1);
					ph  <= ph + 5'd1;
					if (ph == 5'd31) pend <= 1'b1;
				end
			end

			// register and serial protocol
			if (wr) io <= val[4] ? val : {val[7:1], rbit ? ob[out_bit] : io[0]};
			if (start) begin
				in_b    <= '0;
				in_bit  <= '0;
				in_pos  <= '0;
				out_bit <= '0;
				out_pos <= '0;
				c_ok    <= 1'b0;
			end
			if (stop && c_ok && c_rd && c_reg == 3'd0 && in_pos != 4'd0) begin
				poc <= 1'b0;
				fl  <= 2'd0;
			end
			if (rbit) begin
				out_bit <= out_bit + 3'd1;
				if (out_bit == 3'd7 && out_pos != 3'd7) out_pos <= out_pos + 3'd1;
			end
			if (ibit) begin
				in_b   <= ib[6:0];
				in_bit <= in_bit + 3'd1;
				if (in_bit == 3'd7) begin
					in_b <= '0;
					if (in_pos != 4'd8) in_pos <= in_pos + 4'd1;
				end
			end
			if (cmd_in) begin
				c_ok  <= cmd_b[3:0] == 4'h6;
				c_rd  <= cmd_b[7];
				c_reg <= cmd_b[6:4];
			end

			// command writes; the RAM bytes go through rm_* above
			if (dat_in)
				case (c_reg)
					3'd0:
					if (p1) begin
						s1 <= bv[3:1];
						if (bv[0]) begin
							poc  <= 1'b0;
							fl   <= 2'd0;
							ks   <= K_CLR;
							kc   <= '0;
							k_n  <= '0;  // a second committed before this was counted, then cleared
							div  <= 20'(PART - 1);  // and a new one starts
							ph   <= '0;
							pend <= 1'b0;
						end
					end
					default: ;
				endcase
			// the month and leap year for the written day's end of month, and its carry
			case (fld)
				3'd1:    lp <= leap(yr_b);
				3'd2:    mo_l <= mo_b[4:0];
				3'd3:    if (dy_cy) ks <= K_DCR;
				default: ;
			endcase
		end
	end
endmodule
