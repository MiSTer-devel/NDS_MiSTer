// The ARM7's SPI bus (SPICNT 0x040001C0, SPIDATA 0x040001C2) with the three devices on it: power manager,
// firmware flash and TSC2046 touchscreen controller.
// SPICNT keeps bits 15, 14, 11, 10, 9:8 and 1:0 of a 16- or 32-bit write (8-bit writes are ignored); bit 7
// is busy. A SPIDATA write with the bus enabled and idle sends a byte: the device answers at once, the
// answer reads once busy drops (0 while disabled or busy), and busy lasts 64 << baud bus clocks. Without
// bit 11 (hold) chip select drops after the byte; clearing bit 15 drops it too. irq pulses at the end if
// bit 14 is set. A 32-bit write takes SPICNT first. One answer register serves all devices.
//
// Power manager: an index byte (bit 7 read, bits 2:0 register), then each byte reads or writes that
// register: 0 control (a write with bit 6 powers off), 1 battery (0 = good), 2 amplifier, 3 volume,
// 4 backlight (0x40 | 4 bits). 5-7 are 4 again, and 8-7Fh repeat 0-7, as on a DS Lite.
//
// Firmware flash, 256 KiB, read from a copy outside (fw_*): READ 03h, FAST READ 0Bh, RDSR 05h, WREN 06h,
// WRDI 04h, RDID 9Fh (20h 40h 12h). PW 0Ah writes, only after WREN and only in the image's last six pages,
// WiFi connections and user settings, so a stray write can't damage the firmware; the address wraps in its
// page, and each byte is written as it comes. Releasing ends the write enable, and the status then shows busy
// once. PP, the erases and writes elsewhere are not there. Other commands answer FFh. A byte is fetched
// when asked for; fw_req holds busy until fw_ack.
//
// Touchscreen: a byte with bit 7 set converts channel bits 6:4 (bit 3: 8-bit mode); the next two bytes
// return the 12-bit result (bits 11:5, then 4:0 << 3). Channel 1 is Y, 5 X, 6 the microphone (mic,
// or noise while `blow`), others FFFh. Pen up reads X 0 and Y FFFh. Pen down gives ((t * k) >> 8) + o, clamped to 0..4095,
// for the pixel t and the axis's calibration k and o, which the boot program makes the inverse of the
// firmware's own calibration points, so games get the cursor's pixel.
module nds_spi (
	input  logic        clk,
	input  logic        rst,
	input  logic        tick,     // 33.51 MHz enable
	input  logic        io_req,
	input  logic        io_we,
	input  logic [ 3:0] io_be,
	input  logic [31:0] io_wdata,
	output logic [31:0] io_rdata,
	output logic        irq,
	output logic        pwr_off,  // pulse
	output logic [ 1:0] bl_off,   // {upper, lower} backlight off (register 0 bits 3, 2)
	// firmware image: word address, held until fw_ack; byte 0 is fw_rdata[7:0]
	output wire         fw_req,
	output wire  [17:2] fw_addr,
	input  logic        fw_half,  // the image is 128 KiB, mirrored: address bit 17 is ignored (static)
	input  logic        fw_ack,
	input  logic [31:0] fw_rdata,
	output wire         fw_we,    // the request writes byte fw_wd at lane fw_be
	output wire  [ 7:0] fw_wd,
	output wire  [ 3:0] fw_be,
	input  logic        blow,     // somebody blows into the microphone
	input  logic [11:0] mic,      // what it hears; 800h is silence
	output logic        mic_use,  // one clock: a sample was taken
	input  logic        pen,
	input  logic [ 7:0] tx,       // pen pixel x
	input  logic [ 7:0] ty,
	input  logic [13:0] kx,       // calibration scale per axis, unsigned 6.8
	ky,
	input  logic [13:0] ox,  // calibration offset per axis, signed
	oy,
	output logic  pen_down
);
	// ---- SPICNT
	logic en, ie, hold, m16, busy;
	logic [1:0] dev, baud;
	logic [8:0] tmr;
	logic [7:0] sd;

	wire        wcnt = io_req && io_we && io_be[1:0] == 2'b11;
	wire        wdat = io_req && io_we && io_be[2];
	wire        n_en = wcnt ? io_wdata[15] : en;
	wire        n_hold = wcnt ? io_wdata[11] : hold;
	wire  [1:0] n_dev = wcnt ? io_wdata[9:8] : dev;
	wire  [1:0] n_baud = wcnt ? io_wdata[1:0] : baud;
	wire  [7:0] v = io_wdata[23:16];
	wire        go = wdat && n_en && !busy;
	wire        rel = (go && !n_hold) || (wcnt && en && !io_wdata[15]);
	wire  [1:0] rdev = go ? n_dev : dev;

	// ---- firmware flash
	logic f_wel, f_wait;
	// the command, as the class tested for: 0 other, 1 03h, 2 0Bh, 3 05h, 4 0Ah, 5 9Fh
	logic [2:0] f_cmd;
	function automatic logic [2:0] fcls(input logic [7:0] v);
		case (v)

			8'h03: fcls = 3'd1;
			8'h0B: fcls = 3'd2;

			8'h05:   fcls = 3'd3;
			8'h0A:   fcls = 3'd4;
			8'h9F:   fcls = 3'd5;
			default: fcls = 3'd0;
		endcase
	endfunction
	logic [ 2:0] f_pos;

	wire         f_hold = f_pos != 3'd0;  // chip select held: bytes so far (saturates at 7) is not 0

	logic [17:0] f_ra;  // next byte address
	logic [18:0] f_ra1;
	assign fw_req  = f_wait;

	assign fw_addr = {f_ra[17] && !fw_half, f_ra[16:2]};

	wire        f_go = go && n_dev == 2'd1;

	wire [17:0] f_na = {f_ra[9:0], v};
	wire        f_take = f_wait && fw_ack;
	logic f_we, f_wip;  // a write is pending; busy to be reported
	assign fw_we = f_we, fw_wd = sd, fw_be = 4'b0001 << f_ra[1:0];

	wire        f_set = &f_ra[16:11] && f_ra[10:9] != 2'd0 && (f_ra[17] || fw_half);  // 0x3FA00 up

	logic [7:0] f_byte;
	always_comb
		case (f_ra[1:0])
			2'd0: f_byte = fw_rdata[7:0];
			2'd1: f_byte = fw_rdata[15:8];
			2'd2: f_byte = fw_rdata[23:16];
			2'd3: f_byte = fw_rdata[31:24];
		endcase

	// ---- power manager
	logic p_hold, p_rd;
	logic [2:0] p_reg;
	logic [6:0] p_r0;
	assign bl_off = ~p_r0[3:2];
	logic       p_r2;
	logic [1:0] p_r3;
	logic [3:0] p_r4;
	logic [7:0] p_val;
	always_comb
		case (p_reg)
			3'd0:    p_val = {1'b0, p_r0};
			3'd2:    p_val = {7'd0, p_r2};
			3'd3:    p_val = {6'd0, p_r3};
			3'd4:    p_val = {4'h4, p_r4};
			default: p_val = 8'h00;
		endcase

	// ---- touchscreen
	logic [ 1:0] t_pos;  // byte after the control byte (saturates)
	logic [ 3:0] t_ctl;  // channel, 8-bit mode
	logic [11:0] t_mic;  // the microphone when it was asked for; the answer is read in two halves
	logic [15:0] noise = 16'd1;
	always_ff @(posedge clk) noise <= {noise[14:0], noise[15] ^ noise[13] ^ noise[12] ^ noise[10]};
	// The conversion: t * k is summed a bit of t a clock, LSB first and halving, which gives (t * k) >> 8
	// after 8 clocks; o and the clamp follow combinationally. The answer is read 64 or more ticks later.
	logic [ 8:0] tc_m;  // pixel bits still to add, under a marker: 1 = done
	logic        tc_x;
	logic [13:0] tc_p;
	wire         tc_go = go && n_dev == 2'd2 && v[7];
	wire  [13:0] tc_k = tc_x ? kx : ky;
	wire  [13:0] tc_o = tc_x ? ox : oy;
	wire  [14:0] tc_s;

	wire  [13:0] tc_b = tc_m[0] ? tc_k : 14'd0;

	wire  [17:0] ra_l;
	nds_dsp_add2 #(
		.W1(14)
	) u_ra1 (
		.a0(f_ra[16:0]),
		.b0(17'd1),
		.s0(ra_l),
		.a1(tc_p),
		.b1(tc_b),
		.s1(tc_s)
	);
	assign f_ra1 = {f_ra[17] && ra_l[17], f_ra[17] ^ ra_l[17], ra_l[16:0]};
	wire  [15:0] tc_sum = {2'b0, tc_p} + {{2{tc_o[13]}}, tc_o};
	// tc_p is cleared a clock after the control byte, and the steps wait for it (timing)
	logic        tc_q;
	always_ff @(posedge clk) tc_q <= !rst && tc_go;

	always_ff @(posedge clk) begin
		if (rst) begin
			tc_x <= 1'b0;
			tc_m <= 9'd1;
		end else if (tc_go) begin
			tc_x <= v[6:4] == 3'd5;
			tc_m <= {1'b1, v[6:4] == 3'd5 ? tx : ty};
		end else if (tc_m != 9'd1 && !tc_q) tc_m <= {1'b0, tc_m[8:1]};

		if (rst || tc_q) tc_p <= '0;
		else if (tc_m != 9'd1) tc_p <= tc_s[14:1];
	end

	wire  [11:0] t_raw = tc_sum[15] ? 12'h000 : tc_sum[14:12] != 3'd0 ? 12'hFFF : tc_sum[11:0];
	logic [11:0] t_res;
	always_comb begin
		case (t_ctl[3:1])
			3'd1:    t_res = pen ? t_raw : 12'hFFF;
			3'd5:    t_res = pen ? t_raw : 12'h000;
			3'd6:    t_res = t_mic;
			default: t_res = 12'hFFF;
		endcase
		if (t_ctl[0]) t_res[3:0] = 4'h0;
	end
	assign pen_down = pen;

	always_ff @(posedge clk) begin
		if (rst) begin
			en       <= 1'b0;
			ie       <= 1'b0;
			hold     <= 1'b0;
			m16      <= 1'b0;
			busy     <= 1'b0;
			dev      <= '0;
			baud     <= '0;
			tmr      <= '0;
			sd       <= '0;
			irq      <= 1'b0;
			mic_use  <= 1'b0;
			pwr_off  <= 1'b0;
			io_rdata <= '0;
			f_wel    <= 1'b0;
			f_wait   <= 1'b0;
			f_we     <= 1'b0;
			f_wip    <= 1'b0;
			f_cmd    <= '0;
			f_pos    <= '0;
			f_ra     <= '0;
			p_hold   <= 1'b0;
			p_rd     <= 1'b0;
			p_reg    <= '0;
			p_r0     <= 7'h0D;
			p_r2     <= 1'b0;
			p_r3     <= '0;
			p_r4     <= '0;
			t_pos    <= '0;
			t_ctl    <= '0;
		end else begin
			irq      <= 1'b0;
			mic_use  <= 1'b0;
			pwr_off  <= 1'b0;
			io_rdata <= {8'd0, en && !busy ? sd : 8'd0, en, ie, 2'd0, hold, m16, dev, busy, 5'd0, baud};

			if (!(io_req && !io_we)) io_rdata <= '0;

			if (wcnt) begin
				en   <= io_wdata[15];
				ie   <= io_wdata[14];
				hold <= io_wdata[11];
				m16  <= io_wdata[10];
				dev  <= io_wdata[9:8];
				baud <= io_wdata[1:0];
			end

			// transfer time; a firmware byte still on its way holds busy
			if (go) begin
				busy <= 1'b1;

				tmr  <= {n_baud == 2'd3, n_baud[1], n_baud != 2'd0, 6'h3F};  // (64 << baud) - 1
			end else if (busy && tick) begin
				if (tmr != 9'd0) tmr <= tmr - 9'd1;
				else if (!f_wait) begin
					busy <= 1'b0;
					irq  <= ie;
				end
			end

			// power manager
			if (go && n_dev == 2'd0) begin
				if (!p_hold) begin
					p_hold <= 1'b1;
					p_rd   <= v[7];
					p_reg  <= v[2] ? 3'd4 : v[2:0];
					sd     <= 8'h00;
				end else if (p_rd) sd <= p_val;
				else
					case (p_reg)
						3'd0: begin
							p_r0    <= v[6:0];
							pwr_off <= v[6];
						end
						3'd2:    p_r2 <= v[0];
						3'd3:    p_r3 <= v[1:0];
						3'd4:    p_r4 <= v[3:0];
						default: ;
					endcase
			end

			// touchscreen
			if (go && n_dev == 2'd2) begin
				sd <= t_pos == 2'd1 ? {1'b0, t_res[11:5]} : t_pos == 2'd2 ? {t_res[4:0], 3'd0} : 8'h00;
				if (v[7]) begin
					t_pos <= 2'd1;
					t_ctl <= v[6:3];
					if (v[6:4] == 3'd6) begin
						t_mic   <= blow ? noise[11:0] : mic;
						mic_use <= 1'b1;
					end
				end else if (t_pos != 2'd3) t_pos <= t_pos + 2'd1;
			end

			// firmware flash: commands
			if (f_go) begin
				if (!f_hold) begin
					f_cmd <= fcls(v);
					f_pos <= 3'd1;
					sd    <= 8'h00;
					if (v == 8'h04) f_wel <= 1'b0;
					if (v == 8'h06) f_wel <= 1'b1;
				end else begin
					if (f_pos != 3'd7) f_pos <= f_pos + 3'd1;
					case (f_cmd)
						3'd1, 3'd2:
						if (f_pos <= 3'd3) begin
							f_ra <= f_na;
							sd   <= 8'h00;
						end else if (f_cmd == 3'd2 && f_pos == 3'd4) sd <= 8'h00;
						else begin
							f_wait <= 1'b1;
							f_we   <= 1'b0;
						end
						3'd3: begin
							sd    <= {6'd0, f_wel, f_wip};
							f_wip <= 1'b0;
						end
						3'd4: begin
							sd <= f_pos <= 3'd3 ? 8'h00 : v;
							begin
								if (f_pos <= 3'd3) f_ra <= f_na;
								else if (f_set && f_wel) begin
									f_wait <= 1'b1;
									f_we   <= 1'b1;
								end
							end
						end
						3'd5:
						sd <= f_pos == 3'd1 ? 8'h20 : f_pos == 3'd2 ? 8'h40 : f_pos == 3'd3 ? 8'h12 : 8'h00;
						default: begin
							f_pos <= f_pos;
							sd    <= 8'hFF;
						end
					endcase
				end
			end

			// firmware flash: the byte asked for
			if (f_take) begin
				f_wait    <= 1'b0;
				f_ra[7:0] <= f_ra1[7:0];

				if (!fw_we) f_ra[17:8] <= f_ra1[17:8];

				if (!fw_we) sd <= f_byte;
			end

			// chip select release
			if (rel)
				case (rdev)
					2'd0:    p_hold <= 1'b0;
					2'd1: begin
						f_pos <= '0;
						f_cmd <= '0;

						if (f_cmd == 3'd4 && f_pos[2]) begin
							f_wel <= 1'b0;
							f_wip <= f_wel;
						end
					end
					2'd2:    t_pos <= '0;
					default: ;
				endcase
		end
	end
endmodule
