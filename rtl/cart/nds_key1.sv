// A DS game card before its data mode. The DS's own start-up asks for the header in plain commands, then
// switches to KEY1: a Blowfish cipher keyed with the game code and a table from the ARM7 BIOS.
//
//   plain   9F  dummy, FFh               KEY1   1  chip ID
//           00  header                          2  a 4 KiB block of the secure area (0x4000-0x7FFF)
//           90  chip ID                         A  data mode from now on
//           3C  KEY1 from now on                other  zeros
//
// A card holds the first 2 KiB of its secure area encrypted, most dumps hold them decrypted. Such a dump's
// are encrypted here once, at 3C, and the card reads them from area_*:
//
//   3C -> header -> copy the 2 KiB -> level 3 keys -> encrypt all -> level 2 keys -> encrypt 8 bytes -> ready
//                      \_______ already encrypted, or no secure area _______/
//
// The keys stay at level 2, the level of the commands. Commands wait meanwhile, about 5 ms.
module nds_key1 (
	input  logic  clk,
	input  logic  rst,
	// A command: held until done, answered with it
	input  logic         ask,
	input  logic [ 63:0] cmd,        // first byte on the bus in bits 63:56
	output logic         done,
	output logic [  1:0] kind,       // 0 ROM data, 1 chip ID, 2 zeros, 3 0xFF
	output logic [15:12] block,      // ROM address of the data
	output logic         data_mode,  // with done: the last command answered here
	// ARM7 BIOS words, for the key table: held until ack, read data with it
	output logic         bios_req,
	output wire  [ 13:2] bios_addr,
	input  logic         bios_ack,
	input  logic [ 31:0] bios_rdata,
	// ROM: 16-byte reads, held until ack, then four words on rvalid
	output logic         rom_req,
	output logic [ 14:4] rom_addr,
	input  logic         rom_ack,
	input  logic         rom_rvalid,
	input  logic [ 31:0] rom_rdata,
	// The encrypted 2 KiB: data a clock after the address
	input  logic [ 14:2] area_addr,
	output wire          area_hit,  // the address is in it
	output wire  [ 31:0] area_rdata
);

	localparam logic [31:0] DESTROYED = 32'hE7FF_DEFF;  // what the BIOS leaves of a decrypted area's ID
	localparam logic [63:0] AREA_ID = 64'h6A62_4F79_7263_6E65;  // "encryObj", little-endian

	typedef enum logic [3:0] {
		S_IDLE,
		S_CMD,   // a command is decrypted
		S_HEAD,  // game code and secure area address from the header
		S_COPY,  // the 2 KiB to the buffer
		S_LOAD,  // key table from the BIOS
		S_CODE,  // key change, once per level: encrypt the game code,
		S_XOR,   // mix it into the round keys,
		S_FILL,  // and replace all keys with the cipher's output
		S_AREA   // encrypt the buffer
	} state_t;
	state_t        s;

	logic          on;  // commands are encrypted
	logic          enc;  // the dump's secure area is decrypted: serve the buffer
	logic          last;  // the last set of keys, level 2
	logic   [ 1:0] level;  // key changes done
	logic   [ 2:0] step;
	logic   [ 9:0] n;  // key or buffer word
	logic          rk;  // n counts round keys, else S-box words
	logic   [ 1:0] w;  // word of a ROM read
	logic   [31:0] id;  // game code
	logic [31:0] c0, c1, c2;  // the key code made from it
	logic [13:11] base;  // the 2 KiB's ROM address

	// ---- the cipher: 16 rounds of 6 clocks and 2 more, on x and y
	logic         busy;
	logic         dec;
	logic [31:0] x, y;
	logic [31:0] z, acc;
	logic [4:0] rnd;
	logic [2:0] ph;

	function automatic logic [31:0] swap(input logic [31:0] v);
		swap = {v[7:0], v[15:8], v[23:16], v[31:24]};
	endfunction

	// 18 round keys and four S-boxes of 256 words
	logic [4:0] rk_ra;
	logic [31:0] rk_q, sb_q;
	logic [ 9:0] sb_ra;
	logic        key_we;
	logic [ 9:0] key_wa;
	logic [31:0] key_d;
	assign rk_ra = !busy ? n[4:0] : dec ? 5'd17 - rnd : rnd;
	always_comb
		case (ph)
			3'd1:    sb_ra = {2'd0, z[31:24]};
			3'd2:    sb_ra = {2'd1, z[23:16]};
			3'd3:    sb_ra = {2'd2, z[15:8]};
			default: sb_ra = {2'd3, z[7:0]};
		endcase
	always_comb begin
		key_we = 1'b0;
		key_wa = n;
		key_d  = bios_rdata;
		case (s)
			S_LOAD:  key_we = bios_ack;
			S_XOR: begin
				key_we = 1'b1;
				key_d  = rk_q ^ swap(n[0] ? c1 : c0);
			end
			S_FILL: begin
				key_we    = !busy;
				key_wa[0] = step[0];
				key_d     = step[0] ? x : y;
			end
			default: ;
		endcase
	end
	gpu3d_lram #(
		.W (32),
		.AW(5)
	) u_rk (
		.clk,
		.we   (key_we && rk),
		.waddr(key_wa[4:0]),
		.wdata(key_d),
		.raddr(rk_ra),
		.rdata(rk_q)
	);
	gpu3d_lram #(
		.W (32),
		.AW(10),
		.SY(1'b1)
	) u_sbox (
		.clk,
		.we   (key_we && !rk),
		.waddr(key_wa),
		.wdata(key_d),
		.raddr(sb_ra),
		.rdata(sb_q)
	);
	// The table starts at byte 0x30 of the BIOS: 18 round keys, then the S-boxes
	assign bios_addr = {2'd0, n} + (rk ? 12'd12 : 12'd30);

	// ---- the secure area's first 2 KiB
	logic       area_we;
	logic [8:0] area_wa;
	assign area_we = s == S_COPY ? rom_rvalid : s == S_AREA && !busy && (step == 3'd3 || step == 3'd4);
	assign area_wa = s == S_COPY ? {rom_addr[10:4], w} : {n[8:1], !step[0]};
	gpu3d_lram #(
		.W (32),
		.AW(9),
		.SY(1'b1)
	) u_area (
		.clk,
		.we   (area_we),
		.waddr(area_wa),
		.wdata(s == S_COPY ? rom_rdata : step[0] ? x : y),
		.raddr(s == S_AREA ? {n[8:1], step[0]} : area_addr[10:2]),
		.rdata(area_rdata)
	);
	assign area_hit = enc && area_addr[14:11] == {1'b1, base};

	always_ff @(posedge clk) begin
		done      <= 1'b0;
		data_mode <= 1'b0;
		if (rst) begin
			s        <= S_IDLE;
			on       <= 1'b0;
			enc      <= 1'b0;
			busy     <= 1'b0;
			ph       <= 3'd0;
			rnd      <= 5'd0;
			rom_req  <= 1'b0;
			bios_req <= 1'b0;
		end else if (busy) begin
			ph <= ph + 3'd1;
			case (ph)
				3'd0:
				if (rnd[4]) begin
					// the two words get the last two round keys
					ph <= 3'd0;
					if (!rnd[0]) begin
						x   <= x ^ rk_q;
						rnd <= 5'd17;
					end else begin
						y    <= y ^ rk_q;
						rnd  <= 5'd0;
						busy <= 1'b0;
					end
				end else z <= x ^ rk_q;
				3'd2:    acc <= sb_q;
				3'd3:    acc <= acc + sb_q;
				3'd4:    acc <= acc ^ sb_q;
				3'd5: begin
					x   <= (acc + sb_q) ^ y;
					y   <= z;
					ph  <= 3'd0;
					rnd <= rnd + 5'd1;
				end
				default: ;
			endcase
		end else
			case (s)
				S_IDLE:
				if (ask && !done) begin
					if (on) begin
						x    <= cmd[63:32];
						y    <= cmd[31:0];
						dec  <= 1'b1;
						busy <= 1'b1;
						s    <= S_CMD;
					end else begin
						done  <= 1'b1;
						block <= 4'd0;
						case (cmd[63:56])
							8'h9F:   kind <= 2'd3;
							8'h00:   kind <= 2'd0;
							8'h90:   kind <= 2'd1;
							default: kind <= 2'd2;
						endcase
						if (cmd[63:56] == 8'h3C) begin
							on       <= 1'b1;
							rom_addr <= 11'd0;
							rom_req  <= 1'b1;
							w        <= 2'd0;
							s        <= S_HEAD;
						end
					end
				end
				S_CMD: begin
					done      <= 1'b1;
					block     <= y[15:12];
					kind      <= y[31:28] == 4'h1 ? 2'd1 : y[31:28] == 4'h2 ? 2'd0 : 2'd2;
					data_mode <= y[31:28] == 4'hA;
					s         <= S_IDLE;
				end
				S_HEAD: begin
					if (rom_ack) rom_req <= 1'b0;
					if (rom_rvalid) begin
						w <= w + 2'd1;
						if (rom_addr == 11'd0) begin
							// 0x0C: game code
							if (w == 2'd3) begin
								id       <= rom_rdata;
								rom_addr <= 11'd2;
								rom_req  <= 1'b1;
							end
						end else begin
							// 0x20: ROM address of the ARM9 program, which starts with the secure area
							if (w == 2'd0) begin
								base <= rom_rdata[13:11];
								enc  <= rom_rdata[31:14] == 18'd1 && rom_rdata[10:0] == 11'd0;
							end
							if (w == 2'd3) begin
								rom_addr <= {1'b1, base, 7'd0};
								rom_req  <= enc;
								s        <= enc ? S_COPY : S_LOAD;
								last     <= 1'b1;
								n        <= 10'd0;
								rk       <= 1'b1;
							end
						end
					end
				end
				S_COPY: begin
					if (rom_ack) rom_req <= 1'b0;
					if (rom_rvalid) begin
						w <= w + 2'd1;
						// Decrypted: the ID is destroyed, and the word at 0x10 is not the same, as it is
						// all through an area that failed the BIOS's check
						if (w == 2'd0 && rom_addr[10:4] == 7'd0 && rom_rdata != DESTROYED) enc <= 1'b0;
						if (w == 2'd0 && rom_addr[10:4] == 7'd1 && rom_rdata == DESTROYED) enc <= 1'b0;
						if (w == 2'd3) begin
							if (!enc || &rom_addr[10:4]) begin
								last <= !enc;
								s    <= S_LOAD;
							end else begin
								rom_addr[10:4] <= rom_addr[10:4] + 7'd1;
								rom_req        <= 1'b1;
							end
						end
					end
				end
				S_LOAD: begin
					bios_req <= !bios_ack;
					if (bios_ack) begin
						n <= n + 10'd1;
						if (rk && n == 10'd17) begin
							rk <= 1'b0;
							n  <= 10'd0;
						end
						if (!rk && &n) begin
							c0    <= id;
							c1    <= {1'b0, id[31:1]};
							c2    <= {id[30:0], 1'b0};
							dec   <= 1'b0;
							level <= 2'd0;
							step  <= 3'd0;
							s     <= S_CODE;
						end
					end
				end
				S_CODE: begin
					step <= step + 3'd1;
					busy <= 1'b1;
					case (step)
						3'd0: begin
							x <= c2;
							y <= c1;
						end
						3'd1: begin
							c2 <= y;
							y  <= c0;
						end
						default: begin
							c0   <= x;
							c1   <= y;
							busy <= 1'b0;
							step <= 3'd0;
							n    <= 10'd0;
							rk   <= 1'b1;
							s    <= S_XOR;
						end
					endcase
				end
				S_XOR: begin
					n <= n + 10'd1;
					if (n == 10'd17) begin
						n    <= 10'd0;
						x    <= 32'd0;
						y    <= 32'd0;
						busy <= 1'b1;
						s    <= S_FILL;
					end
				end
				S_FILL:
				// two words from each run of the cipher, which goes on from its own output
				if (!step[0])
					step <= 3'd1;
				else begin
					step <= 3'd0;
					n    <= n + 10'd2;
					x    <= y;
					y    <= x;
					busy <= 1'b1;
					if (rk && n == 10'd16) begin
						rk <= 1'b0;
						n  <= 10'd0;
					end
					if (!rk && &n[9:1]) begin
						busy  <= 1'b0;
						n     <= 10'd0;
						level <= level + 2'd1;
						s     <= S_CODE;
						if (level == 2'd1) begin
							c1 <= {c1[30:0], 1'b0};
							c2 <= {1'b0, c2[31:1]};
							if (last) s <= enc ? S_AREA : S_IDLE;
						end
						if (level == 2'd2) s <= S_AREA;
					end
				end
				S_AREA: begin
					step <= step + 3'd1;
					case (step)
						3'd1:    y <= !last && n == 10'd0 ? AREA_ID[31:0] : area_rdata;
						3'd2: begin
							x    <= !last && n == 10'd0 ? AREA_ID[63:32] : area_rdata;
							busy <= 1'b1;
						end
						3'd4: begin
							step <= 3'd0;
							n    <= n + 10'd2;
							if (last) s <= S_IDLE;
							else if (&n[8:1]) begin
								last <= 1'b1;
								n    <= 10'd0;
								rk   <= 1'b1;
								s    <= S_LOAD;
							end
						end
						default: ;
					endcase
				end
				default: s <= S_IDLE;
			endcase
	end

endmodule
