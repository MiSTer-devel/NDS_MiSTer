// SPDX-License-Identifier: GPL-3.0-or-later
// The WiFi start values are from melonDS src/SPI_Firmware.cpp, Copyright 2016-2026 melonDS team, GPL-3.0-or-later.
//
// The firmware image for a DS without one, or with a blank file: the user settings and the WiFi calibration, which
// games check before they use the radio, and as the first connection the access point that Main provides. There is no
// program, so no menu of the DS's own.
// Words 0 to 127 are the image's first 512 bytes, 128 to 511 its last 1,536: three access points, a free page, the
// user settings twice. What lies between them is not written.
module nds_fwinit (
	input  logic [ 8:0] n,
	input  logic        half,  // an image of 128 KiB, not 256
	output logic [31:0] d
);
	always_comb begin
		d = 32'hFFFF_FFFF;
		if (n[8:7] == 2'd0)
			case (n[6:0])
				7'd8: d = half ? 32'hFFFF_3FC0 : 32'hFFFF_7FC0;  // where the user settings are, in 8 bytes
				7'd10: d = 32'h0190_FFFF;  // checksum of the 0x138 bytes from 0x2C on
				7'd11: d = 32'h0600_0138;
				7'd13: d = 32'h0900_00FF;  // ... address 00:09:BF:4D:69:53
				7'd14: d = 32'h5369_4DBF;
				7'd15: d = 32'hFFFF_3FFE;  // channels 1 to 13
				7'd16: d = 32'h0229_9403;  // radio chip of the DS Lite
				7'd17: d = 32'h0017_0002;  // start values
				7'd18: d = 32'h1818_0026;
				7'd19: d = 32'h4840_0048;
				7'd20: d = 32'h0042_0058;
				7'd21: d = 32'h8064_0146;
				7'd22: d = 32'h2443_E6E6;
				7'd23: d = 32'h0001_000E;
				7'd24: d = 32'h0402_0001;
				7'd25: d = 32'h0040_1703;  // baseband
				7'd26: d = 32'h8048_6C1B;
				7'd27: d = 32'h0735_0038;
				7'd28: d = 32'h0000_0000;
				7'd29: d = 32'h0000_0000;
				7'd30: d = 32'h0000_00B0;
				7'd31: d = 32'hC700_0000;
				7'd32: d = 32'h7F24_01BB;
				7'd33: d = 32'h013F_015A;
				7'd34: d = 32'h001D_363F;
				7'd35: d = 32'h1255_3578;
				7'd36: d = 32'h0100_1C34;
				7'd37: d = 32'h7003_380E;
				7'd38: d = 32'h080A_2AC5;
				7'd39: d = 32'h0000_0104;
				7'd40: d = 32'hFEFF_FF00;
				7'd41: d = 32'hFCFE_FEFE;
				7'd42: d = 32'hFAFA_FAFC;
				7'd43: d = 32'hF8F8_FAFA;
				7'd44: d = 32'h1412_00F6;
				7'd45: d = 32'h0323_4112;
				7'd46: d = 32'h0E35_7004;
				7'd47: d = 32'h0000_2C2C;
				7'd48: d = 32'h0000_0000;
				7'd49: d = 32'h0E00_0000;
				7'd50: d = 32'h2812_0000;
				7'd51: d = 32'h4C31_001C;  // ... and the radio
				7'd52: d = 32'h1000_214F;
				7'd53: d = 32'h15FA_08B0;
				7'd54: d = 32'h01C1_E626;
				7'd55: d = 32'h0005_500E;
				7'd56: d = 32'h0000_126D;
				7'd57: d = 32'h000E_FF01;
				7'd58: d = 32'h0000_0002;
				7'd59: d = 32'h0006_0600;
				7'd60: d = 32'h0018_0000;
				7'd61: d = 32'h0200_0002;
				7'd62: d = 32'h0C0C_0C1E;  // channels
				7'd63: d = 32'h0E0C_0C0C;
				7'd64: d = 32'h0E0E_0E0E;
				7'd65: d = 32'h2616_0E0E;
				7'd66: d = 32'h1D1C_1C1C;
				7'd67: d = 32'h1E1E_1D1D;
				7'd68: d = 32'h1E1F_1E1E;
				7'd69: d = 32'h4B01_181F;
				7'd70: d = 32'h4C4B_4B4B;
				7'd71: d = 32'h4C4C_4C4C;
				7'd72: d = 32'h4D4D_4C4C;
				7'd73: d = 32'h716C_024D;
				7'd74: d = 32'h4540_5B76;
				7'd75: d = 32'h3934_2F4A;
				7'd76: d = 32'h1408_033E;
				default: ;
			endcase
		else if (n[8:6] == 3'd2)
			case (n[5:0])
				6'd16: d = 32'h5453694D;  // name: MiSTer. Open, addresses by DHCP
				6'd17: d = 32'h00007265;
				6'd59: d = 32'h01000000;  // set
				6'd63: d = 32'h08980000;  // checksum
				default: d = 32'd0;
			endcase
		else if (n[8:6] == 3'd3 || n[8:6] == 3'd4)
			case (n[5:0])
				6'd57: d = 32'hFF00_0000;  // not set
				6'd63: d = 32'hF00A_0000;  // checksum
				default: d = 32'd0;
			endcase
		else if (n[8:7] == 2'd3)
			case (n[5:0])
				6'd0: d = 32'h0100_0005;  // version 5, birthday 1 January
				6'd1: d = 32'h004D_0001;  // name: MiSTer
				6'd2: d = 32'h0053_0069;
				6'd3: d = 32'h0065_0054;
				6'd4: d = 32'h0000_0072;
				6'd6: d = 32'h0006_0000;
				6'd23: d = 32'h0FF0_0000;
				6'd24: d = 32'hBFFF_0BF0;  // touch: (255, 191) reads FF0h, BF0h
				6'd25: d = 32'h0000_FC31;  // English, backlight high, settings complete
				6'd28: d = 32'h1F70_0000;  // update counter 0, checksum
				default: d = 32'd0;
			endcase
	end
endmodule
