//============================================================================
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

`include "build_id.v"
localparam CONF_STR = {
	"NDS;SS20800000:600000;",
	"FS1,NDS,Load Game,22E00000;",
	"+C,Cheats;",  // +: for a Main that knows this core. Others pass over the line; they would read each game twice for cheats
	"-;",
	"d0R[10],Save State;",
	"d0R[11],Load State;",
	"O[9:8],State Slot,1,2,3,4;",
	"-;",
	"P1,Display Options;",
	"H5P1O[2:1],Screen Layout,Side by Side,Stacked,Single,HDMI+Analog;",
	"h5P1O[30],Screens,Both,Single;",
	"h5H7D2P1O[31],Screen Layout,Side by Side,Stacked;",
	"h7D7P1O[31],Screen Layout,Side by Side;",
	"H8D2P1O[15],Screen Sizes,Equal,Large + Small;",
	"h8D8P1O[15],Screen Sizes,Equal;",
	"P1O[14],Primary Screen,Top,Bottom;",
	"D2P1O[20:18],Screen Gap,None,8 Pixels,16 Pixels,24 Pixels,48 Pixels,64 Pixels,96 Pixels;",
	"P1-;",
	"D9P1O[17:16],Screen Rotation,None,Left,Right;",
	"D4P1O[27],Rotate Controls,On,Off;",
	"P1-;",
	"P1O[122:121],Aspect Ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P1O[7],Scaling,Normal,Integer;",
	"D5P1O[6:4],Scandoubler FX,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
	"h6P1O[29],Direct Video Target,CRT,Scaler;",
	"P1-;",
	"P1-,Swap / Peek;",
	"P1-,Tap to swap. Hold to peek.;",
	"P6,Touch Controls;",
	"P6-;",
	"P6O[26],Touch Stick,Right,Left;",
	"P6O[21],Return to Center,Off,On;",
	"D3P6O[24:22],Stick Range,100%,125%,150%,175%,200%;",
	"h3D3P6-,Turn on Return to Center;",
	"h3D3P6-,to adjust Stick Range.;",
	"P6-;",
	"+P6O[33:32],Gyro Cursor,Off,Slow,Normal,Fast;",
	"+hAP6O[36],Gyro Motion,Tilt,Turn;",
	"+P6O[35:34],Touchpad,Mouse,Pointer,Touch Screen;",
	"+hAP6-,Modifier stops the gyro.;",
	"+P6-;",
	"P6-,Modifier + Touch toggles;",
	"P6-,Touch Lock. Hold Touch to;",
	"P6-,lift the pen while locked.;",
	"-;",
	"P5,System;",
	"P5-;",
	"P5O[3],Boot To,Game,DS Menu;",
	"P5O[28],BIOS,Auto,Built-in;",
	"P5-,Changing Boot To resets DS.;",
	"P5-;",
	"P5O[13:12],Stereo Mix,None,25%,50%,100%;",
	"P5-;",
	"P5-,GBA Slot (Slot-2);",
	"P5FC5,GBA,Load GBA Game,3E000000;",  // 5: other DS cores keep BIOS files as 2 to 4
	"h1P5SC2,SAV,Load GBA Save;",
	"P5-;",
	"P5-,Reset to apply changes.;",
	"H1P5-,Empty slot uses Rumble Pak.;",
	"O[25],Lid,Open,Closed;",
	"-;",
	"R[0],Reset;",
	"J1,A,B,X,Y,L,R,Select,Start,Touch,Swap / Peek,Toggle Single Screen,Modifier;",
	"jn,A,B,X,Y,L,R,Select,Start,R2,R3,L3,L2;",
	"I,DS Menu needs boot0 + boot1.rom,",  // the notices in order: a comma ends one, 31 characters at most
	"DS Menu needs boot1.vhd,",
	"State restored,",
	"This slot is empty,",
	"No save state possible now,",
	"Game too large,",
	"GBA games do not run,",
	"Encrypted game: needs boot1.rom,",
	"DSi games need 64 MB of SDRAM,",
	"Needs the DSi font: boot2.rom,",
	"Touch locked,",
	"Touch released;",
	"v,1;",  // count up when options change their meaning: everyone's settings go back to the defaults
	"V,v", `BUILD_DATE
};

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_sys, clk_2x, clk_sys_e, clk_dq, locked;
pll pll
(
	.refclk(CLK_50M),
	.rst(1'b0),
	.outclk_0(clk_sys),
	.outclk_1(clk_2x),
	.outclk_2(clk_sys_e),
	.outclk_3(clk_dq),
	.locked(locked)
);

reg [1:0] rst_q = 2'b11;
always @(posedge clk_sys) rst_q <= {rst_q[0], RESET | ~locked};
wire rst = rst_q[1];

///////////////////////   HPS   //////////////////////////////////

wire [127:0] status;
wire   [1:0] buttons;
wire  [15:0] sdram_sz;  // 15: known; 1:0: none, 32, 64, 128 MB
wire  [31:0] joystick_0;
wire  [15:0] joystick_l_analog_0, joystick_r_analog_0;
wire  [24:0] ps2_mouse;
wire  [64:0] rtc;
wire         ioctl_download, ioctl_wr;
wire  [15:0] ioctl_index;
wire  [26:0] ioctl_addr;
wire  [15:0] ioctl_dout;
wire         ioctl_wait;
wire   [2:0] img_mounted, sd_ack;
wire  [63:0] img_size;
wire         img_readonly;
wire  [31:0] sd_lba;
wire   [2:0] sd_rd, sd_wr;
wire   [5:0] sd_blk_cnt;
wire  [15:0] sd_buff_din;
wire  [12:0] sd_buff_addr;
wire  [15:0] sd_buff_dout;
wire         sd_buff_wr;
wire         forced_scandoubler, direct_video, direct;
wire  [27:0] direct_out;
wire  [21:0] gamma_bus;
wire  [35:0] ext_bus;
assign ext_bus[32] = 1'b0;
assign ext_bus[15:0] = '0;

// On Scaler pick one or both screens apart from the layout, so Single is always available.
wire scaler   = direct_video && status[29];
wire single   = scaler ? status[30] : status[2];
wire dual     = status[2:1] == 2'd3 && !scaler;

// In 480 lines only one of stacking, two sizes and rotation fits.
// For conflicting saved settings keep the rotation first, then the stack.
wire turned   = status[17:16] != 2'd0;
wire stacked  = !single && (scaler ? status[31] && !turned : status[1]);
wire no_sizes = scaler && (turned || stacked);
wire sizes    = status[15] && !no_sizes;
wire no_stack = scaler && (turned || sizes);
wire no_turn  = scaler && !single && (stacked || sizes);

// Images: 0 the game's save, 1 the DS's firmware, mounted by Main as boot1.vhd, 2 the GBA game's save
// WIDE: 16 bits at a time, which halves the minutes an untrimmed 512 MiB game takes
hps_io #(.CONF_STR(CONF_STR), .VDNUM(3), .WIDE(1)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(ext_bus),
	.gamma_bus(gamma_bus),
	.forced_scandoubler(forced_scandoubler),
	.direct_video(direct_video),

	.status(status),
	.status_in('0),
	.status_set(1'b0),
	// 0: a game, 1: a GBA game too, 2: one screen each, 3: no Return to Center, 4: no Rotation,
	// 5: 31 kHz scaler, 6: Direct Video is on, 7 to 9: no stacking, two sizes or rotation, 10: gyro
	.status_menumask({5'd0, |status[33:32], no_turn, no_sizes, no_stack, direct_video, scaler, !turned, ~status[21], single, gba_have, have[3]}),
	.buttons(buttons),
	.info_req(|notice),
	.info({4'd0, notice}),
	.video_rotated(1'b0),
	.new_vmode(1'b0),
	.RTC(rtc),
	.sdram_sz(sdram_sz),

	.joystick_0(joystick_0),
	.joystick_l_analog_0(joystick_l_analog_0),
	.joystick_r_analog_0(joystick_r_analog_0),
	.joystick_0_rumble(rumble ? 16'h40FF : 16'h0000),  // mostly the small motor
	.joystick_0_ffb('0),
	.ps2_mouse(ps2_mouse),
	.ps2_key(ps2_key),
	.ps2_kbd_clk_in(1'b1),
	.ps2_kbd_data_in(1'b1),
	.ps2_kbd_led_status('0),
	.ps2_kbd_led_use('0),
	.ps2_mouse_clk_in(1'b1),
	.ps2_mouse_data_in(1'b1),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait),
	.ioctl_upload_req(1'b0),
	.ioctl_upload_index('0),
	.ioctl_din('0),

	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_lba('{sd_lba, sd_lba, sd_lba}),
	.sd_blk_cnt('{sd_blk_cnt, 6'd0, 6'd0}),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din('{sd_buff_din, sd_buff_din, sd_buff_din}),
	.sd_buff_wr(sd_buff_wr)
);

///////////////////////   SAVE STATES   //////////////////////////

// Menu, or F1 to F4 to restore a slot and Alt with them to save it
wire [10:0] ps2_key;
reg   [1:0] ss_slot, menu_slot;
reg         ss_save, ss_restore, key_q, key_alt, menu_save, menu_restore;
always @(posedge clk_sys) begin
	key_q        <= ps2_key[10];
	menu_slot    <= status[9:8];
	menu_save    <= status[10];
	menu_restore <= status[11];
	ss_save      <= status[10] & ~menu_save;
	ss_restore   <= status[11] & ~menu_restore;
	if (menu_slot != status[9:8] || (status[10] & ~menu_save) || (status[11] & ~menu_restore)) ss_slot <= status[9:8];
	if (key_q != ps2_key[10]) begin
		if (ps2_key[7:0] == 8'h11) key_alt <= ps2_key[9];
		if (ps2_key[9] && (ps2_key[7:0] == 8'h05 || ps2_key[7:0] == 8'h06 || ps2_key[7:0] == 8'h04 || ps2_key[7:0] == 8'h0C)) begin
			ss_slot    <= ps2_key[7:0] == 8'h05 ? 2'd0 : ps2_key[7:0] == 8'h06 ? 2'd1 : ps2_key[7:0] == 8'h04 ? 2'd2 : 2'd3;
			ss_save    <= key_alt;
			ss_restore <= ~key_alt;
		end
	end
end

///////////////////////   THE DS   ///////////////////////////////

wire [12:0] sd_a;
wire  [1:0] sd_ba;
wire        sd_ras_n, sd_cas_n, sd_we_n, sd_dq_oe;
wire [15:0] sd_dq_o;
reg  [15:0] sd_dq_i;
wire        fb_on;
wire  [9:0] one_w, one_h;
wire  [6:0] gap = status[20] ? (status[19] ? 7'd96 : status[18] ? 7'd64 : 7'd48) : {2'b00, status[19:18], 3'd0};
wire  [3:0] have;
wire        gba_have, rumble;
wire  [3:0] notice;
wire        ce_pix, hs, vs, hb, vb;
wire  [7:0] r, g, b;

nds_system nds
(
	.clk(clk_sys),
	.clk_2x(clk_2x),
	.clk_sys_e(clk_sys_e),
	.rst(rst),
	.restart(status[0] | buttons[1]),
	.big_sdram(sdram_sz[15] & sdram_sz[1]),

	.set_toggle(single && !dual),
	.set_stack(stacked),
	.set_dual(dual),
	.set_direct(scaler),
	.doubler(|status[6:4] || forced_scandoubler),
	.set_sizes(sizes),
	.set_turn(status[17:16]),
	.set_upright(status[27]),
	.set_gap(gap),
	.set_lower(status[14]),
	.set_center(status[21]),
	.set_range(status[24:22]),
	.set_gyro(status[33:32]),
	.set_tilt(~status[36]),
	.set_pad(status[35:34]),
	.set_menu(status[3]),
	.set_lid(status[25]),
	.set_open(status[28]),
	.ss_save(ss_save),
	.ss_restore(ss_restore),
	.ss_slot(ss_slot),
	.joy(joystick_0),
	.stick(status[26] ? joystick_l_analog_0 : joystick_r_analog_0),
	.stick_pad(status[26] ? joystick_r_analog_0 : joystick_l_analog_0),
	.mouse(ps2_mouse),
	.rtc(rtc),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index[7:0]),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(ioctl_wait),
	.img_mounted(img_mounted),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.osd(OSD_STATUS),
	.sd_lba(sd_lba),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr[10:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),

	.sd_a(sd_a),
	.sd_ba(sd_ba),
	.sd_ras_n(sd_ras_n),
	.sd_cas_n(sd_cas_n),
	.sd_we_n(sd_we_n),
	.sd_dq_o(sd_dq_o),
	.sd_dq_oe(sd_dq_oe),
	.sd_dq_i(sd_dq_i),

	.DDRAM_BUSY(DDRAM_BUSY),
	.DDRAM_BURSTCNT(DDRAM_BURSTCNT),
	.DDRAM_ADDR(DDRAM_ADDR),
	.DDRAM_DOUT(DDRAM_DOUT),
	.DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.DDRAM_RD(DDRAM_RD),
	.DDRAM_DIN(DDRAM_DIN),
	.DDRAM_BE(DDRAM_BE),
	.DDRAM_WE(DDRAM_WE),

	.ce_pixel(ce_pix),
	.r(r),
	.g(g),
	.b(b),
	.hs(hs),
	.vs(vs),
	.hb(hb),
	.vb(vb),
	.direct(direct),
	.direct_out(direct_out),
	.toggle(),
	.fb_on(fb_on),
	.fb_dark(FB_FORCE_BLANK),
	.fb_base(FB_BASE),
	.fb_w(FB_WIDTH),
	.fb_h(FB_HEIGHT),
	.fb_stride(FB_STRIDE),
	.one_w(one_w),
	.one_h(one_h),
	.aud_l(AUDIO_L),
	.aud_r(AUDIO_R),
	.have(have),
	.gba_have(gba_have),
	.rumble(rumble),
	.notice(notice)
);
assign DDRAM_CLK = clk_sys;

///////////////////////   SDRAM PINS   ///////////////////////////

assign {SDRAM_CKE, SDRAM_nCS} = 2'b10;
assign SDRAM_A    = sd_a;
assign SDRAM_BA   = sd_ba;
assign SDRAM_nRAS = sd_ras_n;
assign SDRAM_nCAS = sd_cas_n;
assign SDRAM_nWE  = sd_we_n;
assign {SDRAM_DQMH, SDRAM_DQML} = sd_a[12:11];
assign SDRAM_DQ   = sd_dq_oe ? sd_dq_o : 16'hZZZZ;
// Read data is taken 0.8 ns after clk_2x: the middle of the time it is there, on slow and fast boards alike.
always @(posedge clk_dq) sd_dq_i <= SDRAM_DQ;

// The chip's clock is ours upside down, so its edges fall in the middle of our signals.
altddio_out #(
	.extend_oe_disable("OFF"),
	.intended_device_family("Cyclone V"),
	.invert_output("OFF"),
	.lpm_hint("UNUSED"),
	.lpm_type("altddio_out"),
	.oe_reg("UNREGISTERED"),
	.power_up_high("OFF"),
	.width(1)
) sdram_clk
(
	.datain_h(1'b0),
	.datain_l(1'b1),
	.outclock(clk_2x),
	.dataout(SDRAM_CLK),
	.aclr(1'b0),
	.aset(1'b0),
	.oe(1'b1),
	.outclocken(1'b1),
	.sclr(1'b0),
	.sset(1'b0)
);

///////////////////////   PICTURE, SOUND   ///////////////////////

// The framework's HDMI and VGA clock switches only accept a PLL output here.
assign CLK_VIDEO = clk_sys;
wire [2:0] fx = status[6:4];
assign VGA_SL = !direct && fx > 3'd1 ? 2'(fx - 1'd1) : 2'd0;
wire [27:0] native_out;
video_mixer #(.LINE_LENGTH(512), .GAMMA(1)) video_mixer
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(native_out[27]),
	.ce_pix(ce_pix),
	.scandoubler(|fx || forced_scandoubler),
	.hq2x(fx == 3'd1),
	.gamma_bus(gamma_bus),
	.R(r),
	.G(g),
	.B(b),
	.HSync(hs),
	.VSync(vs),
	.HBlank(hb),
	.VBlank(vb),
	.HDMI_FREEZE(1'b0),
	.freeze_sync(),
	.VGA_R(native_out[23:16]),
	.VGA_G(native_out[15:8]),
	.VGA_B(native_out[7:0]),
	.VGA_VS(native_out[25]),
	.VGA_HS(native_out[26]),
	.VGA_DE(native_out[24])
);
assign {CE_PIXEL, VGA_HS, VGA_VS, VGA_DE, VGA_R, VGA_G, VGA_B} = direct ? direct_out : native_out;

// Stacked or turned screens, two sizes and a gap are a picture in DDR3 (nds_layout).
assign FB_EN     = fb_on;
assign FB_FORMAT = 5'b00110;  // 32 bits: R, G, B, unused

// Shape on HDMI: the DS's, whole multiples of its pixels, or the framework's
wire [1:0] ar = status[122:121];
wire [11:0] int_w, int_h;
reg  vs_q;
always @(posedge clk_sys) vs_q <= vs;
nds_scale nds_scale
(
	.clk(clk_sys),
	.frame(vs && !vs_q),
	.one_w(one_w),
	.one_h(one_h),
	.hdmi_w(HDMI_WIDTH),
	.hdmi_h(HDMI_HEIGHT),
	.w(int_w),
	.h(int_h)
);
wire integer_scale = status[7] && int_w != 12'd0;
assign VIDEO_ARX = integer_scale ? {1'b1, int_w} : |ar ? 13'(ar - 1'd1) : {3'd0, one_w};
assign VIDEO_ARY = integer_scale ? {1'b1, int_h} : |ar ? 13'd0 : {3'd0, one_h};
assign {VGA_F1, VGA_SCALER} = '0;
assign VGA_DISABLE = direct;  // keep the 31 kHz picture off the native CRT output
assign {HDMI_FREEZE, HDMI_BOB_DEINT} = '0;
assign HDMI_BLACKOUT = 1'b1;  // three black frames when the picture's size changes, instead of a torn one
assign AUDIO_S   = 1'b1;
assign AUDIO_MIX = status[13:12];

///////////////////////   NOT USED   /////////////////////////////

assign LED_USER = ioctl_download | |sd_ack;
assign {LED_POWER, LED_DISK, BUTTONS} = '0;
assign {UART_RTS, UART_TXD, UART_DTR} = '0;
assign USER_OUT = '1;
assign ADC_BUS = 'z;
assign {SD_SCK, SD_MOSI, SD_CS} = 'z;

`ifdef MISTER_DUAL_SDRAM
assign {SDRAM2_CLK, SDRAM2_A, SDRAM2_BA, SDRAM2_DQ,
        SDRAM2_nCS, SDRAM2_nCAS, SDRAM2_nRAS, SDRAM2_nWE} = 'z;
`endif

endmodule
