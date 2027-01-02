// Buttons, screen modes and the touch cursor.
//
// While Alt is held, the pad does something else and the game does not see these buttons:
//
//   D-pad  moves the cursor      A  touches              X       closes the lid
//                                B  blows                Y       Swap Screen
//   Touch  locks or releases the pen                     Select  Screen Mode
//
// One stick is a second D-pad. The cursor lives on the DS's lower screen; the other stick and a mouse move
// it too. The Touch button, a mouse button and Alt + A put the pen down. A locked pen stays down even with
// the lower screen hidden. Hold Touch to lift it. With Return to Center the stick's place is the cursor's,
// and the middle when it is let go. A tap of Swap Screen stays; held, it shows the other screen until it is let go.
// When the picture is turned, D-pad and cursor turn with it: up stays up for the player.
// A controller's gyro moves the cursor too, but not with Alt held: so the player can turn back to the middle. A place on
// a PlayStation touchpad can be a place on the lower screen (set_pad 1, press it to touch; 2, a finger there touches).
module nds_controls (
	input  logic        clk,
	input  logic        rst,
	input  logic        unlock,      // the DS starts over or a state was restored
	input  logic        frame,       // one clock per frame
	input  logic [31:0] joy,         // right left down up A B X Y L R Select Start, then the core's own:
	                                 // Touch, Swap Screen, Screen Mode, Alt
	input  logic [15:0] stick,       // for the cursor: {Y, X}, signed, down and right are positive
	input  logic [15:0] stick_pad,   // as a D-pad
	input  logic [ 1:0] turn,        // the picture: 1 turned left, 2 right
	input  logic [24:0] mouse,       // hps_io's ps2_mouse
	input  logic signed [12:0] gyro_x,  // since the last frame, in 1/16 pixel
	input  logic signed [12:0] gyro_y,
	input  logic [ 1:0] set_pad,     // menu: what the touchpad is; 0 a mouse, and nothing comes here
	input  logic        pad_on,      // a finger is there
	input  logic        pad_down,    // the pad is pressed
	input  logic [11:0] pad_x,
	input  logic [11:0] pad_y,
	input  logic [ 1:0] set_mode,    // menu: side by side, stacked, toggle, or one screen each
	input  logic        set_sizes,   // menu: a large and a small screen, when both are shown
	input  logic        set_lower,   // menu: the lower screen is the primary one
	input  logic        set_center,  // menu: the cursor goes back to the middle with the stick
	input  logic [ 2:0] set_range,   // menu: how far it goes then: 100, 125, 150, 175, 200 %
	output logic        toggle,
	output logic        lower,       // left, or shown in toggle mode, or the large one
	output logic [11:0] keys,        // the DS's: A B Select Start Right Left Up Down R L X Y
	output logic        lid,
	output logic        blow,
	output logic        pen,
	output logic        locked,
	output logic        lock_press,  // one clock, before locked changes
	output logic [ 7:0] cur_x,
	output logic [ 7:0] cur_y,
	output logic        cur_on
);
	// a button that went down with Alt stays away from the game until it is released
	localparam logic [11:0] SHIFTED = 12'b0100_1111_1111;  // D-pad, A B X Y, Select
	wire         alt = joy[15];
	// the stick as a D-pad, eight ways: a direction counts from a third of the way, and not if the other
	// is more than twice as far
	logic [ 7:0] ax, ay;
	assign ax = stick_pad[7] ? ~stick_pad[7:0] : stick_pad[7:0];
	assign ay = stick_pad[15] ? ~stick_pad[15:8] : stick_pad[15:8];
	wire         go_x = ax > 8'd42 && {ax, 1'b0} >= {1'b0, ay}, go_y = ay > 8'd42 && {ay, 1'b0} >= {1'b0, ax};
	logic [ 3:0] pad;  // up down left right, as the player sees them
	always_ff @(posedge clk)
		pad <= joy[3:0] | {go_y && stick_pad[15], go_y && !stick_pad[15], go_x && stick_pad[7], go_x && !stick_pad[7]};
	logic [ 3:0] dir;  // the DS's
	always_comb
		case (turn)
			2'd1:    dir = {pad[1], pad[0], pad[2], pad[3]};  // right is the DS's down, up its right
			2'd2:    dir = {pad[0], pad[1], pad[3], pad[2]};  // right is its up, up its left
			default: dir = pad;
		endcase
	wire  [11:0] btn = {joy[11:4], dir};
	logic [11:0] taken;
	logic [11:0] kept;  // down since before Alt: they stay the game's, so that a run goes on
	wire  [11:0] game = btn & ~taken & (alt ? ~SHIFTED | kept : 12'hFFF);
	wire  [11:0] extra = alt ? btn & SHIFTED & ~kept : 12'd0;
	// With Alt on a trigger, it can come and go while Y or Select is still down.
	wire         swap = joy[13] || extra[7] || (joy[7] && taken[7]);
	wire         mode = joy[14] || extra[10] || (joy[10] && taken[10]);
	// Count a press at once. A trigger has to stay up for five frames before the next one.
	localparam logic [2:0] UP = 3'd5;
	logic [ 2:0] up_swap, up_mode, up_touch;  // frames still to go
	logic        flip_mode, flip_scr;
	wire  [ 3:0] settings = {set_mode, set_sizes, set_lower};
	logic [ 3:0] set_q;
	localparam logic [4:0] PEEK = 5'd25;  // a third of a second and UP
	logic [ 4:0] held;  // from 1 at the press to PEEK, 0 when there is no swap to undo
	wire         seen = !toggle || lower;  // the lower screen shows

	assign toggle = (set_mode == 2'd2) ^ flip_mode;
	assign lower  = set_lower ^ flip_scr;
	assign lid    = extra[6];
	assign blow   = extra[5];
	assign keys   = {game[7], game[6], game[8], game[9], game[2], game[3], game[1], game[0], game[11], game[10], game[5], game[4]};

	// ---- cursor: position in 1/16 pixel
	logic [11:0] px, py;
	logic        m_t, m_btn;
	logic [ 7:0] show;  // frames the cursor stays on
	function automatic logic [11:0] move(input logic [11:0] p, input logic signed [12:0] d, input logic [11:0] top);
		logic signed [13:0] s;
		s    = $signed({2'b00, p}) + 14'(d);
		move = s < 0 ? 12'd0 : s > $signed({2'b00, top}) ? top : s[11:0];
	endfunction
	localparam logic [11:0] MAX_X = {8'd255, 4'd15}, MAX_Y = {8'd191, 4'd15};
	// a stick's step per frame: nothing near the middle, then up to 7 pixels
	function automatic logic signed [12:0] push(input logic signed [7:0] s);
		push = s > 8'sd12 ? 13'(s - 8'sd12) : s < -8'sd12 ? 13'(s + 8'sd12) : 13'sd0;
	endfunction
	// movement across and down the picture, turned into the DS's
	function automatic logic signed [12:0] on_x(input logic signed [12:0] a, input logic signed [12:0] d);
		on_x = turn[0] ? -d : turn[1] ? d : a;
	endfunction
	function automatic logic signed [12:0] on_y(input logic signed [12:0] a, input logic signed [12:0] d);
		on_y = turn[0] ? a : turn[1] ? -a : d;
	endfunction
	wire signed [12:0] rx = push(stick[7:0]), ry = push(stick[15:8]);
	wire signed [12:0] gx = alt ? 13'sd0 : on_x(gyro_x, gyro_y), gy = alt ? 13'sd0 : on_y(gyro_x, gyro_y);
	wire               gyro_on = gx > 13'sd7 || gx < -13'sd7 || gy > 13'sd7 || gy < -13'sd7;  // not just an unsteady hand
	wire signed [12:0] sx = gx + (set_center ? 13'sd0 : on_x(rx, ry)) + (extra[0] ? 13'sd32 : 13'sd0) - (extra[1] ? 13'sd32 : 13'sd0);
	wire signed [12:0] sy = gy + (set_center ? 13'sd0 : on_y(rx, ry)) + (extra[2] ? 13'sd32 : 13'sd0) - (extra[3] ? 13'sd32 : 13'sd0);
	wire signed [12:0] ma = {{1{mouse[4]}}, mouse[15:8], 4'd0};
	wire signed [12:0] md = -$signed({{1{mouse[5]}}, mouse[23:16], 4'd0});
	wire signed [12:0] mx = on_x(ma, md), my = on_y(ma, md);
	// The finger's place. The pad is also a mouse; what it says as one is left out, for a moment after the finger is gone too.
	logic        pad_q;
	logic [ 2:0] pad_hold;
	logic [11:0] pad_px, pad_py;
	wire  [11:0] pad_v = turn == 2'd0 ? pad_y : pad_x;
	wire  [13:0] pad_v3 = {2'd0, pad_v} + {1'b0, pad_v, 1'b0};
	always_ff @(posedge clk) begin
		pad_px <= turn[0] ? ~pad_y : turn[1] ? pad_y : pad_x;
		pad_py <= turn[1] ? MAX_Y - pad_v3[13:2] : pad_v3[13:2];
	end
	// Return to Center: a pushed stick is worth 115, and at 100 % that is the edge of the screen
	logic signed [ 6:0] kx, ky;
	always_comb
		case (set_range)
			3'd0:    {kx, ky} = {7'sd18, 7'sd14};
			3'd1:    {kx, ky} = {7'sd23, 7'sd17};
			3'd2:    {kx, ky} = {7'sd27, 7'sd20};
			3'd3:    {kx, ky} = {7'sd32, 7'sd24};
			default: {kx, ky} = {7'sd36, 7'sd27};
		endcase
	wire               push_on = rx != 13'sd0 || ry != 13'sd0;
	logic              push_q;  // in the last frame
	logic signed [ 7:0] ax_q, ay_q;
	(* multstyle = "logic" *) logic signed [14:0] cx, cy;  // from the middle
	always_ff @(posedge clk) begin
		ax_q <= 8'(on_x(rx, ry));
		ay_q <= 8'(on_y(rx, ry));
		cx   <= ax_q * kx;
		cy   <= ay_q * ky;
	end
	function automatic logic [11:0] place(input logic signed [14:0] d, input logic [11:0] mid, input logic [11:0] top);
		logic signed [15:0] s;
		s     = 16'(d) + $signed({4'b0000, mid});
		place = s < 0 ? 12'd0 : s > $signed({4'b0000, top}) ? top : s[11:0];
	endfunction
	// Alt + Touch toggles the lock. Keep the press out of Touch even if Alt comes up first.
	logic        lock_key;
	assign lock_press = alt && joy[12] && up_touch == 3'd0 && !unlock && !rst;
	wire         touch = joy[12] && !(up_touch == 3'd0 ? alt : lock_key);
	assign cur_x  = px[11:4];
	assign cur_y  = py[11:4];
	assign cur_on = seen && (show != 8'd0 || (locked && touch));
	assign pen    = locked ? !touch : seen && (touch || m_btn || extra[4] || pad_down || (pad_on && set_pad[1] && pad_hold == 3'd7));
	always_ff @(posedge clk) begin
		taken  <= btn & (taken | extra);
		kept   <= btn & ~taken & (kept | {12{!alt}});
		if (swap) up_swap <= UP;
		else if (frame && up_swap != 3'd0) up_swap <= up_swap - 3'd1;
		if (mode) up_mode <= UP;
		else if (frame && up_mode != 3'd0) up_mode <= up_mode - 3'd1;
		if (joy[12]) up_touch <= UP;
		else if (frame && up_touch != 3'd0) up_touch <= up_touch - 3'd1;
		if (up_touch == 3'd0) lock_key <= alt;
		if (lock_press) locked <= !locked;
		if (rst || unlock) begin
			locked   <= 1'b0;
			lock_key <= joy[12];
			up_touch <= joy[12] ? UP : 3'd0;
		end
		if (swap && up_swap == 3'd0) begin
			flip_scr <= !flip_scr;
			held     <= 5'd1;
		end else if (frame && !swap && up_swap == 3'd1) begin
			if (held == PEEK) flip_scr <= !flip_scr;
			held <= 5'd0;
		end else if (frame && held != 5'd0 && held != PEEK) held <= held + 5'd1;
		if (mode && up_mode == 3'd0) {flip_mode, flip_scr, held} <= {!flip_mode, 6'd0};
		// a change in the menu wins over the buttons
		set_q <= settings;
		if (set_q != settings) {flip_mode, flip_scr, held} <= 7'd0;
		if (frame) begin
			px <= move(px, sx, MAX_X);
			py <= move(py, sy, MAX_Y);
			if (show != 8'd0) show <= show - 8'd1;
			push_q <= push_on;
			if (set_center && (push_on || push_q)) begin
				px <= place(cx, {8'd128, 4'd0}, MAX_X);
				py <= place(cy, {8'd96, 4'd0}, MAX_Y);
			end
			if (pad_hold != 3'd0) pad_hold <= pad_hold - 3'd1;
			if (!locked && (sx != gx || sy != gy || gyro_on || push_on || joy[12] || m_btn || alt)) show <= 8'd180;
		end else if (m_t != mouse[24]) begin
			m_t   <= mouse[24];
			m_btn <= |mouse[1:0];  // a PlayStation touchpad clicks with the right button
			if (pad_hold == 3'd0) begin
				px <= move(px, mx, MAX_X);
				py <= move(py, my, MAX_Y);
			end
			if (!locked) show <= 8'd180;
		end
		pad_q <= pad_on;
		if (pad_q) begin
			pad_hold <= 3'd7;
			px       <= pad_px;
			py       <= pad_py;
			if (!locked) show <= 8'd180;
		end
		// Show the lock briefly. Aiming still moves the pen without bringing the cursor back.
		if (lock_press) show <= locked ? 8'd180 : 8'd60;
		if (rst) begin
			{flip_mode, flip_scr, m_btn} <= 3'd0;
			pad_hold                     <= 3'd0;
			held                         <= 5'd0;
			up_swap                      <= swap ? UP : 3'd0;
			up_mode                      <= mode ? UP : 3'd0;
			taken                        <= 12'd0;
			kept                         <= 12'd0;
			px                                <= {8'd128, 4'd0};
			py                                <= {8'd96, 4'd0};
			show                              <= 8'd0;
			m_t                               <= mouse[24];
		end
	end
endmodule
