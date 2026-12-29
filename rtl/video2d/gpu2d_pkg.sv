// Types shared by the 2D engine. One engine serves DS engines A and B line by line.
package gpu2d_pkg;

	// One engine's state at the start of a visible line, after the registers' per-line updates.
	// Written through the state port as 32-bit words (word map in gpu2d.sv).
	typedef struct packed {
		logic             enabled;                   // POWCNT1 engine enable
		logic             forced_blank;              // DISPCNT forced blank, latched
		logic             obj_enable;                // OBJ enable, latched
		logic [4:0]       layer_enable;              // layer enables, latched
		logic [31:0]      dispcnt;
		logic [3:0][15:0] bgcnt;
		logic [3:0][15:0] bgxpos;
		logic [3:0][15:0] bgypos;
		logic [1:0][31:0] xref;                      // internal reference points of BG2 and BG3
		logic [1:0][31:0] yref;
		logic [1:0][15:0] rota;
		logic [1:0][15:0] rotc;
		logic [3:0][7:0]  win0;                      // x1, x2, y1, y2
		logic [3:0][7:0]  win1;
		logic [3:0][7:0]  wincnt;                    // in, in1, out, objwin
		logic [1:0]       w0act,        w1act;       // window vertical state at line start
		logic [3:0]       bg_mos_w;                  // BG mosaic H size
		logic [3:0]       obj_mos_w;                 // OBJ mosaic H size
		logic [8:0]       bg_mos_line;               // BG mosaic source line
		logic [7:0]       obj_mos_line;              // OBJ mosaic source line, low 8 bits
		logic [13:0]      blendcnt;
		logic [4:0]       eva,          evb,   evy;  // each <= 16
		logic [15:0]      mbright;                   // MASTER_BRIGHT
	} eng_state_t;

	// VRAM spaces behind the block port, each a flat view
	localparam logic [2:0] SP_BG = 3'd0, SP_OBJ = 3'd1, SP_BGEXT = 3'd2, SP_OBJEXT = 3'd3, SP_LCDC = 3'd4,
		SP_TEX = 3'd5, SP_TPAL = 3'd6;  // 3D texture / texture palette (nds_gpu3d)

	// block address: {space, engine, byte offset[18:5]}
	typedef logic [17:0] blk_t;

	// The slot of a BG extended palette block (engine b[14], layer b[9:8], palette b[7:4], colours b[3:0]).
	// Chosen by search over real pictures: neighbouring palettes and the layers of a line share few slots
	localparam int EXTW = 7;
	function automatic logic [EXTW-1:0] ext_slot(input blk_t b);
		return {b[6] ^ b[14], b[5], b[4] ^ b[9] ^ b[14], b[3] ^ b[7] ^ b[8], b[2] ^ b[8], b[1] ^ b[7], b[0] ^ b[9] ^ b[14]};
	endfunction

	// 18-bit colour, r[5:0] g[11:6] b[17:12]; bit 15 of the input is green's low bit
	function automatic logic [17:0] c15to18(input logic [15:0] c);
		return {c[14:10], 1'b0, c[9:5], c[15], c[4:0], 1'b0};
	endfunction

endpackage
