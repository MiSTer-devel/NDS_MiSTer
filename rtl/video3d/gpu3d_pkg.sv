// Types shared by the 3D rasterizer's modules.
package gpu3d_pkg;
	// One polygon's span on one line: from the span stage (gpu3d_front) to the pixel pipeline.
	typedef struct packed {
		logic [31:0] attr, texparam;
		logic [12:0] texpal;
		logic facing, wbuf, lin;
		logic [1:0] yedge;  // {the polygon's first line, its first or last}
		logic signed [11:0] xs;
		// segments 1-3: left edge, inside, right edge; segment k covers [sb[k], se[k])
		logic [2:0] en;
		logic [1:0] thin;  // {right, left} edge drawn only where the texture lets something through
		logic signed [2:0][11:0] sb, se;
		logic [15:0] wl, wr;
		logic [9:0] xdiff;
		// Attribute endpoints, five lanes r g b s t. abase = the smaller endpoint (mod 2^16), ad = |right -
		// left|, alt = left < right.
		logic [4:0][15:0] abase;
		logic [4:0][16:0] ad;
		logic [4:0] alt;
		logic [1:0] snap;  // s, t: linear, and rising from a whole texel
		// linear interpolation: ad / xdiff and ad % xdiff
		logic [4:0][15:0] aqs;
		logic [4:0][9:0] ars;
		// Depth: left Z or W, and {zlt, dz}: the difference to the right (W-buffer), or the step a pixel, dz, down
		// if zlt (Z-buffer). The W-buffer's depth is the result shifted by wsh: {right, by 4, 8 or 12 bits}.
		logic [23:0] zbase, dz;
		logic zlt;
		logic [2:0] wsh;
		logic [22:0] xrecip;
		// Antialias coverage start and step per edge (a Y-major edge's coverage is a start with step 0).
		logic [9:0] l_cstart, r_cstart, l_cinc, r_cinc;
		// toon/highlight polygon, and red without the vertex colours' 0xF fill as a sixth attribute (the toon
		// table index)
		logic toon, talt;
		logic [8:0] tbase;
		logic [9:0] tad;
		logic lp;  // line parity (gpu3d_raster's line buffers)
		logic [1:0] lk, rk;  // the left and right edge's slope: {X-major, falling}; a steep right one: {0, upright}
		// The four coverage fields above are 0: the span's coverage start and step per side are in
		// gpu3d_front's u_cv MLAB at {ci, side}.
		logic [3:0] ci;
	} span_t;

	// DS fog: a density of 127 counts as 128. The density is T0 + floor((T1 - T0) * f / 2^17) with T0, T1
	// table entries (0-127) and f a 17-bit fraction, or T0 itself off the table (spec). It lies between T0
	// and T1, so it is 127 only when T0 is, and then off the table, with T1 127 too, or with f = 0. That
	// needs no product.
	function automatic logic fog_full(input logic spec, input logic [6:0] t0, input logic [6:0] t1,
									  input logic [16:0] f);

		fog_full = (&t0) && (spec || (&t1) || f == 17'd0);

	endfunction
endpackage
