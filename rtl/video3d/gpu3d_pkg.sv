// Types shared by the 3D rasterizer's modules.
package gpu3d_pkg;
	// One polygon's span on one line: from the span stage (gpu3d_front) to the pixel pipeline.
	typedef struct packed {
		logic [31:0] attr, texparam;
		logic [12:0] texpal;
		logic facing, wbuf, lin;
		logic [3:0] yedge;
		logic signed [11:0] xs;
		// segments 1-3: left edge, inside, right edge; segment k covers [sb[k], se[k])
		logic [2:0] en;
		logic signed [2:0][11:0] sb, se;
		logic [15:0] wl, wr;
		logic [9:0] xdiff;
		// Attribute endpoints, five lanes r g b s t. abase = the smaller endpoint (mod 2^16), ad = |right -
		// left|, alt = left < right.
		logic [4:0][15:0] abase;
		logic [4:0][16:0] ad;
		logic [4:0] alt;
		// linear interpolation: ad / xdiff and ad % xdiff
		logic [4:0][15:0] aqs;
		logic [4:0][9:0] ars;
		// Depth: left Z, and {zlt, dz}: the difference to the right (W-buffer), or the step a pixel, dz, down if
		// zlt (Z-buffer).
		logic [23:0] zbase, dz;
		logic zlt;
		logic [22:0] xrecip;
		// Antialias coverage start and step per edge (a Y-major edge's coverage is a start with step 0).
		logic [9:0] l_cstart, r_cstart, l_cinc, r_cinc;
		// toon/highlight polygon, and red without the vertex colours' 0xF fill as a sixth attribute (the toon
		// table index)
		logic toon, talt;
		logic [8:0] tbase;
		logic [9:0] tad;
		logic lp;  // line parity (gpu3d_raster's line buffers)
		logic [1:0] lk, rk;  // the left and right edge's slope: {X-major, falling}
		// The four coverage fields above are 0: the span's coverage start and step per side are in
		// gpu3d_front's u_cv MLAB at {ci, side}.
		logic [3:0] ci;
	} span_t;

	// How a linear texture coordinate between the ends a and b is rounded (DS). [0]: up a little, clear where the
	// texture is enlarged to more than about twice its size (the ends less than 8 units a pixel apart; len is the
	// number of pixels / 4). [1]: the ends are 4096 units or more apart.
	function automatic logic [1:0] tex_round(input logic [16:0] a, input logic [16:0] b, input logic [7:0] len);
		logic [11:0] d;
		logic [10:0] m;
		d = a[16:5] - b[16:5];
		m = d[10:0] ^ {11{d[11]}};
		return {|m[10:7], m >= {3'd0, len}};
	endfunction

	// DS fog: a density of 127 counts as 128. The density is T0 + floor((T1 - T0) * f / 2^17) with T0, T1
	// table entries (0-127) and f a 17-bit fraction, or T0 itself off the table (spec). It lies between T0
	// and T1, so it is 127 only when T0 is, and then off the table, with T1 127 too, or with f = 0. That
	// needs no product.
	function automatic logic fog_full(input logic spec, input logic [6:0] t0, input logic [6:0] t1,
									  input logic [16:0] f);

		fog_full = (&t0) && (spec || (&t1) || f == 17'd0);

	endfunction
endpackage
