// The affine reference points (BG2/BG3 X and Y of both engines) that nds_disp steps every line,
// kept in MLABs. Address {x, i, y}: engine, BG2 or BG3, coordinate. Entries {0, x, i, y} are
// the registers the CPU writes; entries {1, x, i, y} are the internal copies, reached only
// through p_* and s_*.
// Reads (c_q for the CPU side, s_q for the line sequencer) give the value as it is before this
// edge's writes. If the sequencer (p_we) and the CPU (c_we) write one reference in one clock,
// the sequencer wins and the CPU write is lost.
// There is one write port: a CPU write waits in a queue for a clock without a sequencer write,
// and reads see the queued value. The owner clears every entry after reset (z_we, z_a) before
// anything reads or writes it.
module nds_disp_refs #(
	parameter int QD = 1,
	parameter int W  = 28
) (
	input  logic        clk,
	input  logic        rst,
	input  logic [ 2:0] c_a,
	output logic [31:0] c_q,
	input  logic        c_we,
	input  logic [31:0] c_wd,
	input  logic [ 3:0] s_a,
	output logic [31:0] s_q,
	input  logic        p_we,
	input  logic [ 3:0] p_a,
	input  logic [31:0] p_wd,
	input  logic        z_we,  // clear entry z_a (after reset)
	input  logic [ 3:0] z_a
);
	logic [W-1:0] mc_q, ms_q;
	logic [QD-1:0] qv = '0;
	logic [   2:0] qa      [QD];
	logic [ W-1:0] qd      [QD];

	// the value of reference a now
	function automatic logic [W-1:0] now(input logic [3:0] a, input logic [W-1:0] m);
		logic [W-1:0] r;
		r = m;
		for (int k = 0; k < QD; k++) if (qv[k] && {1'b0, qa[k]} == a) r = qd[k];
		return r;
	endfunction
	wire [W-1:0] c_n = now({1'b0, c_a}, mc_q);
	wire [W-1:0] s_n = now(s_a, ms_q);
	assign c_q = 32'($signed(c_n));
	assign s_q = 32'($signed(s_n));

	// the write port: the sequencer's write, else the oldest queued one
	logic dr;  // a queued write goes in now
	int   dk;
	always_comb begin
		dr = 1'b0;
		dk = 0;
		for (int k = QD - 1; k >= 0; k--)
		if (qv[k]) begin
			dr = !p_we;
			dk = k;
		end
	end
	wire         we = !rst && (z_we || p_we || dr);
	wire [  3:0] wa = z_we ? z_a : p_we ? p_a : {1'b0, qa[dk]};
	wire [W-1:0] wd = z_we ? W'(0) : p_we ? p_wd[W-1:0] : qd[dk];
	generate
		if (1) begin : g_ml
			(* ramstyle = "MLAB, no_rw_check" *) logic [W-1:0] mem_c[0:15];
			always_ff @(posedge clk) if (we) mem_c[wa] <= wd;
			assign mc_q = mem_c[{1'b0, c_a}];
		end
	endgenerate

	(* ramstyle = "MLAB, no_rw_check" *) logic [W-1:0] mem_s[0:15];
	always_ff @(posedge clk) if (we) mem_s[wa] <= wd;
	assign ms_q = mem_s[s_a];

	always_ff @(posedge clk) begin
		if (rst) begin
			qv <= '0;
		end else begin : upd
			logic done;
			if (dr) qv[dk] <= 1'b0;
			// the sequencer's write supersedes a queued write of its reference
			if (p_we) for (int k = 0; k < QD; k++) if ({1'b0, qa[k]} == p_a) qv[k] <= 1'b0;
			// a CPU write (lost to a sequencer write of the same reference):
			// replaces its reference's queued value, else takes a free entry
			done = !c_we || (p_we && p_a == {1'b0, c_a});
			for (int k = 0; k < QD; k++)
			if (!done && qv[k] && qa[k] == c_a && !(dr && dk == k)) begin
				qd[k] <= c_wd[W-1:0];
				done = 1'b1;
			end
			for (int k = 0; k < QD; k++)
			if (!done && (!qv[k] || (dr && dk == k))) begin
				qv[k] <= 1'b1;
				qa[k] <= c_a;
				qd[k] <= c_wd[W-1:0];
				done = 1'b1;
			end

		end
	end

endmodule
