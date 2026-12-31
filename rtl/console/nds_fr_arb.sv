// The external SRAM's clients: the BIOS loader at start-up, the ARM7 port (store FIFO and cache fills) and
// the fabric (ARM9, DMA, sound and the save states). One access at a time; a client holds its request
// until done, one pulse per word.
// The ARM7's posted stores drain before the fabric goes, so it never reads older data than the ARM7 wrote;
// otherwise the ARM7 port and the fabric take turns. Each finished write by the fabric or the loader is
// reported on inv so the ARM7's caches drop that line.
module nds_fr_arb (
	input  logic        clk,
	input  logic        rst,
	input  logic        l_req,
	input  logic [17:2] l_addr,
	input  logic [31:0] l_wdata,
	output logic        l_done,
	input  logic        a_req,
	input  logic        a_we,
	input  logic [17:2] a_addr,
	input  logic [ 3:0] a_be,
	input  logic [31:0] a_wdata,
	input  logic        a_stores,  // the ARM7 port has stores queued
	input  logic        a_burst,   // with a_req: a 4-word read, a_done per word
	output logic        a_done,
	input  logic        f_req,
	input  logic        f_we,
	input  logic [19:2] f_addr,
	input  logic [ 3:0] f_be,
	input  logic [31:0] f_wdata,
	output logic        f_done,
	output logic        inv,       // someone else wrote this word
	output logic [17:2] inv_addr,
	output logic        fr_req,
	output logic        fr_pre,    // a client owns the SRAM (a register, set whenever fr_req is)
	output logic        fr_we,
	output logic [19:2] fr_addr,
	output logic [ 3:0] fr_be,
	output logic [31:0] fr_wdata,
	input  logic        fr_done,
	input  logic        fr_last,   // with fr_done: the request's last word
	output logic        fr_burst
);
	typedef enum logic [1:0] {
		O_NONE,
		O_L,
		O_A,
		O_F
	} own_t;
	own_t own;
	logic last_f;
	// The clock after the ARM7 port's last done: it still owns the SRAM, and its next access can start there
	logic hold;
	wire  h_yield = l_req || (f_req && !a_stores);

	wire  h_go = a_req && !h_yield;

	always_ff @(posedge clk) begin
		inv  <= 1'b0;
		hold <= 1'b0;
		if (rst) begin
			own    <= O_NONE;
			last_f <= 1'b0;
		end else if (hold && own == O_A) begin
			if (!h_go) begin
				if (l_req) own <= O_L;
				else if (f_req && !a_stores) begin
					own    <= O_F;
					last_f <= 1'b1;
				end else own <= O_NONE;
			end
		end else if (own == O_NONE) begin
			if (l_req) own <= O_L;
			else if (a_req && (a_stores || last_f || !f_req)) begin
				own    <= O_A;
				last_f <= 1'b0;
			end else if (f_req && !a_stores) begin
				own    <= O_F;
				last_f <= 1'b1;
			end
		end else if (fr_done && (own != O_A || fr_last)) begin
			if (own == O_A) hold <= 1'b1;
			else own <= O_NONE;
			if (own == O_L || (own == O_F && f_we)) begin
				inv      <= fr_addr[19:18] == 2'b00;
				inv_addr <= fr_addr[17:2];
			end
		end
	end
	assign fr_req   = own == O_A ? !hold || h_go : own != O_NONE;
	assign fr_pre   = own != O_NONE;
	assign fr_we    = own == O_L ? 1'b1 : own == O_A ? a_we : f_we;
	assign fr_burst = own == O_A && a_burst && !a_we;
	assign fr_addr  = own == O_L ? {2'b00, l_addr} : own == O_A ? {2'b00, a_addr} : f_addr;
	assign fr_be    = own == O_L ? 4'hF : own == O_A ? a_be : f_be;
	assign fr_wdata = own == O_L ? l_wdata : own == O_A ? a_wdata : f_wdata;
	assign l_done   = own == O_L && fr_done;
	assign a_done   = own == O_A && fr_done;
	assign f_done   = own == O_F && fr_done;
endmodule
