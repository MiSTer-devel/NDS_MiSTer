// The DS geometry engine's microcode word and fixed addresses (gpu3d_gxeng; the words themselves are in
// gpu3d_ucode.sv). Every X_LO / X_W pair is a field's lowest bit and width.
//
// The engine runs one word a clock through four stages:
//   I  the next address is picked; register-file read and write addresses; X1, X2, LC, dirty
//   O  R gets the adder's result; the vector MAC takes its factors
//   M  R is written to the register file; the output (OUT) acts on R
//   A  the sums accumulate
// A word is two slices: A acts in I, N (held from the clock before) in O and M.
// R is an operand of the next word, and a jc sees it two words on. A register-file word written by word i is
// readable by i+3. An index register set by word i addresses word i+1.
package gpu3d_gxu_pkg;

	// Slice A.
	//   NX    where next: NX_* below
	//   TGT   jump target; for DISP, where to go when there is no work
	//   COND  what JC / JNC test: C_* / NC_* below
	//   RA    port A reads RA + X[RAX]; RAX 1 = X1, 2 = X2, else no index
	//   RB    port B reads RB + X[RBX]
	//   WA    with WE, R is written to WA + X[WX] (a DISP that collects a parameter writes PARAM + its count)
	//   XOP   index, loop and flag operation: X_* below
	//   XARG  its argument; some conditions take theirs from it too
	localparam int A_W = 70;
	localparam int A_NX_LO = 0, A_NX_W = 3;
	localparam int A_TGT_LO = 3, A_TGT_W = 11;
	localparam int A_COND_LO = 14, A_COND_W = 5;
	localparam int A_RA_LO = 19, A_RA_W = 11;
	localparam int A_RAX_LO = 30, A_RAX_W = 2;
	localparam int A_RB_LO = 32, A_RB_W = 11;
	localparam int A_RBX_LO = 43, A_RBX_W = 2;
	localparam int A_WA_LO = 45, A_WA_W = 11;
	localparam int A_WX_LO = 56, A_WX_W = 2;
	localparam int A_WE_LO = 58, A_WE_W = 1;
	localparam int A_XOP_LO = 59, A_XOP_W = 3;
	localparam int A_XARG_LO = 62, A_XARG_W = 8;

	// Slice B: the layout for a wider ALU, which this engine does not have. Only ACC, MB, XSH and OUT are
	// used: gpu3d_gxeng moves them here from slice N.
	localparam int B_W = 35;
	localparam int B_XS_LO = 0, B_XS_W = 4;
	localparam int B_YS_LO = 4, B_YS_W = 2;
	localparam int B_AOP_LO = 6, B_AOP_W = 5;
	localparam int B_FL_LO = 11, B_FL_W = 1;
	localparam int B_IMI_LO = 12, B_IMI_W = 7;
	localparam int B_MA_LO = 19, B_MA_W = 1;
	localparam int B_MB_LO = 20, B_MB_W = 2;
	localparam int B_ACC_LO = 22, B_ACC_W = 3;
	localparam int B_XSH_LO = 25, B_XSH_W = 3;
	localparam int B_OUT_LO = 28, B_OUT_W = 4;
	localparam int B_DV_LO = 32, B_DV_W = 3;

	// Slice N.
	//   XL   the adder's X: 0 register PS (NPS_*), 1 port A, 2 a vector MAC sum, 3 P (the parameter)
	//   MD   R[16:0] = 0: X + Y, 1: X + (R & Y), 2: (R & ~X) + Y, 3: Y - R
	//   UH   R[31:17] = 0: zeros, 1: port A, 2: the vector MAC sum, 3: P
	//   PS   which register XL 0 reads
	//   Y    17-bit immediate
	//   ACC  vector MAC step: ACC_* below
	//   MB   its factor: 0 port B, 1 CurVertex x, y, z by row, then 1000h
	//   XSH  bit 2: the sum is read as bits 39:24 sign-extended, else 43:12. With OUT = O_KEY: the sort-table
	//        operation (SM_*). With OUT = O_NPNV: 1 commits the polygon
	//   OUT  what R does in stage M: O_* below
	localparam int N_W = 38;
	localparam int N_XL_LO = 0, N_XL_W = 2;
	localparam int N_MD_LO = 2, N_MD_W = 2;
	localparam int N_UH_LO = 4, N_UH_W = 2;
	localparam int N_PS_LO = 6, N_PS_W = 4;
	localparam int N_Y_LO = 10, N_Y_W = 17;
	localparam int N_ACC_LO = 27, N_ACC_W = 3;
	localparam int N_MB_LO = 30, N_MB_W = 1;
	localparam int N_XSH_LO = 31, N_XSH_W = 3;
	localparam int N_OUT_LO = 34, N_OUT_W = 4;

	// Unused: the operand width that goes with B_IMI.
	localparam int IMX_W = 32;

	// NX. CALL and RET use a return stack of 8. DISP takes the next piece of work: a waiting polygon or state
	// token, else the FIFO entry it may pop (its handler, or DPARAM for a parameter that is not the last),
	// else it goes to TGT. DJNZ decrements LC and jumps unless LC was 1.
	localparam int NX_NEXT = 0;
	localparam int NX_JMP = 1;
	localparam int NX_JC = 2;
	localparam int NX_JNC = 3;
	localparam int NX_CALL = 4;
	localparam int NX_RET = 5;
	localparam int NX_DISP = 6;
	localparam int NX_DJNZ = 7;

	// COND codes. The C_* names are those of the wider ALU's conditions; codes 0-9, 12, 14 and 16 test
	// something else here, named by NC_* at the end of this package (same numbers). The rest:
	//   10 MREQ    a matrix read (or a clip-matrix update) is waiting and can be served
	//   11 SWAPGO  a VBlank has taken a buffer swap
	//   13 DIRTY   the clip matrix needs updating
	//   19 SDRAW   the polygon store still draws from its on-chip lists
	//   21 PTRIV   the polygon is wholly outside one plane
	//   23 FRUN    the finish unit is not done; XARG bit 0 the phase (bounds, records), bit 1 drops the job
	//   26 MFIT    the vector MAC's RAMs hold every parameter of this matrix command
	//   28 CLW     XARG bit 2 clear: 0 clip unit not done (starts it; 2: with a face of a BOX_TEST), 1 no vertex
	//              left or out of vertex groups, for a BOX_TEST always true, so that all its faces are done;
	//              3 never true. Set: 4 the job is a polygon token's, 5 the cull unit rejected it, 6 it kept
	//              it, 7 MTX_MODE is 2
	// In a BOX_TEST code 3 (R16) is true if all eight corners are beyond the same planes. All others are always
	// true.
	localparam int C_Z = 0;
	localparam int C_N = 1;
	localparam int C_C = 2;
	localparam int C_LT = 3;
	localparam int C_BIT = 4;
	localparam int C_A63 = 5;
	localparam int C_AZ = 6;
	localparam int C_NFIT = 7;
	localparam int C_DBUSY = 8;
	localparam int C_OBUSY = 9;
	localparam int C_MREQ = 10;
	localparam int C_SWAPGO = 11;
	localparam int C_SORTBUSY = 12;
	localparam int C_DIRTY = 13;
	localparam int C_DSR = 14;
	localparam int C_ALWAYS = 15;
	localparam int C_LBUSY = 16;
	localparam int C_VBUSY = 17;
	localparam int C_VARM = 18;
	localparam int C_SDRAW = 19;
	localparam int C_PSTEP = 20;
	localparam int C_PTRIV = 21;
	localparam int C_TEX3 = 22;
	localparam int C_FRUN = 23;
	localparam int C_PFIT = 24;
	localparam int C_PTF = 25;
	localparam int C_MFIT = 26;
	localparam int C_DSC = 27;
	localparam int C_CLW = 28;

	// XOP.
	//   SETX   XARG[1:0] names X1 or X2. XARG[0] set: the matrix read's selector. Else 400h + 16 * R[4:0], a
	//          matrix stack entry
	//   SETXI  the named register takes this word's port A address
	//   ADDX, MOVX  act as SETX
	//   LCI    LC = XARG[5:0]
	//   LCR    nothing
	//   DIRTY  unless XARG[1]: dirty = XARG[0]
	localparam int X_NOP = 0;
	localparam int X_SETX = 1;
	localparam int X_ADDX = 2;
	localparam int X_LCI = 3;
	localparam int X_LCR = 4;
	localparam int X_DIRTY = 5;
	localparam int X_MOVX = 6;
	localparam int X_SETXI = 7;

	// Operand, ALU and MAC codes of the wider ALU's slice B; this engine does not use them.
	localparam int XS_QA = 0;
	localparam int XS_R = 1;
	localparam int XS_ACCX = 2;
	localparam int XS_P = 3;
	localparam int XS_Q = 4;
	localparam int XS_ZDOT = 5;
	localparam int XS_MSEL = 6;
	localparam int XS_ZERO = 7;
	localparam int XS_VOCW = 8;
	localparam int XS_VOCS = 9;
	localparam int XS_SBL = 10;
	localparam int XS_SCT = 11;
	localparam int XS_SNX = 12;
	localparam int XS_SYB = 13;
	localparam int XS_ATR = 14;
	localparam int XS_VXR = 15;
	localparam int YS_QB = 0;
	localparam int YS_R = 1;
	localparam int YS_IMM = 2;
	localparam int YS_ZERO = 3;
	localparam int IM_SX = 0;
	localparam int IM_ZX = 1;
	localparam int IM_SH8 = 2;
	localparam int IM_IM3 = 3;
	localparam int AOP_ADD = 0;
	localparam int AOP_SUB = 1;
	localparam int AOP_RSUB = 2;
	localparam int AOP_AND = 3;
	localparam int AOP_OR = 4;
	localparam int AOP_XOR = 5;
	localparam int AOP_SHL = 6;
	localparam int AOP_SHR = 7;
	localparam int AOP_SAR = 8;
	localparam int AOP_SX16 = 9;
	localparam int AOP_SX11 = 10;
	localparam int AOP_MAX = 11;
	localparam int AOP_MIN = 12;
	localparam int AOP_BIC = 13;
	localparam int AOP_PASSX = 14;
	localparam int AOP_SLT = 15;
	localparam int AOP_MABS = 16;
	localparam int AOP_K4 = 17;
	localparam int AOP_FSH = 18;
	localparam int MA_QA = 0;
	localparam int MA_R = 1;
	localparam int MB_QB = 0;
	localparam int MB_R = 1;
	localparam int MB_IMM = 2;
	localparam int MB_MB3 = 3;

	// ACC, the vector MAC: four sums, each a row of factors times a matrix column or the parameters.
	//   LD    first step of a transform by the clip matrix
	//   VLD   the same by the clip matrix (MB = 1) or the position matrix (MB = 0)
	//   VLDT  first step with the parameters as the matrix
	//   VADD  next step
	//   ADD   first step of one column taken from words 060h..; ADDM, VADD go on
	//   SUB   unused
	localparam int ACC_NONE = 0;
	localparam int ACC_LD = 1;
	localparam int ACC_ADD = 2;
	localparam int ACC_SUB = 3;
	localparam int ACC_ADDM = 4;
	localparam int ACC_VLD = 5;
	localparam int ACC_VADD = 6;
	localparam int ACC_VLDT = 7;

	// XSH names of the wider ALU (accumulator shift); here XSH is as described at slice N.
	localparam int XSH_S0 = 0;
	localparam int XSH_S9 = 1;
	localparam int XSH_S12 = 2;
	localparam int XSH_S21 = 3;
	localparam int XSH_S32 = 4;
	localparam int XSH_X5 = 5;
	localparam int XSH_X6 = 6;
	localparam int XSH_S31 = 7;

	// OUT.
	//   PUSHH  (pair copy, acts in O) port B's word is also written, to the vector matrix or stack word
	//          that matches the position matrix word WA
	//   KEY    sort-table operation XSH
	//   NPNV   XSH 1: commit the polygon (acts in O); XSH 0: clear the polygon and vertex counts
	//   OC     polygon outcome: R[4] rejected, R[3:0] = 4 a quad
	//   SWAP   the swap is done; start the polygon order's output
	//   BOX    take a BOX_TEST's result from the clip unit
	//   TDONE  a test's results are in
	//   MRES   R is the matrix read's word  OVF   polygon or vertex RAM overflow
	//   VPOS   R is a transformed position word (for the outcodes)
	//   O0-O3, PUSHV are not used.
	localparam int O_NONE = 0;
	localparam int O_O0 = 1;
	localparam int O_O1 = 2;
	localparam int O_O2 = 3;
	localparam int O_O3 = 4;
	localparam int O_PUSHH = 5;
	localparam int O_PUSHV = 6;
	localparam int O_KEY = 7;
	localparam int O_NPNV = 8;
	localparam int O_OC = 9;
	localparam int O_SWAP = 10;
	localparam int O_BOX = 11;
	localparam int O_TDONE = 12;
	localparam int O_MRES = 13;
	localparam int O_OVF = 14;
	localparam int O_VPOS = 15;

	// Unused: the wider ALU's divider codes.
	localparam int DIV_NONE = 0;
	localparam int DIV_D64 = 1;
	localparam int DIV_D32 = 2;
	localparam int DIV_D3 = 3;

	// Sort-table operations (OUT = O_KEY), for the polygon sort at a swap. BL: a list head per bucket; CT: a
	// count per bucket; NX, YB: next polygon and {translucent, ybot} per polygon. A tag bit empties BL and
	// CT.
	//   RB      read BL at {R[16], R[7:0]} and CT at {R[16], R[15:8]}; later writes go to these entries
	//   RP      read NX and YB at polygon R[10:0]
	//   COMMIT  put the new polygon at the head of its BL list
	//   WCT     CT = R
	//   SOW     output order position R = the polygon last read by RP; CT = R
	//   WBL     BL = the polygon count
	//   SOD     flip the tag; R[0] ends the order's output
	localparam int SM_RB = 0;
	localparam int SM_RP = 1;
	localparam int SM_COMMIT = 2;
	localparam int SM_WCT = 3;
	localparam int SM_SOW = 4;
	localparam int SM_WBL = 5;
	localparam int SM_SOD = 6;

	// PS: VW the last vertex's outcodes; LA0-LA3 the groups of the polygon's vertices; LN its vertex count;
	// CS how many are reused from the strip; OCM its outcodes; SCT, SBL, SNX, SYB the sort tables' read data.
	localparam int NPS_ZERO = 0;
	localparam int NPS_VW = 1;
	localparam int NPS_LA0 = 4;
	localparam int NPS_LA1 = 5;
	localparam int NPS_LA2 = 6;
	localparam int NPS_LA3 = 7;
	localparam int NPS_LN = 8;
	localparam int NPS_CS = 9;
	localparam int NPS_OCM = 10;
	localparam int NPS_SCT = 12;
	localparam int NPS_SBL = 13;
	localparam int NPS_SNX = 14;
	localparam int NPS_SYB = 15;

	// Conditions at the COND codes: R0..R16 are bits of R. SEL a bit of the matrix read's selector (XARG[4]
	// clear: bit XARG[3:2]; set: bit 4, or any of bits 10:5 with XARG[2]). MB0, MB1 MTX_MODE bits. SEND the
	// end of a sort list. OCMZ no vertex outside any plane. ZDC 1-dot test off. ZDR the finish unit's 1-dot
	// verdict. PVF polygon or vertex RAM full. SIMP = OCMZ, ZDC and not PVF.
	localparam int NC_R0 = 0;
	localparam int NC_R12 = 1;
	localparam int NC_R13 = 2;
	localparam int NC_R16 = 3;
	localparam int NC_SEL = 4;
	localparam int NC_MB0 = 5;
	localparam int NC_MB1 = 6;
	localparam int NC_SEND = 7;
	localparam int NC_OCMZ = 8;
	localparam int NC_ZDC = 9;
	localparam int NC_ZDR = 12;
	localparam int NC_PVF = 14;
	localparam int NC_SIMP = 16;

	// Register-file map (2048 words of 32 bits), as far as the RTL and microcode share it:
	//   000 projection, 010 position, 020 vector, 030 texture, 040 clip matrix; 050 identity; 060 temporaries
	//   080 command parameters; 0B0 / 0C0 projection / texture stack
	//   100 lights, 16 words each; 180 shininess table (128 words)
	//   200 vertex groups of 16 words (0-3 position, 4-6 colour, 8-9 texcoords, A-E for the clip unit): 0-7 the
	//       polygon's, the rest for clipping; BOX_TEST has its corners in 8-15 (F: outcode) and its cuts from 16
	//   278 POS_TEST and VEC_TEST results
	//   400 position stack, 600 vector stack
	// The LU_, VF_, FF_, PU_, CL_, PX_ and FU_ prefixes name the unit concerned; not every constant is used.
	localparam logic [10:0] LU_A_VEC = 11'h020;
	localparam logic [10:0] LU_A_CATTR = 11'h0D3;
	localparam logic [10:0] LU_A_USETAB = 11'h0E1;
	localparam logic [10:0] LU_A_MEMI = 11'h161;
	localparam logic [10:0] LU_A_CURCOL = 11'h14B;
	localparam logic [10:0] LU_A_LIGHT = 11'h100;
	localparam logic [10:0] LU_A_SHIN = 11'h180;

	// Words within a light's block.
	localparam int LU_LDIR = 0;
	localparam int LU_LRECIP = 3;
	localparam int LU_LDL = 7;
	localparam int LU_LSL = 10;
	localparam int LU_LAL = 13;
	localparam logic [10:0] VF_A_KT = 11'h0EB;
	localparam logic [10:0] VF_A_KB = 11'h0EC;
	localparam logic [10:0] VF_A_WOR = 11'h0ED;
	localparam logic [10:0] VF_A_DEG = 11'h0EE;
	localparam logic [10:0] VF_A_IDX = 11'h07F;
	localparam logic [10:0] VF_A_IDXB = 11'h0FD;

	// Words within a vertex group.
	localparam int VF_G_C = 4;
	localparam int VF_G_W = 7;
	localparam int VF_G_T = 8;
	localparam int VF_G_FX = 10;
	localparam int VF_G_FY = 11;
	localparam int VF_G_W1 = 12;
	localparam logic [10:0] FF_A_CURCOL = 11'h14B;
	localparam logic [10:0] FF_A_TEXC = 11'h150;
	localparam logic [10:0] FF_A_RAWTC = 11'h14E;
	localparam logic [10:0] FF_A_TEXM = 11'h0D5;
	localparam logic [10:0] FF_A_CLIP = 11'h040;
	localparam logic [10:0] FF_A_TEX = 11'h030;
	localparam logic [10:0] FF_A_CURV = 11'h148;
	localparam logic [10:0] FF_A_PROJ = 11'h000;
	localparam logic [10:0] FF_A_POS = 11'h010;
	localparam logic [10:0] FF_A_S12 = 11'h06C;
	localparam logic [10:0] FF_A_SUBV = 11'h2CD;
	localparam logic [10:0] PU_A_PMODE = 11'h0D1;
	localparam logic [10:0] PU_A_VNIP = 11'h0D8;
	localparam logic [10:0] PU_A_NCONS = 11'h0D9;
	localparam logic [10:0] PU_A_LSREUSE = 11'h0E4;
	localparam logic [10:0] PU_A_SLOT = 11'h16B;
	localparam logic [10:0] CL_A_OCM = 11'h0E7;
	localparam logic [10:0] PU_A_POOL = 11'h0E9;
	localparam logic [10:0] PU_POOL0 = 11'h280;
	localparam logic [10:0] PX_A_POSTEST = 11'h278;
	localparam logic [10:0] FU_A_LA = 11'h171;
	localparam logic [10:0] FU_A_LN = 11'h0E6;
	localparam logic [10:0] FU_A_CS = 11'h0E5;
	localparam logic [10:0] FU_A_CSP = 11'h0ED;
	localparam logic [10:0] FU_A_FATTR = 11'h0DD;
	localparam logic [10:0] FU_A_VP = 11'h167;
	localparam logic [10:0] FU_A_TEXPAL = 11'h0D6;
	localparam logic [10:0] FU_A_FACING = 11'h0EA;
	localparam logic [10:0] FU_A_TEXP = 11'h0D4;
	localparam logic [10:0] FU_A_TRT = 11'h0E2;
	localparam logic [10:0] FU_A_TRA = 11'h0E3;
	localparam logic [10:0] FU_A_T = 11'h060;
	localparam int FU_G_P = 0;
	localparam int FU_G_FZ = 15;

	// Control-store addresses (not used by the RTL), and the planes the trivial reject tests (all but z > w).
	localparam logic [10:0] PU_A_SUBP = 11'h2F5;
	localparam logic [10:0] PU_A_SUBPC = 11'h2F7;
	localparam logic [10:0] PU_A_SV1 = 11'h2D3;
	localparam logic [5:0] PU_TRIVM = 6'h3B;

	// Handler numbers (gx_hidx) of commands the hardware looks for.
	localparam logic [5:0] FF_HCOLOR = 6'd14;
	localparam logic [5:0] FF_HTEXC = 6'd16;
	localparam logic [5:0] PX_HBOX = 6'd35;
	localparam logic [5:0] PX_HPOS = 6'd36;
	localparam logic [5:0] PX_HVEC = 6'd37;
	localparam logic [5:0] FF_HV16 = 6'd17;
	localparam logic [5:0] FF_HV10 = 6'd18;
	localparam logic [5:0] FF_HVXY = 6'd19;
	localparam logic [5:0] FF_HVXZ = 6'd20;
	localparam logic [5:0] FF_HVYZ = 6'd21;
	localparam logic [5:0] FF_HVDF = 6'd22;

	// Microcode entry points: reset, a parameter that is not the last, and a polygon job's end and start.
	localparam logic [10:0] TV_A_RESET = 11'h130;
	localparam logic [10:0] TV_A_DPARAM = 11'h170;
	localparam logic [10:0] TV_A_SUBPR = 11'h171;
	localparam logic [10:0] TV_A_SUBPC = 11'h172;
	localparam logic [63:0] TV_HS = 64'h000000BEC2803FFE;

	// A handler's entry point: the bits of its number, shuffled, times 16.
	function automatic [10:0] tv_h(input [5:0] h);
		tv_h = {1'b0, h[2], !h[1], h[0], h[5], h[3], h[4], 4'd0};
	endfunction

	// Handlers that cannot change what the lighting unit reads.
	localparam logic [63:0] LU_SAFE = 64'h0000000103FF0001;
	localparam logic [5:0] LU_HNORMAL = 6'd15;

	// Command byte to handler number 0..37 (0: NOP and unknown commands).
	function automatic [5:0] gx_hidx(input [7:0] c);
		if (c >= 8'h10 && c <= 8'h1C) gx_hidx = 6'(c - 8'h10 + 8'd1);
		else if (c >= 8'h20 && c <= 8'h2B) gx_hidx = 6'(c - 8'h20 + 8'd14);
		else if (c >= 8'h30 && c <= 8'h34) gx_hidx = 6'(c - 8'h30 + 8'd26);
		else if (c == 8'h40 || c == 8'h41) gx_hidx = 6'(c - 8'h40 + 8'd31);
		else if (c == 8'h50) gx_hidx = 6'd33;
		else if (c == 8'h60) gx_hidx = 6'd34;
		else if (c >= 8'h70 && c <= 8'h72) gx_hidx = 6'(c - 8'h70 + 8'd35);
		else gx_hidx = 6'd0;
	endfunction

	// Parameter words of the multi-parameter commands, by handler number; 0 for the rest.
	function automatic [5:0] gx_np(input [5:0] i);
		case (i)
			6'd7, 6'd9:          gx_np = 6'd16;
			6'd8, 6'd10:         gx_np = 6'd12;
			6'd11:               gx_np = 6'd9;
			6'd12, 6'd13, 6'd35: gx_np = 6'd3;
			6'd17, 6'd36:        gx_np = 6'd2;
			6'd30:               gx_np = 6'd32;
			default:             gx_np = 6'd0;
		endcase
	endfunction

	// The command byte of a stored FIFO entry: {multi-parameter, vertex command (23h..28h), handler number},
	// decoded as the entry is written so that dispatch needs no decode after the read.
	function automatic [7:0] gx_ecode(input [7:0] c);
		gx_ecode = {gx_np(gx_hidx(c)) != 6'd0, c >= 8'h23 && c <= 8'h28, gx_hidx(c)};
	endfunction
endpackage
