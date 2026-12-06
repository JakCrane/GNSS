// One tracking channel: carrier wipe-off, code replica, early/prompt/late correlators.
//
// Two modes (gal):
//   0  GPS L1 C/A: 1023-chip code from ca_gen (LFSRs), dump every 1 ms code period,
//      early / prompt / late 8 samples (half a chip) apart. As it always was.
//   1  Galileo E1 OS: 4092-chip codes from a per-channel memory loaded by the MCU,
//      BOC(1,1) subcarrier on the replica, dump every 4 ms code period, early / prompt /
//      late only 2 samples (1/8 chip) apart. E/P/L follow the pilot E1-C (no data on it,
//      so the loops can use a pure PLL); a fourth correlator (ipd/qpd) is the prompt on
//      the data E1-B, one navigation symbol per 4 ms dump.
//   2  BeiDou B1C (bds): as Galileo, but 10230-chip codes (data B1C_data in the low byte,
//      pilot B1C_pilot in the high byte of the memory), 10 ms dumps. The pilot is QMBOC;
//      the replica is its BOC(1,1) part (29/33 of the pilot's power). The data component
//      is in phase quadrature with the pilot, so its symbols show in qpd, not ipd.
// A 4 ms Galileo dump can't overflow the 20-bit accumulators (65472 x |6| = 392832); a
// 10 ms B1C one could only with a strong in-band interferer (a real signal sums to ~1e4).
// Changing mode resets the channel (code NCO, code position, both code generators).
module channel (
    input  logic                clk,
    input  logic                reset,
    input  logic                gal,        // 1 Galileo E1
    input  logic                bds,        // 1 BeiDou B1C (gal = bds = 0: GPS L1 C/A)
    input  logic [5:0]          prn,        // GPS only (Galileo codes come from the memory)
    input  logic [31:0]         code_fword,
    input  logic [31:0]         carrier_fword,
    input  logic signed [2:0]   sample,
    input  logic [17:0]         slew,
    input  logic                slew_load,

    // Galileo code memory write port: word k = {E1-C chips 8k..8k+7, E1-B chips 8k..8k+7},
    // first chip in the MSB of each byte (the order of the ICD's hex tables). 512 words.
    input  logic                code_we,
    input  logic [10:0]         code_waddr,
    input  logic [15:0]         code_wdata,

    output logic signed [19:0]  ie, ip, il, qe, qp, ql,
    output logic signed [19:0]  ipd, qpd,   // Galileo data (E1-B) prompt; 0 in GPS mode
    output logic                early,
    output logic                prompt,     // now (as in not late not early)
    output logic                late,
    output logic                dump,
    output logic                epoch,
    output logic [13:0]         chip_idx,   // chip of the early replica: 0..1022 / 4091 / 10229
    output logic [15:0]         code_phase,
    output logic [23:0]         carr_cyc,   // carrier replica: whole cycles since reset (mod 2^24)
    output logic [15:0]         carr_frac   //   and the fraction of the current one x 65536
);

    // ------------------------------------------------------------ mode change = reset
    // A few clocks long, so the code memory's read (one clock late) has settled on chip 0.
    wire  [1:0] mode     = {bds, gal};
    logic [1:0] mode_d   = '0;
    logic [2:0] mode_rst = '0;
    always_ff @(posedge clk) begin
        mode_d <= mode;
        if (mode != mode_d)     mode_rst <= 3'd4;
        else if (mode_rst != 0) mode_rst <= mode_rst - 1'b1;
    end
    wire rst = reset || (mode != mode_d) || (mode_rst != 0);
    wire boc = gal | bds;                      // BOC(1,1) from the code memory

    // ------------------------------------------------------------ slew
    logic [17:0] slew_left = '0;

    always_ff @(posedge clk) begin
        if (slew_load) begin
            slew_left <= slew;
        end else if (slew_left != 0) begin
            slew_left <= slew_left - 1'b1;
        end
    end

    // ------------------------------------------------------------ code NCO
    logic chip_en;
    logic [31:0] phase;

    code_nco nco (
        .clk     (clk),
        .reset   (rst),
        .fword   (code_fword),
        .enable  (slew_left == 0),

        .chip_en (chip_en),
        .phase   (phase)
    );

    // which chip of the code the replica is on: moves on every chip_en, so chip_cnt == 0
    // exactly at the start of each code period (GPS: the same moment ca_gen's g1 is all 1s)
    wire  [13:0] last_chip = bds ? 14'd10229 : gal ? 14'd4091 : 14'd1022;
    logic [13:0] chip_cnt  = '0;
    wire  [13:0] chip_nxt  = (chip_cnt >= last_chip) ? 14'd0 : chip_cnt + 1'b1;
    always_ff @(posedge clk)
        if (rst)          chip_cnt <= '0;
        else if (chip_en) chip_cnt <= chip_nxt;

    assign chip_idx   = chip_cnt;
    assign code_phase = phase[31:16];

    // ------------------------------------------------------------ GPS: C/A generator
    logic ca_chip;

    ca_gen ca (
        .clk (clk),
        .reset (rst),
        .chip_en (chip_en),
        .prn (prn),

        .chip (ca_chip),
        .epoch ()
    );

    // ------------------------------------------------------------ Galileo: code memory
    // Read one clock late (block RAM), so it always reads the NEXT chip's word: the bit
    // is ready long before the next chip_en (a chip is ~16 clocks). In reset it reads chip 0.
    // 2048 words: Galileo uses 512, BeiDou B1C 1279.
    logic [15:0] mem [0:2047];
    logic [15:0] mem_q   = '0;
    logic [2:0]  mem_bit = '0;
    wire  [13:0] rd_chip = rst ? 14'd0 : chip_nxt;

    always_ff @(posedge clk) begin
        if (code_we) mem[code_waddr] <= code_wdata;
        mem_q   <= mem[rd_chip[13:3]];
        mem_bit <= rd_chip[2:0];
    end

    wire c_next = mem_q[4'd15 - {1'b0, mem_bit}];     // pilot E1-C: high byte
    wire b_next = mem_q[4'd7  - {1'b0, mem_bit}];     // data  E1-B: low byte
    logic c_chip = 1'b0, b_chip = 1'b0;
    always_ff @(posedge clk)
        if (rst || chip_en) begin
            c_chip <= c_next;
            b_chip <= b_next;
        end

    // ------------------------------------------------------------ replicas
    // BOC(1,1): + over the first half of each chip, - over the second (phase[31] = second
    // half), as an XOR on the 0/1 replica (1 = -1).
    wire sub     = boc & phase[31];
    wire rep     = (boc ? c_chip : ca_chip) ^ sub;    // what E/P/L correlate against
    wire rep_dat = boc & (b_chip ^ phase[31]);         // data component, for the data prompt

    logic [15:0] rep_hist = '0;                        // [k] = rep k+1 clocks ago
    logic [1:0]  dat_hist = '0;
    always_ff @(posedge clk) begin
        rep_hist <= {rep_hist[14:0], rep};
        dat_hist <= {dat_hist[0], rep_dat};
    end

    // GPS: E-P-L 8 samples (1/2 chip) apart. Galileo: 2 samples (1/8 chip): the BOC peak
    // is about a third as wide, with side peaks at +-1/2 chip that wide spacing would see.
    assign early  = rep;
    assign prompt = boc ? rep_hist[1] : rep_hist[7];
    assign late   = boc ? rep_hist[3] : rep_hist[15];
    wire   dprompt = dat_hist[1];

    // ------------------------------------------------------------ dump
    assign epoch = (chip_cnt == 14'd0);

    logic epoch_d = 1'b0;                      // epoch, one clock ago

    always_ff @(posedge clk)
        epoch_d <= epoch;

    wire dump_now = epoch && !epoch_d;

    // ------------------------------------------------------------ correlators
    logic signed [3:0] i_mix, q_mix;
    logic [31:0]       carr_ph;

    carrier_mixer mix (
        .clk(clk),
        .reset(reset),
        .sample(sample),
        .carrier_fword(carrier_fword),

        .i_mix(i_mix),
        .q_mix(q_mix),
        .carr_phase(carr_ph),
        .carr_cycles(carr_cyc)
    );
    assign carr_frac = carr_ph[31:16];

    wire signed [3:0] ie_now = early  ? -i_mix : i_mix;
    wire signed [3:0] ip_now = prompt ? -i_mix : i_mix;
    wire signed [3:0] il_now = late   ? -i_mix : i_mix;

    wire signed [3:0] qe_now = early  ? -q_mix : q_mix;
    wire signed [3:0] qp_now = prompt ? -q_mix : q_mix;
    wire signed [3:0] ql_now = late   ? -q_mix : q_mix;

    wire signed [3:0] ipd_now = !boc ? 4'sd0 : (dprompt ? -i_mix : i_mix);
    wire signed [3:0] qpd_now = !boc ? 4'sd0 : (dprompt ? -q_mix : q_mix);

    logic signed [19:0] ie_acc = '0, ip_acc = '0, il_acc = '0;
    logic signed [19:0] qe_acc = '0, qp_acc = '0, ql_acc = '0;
    logic signed [19:0] ipd_acc = '0, qpd_acc = '0;
    logic signed [19:0] ie_out = '0, ip_out = '0, il_out = '0;
    logic signed [19:0] qe_out = '0, qp_out = '0, ql_out = '0;
    logic signed [19:0] ipd_out = '0, qpd_out = '0;

    always_ff @(posedge clk) begin
        if (rst) begin
            ie_acc <= '0; ip_acc <= '0; il_acc <= '0;
            qe_acc <= '0; qp_acc <= '0; ql_acc <= '0;
            ipd_acc <= '0; qpd_acc <= '0;
        end else if (dump_now) begin
            ie_out <= ie_acc + ie_now;  ie_acc <= '0;
            ip_out <= ip_acc + ip_now;  ip_acc <= '0;
            il_out <= il_acc + il_now;  il_acc <= '0;
            qe_out <= qe_acc + qe_now;  qe_acc <= '0;
            qp_out <= qp_acc + qp_now;  qp_acc <= '0;
            ql_out <= ql_acc + ql_now;  ql_acc <= '0;
            ipd_out <= ipd_acc + ipd_now;  ipd_acc <= '0;
            qpd_out <= qpd_acc + qpd_now;  qpd_acc <= '0;
        end else begin
            ie_acc <= ie_acc + ie_now;
            ip_acc <= ip_acc + ip_now;
            il_acc <= il_acc + il_now;
            qe_acc <= qe_acc + qe_now;
            qp_acc <= qp_acc + qp_now;
            ql_acc <= ql_acc + ql_now;
            ipd_acc <= ipd_acc + ipd_now;
            qpd_acc <= qpd_acc + qpd_now;
        end
    end

    assign ie = ie_out;  assign ip = ip_out;  assign il = il_out;
    assign qe = qe_out;  assign qp = qp_out;  assign ql = ql_out;
    assign ipd = ipd_out;  assign qpd = qpd_out;
    assign dump = dump_now;

endmodule
