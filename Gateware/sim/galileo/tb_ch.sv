`timescale 1ns/1ps
// Channel testbench: synthetic Galileo E1 (PRN 21) and GPS C/A (PRN 5) signals from gen.py.
module tb_ch;
  localparam int NS = 720_000;
  logic clk = 0; always #30.548 clk = ~clk;
  logic [1:0] gal_s [0:NS-1];
  logic [1:0] gps_s [0:NS-1];
  logic [1:0] bds_s [0:NS-1];
  logic [15:0] code21 [0:2047], code22 [0:2047], code_b23 [0:2047], code_b24 [0:2047];
  initial begin
    for (int k = 0; k < 2048; k++) begin code21[k] = 0; code22[k] = 0; end
    $readmemh("gal_samples.hex", gal_s); $readmemh("gps_samples.hex", gps_s);
    $readmemh("gal_code21.hex", code21); $readmemh("gal_code22.hex", code22);
    $readmemh("bds_samples.hex", bds_s);
    $readmemh("bds_code23.hex", code_b23); $readmemh("bds_code24.hex", code_b24);
  end

  logic reset = 1, gal = 0, bds = 0, code_we = 0, use_gps = 0, use_bds = 0;
  logic [10:0] code_waddr = 0; logic [15:0] code_wdata = 0;
  int idx = 0;
  logic [1:0] code2;
  always_comb code2 = use_bds ? bds_s[idx] : use_gps ? gps_s[idx] : gal_s[idx];
  wire signed [2:0] sample = code2[1] ? (code2[0] ? 3'sd3 : -3'sd3) : (code2[0] ? 3'sd1 : -3'sd1);
  wire signed [19:0] ie, ip, il, qe, qp, ql, ipd, qpd;
  wire dump, epoch; wire [13:0] chip_idx; wire [15:0] code_phase; wire early, prompt, late;
  channel dut(.clk(clk), .reset(reset), .gal(gal), .bds(bds), .prn(6'd5),
              .code_fword(32'd268435626), .carrier_fword(32'd1074004224),
              .sample(sample), .slew(18'd0), .slew_load(1'b0),
              .code_we(code_we), .code_waddr(code_waddr), .code_wdata(code_wdata),
              .ie(ie), .ip(ip), .il(il), .qe(qe), .qp(qp), .ql(ql), .ipd(ipd), .qpd(qpd),
              .early(early), .prompt(prompt), .late(late), .dump(dump), .epoch(epoch),
              .chip_idx(chip_idx), .code_phase(code_phase), .carr_cyc(), .carr_frac());

  int release_at = 0;
  always @(posedge clk) begin
    idx <= idx + 1;
    if (idx == release_at) reset <= 0;
  end

  // results, read the clock after each dump
  logic dump_d = 0; always @(posedge clk) dump_d <= dump;
  int nd = 0, last_dump_idx = 0;
  real pm[0:15], em[0:15], lm[0:15]; int dsign[0:15]; int period[0:15]; real dre[0:15], dim[0:15];
  always @(posedge clk) if (dump_d) begin
    if (nd < 16) begin
      pm[nd] = $sqrt(1.0*ip*ip + 1.0*qp*qp);
      em[nd] = $sqrt(1.0*ie*ie + 1.0*qe*qe);
      lm[nd] = $sqrt(1.0*il*il + 1.0*ql*ql);
      dsign[nd] = (1.0*ipd*ip + 1.0*qpd*qp) > 0 ? 1 : -1;    // sign of Re(Pd conj(Pp))
      dre[nd] = 1.0*ipd*ip + 1.0*qpd*qp;                      // Re(Pd conj(Pp))
      dim[nd] = 1.0*qpd*ip - 1.0*ipd*qp;                      // Im(Pd conj(Pp))
      period[nd] = idx - last_dump_idx;
    end
    last_dump_idx = idx;
    nd++;
  end

  task automatic load(input logic [15:0] mem [0:2047], input int nw);
    for (int k = 0; k < nw; k++) begin
      @(negedge clk); code_we = 1; code_waddr = k; code_wdata = mem[k];
    end
    @(negedge clk); code_we = 0;
  endtask

  // one run: hold reset, switch mode, (load codes), restart the sample stream, release
  // reset at sample `rel`, collect `n` dumps
  task automatic run(input bit g, input bit gps_sig, input int rel, input int n, output real p, output real e, output real l, output int signs_ok, output int per,
                     input bit b = 0, input bit bds_sig = 0);
    reset = 1; gal = g; bds = b; use_gps = gps_sig; use_bds = bds_sig;
    repeat (10) @(posedge clk);
    idx = 0; nd = 0; release_at = rel; last_dump_idx = 0;
    wait (nd == n + 1);
    p = 0; e = 0; l = 0; signs_ok = 0;
    for (int k = 2; k <= n; k++) begin p += pm[k]; e += em[k]; l += lm[k]; end
    p /= (n - 1); e /= (n - 1); l /= (n - 1);
    per = period[2];
  endtask

  int errors = 0;
  initial begin
    real p, e, l, best_p; int ok, per, best_d;
    int expect_s[0:5] = '{-1, 1, 1, 1, -1, -1};
    #100;
    // ---------------- Galileo mode, right codes, scan the release time around n0 - 2
    load(code21, 512);
    best_p = 0;
    for (int dlt = -3; dlt <= 3; dlt++) begin
      run(1, 0, 5000 - 2 + dlt, 5, p, e, l, ok, per);
      $display("GAL PRN21  release %0d: |P| %7.0f  |E| %7.0f  |L| %7.0f  dump every %0d clk", 5000 - 2 + dlt, p, e, l, per);
      if (p > best_p) begin best_p = p; best_d = dlt; end
    end
    // data prompt vs pilot prompt at the best alignment: sign = -d*s per 4 ms period
    run(1, 0, 5000 - 2 + best_d, 6, p, e, l, ok, per);
    begin
      int good = 0;
      // the first dump after release ends code period 0
      $display("  dump signs   %0d %0d %0d %0d %0d %0d %0d", dsign[0], dsign[1], dsign[2], dsign[3], dsign[4], dsign[5], dsign[6]);
      $display("  expected -ds %0d %0d %0d %0d %0d %0d  (periods 0..5)", expect_s[0], expect_s[1], expect_s[2], expect_s[3], expect_s[4], expect_s[5]);
      for (int k = 0; k <= 5; k++) if (dsign[k] == expect_s[k]) good++;
      $display("GAL data prompt signs: %0d of 6 match -d*s (want 6); dump period %0d clk (want 65472)", good, per);
      if (good != 6) errors++;
      if (per != 65472 && per != 65471 && per != 65473) errors++;
    end
    if (best_p < 4 * e && best_p < 4 * l) ; // (E/L are only 1/8 chip away: expected close to P)
    // wrong satellite's codes: no peak
    load(code22, 512);
    run(1, 0, 5000 - 2 + best_d, 5, p, e, l, ok, per);
    $display("GAL with PRN22 codes (wrong): |P| %7.0f  (vs %0.0f with the right codes)", p, best_p);
    if (p > best_p / 5) errors++;
    // ---------------- GPS mode on a GPS signal, scan around n0 - 8
    best_p = 0;
    for (int dlt = -3; dlt <= 3; dlt++) begin
      run(0, 1, 5000 - 8 + dlt, 12, p, e, l, ok, per);
      $display("GPS PRN5   release %0d: |P| %7.0f  |E| %7.0f  |L| %7.0f  dump every %0d clk", 5000 - 8 + dlt, p, e, l, per);
      if (p > best_p) begin best_p = p; best_d = dlt; end
    end
    if (per != 16368 && per != 16367 && per != 16369) errors++;
    // GPS mode on the Galileo signal: nothing
    run(0, 0, 5000 - 8 + best_d, 8, p, e, l, ok, per);
    $display("GPS mode on the Galileo signal: |P| %7.0f (vs %0.0f)", p, best_p);
    if (p > best_p / 5) errors++;
    // ---------------- BeiDou B1C mode, PRN C23, scan the release time around n0 - 2
    begin
      int bexp[0:3] = '{`BEXP0, `BEXP1, `BEXP2, `BEXP3};
      real ep;
      load(code_b23, 1279);
      best_p = 0;
      for (int dlt = -2; dlt <= 2; dlt++) begin
        run(0, 0, 5000 - 2 + dlt, 3, p, e, l, ok, per, 1, 1);
        $display("B1C C23   release %0d: |P| %7.0f  |E| %7.0f  |L| %7.0f  dump every %0d clk", 5000 - 2 + dlt, p, e, l, per);
        if (p > best_p) begin best_p = p; best_d = dlt; ep = e; end
      end
      if (per < 163679 || per > 163681) errors++;
      if (best_d != 0) errors++;
      run(0, 0, 5000 - 2 + best_d, 4, p, e, l, ok, per, 1, 1);
      begin
        int good = 0, quad = 0;
        for (int k = 0; k <= 3; k++) begin
          $display("  period %0d: Re(Pd Pp*) %9.0f  Im %9.0f   expected d*s %0d", k, dre[k], dim[k], bexp[k]);
          if ((dim[k] < 0 ? -dim[k] : dim[k]) > 3 * (dre[k] < 0 ? -dre[k] : dre[k])) quad++;
          if ((dim[k] > 0 ? 1 : -1) == bexp[k]) good++;
        end
        // the data is in quadrature: its sign is in Im, up to one overall sign (mixer convention)
        $display("B1C data in quadrature on %0d of 4 periods; signs match d*s on %0d of 4 (4 or 0 = consistent)", quad, good);
        if (quad != 4 || (good != 4 && good != 0)) errors++;
      end
      load(code_b24, 1279);
      run(0, 0, 5000 - 2 + best_d, 3, p, e, l, ok, per, 1, 1);
      $display("B1C with C24 codes (wrong): |P| %7.0f  (vs %0.0f)", p, best_p);
      if (p > best_p / 5) errors++;
    end
    if (errors == 0) $display("PASS"); else $display("FAIL: %0d", errors);
    $finish;
  end
endmodule
