`timescale 1ns/1ps
// SPI link testbench: an MCU-like master (mode 1, 16 MHz SCK, a gap of GAP SCK periods
// between bytes - the H7's "master inter-data idleness") against mcu_spi + regs with 16
// channels. Checks ID / NCH reads, CH_SEL write + read-back (4-bit select), a full
// 401-byte all-results stream, the 81-byte measurement stream and a 16-channel NCO burst.
module tb_spi;
  localparam int NCH = 16;
  logic clk = 0; always #30.548 clk = ~clk;            // 16.368 MHz
  logic sck = 0, cs = 1, mosi = 0; wire miso;

  logic [7:0] tx_byte, rx_byte; logic active, rx_valid, rx_first, tx_taken;
  mcu_spi spi(.clk(clk), .mcu_sck(sck), .mcu_cs(cs), .mcu_mosi(mosi), .tx_byte(tx_byte), .mcu_miso(miso),
              .active(active), .rx_byte(rx_byte), .rx_valid(rx_valid), .rx_first(rx_first), .tx_taken(tx_taken));

  logic [NCH*20-1:0] ie, qe, ip, qp, il, ql, ipd, qpd;
  logic [NCH*14-1:0] chip_idx; logic [NCH*16-1:0] code_phase; logic [NCH*24-1:0] carr_cyc; logic [NCH*16-1:0] carr_frac;
  logic [NCH-1:0] dump = '0; logic meas_tick = 0;
  wire [NCH*32-1:0] code_fw, carr_fw;
  initial for (int i = 0; i < NCH; i++) begin
    ie[i*20 +: 20] = 20'(1000 * i + 1);   qe[i*20 +: 20] = 20'(-(1000 * i + 2));
    ip[i*20 +: 20] = 20'(1000 * i + 3);   qp[i*20 +: 20] = 20'(1000 * i + 4);
    il[i*20 +: 20] = 20'(1000 * i + 5);   ql[i*20 +: 20] = 20'(1000 * i + 6);
    ipd[i*20 +: 20] = 20'(1000 * i + 7);  qpd[i*20 +: 20] = 20'(1000 * i + 8);
    chip_idx[i*14 +: 14] = 14'(100 * i + 9); code_phase[i*16 +: 16] = 16'(i * 4000);
    carr_cyc[i*24 +: 24] = 24'(i * 70000); carr_frac[i*16 +: 16] = 16'(i * 3000);
  end
  regs #(.NCH(NCH)) r(.clk(clk), .rx_byte(rx_byte), .rx_valid(rx_valid), .rx_first(rx_first), .ld(1'b1), .cap_busy(1'b0),
      .tx_taken(tx_taken), .cap_rdata(8'h00), .active(active), .dump(dump), .ie(ie), .qe(qe), .ip(ip), .qp(qp), .il(il), .ql(ql),
      .ipd(ipd), .qpd(qpd), .meas_tick(meas_tick), .meas_div(21'd0), .chip_idx(chip_idx), .code_phase(code_phase),
      .carr_cyc(carr_cyc), .carr_frac(carr_frac), .rf_busy(1'b0), .tx_byte(tx_byte), .irq(), .cap_start(), .cap_next(),
      .ch_reset(), .ch_gal(), .ch_bds(), .code_we(), .code_waddr(), .code_wdata(), .ch_prn(), .ch_code_fword(code_fw),
      .ch_carr_fword(carr_fw), .ch_slew(), .ch_slew_load(), .rf_word(), .rf_start());

  localparam real T = 62.5;                             // SCK period, ns (16 MHz)
  int GAP = `GAP;                                       // SCK periods between bytes
  task automatic xfer(input byte out[], output byte in[]);
    in = new[out.size()];
    cs = 0; #(T);
    for (int k = 0; k < out.size(); k++) begin
      for (int b = 7; b >= 0; b--) begin
        sck = 1; mosi = out[k][b];                      // mode 1: master drives on the rising edge
        #(T / 2);
        sck = 0; in[k][b] = miso;                       // ... and samples on the falling edge
        #(T / 2);
      end
      #(GAP * T);
    end
    #(T); cs = 1; #(4 * T);
  endtask

  int errors = 0;
  initial begin
    byte o[], i[];
    #2000;
    // ID and channel count
    o = new[3]; o = '{8'h00, 0, 0}; xfer(o, i);
    $display("ID %h (want 5a)", i[1]); if (i[1] != 8'h5A) errors++;
    o = '{8'h05, 0, 0}; xfer(o, i);
    $display("NCH %0d (want 16)", i[1]); if (i[1] != 16) errors++;
    // select channel 13 and read it back
    o = new[2]; o = '{8'h8F, 8'd13}; xfer(o, i);
    o = '{8'h0F, 0}; xfer(o, i);
    $display("CH_SEL read back %0d (want 13)", i[1]); if (i[1] != 13) errors++;
    // all results: 16 x 25 bytes
    o = new[1 + 25 * NCH]; foreach (o[k]) o[k] = 0; o[0] = 8'h06; xfer(o, i);
    begin
      automatic int bad = 0;
      for (int c = 0; c < NCH; c++) begin
        automatic int v[8] = '{1000*c+1, -(1000*c+2), 1000*c+3, 1000*c+4, 1000*c+5, 1000*c+6, 1000*c+7, 1000*c+8};
        automatic int pos[8] = '{0, 3, 6, 9, 12, 15, 19, 22};    // ie qe ip qp il ql, (dump count at 18), ipd qpd
        for (int f = 0; f < 8; f++) begin
          automatic int got = {{8{i[1 + 25*c + pos[f] + 2][7]}}, i[1 + 25*c + pos[f] + 2], i[1 + 25*c + pos[f] + 1], i[1 + 25*c + pos[f]]};
          if (got != v[f]) begin bad++; if (bad < 5) $display("  ch %0d field %0d: %0d (want %0d)", c, f, got, v[f]); end
        end
      end
      $display("all-results stream: %0d of %0d fields wrong", bad, 8 * NCH); if (bad) errors++;
    end
    // measurement latch stream
    @(posedge clk) meas_tick = 1; @(posedge clk) meas_tick = 0;
    o = new[1 + 1 + 5 * NCH]; foreach (o[k]) o[k] = 0; o[0] = 8'h40; xfer(o, i);
    begin
      automatic int bad = 0;
      for (int c = 0; c < NCH; c++) begin
        automatic int chip = {i[1 + 1 + 5*c + 1], i[1 + 1 + 5*c]} & 16'hFFFF;
        if (chip != 100 * c + 9) begin bad++; if (bad < 4) $display("  meas ch %0d chip %0d (want %0d)", c, chip, 100*c+9); end
      end
      $display("measurement stream: tick %0d, %0d of %0d channels wrong", i[1], bad, NCH); if (bad || i[1] != 1) errors++;
    end
    // NCO burst to all 16 channels, live at frame end
    o = new[1 + 2 + 8 * NCH]; o[0] = 8'h87; o[1] = 8'hFF; o[2] = 8'hFF;
    for (int c = 0; c < NCH; c++) begin
      automatic int cw = 32'h1000_0000 + c, kw = 32'h4000_0000 + 16 * c;
      for (int b = 0; b < 4; b++) begin o[3 + 8*c + b] = cw[8*b +: 8]; o[3 + 8*c + 4 + b] = kw[8*b +: 8]; end
    end
    xfer(o, i);
    repeat (5) @(posedge clk);
    begin
      automatic int bad = 0;
      for (int c = 0; c < NCH; c++)
        if (code_fw[c*32 +: 32] != 32'h1000_0000 + c || carr_fw[c*32 +: 32] != 32'h4000_0000 + 16 * c) bad++;
      $display("NCO burst: %0d of %0d channels wrong", bad, NCH); if (bad) errors++;
    end
    if (errors == 0) $display("PASS (gap %0d SCK periods)", GAP); else $display("FAIL: %0d (gap %0d)", errors, GAP);
    $finish;
  end
endmodule
