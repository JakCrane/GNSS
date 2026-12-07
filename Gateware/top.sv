module top (
    input  logic clk,

    input logic mcu_sck, mcu_cs, mcu_mosi,
    output logic mcu_miso,
    
    output logic mcu_irq,          // high while any channel has an unread dump (pin 23 -> MCU PC10)
    output logic rf_shdn_n,
    output logic rf_idle_n,
    output logic rf_cs_n,          // MAX2769 3-wire configuration bus
    output logic rf_sclk,
    output logic rf_sdata,
    input logic rf_ld,
    input logic rf_i0,
    input logic rf_i1

);
    // Need to pull these high for the chip to work which supplies the TCXO -> clk
    assign rf_shdn_n = 1'b1;
    assign rf_idle_n = 1'b1;

    logic ld_sync;
    logic i0_sync;
    logic i1_sync;

    logic busy;
    logic [7:0] rdata;

    sync2  #(.INIT(1'b0)) ld_sync_i ( // parameter redundant for now but for readability
        .clk(clk), 
        .raw_data(rf_ld),
        .synchronised_data(ld_sync)
    );

    sync2 rf_i0_i (
        .clk(clk), 
        .raw_data(rf_i0),
        .synchronised_data(i0_sync)
    );

    sync2 rf_i1_i (
        .clk(clk), 
        .raw_data(rf_i1),
        .synchronised_data(i1_sync)
    );

    logic       spi_active, rx_valid, rx_first, tx_taken;
    logic [7:0] rx_byte, tx_byte;

    mcu_spi spi (
        .clk       (clk),
        .mcu_sck   (mcu_sck),
        .mcu_cs    (mcu_cs),
        .mcu_mosi  (mcu_mosi),
        .tx_byte   (tx_byte),
        .mcu_miso  (mcu_miso),
        .active    (spi_active),
        .rx_byte   (rx_byte),
        .rx_valid  (rx_valid),
        .rx_first  (rx_first),
        .tx_taken  (tx_taken)
    );

    localparam int NCH = 16;                    // tracking channels (1..16; firmware NCH must match)

    wire signed [2:0] sample = i1_sync ? (i0_sync ?  3'sd3 :  3'sd1)
                                   : (i0_sync ? -3'sd3 : -3'sd1);

    // per-channel buses: channel i in bits [i*W +: W]
    logic [NCH-1:0]    ch_reset, ch_gal, ch_bds, ch_slew_load, dump, code_we;
    logic [10:0]       code_waddr;
    logic [15:0]       code_wdata;
    logic [NCH*6-1:0]  ch_prn;
    logic [NCH*32-1:0] ch_code_fword, ch_carr_fword;
    logic [NCH*18-1:0] ch_slew;
    logic [NCH*20-1:0] ie, qe, ip, qp, il, ql, ipd, qpd;

// ---- measurement tick: every 100 ms, the same clock edge for every channel
    localparam int MEAS_CLKS = 1_636_800;       // 0.1 s × 16.368 MHz
    logic [20:0] meas_div  = '0;
    logic        meas_tick = 1'b0;
    always_ff @(posedge clk) begin
        meas_tick <= (meas_div == 21'(MEAS_CLKS - 1));
        meas_div  <= (meas_div == 21'(MEAS_CLKS - 1)) ? '0 : meas_div + 1'b1;
    end

    logic [NCH*14-1:0] chip_idx;
    logic [NCH*16-1:0] code_phase;
    logic [NCH*24-1:0] carr_cyc;
    logic [NCH*16-1:0] carr_frac;

    for (genvar i = 0; i < NCH; i++) begin : g_ch
        channel ch (
            .clk           (clk),
            .reset         (ch_reset[i]),
            .gal           (ch_gal[i]),
            .bds           (ch_bds[i]),
            .prn           (ch_prn[i*6 +: 6]),
            .code_fword    (ch_code_fword[i*32 +: 32]),
            .carrier_fword (ch_carr_fword[i*32 +: 32]),
            .sample        (sample),
            .slew          (ch_slew[i*18 +: 18]),
            .slew_load     (ch_slew_load[i]),
            .code_we       (code_we[i]),
            .code_waddr    (code_waddr),
            .code_wdata    (code_wdata),

            .ie (ie[i*20 +: 20]), .qe (qe[i*20 +: 20]),
            .ip (ip[i*20 +: 20]), .qp (qp[i*20 +: 20]),
            .il (il[i*20 +: 20]), .ql (ql[i*20 +: 20]),
            .ipd (ipd[i*20 +: 20]), .qpd (qpd[i*20 +: 20]),
            .early(), .prompt(), .late(), 
            .dump          (dump[i]),
            .epoch(),
            .chip_idx(chip_idx[i*14 +: 14]),
            .code_phase(code_phase[i*16 +: 16]),
            .carr_cyc(carr_cyc[i*24 +: 24]),
            .carr_frac(carr_frac[i*16 +: 16])
        );
    end

    logic cap_start, cap_next;
    logic [31:0] rf_word;
    logic        rf_start, rf_busy;

    rf3w rf_cfg (
        .clk   (clk),
        .start (rf_start),
        .word  (rf_word),
        .busy  (rf_busy),
        .cs_n  (rf_cs_n),
        .sclk  (rf_sclk),
        .sdata (rf_sdata)
    );

    regs #(.NCH(NCH)) regs_i (
        .clk            (clk),
        .rx_byte        (rx_byte),
        .rx_valid       (rx_valid),
        .rx_first       (rx_first),
        .ld             (ld_sync),
        .cap_busy       (busy),
        .tx_taken       (tx_taken),
        .cap_rdata      (rdata),
        .active         (spi_active),
        .dump           (dump),
        .ie(ie), .qe(qe), .ip(ip), .qp(qp), .il(il), .ql(ql),
        .ipd(ipd), .qpd(qpd),
        .meas_tick      (meas_tick),
        .meas_div       (meas_div),
        .chip_idx       (chip_idx),
        .code_phase     (code_phase),
        .carr_cyc       (carr_cyc),
        .carr_frac      (carr_frac),
        .rf_busy        (rf_busy),

        .tx_byte        (tx_byte),
        .irq            (mcu_irq),
        
        // Things MCU control through regs
        .cap_start      (cap_start),
        .cap_next       (cap_next),
        
        .ch_reset       (ch_reset),
        .ch_gal         (ch_gal),
        .ch_bds         (ch_bds),
        .code_we        (code_we),
        .code_waddr     (code_waddr),
        .code_wdata     (code_wdata),
        .ch_prn         (ch_prn),
        .ch_code_fword  (ch_code_fword),
        .ch_carr_fword  (ch_carr_fword),
        .ch_slew        (ch_slew),
        .ch_slew_load   (ch_slew_load),
        .rf_word        (rf_word),
        .rf_start       (rf_start)
    );

    capture cap (
        .clk        (clk),
        .sample     ({i0_sync, i1_sync}), // mag, sign
        .start      (cap_start),
        .ready_next (cap_next),
        .busy       (busy),
        .rdata      (rdata)
    );


endmodule