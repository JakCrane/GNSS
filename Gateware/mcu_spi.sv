// SPI slave to the MCU, SPI mode 1 (CPOL 0, CPHA 1), clocked by SCK itself.
//
// The old design sampled SCK with the 16.368 MHz system clock, which limited SPI to 4 MHz.
// Here the shifting runs on SCK's own edges, so SCK can be 16 MHz:
//   - MISO changes on SCK rising edges (the MCU samples on falling edges, half a period
//     later). The register block offers the next byte only on the clock a byte completes
//     (rx_valid), so it is latched then (tx_hold) and shifted from the next byte's first
//     rising edge; that edge also signals tx_taken (a toggle, like the received bytes)
//   - MOSI is sampled on falling edges; after the 8th, the byte is held and a toggle flips
// The system clock domain sees the toggle (2-flop synchroniser) and gives one-clock
// rx_valid / rx_first pulses, as before. It then has until the next byte's first rising
// edge to put the next `tx_byte` up, which is why the MCU leaves a gap between bytes
// (SPI "master inter-data idleness", see Firmware fpga/config.rs): the round trip is
// 2-3 system clocks to see the byte + 1-2 to compute the reply, < 0.4 us.
// CS high resets the SCK-domain state (asynchronously: there are no SCK edges then).
// CS reaches the system domain through 3 flops, one more than the byte toggle, so a byte
// completed just before CS rises is always delivered before the frame end.
module mcu_spi (
    input  logic       clk,
    input  logic       mcu_sck, mcu_cs, mcu_mosi,
    input  logic [7:0] tx_byte,     // what to send in the NEXT byte slot

    output logic       mcu_miso,
    output logic       active,      // CS is low (a frame is in progress)
    output logic [7:0] rx_byte,     // the byte just received
    output logic       rx_valid,    // 1-clock pulse each time a byte completes
    output logic       rx_first,    // high with rx_valid if this was byte 0 (the header)
    output logic       tx_taken     // 1-clock pulse: a byte loaded from tx_byte has gone out
);
    // ---------------------------------------------------------------- SCK domain
    logic [7:0] tx_hold  = '0;                  // system domain, see below
    logic [2:0] tx_cnt   = '0;
    logic [7:0] tx_sh    = '0;
    logic       tx_first = 1'b1;
    logic       tx_tog   = 1'b0;
    always_ff @(posedge mcu_sck or posedge mcu_cs) begin
        if (mcu_cs) begin
            tx_cnt   <= '0;
            tx_sh    <= '0;
            tx_first <= 1'b1;
        end else begin
            tx_sh  <= (tx_cnt == 3'd0) ? tx_hold : {tx_sh[6:0], 1'b0};
            tx_cnt <= tx_cnt + 1'b1;
            if (tx_cnt == 3'd0) begin
                if (!tx_first) tx_tog <= ~tx_tog;   // a byte offered after the header went out
                tx_first <= 1'b0;
            end
        end
    end
    assign mcu_miso = tx_sh[7];

    logic [2:0] rx_cnt   = '0;
    logic [6:0] rx_sr    = '0;
    logic       first    = 1'b1;
    logic [7:0] rx_hold  = '0;
    logic       hold_first = 1'b0;
    logic       rx_tog   = 1'b0;
    always_ff @(negedge mcu_sck or posedge mcu_cs) begin
        if (mcu_cs) begin
            rx_cnt <= '0;
            first  <= 1'b1;
        end else begin
            rx_sr  <= {rx_sr[5:0], mcu_mosi};
            rx_cnt <= rx_cnt + 1'b1;
            if (rx_cnt == 3'd7) begin
                rx_hold    <= {rx_sr, mcu_mosi};
                hold_first <= first;
                first      <= 1'b0;
                rx_tog     <= ~rx_tog;
            end
        end
    end

    // ---------------------------------------------------------------- system domain
    logic [2:0] tog_s = '0;
    always_ff @(posedge clk) tog_s <= {tog_s[1:0], rx_tog};
    wire byte_done = tog_s[2] ^ tog_s[1];

    logic [2:0] cs_s = '1;
    always_ff @(posedge clk) cs_s <= {cs_s[1:0], mcu_cs};
    assign active = !cs_s[2];

    assign rx_valid = byte_done;
    assign rx_byte  = rx_hold;                 // stable for 8 SCK periods after the toggle
    assign rx_first = byte_done && hold_first;
    always_ff @(posedge clk) if (byte_done) tx_hold <= tx_byte;

    logic [2:0] ttog_s = '0;
    always_ff @(posedge clk) ttog_s <= {ttog_s[1:0], tx_tog};
    assign tx_taken = ttog_s[2] ^ ttog_s[1];
endmodule
