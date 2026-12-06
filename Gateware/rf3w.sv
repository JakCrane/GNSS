// MAX2769B 3-wire serial master: sends one 32-bit word per `start`.
//
// Word format (datasheet "Serial Interface, Address, and Bit Assignments", Figure 5):
// 28 data bits D27..D0 then 4 address bits A3..A0, MSB first, while CS is low; the
// MAX2769 latches SDATA on each SCLK rising edge and loads the register when CS rises.
// Here word[31:4] = data, word[3:0] = register address, sent word[31] first.
//
// SCLK = clk / (2*DIV): 16.368 MHz / 16 = 1.023 MHz with DIV = 8. The datasheet's
// minimums (10 ns setup/hold, 25 ns SCLK high/low, CS high >= 1 clock) are all met with
// a lot of margin: everything here moves in steps of DIV clocks (~0.5 us).
module rf3w #(
    parameter int DIV = 8
) (
    input  logic        clk,
    input  logic        start,      // 1-clock pulse: send `word`
    input  logic [31:0] word,
    output logic        busy,
    output logic        cs_n,
    output logic        sclk,
    output logic        sdata
);
    typedef enum logic [1:0] { IDLE, SHIFT, CS_UP, GAP } state_t;
    state_t      st   = IDLE;
    logic [31:0] sh   = '0;
    logic [4:0]  nbit = '0;         // bits sent so far in this word
    logic [7:0]  cnt  = '0;         // clocks within the current half SCLK period

    initial begin
        cs_n  = 1'b1;               // idle: CS high, SCLK low
        sclk  = 1'b0;
        sdata = 1'b0;
    end

    wire half_done = (cnt == 8'(DIV - 1));

    always_ff @(posedge clk) begin
        cnt <= half_done ? '0 : cnt + 1'b1;
        case (st)
            IDLE: begin
                cnt <= '0;
                if (start) begin
                    sh    <= word;
                    sdata <= word[31];
                    cs_n  <= 1'b0;   // first SCLK rise comes DIV clocks later (tCSS)
                    nbit  <= '0;
                    st    <= SHIFT;
                end
            end
            SHIFT: if (half_done) begin
                if (!sclk) begin
                    sclk <= 1'b1;                    // MAX2769 samples SDATA here
                end else begin
                    sclk <= 1'b0;                    // next bit goes out on the falling edge
                    if (nbit == 5'd31) begin
                        st <= CS_UP;
                    end else begin
                        nbit  <= nbit + 1'b1;
                        sh    <= {sh[30:0], 1'b0};
                        sdata <= sh[30];
                    end
                end
            end
            CS_UP: if (half_done) begin              // DIV clocks after the last falling edge
                cs_n  <= 1'b1;                       // rising CS loads the register
                sdata <= 1'b0;
                st    <= GAP;
            end
            GAP: if (half_done) st <= IDLE;          // CS stays high a while before the next word
        endcase
    end

    assign busy = (st != IDLE);
endmodule
