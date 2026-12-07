module regs #(
    parameter int NCH = 4                       // tracking channels (1..16)
) (
    input  logic       clk,
    input  logic [7:0] rx_byte,
    input  logic       rx_valid,
    input  logic       rx_first,
    input  logic       ld,
    input  logic       cap_busy,
    input  logic       tx_taken,
    input  logic [7:0] cap_rdata,
    input  logic       active,                  // from mcu_spi: CS low
    input  logic [NCH-1:0]    dump,
    input  logic [NCH*20-1:0] ie, qe, ip, qp, il, ql,
    input  logic [NCH*20-1:0] ipd, qpd,         // Galileo data prompt (0 in GPS mode)
    input  logic              meas_tick,
    input  logic [20:0]       meas_div,         // samples since the last tick
    input  logic [NCH*14-1:0] chip_idx,
    input  logic [NCH*16-1:0] code_phase,
    input  logic [NCH*24-1:0] carr_cyc,         // carrier replica phase (RTK), see mixer.sv
    input  logic [NCH*16-1:0] carr_frac,
    input  logic              rf_busy,          // MAX2769 3-wire word still going out

    output logic [7:0] tx_byte,
    output logic       irq,                     // high while any channel has an unread dump
    output logic       cap_start,
    output logic       cap_next,
    output logic [NCH-1:0]    ch_reset,
    output logic [NCH-1:0]    ch_gal,           // 1: channel in Galileo E1 mode
    output logic [NCH-1:0]    ch_bds,           // 1: channel in BeiDou B1C mode
    output logic [NCH-1:0]    code_we,          // Galileo code memory write, one channel
    output logic [10:0]       code_waddr,
    output logic [15:0]       code_wdata,
    output logic [NCH*6-1:0]  ch_prn,
    output logic [NCH*32-1:0] ch_code_fword,
    output logic [NCH*32-1:0] ch_carr_fword,
    output logic [NCH*18-1:0] ch_slew,
    output logic [NCH-1:0]    ch_slew_load,
    output logic [31:0]       rf_word,          // to rf3w: data[27:0], address[3:0]
    output logic              rf_start
);
    // random info, id health check ect
    localparam logic [6:0] A_ID        = 7'h00;
    localparam logic [6:0] A_STATUS    = 7'h01;
    localparam logic [6:0] A_CTRL      = 7'h02;   // write bit 0 = 1 → start capture
    localparam logic [6:0] A_CAPDATA   = 7'h03;   // each read = next captured byte
    localparam logic [6:0] A_DUMPFLAGS = 7'h04;   // bit i = channel i dumped since last read; reading clears
    localparam logic [6:0] A_NCH       = 7'h05;   // number of channels in this build
    localparam logic [6:0] A_ALLRES    = 7'h06;   // read:  every channel's 25 result bytes, ch0 first (streaming)
                                                  //        reading it also clears the dump flags, like 0x04
    localparam logic [6:0] A_NCO_ALL   = 7'h07;   // write: [mask lo, mask hi] then 8 bytes per channel: code[4], carr[4] (streaming)
    localparam logic [6:0] A_RFCFG     = 7'h08;   // write 4 bytes LE (0x08..0x0B): a MAX2769 word,
                                                  // {data[27:0], addr[3:0]}; sent at frame end.
                                                  // STATUS bit 2 = still sending.
    localparam logic [6:0] A_CODEMEM   = 7'h0C;   // write (streaming) to channel `sel`'s Galileo code
                                                  // memory: [word addr lo, hi] then byte pairs
                                                  // (pilot byte, data byte), one 16-bit word each
                                                  // (11-bit word address: B1C needs 1279 words)
    localparam logic [6:0] A_CARRMEAS  = 7'h0D;   // read (streaming): carrier-phase latch, taken at
                                                  // the same tick as A_MEAS: tick count, then per
                                                  // channel cycles (u24 LE) + fraction (u16 LE)

    localparam logic [6:0] A_CH_SEL    = 7'h0F;   // which channel 0x10..0x32 refer to
    // DLL fix
    localparam logic [6:0] A_CH_CTRL   = 7'h10;   // bit 0 = hold in reset, bit 1 = Galileo E1, bit 2 = BeiDou B1C
    localparam logic [6:0] A_CH_PRN    = 7'h11;
    localparam logic [6:0] A_CODE      = 7'h12;   // 4 bytes LE: 0x12..0x15
    localparam logic [6:0] A_CARR      = 7'h16;   // 4 bytes LE: 0x16..0x19
    localparam logic [6:0] A_SLEW      = 7'h1A;   // 3 bytes LE: 0x1A..0x1C (18 bits), the third arms it

    localparam logic [6:0] A_RESULTS   = 7'h20;   // 6 x int24 LE + dump count + 2 x int24: 0x20..0x38
    localparam logic [6:0] A_DUMPCNT   = 7'h32;   //   (0x33..0x38: Galileo data prompt I, Q)
    localparam logic [6:0] A_RES_END   = 7'h38;

    localparam logic [6:0] A_MEAS      = 7'h40;   // read (streaming): tick, then 5 bytes per channel
    localparam int         MEAS_BYTES = 1 + 5 * NCH;

    localparam int         CARR_BYTES = 1 + 5 * NCH;
    localparam logic [6:0] A_CAPTIME  = 7'h0E;    // read (streaming) 4 bytes: when the last capture
                                                  // started: tick count, then samples since that
                                                  // tick (u24 LE) - places a capture on the latch grid
    localparam int         RES_BYTES = 25;
    localparam int         ALL_BYTES = RES_BYTES * NCH;

    // ---------------------------------------------------------------- SPI framing
    logic [6:0] addr = '0;
    wire        hdr_write = rx_byte[7];
    wire  [6:0] hdr_addr  = rx_byte[6:0];
    logic       is_write  = 1'b0;            // remembered from the header

    // streaming addresses stay put: every byte of the frame goes to / comes from the same port
    wire       stream_addr = (addr == A_CAPDATA) || (addr == A_ALLRES) || (addr == A_NCO_ALL)
                          || (addr == A_CODEMEM) || (addr == A_CARRMEAS) || (addr == A_CAPTIME)
                          || (addr == A_MEAS);
    wire [6:0] next_addr   = stream_addr ? addr : addr + 1'b1;
    wire [6:0] rd_addr     = rx_first ? hdr_addr : next_addr;

    wire wr = rx_valid && !rx_first && is_write;

    wire  reading = rx_first ? !hdr_write : !is_write;
    logic loaded_capdata = 1'b0;

    logic active_d = 1'b0;
    always_ff @(posedge clk) active_d <= active;
    wire frame_end = active_d && !active;

    always_ff @(posedge clk) begin
        if (rx_first) begin
            addr     <= hdr_addr;            // byte 1 belongs to the header's address
            is_write <= hdr_write;
        end else if (rx_valid) begin
            addr <= next_addr;             // move to the next slot
        end
        if (rx_valid) loaded_capdata <= reading && (rd_addr == A_CAPDATA);
    end

    // ---------------------------------------------------------------- channel select
    // Writes to 0x10..0x1C and reads of 0x20..0x32 go to channel `sel`. A write frame
    // starting at 0x0F selects and configures in one go: [sel, ctrl, prn, code, carr, slew].
    logic [3:0] sel = '0;
    wire        sel_ok = (32'(sel) < NCH);

    // ---------------------------------------------------------------- burst NCO write
    // A_NCO_ALL write frame: bytes 0, 1 = mask (bit i: update channel i), then 8 bytes for each
    // channel 0..NCH-1 in turn (code fword LE, carrier fword LE). Bytes for channels not in
    // the mask are ignored. Like the per-channel path, the words land in the shadows and go
    // live at frame end, so every channel changes on the same clock.
    logic [7:0]  nco_ptr  = '0;                   // byte number within the frame (0, 1 = mask)
    logic [15:0] nco_mask = '0;
    wire  [6:0]  nco_k    = 7'(nco_ptr - 8'd2);   // data byte number after the mask
    wire  [3:0]  nco_ch   = nco_k[6:3];
    wire  [2:0]  nco_b    = nco_k[2:0];           // 0..3 code, 4..7 carrier
    wire         nco_wr   = wr && (addr == A_NCO_ALL) && (nco_ptr >= 8'd2) && (nco_ptr <= 8'(1 + 8 * NCH))
                            && (32'(nco_ch) < NCH) && nco_mask[nco_ch];

    always_ff @(posedge clk) begin
        if (rx_first) begin
            nco_ptr <= '0;
        end else if (wr && addr == A_NCO_ALL) begin
            if (nco_ptr == 0) nco_mask[7:0]  <= rx_byte;
            if (nco_ptr == 1) nco_mask[15:8] <= rx_byte;
            if (nco_ptr != '1) nco_ptr <= nco_ptr + 1'b1;   // stop at the end, don't wrap
        end
    end

    // ---------------------------------------------------------------- per-channel shadows
    // Written byte by byte during a frame; copied to the live registers at frame end so a
    // channel never sees half a frequency word.
    logic [NCH-1:0]    sh_rst  = '1;                       // start held in reset
    logic [NCH-1:0]    sh_gal  = '0;                       // start in GPS mode
    logic [NCH-1:0]    sh_bds  = '0;
    logic [NCH*6-1:0]  sh_prn  = '0;
    logic [NCH*32-1:0] sh_code = {NCH{32'h1000_0000}};     // nominal 1.023 MHz
    logic [NCH*32-1:0] sh_carr = {NCH{32'h4000_0000}};     // nominal 4.092 MHz
    logic [NCH*18-1:0] sh_slew = '0;

    always_ff @(posedge clk) begin
        if (wr) begin
            if (addr == A_CH_SEL) sel <= rx_byte[3:0];
            if (sel_ok) begin
                case (addr)
                    A_CH_CTRL:     begin
                                       sh_rst[sel] <= rx_byte[0];
                                       sh_gal[sel] <= rx_byte[1];
                                       sh_bds[sel] <= rx_byte[2];
                                   end
                    A_CH_PRN:      sh_prn [sel*6 +: 6]           <= rx_byte[5:0];
                    A_CODE + 7'd0: sh_code[sel*32 +  0 +: 8]     <= rx_byte;
                    A_CODE + 7'd1: sh_code[sel*32 +  8 +: 8]     <= rx_byte;
                    A_CODE + 7'd2: sh_code[sel*32 + 16 +: 8]     <= rx_byte;
                    A_CODE + 7'd3: sh_code[sel*32 + 24 +: 8]     <= rx_byte;
                    A_CARR + 7'd0: sh_carr[sel*32 +  0 +: 8]     <= rx_byte;
                    A_CARR + 7'd1: sh_carr[sel*32 +  8 +: 8]     <= rx_byte;
                    A_CARR + 7'd2: sh_carr[sel*32 + 16 +: 8]     <= rx_byte;
                    A_CARR + 7'd3: sh_carr[sel*32 + 24 +: 8]     <= rx_byte;
                    A_SLEW + 7'd0: sh_slew[sel*18 +  0 +: 8]     <= rx_byte;
                    A_SLEW + 7'd1: sh_slew[sel*18 +  8 +: 8]     <= rx_byte;
                    A_SLEW + 7'd2: sh_slew[sel*18 + 16 +: 2]     <= rx_byte[1:0];
                    default: ;
                endcase
            end
        end
        // burst path (A_NCO_ALL): same shadows, channel from the byte position
        if (nco_wr) begin
            if (!nco_b[2]) sh_code[nco_ch*32 + nco_b[1:0]*8 +: 8] <= rx_byte;
            else           sh_carr[nco_ch*32 + nco_b[1:0]*8 +: 8] <= rx_byte;
        end
    end

    // slew: writing a channel's high byte arms it; it fires once, at frame end
    logic [NCH-1:0] slew_pend   = '0;
    logic [NCH-1:0] slew_load_r = '0;
    always_ff @(posedge clk) begin
        slew_load_r <= '0;
        if (frame_end) begin
            slew_load_r <= slew_pend;
            slew_pend   <= '0;
        end else if (wr && sel_ok && addr == A_SLEW + 7'd2) begin
            slew_pend[sel] <= 1'b1;
        end
    end

    // live registers: all channels copied at every frame end (unwritten ones don't change)
    logic [NCH-1:0]    rst_r  = '1;
    logic [NCH-1:0]    gal_r  = '0;
    logic [NCH-1:0]    bds_r  = '0;
    logic [NCH*6-1:0]  prn_r  = '0;
    logic [NCH*32-1:0] code_r = {NCH{32'h1000_0000}};
    logic [NCH*32-1:0] carr_r = {NCH{32'h4000_0000}};
    always_ff @(posedge clk) begin
        if (frame_end) begin
            rst_r  <= sh_rst;
            gal_r  <= sh_gal;
            bds_r  <= sh_bds;
            prn_r  <= sh_prn;
            code_r <= sh_code;
            carr_r <= sh_carr;
        end
    end

    assign ch_reset      = rst_r;
    assign ch_gal        = gal_r;
    assign ch_bds        = bds_r;
    assign ch_prn        = prn_r;
    assign ch_code_fword = code_r;
    assign ch_carr_fword = carr_r;
    assign ch_slew       = sh_slew;
    assign ch_slew_load  = slew_load_r;

    // ---------------------------------------------------------------- MAX2769 configuration
    // The word is collected byte by byte; once its last byte (0x0B) has been written, it
    // goes to rf3w when the frame ends (one 1-clock start pulse).
    logic [31:0] rf_sh      = '0;
    logic        rf_pend    = 1'b0;
    logic        rf_start_r = 1'b0;
    wire  [1:0]  rf_idx     = 2'(addr - A_RFCFG);
    wire         rf_wr      = wr && (addr >= A_RFCFG) && (addr <= A_RFCFG + 7'd3);

    always_ff @(posedge clk) begin
        rf_start_r <= 1'b0;
        if (rf_wr) begin
            rf_sh[rf_idx*8 +: 8] <= rx_byte;
            if (rf_idx == 2'd3) rf_pend <= 1'b1;
        end else if (frame_end && rf_pend) begin
            rf_start_r <= 1'b1;
            rf_pend    <= 1'b0;
        end
    end

    assign rf_word  = rf_sh;
    assign rf_start = rf_start_r;

    // ---------------------------------------------------------------- Galileo code memory
    // A_CODEMEM frame to the selected channel: byte 0, 1 = first word address (9 bits),
    // then pairs (E1-C byte, E1-B byte), each pair written as one word, address counting
    // up. The whole 1023-byte-per-code table is 512 words; the MCU sends it in chunks.
    // (Hold the channel in reset while loading: the memory is read every chip.)
    logic [10:0] cm_ptr   = '0;         // byte number in the frame
    logic [10:0] cm_addr  = '0;
    logic [7:0]  cm_c     = '0;
    logic        cm_we_r  = 1'b0;
    logic [10:0] cm_waddr = '0;
    logic [15:0] cm_wdata = '0;

    always_ff @(posedge clk) begin
        cm_we_r <= 1'b0;
        if (rx_first) begin
            cm_ptr <= '0;
        end else if (wr && addr == A_CODEMEM) begin
            if (cm_ptr != '1) cm_ptr <= cm_ptr + 1'b1;
            if (cm_ptr == 0)         cm_addr[7:0] <= rx_byte;
            else if (cm_ptr == 1)    cm_addr[10:8] <= rx_byte[2:0];
            else if (!cm_ptr[0])     cm_c         <= rx_byte;        // even: E1-C byte
            else begin                                               // odd: E1-B byte, write
                cm_we_r  <= sel_ok;
                cm_waddr <= cm_addr;
                cm_wdata <= {cm_c, rx_byte};
                cm_addr  <= cm_addr + 1'b1;
            end
        end
    end

    assign code_we    = cm_we_r ? ({{(NCH-1){1'b0}}, 1'b1} << sel) : '0;
    assign code_waddr = cm_waddr;
    assign code_wdata = cm_wdata;

    // ---------------------------------------------------------------- dumps
    logic [NCH*8-1:0] dump_cnt = '0;
    for (genvar i = 0; i < NCH; i++) begin : g_cnt
        always_ff @(posedge clk) if (dump[i]) dump_cnt[i*8 +: 8] <= dump_cnt[i*8 +: 8] + 1'b1;
    end

    // Sticky "new dump" flags, one per channel. Reading A_DUMPFLAGS (or starting a burst read
    // of A_ALLRES) clears them; a dump on that same clock is kept for next time - its new
    // results weren't in the snapshot either, so the next read picks it up.
    logic [NCH-1:0] dump_flags = '0;
    wire flags_read = rx_first && !hdr_write && (hdr_addr == A_DUMPFLAGS || hdr_addr == A_ALLRES);
    always_ff @(posedge clk)
        dump_flags <= (flags_read ? '0 : dump_flags) | dump;

    assign irq = |dump_flags;

    // ---------------------------------------------------------------- results (selected channel)
    // the selected channel's correlators, sign-extended 20 -> 24 bits
    wire [19:0] s_ie = ie[sel*20 +: 20], s_qe = qe[sel*20 +: 20];
    wire [19:0] s_ip = ip[sel*20 +: 20], s_qp = qp[sel*20 +: 20];
    wire [19:0] s_il = il[sel*20 +: 20], s_ql = ql[sel*20 +: 20];
    wire [19:0] s_ipd = ipd[sel*20 +: 20], s_qpd = qpd[sel*20 +: 20];
    wire [RES_BYTES*8-1:0] results_live = sel_ok ? {{{4{s_qpd[19]}}, s_qpd}, {{4{s_ipd[19]}}, s_ipd},
                                          dump_cnt[sel*8 +: 8],
                                          {{4{s_ql[19]}}, s_ql}, {{4{s_il[19]}}, s_il},
                                          {{4{s_qp[19]}}, s_qp}, {{4{s_ip[19]}}, s_ip},
                                          {{4{s_qe[19]}}, s_qe}, {{4{s_ie[19]}}, s_ie}}
                                       : '0;

    logic [RES_BYTES*8-1:0] snap = '0;
    always_ff @(posedge clk)
        if (rx_first) snap <= results_live;       // freeze everything when a frame starts

    wire [RES_BYTES*8-1:0] results = rx_first ? results_live : snap;
    wire [4:0]   res_idx = 5'(rd_addr - A_RESULTS);

    // ---------------------------------------------------------------- results (all channels)
    // Same byte layout as 0x20..0x32, channel after channel, read through the A_ALLRES port.
    logic [ALL_BYTES*8-1:0] all_live;
    always_comb
        for (int i = 0; i < NCH; i++)
            all_live[i*RES_BYTES*8 +: RES_BYTES*8] = {
                {{4{qpd[i*20+19]}}, qpd[i*20 +: 20]}, {{4{ipd[i*20+19]}}, ipd[i*20 +: 20]},
                dump_cnt[i*8 +: 8],
                {{4{ql[i*20+19]}}, ql[i*20 +: 20]}, {{4{il[i*20+19]}}, il[i*20 +: 20]},
                {{4{qp[i*20+19]}}, qp[i*20 +: 20]}, {{4{ip[i*20+19]}}, ip[i*20 +: 20]},
                {{4{qe[i*20+19]}}, qe[i*20 +: 20]}, {{4{ie[i*20+19]}}, ie[i*20 +: 20]}};

    // frozen when a frame starts, so a dump mid-read can't tear it
    logic [ALL_BYTES*8-1:0] all_snap = '0;
    always_ff @(posedge clk)
        if (rx_first) all_snap <= all_live;

    // Which byte of the burst goes out next. Byte 0 is picked on the header byte (rx_first),
    // every later byte on the rx_valid of the byte before it.
    logic [9:0] all_ptr = '0;
    always_ff @(posedge clk)
        if (rx_first)                                                    all_ptr <= 10'd1;
        else if (rx_valid && addr == A_ALLRES && all_ptr != 10'h3FF)    all_ptr <= all_ptr + 1'b1;

    wire [9:0]             all_idx = rx_first ? 10'd0 : all_ptr;
    wire [ALL_BYTES*8-1:0] all_rd  = rx_first ? all_live : all_snap;

    // ---------------------------------------------------------------- measurement latch
    // On meas_tick, every channel's code position is copied on the same clock edge.
    // Byte k of the block is meas[k*8 +: 8]; multi-byte values little-endian.
    //   0         tick count
    //   1+5i, 2+5i  chip index (14 bits: 0..1022 GPS, 0..4091 Galileo, 0..10229 B1C)
    //   3+5i, 4+5i  code NCO phase (top 16 bits)
    //   5+5i        dump count at the tick
    logic [7:0]              tick_cnt = '0;
    logic [MEAS_BYTES*8-1:0] meas     = '0;

    always_ff @(posedge clk) begin
        if (meas_tick) begin
            tick_cnt   <= tick_cnt + 1'b1;
            meas[7:0]  <= tick_cnt + 1'b1;
            for (int i = 0; i < NCH; i++) begin
                meas[(1 + 5*i)*8 +: 16] <= {2'b0, chip_idx[i*14 +: 14]};
                meas[(3 + 5*i)*8 +: 16] <= code_phase[i*16 +: 16];
                // + dump[i]: if this channel dumps on the same clock, chip_idx is already 0
                // but dump_cnt only goes up next clock, so add it here to keep them consistent
                meas[(5 + 5*i)*8 +: 8]  <= dump_cnt[i*8 +: 8] + 8'(dump[i]);
            end
        end
    end

    // freeze it when a frame starts, like the results, so a tick mid-read can't tear it
    logic [MEAS_BYTES*8-1:0] meas_snap = '0;
    always_ff @(posedge clk)
        if (rx_first) meas_snap <= meas;

    wire [MEAS_BYTES*8-1:0] meas_rd  = rx_first ? meas : meas_snap;
    logic [7:0] meas_ptr = '0;
    always_ff @(posedge clk)
        if (rx_first)                                                 meas_ptr <= 8'd1;
        else if (rx_valid && addr == A_MEAS && meas_ptr != 8'hFF)    meas_ptr <= meas_ptr + 1'b1;
    wire [7:0]              meas_idx = rx_first ? 8'd0 : meas_ptr;

    // ---------------------------------------------------------------- carrier-phase latch
    // Same tick, same clock edge as the code latch above; read through A_CARRMEAS.
    //   0          tick count (to check it is the same tick as A_MEAS)
    //   1+5i..3+5i  whole carrier cycles (mod 2^24)
    //   4+5i, 5+5i  fraction of a cycle x 65536
    logic [CARR_BYTES*8-1:0] carr = '0;
    always_ff @(posedge clk) begin
        if (meas_tick) begin
            carr[7:0] <= tick_cnt + 1'b1;
            for (int i = 0; i < NCH; i++) begin
                carr[(1 + 5*i)*8 +: 24] <= carr_cyc[i*24 +: 24];
                carr[(4 + 5*i)*8 +: 16] <= carr_frac[i*16 +: 16];
            end
        end
    end

    logic [CARR_BYTES*8-1:0] carr_snap = '0;
    always_ff @(posedge clk)
        if (rx_first) carr_snap <= carr;

    logic [7:0] carr_ptr = '0;
    always_ff @(posedge clk)
        if (rx_first)                                                     carr_ptr <= 8'd1;
        else if (rx_valid && addr == A_CARRMEAS && carr_ptr != 8'hFF)    carr_ptr <= carr_ptr + 1'b1;

    wire [7:0]              carr_idx = rx_first ? 8'd0 : carr_ptr;

    // ---------------------------------------------------------------- capture time stamp
    // At a capture start: which tick it follows and how many samples after it. (Started on
    // a tick's own clock edge, tick_cnt hasn't moved yet: count that tick.)
    logic [31:0] cap_time = '0;
    always_ff @(posedge clk)
        if (cap_start) cap_time <= {3'b0, meas_div, meas_tick ? tick_cnt + 1'b1 : tick_cnt};
    logic [31:0] cap_time_snap = '0;
    always_ff @(posedge clk)
        if (rx_first) cap_time_snap <= cap_time;
    logic [2:0] ct_ptr = '0;
    always_ff @(posedge clk)
        if (rx_first)                                              ct_ptr <= 3'd1;
        else if (rx_valid && addr == A_CAPTIME && ct_ptr != 3'd7)  ct_ptr <= ct_ptr + 1'b1;
    wire [2:0]  ct_idx = rx_first ? 3'd0 : ct_ptr;
    wire [31:0] ct_rd  = rx_first ? cap_time : cap_time_snap;
    wire [CARR_BYTES*8-1:0] carr_rd  = rx_first ? carr : carr_snap;

    // ---------------------------------------------------------------- read mux
    always_comb begin
        if (rd_addr >= A_RESULTS && rd_addr <= A_RES_END) begin
            tx_byte = results[res_idx*8 +: 8];               // byte number res_idx
        end else if (rd_addr == A_MEAS) begin
            tx_byte = (32'(meas_idx) < MEAS_BYTES) ? meas_rd[meas_idx*8 +: 8] : 8'h00;
        end else if (rd_addr == A_CAPTIME) begin
            tx_byte = (ct_idx < 3'd4) ? ct_rd[ct_idx*8 +: 8] : 8'h00;
        end else if (rd_addr == A_CARRMEAS) begin
            tx_byte = (32'(carr_idx) < CARR_BYTES) ? carr_rd[carr_idx*8 +: 8] : 8'h00;
        end else if (rd_addr == A_ALLRES) begin
            tx_byte = (32'(all_idx) < ALL_BYTES) ? all_rd[all_idx*8 +: 8] : 8'h00;
        end else begin
            case (rd_addr)
                A_ID:        tx_byte = 8'h5A;
                A_STATUS:    tx_byte = {5'b0, rf_busy, cap_busy, ld};
                A_CAPDATA:   tx_byte = cap_rdata;
                A_DUMPFLAGS: tx_byte = 8'(dump_flags);
                A_NCH:       tx_byte = 8'(NCH);
                A_CH_SEL:    tx_byte = {4'b0, sel};
                default:     tx_byte = 8'h00;
            endcase
        end
    end

    assign cap_start = wr && (addr == A_CTRL) && rx_byte[0];
    assign cap_next  = tx_taken && loaded_capdata;

endmodule
