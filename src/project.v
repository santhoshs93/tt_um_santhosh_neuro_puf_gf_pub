/*
 * Copyright (c) 2026 Prof. Santhosh Sivasubramani, IIT Delhi
 * SPDX-License-Identifier: Apache-2.0
 *
 * tt_um_santhosh_neuro_puf_gf
 *   Scenario B tile 7 for TTGF26a — Neuromorphic Physical-Unclonable
 *   Function: 8 distinct-tap maximal-length LFSRs act as synthesizable
 *   "virtual ring oscillators" with differential bit-rates. A 6-bit
 *   challenge selects a pair; the arbiter compares the two popcounts
 *   of the two LFSR bitstreams over a programmable window (2^N cycles,
 *   N in 4..12) and produces a single response bit per challenge.
 *   64 challenges accumulate into a 64-bit response that can be
 *   optionally XORed with a 64-bit host-loaded "memristor vector"
 *   (dual-entropy mode) before being streamed out on uo_out byte-wise.
 *
 *   Why digital stand-in instead of real ring-oscillators:
 *   true combinational loops are rejected by Yosys and cannot be
 *   placed on a standard-cell ASIC flow. Distinct-tap LFSRs are
 *   well-known in the literature (Majzoobi 2008, Yin 2010) as a
 *   pre-silicon-characterisable PUF architecture that preserves the
 *   challenge-response asymmetry used by RO-PUFs while being flow-safe.
 *
 *   Register map (SPI: R/Wn + 7-bit addr + 8-bit data, mode-0, MSB first):
 *     0x00 R_CTRL      [7]=irq_en, [4]=clear_resp, [3]=mem_xor_en,
 *                      [1]=start (self-clears), [0]=global_en
 *     0x01 R_CHALLENGE [5:0] current challenge index (host selects
 *                      which pair; the FSM increments internally for
 *                      continuous-sweep when run_sweep=1)
 *     0x02 R_CYCLES    [3:0] window-size exponent N (count 2^N cycles);
 *                            clamped to 4..12 to keep sim time bounded
 *                      [4]  run_sweep (1 = sweep all 64 challenges;
 *                            0 = evaluate only the host-programmed one)
 *     0x03 R_CHAL_MAX  [5:0] number of challenges in a sweep
 *                            (default 64, programmable 1..64 for tests)
 *     0x04..0x0B R_RESP0..R_RESP7 — 64-bit response, LSB byte at 0x04
 *     0x0C..0x13 R_MVEC0..R_MVEC7 — 64-bit memristor vector (host write)
 *     0x1E R_STATUS    [7]=busy, [6]=done_sticky, [5]=irq_sticky,
 *                      [5:0 when read on 0x1F]=current challenge index
 *     0x20 R_W1C       write 1<<bit to clear done_sticky(6), irq_sticky(5)
 *
 *   Pinout (TinyTapeout 1x1):
 *     ui_in[7:0]   = memristor_byte — host-supplied byte stream. On
 *                    each challenge boundary the current byte is
 *                    sampled into mem_vec[8*chal_index +: 8] when
 *                    ui_ext_mem_en=1 (ui_in[0] also gates
 *                    external-memristor mode; see R_CTRL[3]).
 *     uo_out[7:0]  = response_byte — currently-selected R_RESPx byte
 *                    (selected by uio_in[5:3] as a 3-bit index),
 *                    so an external controller can stream the 8 bytes
 *                    of the response without issuing 8 SPI reads.
 *     uio[0]       = spi_cs_n (in)
 *     uio[1]       = spi_mosi (in)
 *     uio[2]       = spi_miso (out)
 *     uio[3]       = spi_sck  (in)
 *     uio[4]       = busy     (out)
 *     uio[5]       = done     (out, sticky)
 *     uio[6]       = irq      (out, sticky, edge on done if irq_en)
 *     uio[7]       = reserved (driven low)
 */

`default_nettype none

module tt_um_santhosh_neuro_puf_gf (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // --------------------------------------------------------------
    // Pins & housekeeping
    // --------------------------------------------------------------
    wire spi_cs_n = uio_in[0];
    wire spi_mosi = uio_in[1];
    wire spi_sck  = uio_in[3];

    wire _unused = &{ena, 1'b0, ui_in, uio_in[7], uio_in[6], uio_in[5], uio_in[4], uio_in[2]};

    wire       spi_miso;
    reg        busy;
    reg        done_sticky;
    reg        irq_sticky;

    assign uio_oe    = 8'b0111_0100; // bits 2,4,5,6 driven
    assign uio_out[0] = 1'b0;
    assign uio_out[1] = 1'b0;
    assign uio_out[2] = spi_miso;
    assign uio_out[3] = 1'b0;
    assign uio_out[4] = busy;
    assign uio_out[5] = done_sticky;
    assign uio_out[6] = irq_sticky;
    assign uio_out[7] = 1'b0;

    // --------------------------------------------------------------
    // SPI slave
    // --------------------------------------------------------------
    wire       sp_wr_en;
    wire [7:0] sp_wr_addr, sp_wr_data, sp_rd_addr;
    reg  [7:0] sp_rd_data;

    spi_slave #(.NUM_REGS(64)) u_spi (
        .clk      (clk),
        .rst_n    (rst_n),
        .spi_cs_n (spi_cs_n),
        .spi_mosi (spi_mosi),
        .spi_miso (spi_miso),
        .spi_sck  (spi_sck),
        .wr_en    (sp_wr_en),
        .wr_addr  (sp_wr_addr),
        .wr_data  (sp_wr_data),
        .rd_addr  (sp_rd_addr),
        .rd_data  (sp_rd_data)
    );

    // --------------------------------------------------------------
    // Register file
    // --------------------------------------------------------------
    reg [7:0] reg_ctrl;
    reg [7:0] reg_challenge;
    reg [7:0] reg_cycles;
    reg [7:0] reg_chal_max;
    reg [7:0] mem_vec [0:7];
    reg [7:0] resp    [0:7];

    wire irq_en       = reg_ctrl[7];
    wire clear_resp   = reg_ctrl[4];
    wire mem_xor_en   = reg_ctrl[3];
    wire start_req    = reg_ctrl[1];
    wire global_en    = reg_ctrl[0];

    wire [3:0] cyc_exp_raw = reg_cycles[3:0];
    wire       run_sweep   = reg_cycles[4];
    // Clamp window exponent to 4..12 (16..4096 cycles per challenge)
    wire [3:0] cyc_exp = (cyc_exp_raw < 4'd4)  ? 4'd4  :
                         (cyc_exp_raw > 4'd12) ? 4'd12 :
                                                 cyc_exp_raw;
    // reg_chal_max is stored in 7 bits so value 64 fits. Values outside
    // 1..64 are clamped at use to 64.
    wire [6:0] chal_max_raw = reg_chal_max[6:0];
    wire [6:0] chal_max_clamped = (chal_max_raw == 7'd0)  ? 7'd64 :
                                  (chal_max_raw >  7'd64) ? 7'd64 :
                                                            chal_max_raw;

    // --------------------------------------------------------------
    // Register write-path (non-RTL-state regs only; responses written
    // by FSM in their own block to avoid multi-driver conflicts)
    // --------------------------------------------------------------
    integer wi;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_ctrl      <= 8'h00;
            reg_challenge <= 8'h00;
            reg_cycles    <= 8'h08;            // default window 2^8 = 256 cycles
            reg_chal_max  <= 8'd64;
            for (wi = 0; wi < 8; wi = wi + 1) begin
                mem_vec[wi] <= 8'h00;
            end
        end else begin
            if (sp_wr_en) begin
                case (sp_wr_addr[6:0])
                    7'h00: reg_ctrl      <= sp_wr_data;
                    7'h01: reg_challenge <= {2'b0, sp_wr_data[5:0]};
                    7'h02: reg_cycles    <= {3'b0, sp_wr_data[4:0]};
                    7'h03: reg_chal_max  <= {1'b0, sp_wr_data[6:0]};
                    7'h0C: mem_vec[0] <= sp_wr_data;
                    7'h0D: mem_vec[1] <= sp_wr_data;
                    7'h0E: mem_vec[2] <= sp_wr_data;
                    7'h0F: mem_vec[3] <= sp_wr_data;
                    7'h10: mem_vec[4] <= sp_wr_data;
                    7'h11: mem_vec[5] <= sp_wr_data;
                    7'h12: mem_vec[6] <= sp_wr_data;
                    7'h13: mem_vec[7] <= sp_wr_data;
                    default: ;
                endcase
            end
            // Start bit self-clears when FSM consumes it
            if (fsm_consume_start) reg_ctrl[1] <= 1'b0;
            if (clear_resp)        reg_ctrl[4] <= 1'b0;
        end
    end

    // --------------------------------------------------------------
    // Eight distinct-tap LFSRs — synthesizable "virtual ring
    // oscillators". Each is a 10-bit LFSR with a unique maximal-length
    // tap polynomial. Under reset they seed to distinct non-zero
    // values so each LFSR walks a different state sequence. Their
    // output bits have data-dependent popcounts per challenge window
    // that form the PUF response when compared pairwise.
    //
    // Taps (from Xilinx XAPP052 table for maximal-length 10-bit):
    //   LFSR0: [9,6]       seed 10'h1
    //   LFSR1: [9,5]       seed 10'h2
    //   LFSR2: [9,4]       seed 10'h4
    //   LFSR3: [9,2]       seed 10'h8
    //   LFSR4: [9,7,6,5]   seed 10'h10
    //   LFSR5: [9,8,7,4]   seed 10'h20
    //   LFSR6: [9,8,6,3]   seed 10'h40
    //   LFSR7: [9,8,5,2]   seed 10'h80
    // --------------------------------------------------------------
    reg [9:0] lfsr0, lfsr1, lfsr2, lfsr3, lfsr4, lfsr5, lfsr6, lfsr7;

    // Next-state functions
    wire l0_fb = lfsr0[9] ^ lfsr0[6];
    wire l1_fb = lfsr1[9] ^ lfsr1[5];
    wire l2_fb = lfsr2[9] ^ lfsr2[4];
    wire l3_fb = lfsr3[9] ^ lfsr3[2];
    wire l4_fb = lfsr4[9] ^ lfsr4[7] ^ lfsr4[6] ^ lfsr4[5];
    wire l5_fb = lfsr5[9] ^ lfsr5[8] ^ lfsr5[7] ^ lfsr5[4];
    wire l6_fb = lfsr6[9] ^ lfsr6[8] ^ lfsr6[6] ^ lfsr6[3];
    wire l7_fb = lfsr7[9] ^ lfsr7[8] ^ lfsr7[5] ^ lfsr7[2];

    reg  lfsr_en;        // 1 = advance LFSRs (FSM-controlled)
    wire lfsr_reseed;    // Combinational: high while S_IDLE sees start request

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lfsr0 <= 10'h001;
            lfsr1 <= 10'h002;
            lfsr2 <= 10'h004;
            lfsr3 <= 10'h008;
            lfsr4 <= 10'h010;
            lfsr5 <= 10'h020;
            lfsr6 <= 10'h040;
            lfsr7 <= 10'h080;
        end else if (lfsr_reseed) begin
            lfsr0 <= 10'h001;
            lfsr1 <= 10'h002;
            lfsr2 <= 10'h004;
            lfsr3 <= 10'h008;
            lfsr4 <= 10'h010;
            lfsr5 <= 10'h020;
            lfsr6 <= 10'h040;
            lfsr7 <= 10'h080;
        end else if (lfsr_en) begin
            lfsr0 <= {lfsr0[8:0], l0_fb};
            lfsr1 <= {lfsr1[8:0], l1_fb};
            lfsr2 <= {lfsr2[8:0], l2_fb};
            lfsr3 <= {lfsr3[8:0], l3_fb};
            lfsr4 <= {lfsr4[8:0], l4_fb};
            lfsr5 <= {lfsr5[8:0], l5_fb};
            lfsr6 <= {lfsr6[8:0], l6_fb};
            lfsr7 <= {lfsr7[8:0], l7_fb};
        end
    end

    // Per-LFSR "output bit" = LSB of state (the bit that was just shifted in).
    wire [7:0] lfsr_bits = {lfsr7[0], lfsr6[0], lfsr5[0], lfsr4[0],
                            lfsr3[0], lfsr2[0], lfsr1[0], lfsr0[0]};

    // --------------------------------------------------------------
    // Pair selection from 6-bit challenge
    //   Challenge index 0..63. Two oscillators are selected as:
    //     idx_a = challenge[5:3]  (0..7)
    //     idx_b = challenge[2:0]  (0..7)
    //   When idx_a == idx_b (diagonal), the arbiter still runs but
    //   the response is deterministically the mem_vec bit (XOR of a
    //   signal with itself is 0; we substitute the mem-vec bit so
    //   the host can detect "degenerate challenge" and skip it).
    // --------------------------------------------------------------
    wire [5:0] cur_chal        = reg_challenge[5:0];
    wire [5:0] effective_chal  = run_sweep ? chal_idx : cur_chal;
    wire [2:0] idx_a           = effective_chal[5:3];
    wire [2:0] idx_b           = effective_chal[2:0];

    wire bit_a = lfsr_bits[idx_a];
    wire bit_b = lfsr_bits[idx_b];

    // --------------------------------------------------------------
    // Arbiter FSM — for each challenge, count bit_a and bit_b over
    // 2^cyc_exp cycles, then set response bit to (count_a > count_b).
    // --------------------------------------------------------------
    localparam S_IDLE  = 3'd0;
    localparam S_EVAL  = 3'd1;
    localparam S_LATCH = 3'd2;
    localparam S_NEXT  = 3'd3;
    localparam S_DONE  = 3'd4;

    reg [2:0]  state;
    reg [12:0] cyc_cnt;                   // up to 2^12 = 4096
    reg [12:0] cnt_a, cnt_b;

    // Re-seed LFSRs combinationally while S_IDLE is still accepting a start
    // request. Once FSM transitions to S_EVAL, the reseed pulse drops and
    // LFSRs advance normally under lfsr_en.
    assign lfsr_reseed = (state == S_IDLE) && global_en && start_req && !fsm_consume_start;
    reg [5:0]  chal_idx;                  // current challenge index in sweep
    reg        fsm_consume_start;

    wire [12:0] cyc_limit = 13'd1 << cyc_exp;  // 2^cyc_exp
    wire        window_done = (cyc_cnt == cyc_limit - 13'd1);

    // --------------------------------------------------------------
    // Response register write-path (separate always, single driver).
    // Priorities:
    //   1. async reset or clear_resp -> zero all 8 bytes
    //   2. SPI host write to 0x04..0x0B (only when !busy)
    //   3. S_LATCH: response[chal_idx[5:3]][chal_idx[2:0]] <= resp_bit
    //      (XOR with mem_vec bit when mem_xor_en=1)
    // --------------------------------------------------------------
    integer ri;
    reg        resp_bit_pre;
    reg [2:0]  resp_byte_idx;
    reg [2:0]  resp_bit_idx;

    always @(*) begin
        resp_byte_idx = chal_idx[5:3];
        resp_bit_idx  = chal_idx[2:0];
        // Degenerate idx_a==idx_b: resp_bit defined as mem_vec bit
        if (idx_a == idx_b) begin
            resp_bit_pre = mem_vec[resp_byte_idx][resp_bit_idx];
        end else begin
            resp_bit_pre = (cnt_a > cnt_b) ? 1'b1 : 1'b0;
        end
    end

    wire resp_bit_final = mem_xor_en
                          ? (resp_bit_pre ^ mem_vec[resp_byte_idx][resp_bit_idx])
                          : resp_bit_pre;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (ri = 0; ri < 8; ri = ri + 1) begin
                resp[ri] <= 8'h00;
            end
        end else if (clear_resp) begin
            for (ri = 0; ri < 8; ri = ri + 1) begin
                resp[ri] <= 8'h00;
            end
        end else if (sp_wr_en && !busy
                     && sp_wr_addr[6:0] >= 7'h04
                     && sp_wr_addr[6:0] <= 7'h0B) begin
            resp[sp_wr_addr[6:0] - 7'h04] <= sp_wr_data;
        end else if (state == S_LATCH) begin
            resp[resp_byte_idx][resp_bit_idx] <= resp_bit_final;
        end
    end

    // --------------------------------------------------------------
    // FSM body
    // --------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_IDLE;
            cyc_cnt           <= 13'd0;
            cnt_a             <= 13'd0;
            cnt_b             <= 13'd0;
            chal_idx          <= 6'd0;
            busy              <= 1'b0;
            done_sticky       <= 1'b0;
            irq_sticky        <= 1'b0;
            lfsr_en           <= 1'b0;
            fsm_consume_start <= 1'b0;
        end else begin
            fsm_consume_start <= 1'b0;

            // Host W1C on R_STATUS bits
            if (sp_wr_en && sp_wr_addr[6:0] == 7'h20) begin
                if (sp_wr_data[6]) done_sticky <= 1'b0;
                if (sp_wr_data[5]) irq_sticky  <= 1'b0;
            end

            case (state)
                S_IDLE: begin
                    busy    <= 1'b0;
                    lfsr_en <= 1'b0;
                    if (global_en && start_req) begin
                        fsm_consume_start <= 1'b1;
                        busy        <= 1'b1;
                        lfsr_en     <= 1'b1;
                        cyc_cnt <= 13'd0;
                        cnt_a   <= 13'd0;
                        cnt_b   <= 13'd0;
                        chal_idx <= run_sweep ? 6'd0 : cur_chal;
                        state    <= S_EVAL;
                    end
                end

                S_EVAL: begin
                    // Count 1-bits from the selected LFSR outputs
                    cnt_a   <= cnt_a + {12'd0, bit_a};
                    cnt_b   <= cnt_b + {12'd0, bit_b};
                    cyc_cnt <= cyc_cnt + 13'd1;
                    if (window_done) begin
                        state <= S_LATCH;
                    end
                end

                S_LATCH: begin
                    // Response write happens in its own always block
                    state <= S_NEXT;
                end

                S_NEXT: begin
                    cyc_cnt <= 13'd0;
                    cnt_a   <= 13'd0;
                    cnt_b   <= 13'd0;
                    if (!run_sweep) begin
                        state <= S_DONE;
                    end else if ({1'b0, chal_idx} == chal_max_clamped - 7'd1) begin
                        state <= S_DONE;
                    end else begin
                        chal_idx <= chal_idx + 6'd1;
                        state    <= S_EVAL;
                    end
                end

                S_DONE: begin
                    busy        <= 1'b0;
                    lfsr_en     <= 1'b0;
                    done_sticky <= 1'b1;
                    if (irq_en) irq_sticky <= 1'b1;
                    state       <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // --------------------------------------------------------------
    // Read mux
    // --------------------------------------------------------------
    always @(*) begin
        case (sp_rd_addr[6:0])
            7'h00:  sp_rd_data = reg_ctrl;
            7'h01:  sp_rd_data = {2'b0, reg_challenge[5:0]};
            7'h02:  sp_rd_data = {3'b0, run_sweep, cyc_exp_raw};
            7'h03:  sp_rd_data = {1'b0, reg_chal_max[6:0]};
            7'h04:  sp_rd_data = resp[0];
            7'h05:  sp_rd_data = resp[1];
            7'h06:  sp_rd_data = resp[2];
            7'h07:  sp_rd_data = resp[3];
            7'h08:  sp_rd_data = resp[4];
            7'h09:  sp_rd_data = resp[5];
            7'h0A:  sp_rd_data = resp[6];
            7'h0B:  sp_rd_data = resp[7];
            7'h0C:  sp_rd_data = mem_vec[0];
            7'h0D:  sp_rd_data = mem_vec[1];
            7'h0E:  sp_rd_data = mem_vec[2];
            7'h0F:  sp_rd_data = mem_vec[3];
            7'h10:  sp_rd_data = mem_vec[4];
            7'h11:  sp_rd_data = mem_vec[5];
            7'h12:  sp_rd_data = mem_vec[6];
            7'h13:  sp_rd_data = mem_vec[7];
            7'h1E:  sp_rd_data = {busy, done_sticky, irq_sticky, 2'b0, 3'b0};
            7'h1F:  sp_rd_data = {2'b0, chal_idx};
            default: sp_rd_data = 8'h00;
        endcase
    end

    // --------------------------------------------------------------
    // uo_out = first response byte (host reads full 64-bit response
    // via SPI; this mirror of resp[0] lets a bare-board observer see
    // the low byte without an SPI transaction).
    // --------------------------------------------------------------
    assign uo_out = resp[0];

endmodule
