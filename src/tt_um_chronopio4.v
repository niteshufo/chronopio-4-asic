`default_nettype none

// ============================================================================
// ChronoPIO-4: 4-Core Cycle-Deterministic Programmable Protocol Emulator ASIC
// Target: IHP 130nm CMOS5L (Tiny Tapeout 8x4) @ 60 MHz
// Features:
//   - 4 Independent Micro-Sequencer Engines (UART, SPI, I2C, CAN/Custom)
//   - 16-bit Cycle-Accurate ISA with inline delay counter (0-31 cycles)
//   - Serial Instruction Loader via ui_in[2:0] (PROG_LOAD, PROG_DATA, PROG_CLK)
//   - Hardware Edge Detector + Shared CRC-8 Assist Engine
// ============================================================================
module tt_um_chronopio4 (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // 60 MHz system clock
    input  wire       rst_n     // active-low reset
);

    // ------------------------------------------------------------------------
    // 1. Host Serial Instruction Loader (SPI-like shift loader into 4x16 IMEM)
    //    ui_in[0] = PROG_CLK, ui_in[1] = PROG_DATA, ui_in[2] = PROG_LOAD
    //    ui_in[3] = CORE_EN (1 = Run engines, 0 = Pause/Program)
    //    ui_in[7:4] = General-purpose protocol input pins (RX, MISO, etc.)
    // ------------------------------------------------------------------------
    wire prog_clk  = ui_in[0];
    wire prog_data = ui_in[1];
    wire prog_load = ui_in[2];
    wire core_en   = ui_in[3];

    reg [2:0] prog_clk_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            prog_clk_sync <= 3'b000;
        else
            prog_clk_sync <= {prog_clk_sync[1:0], prog_clk};
    end
    wire prog_clk_rise = (prog_clk_sync[2:1] == 2'b01);

    // 22-bit shift packet: [21:20] core_id (0..3), [19:16] addr (0..15), [15:0] instr
    reg [21:0] prog_shift;
    reg [15:0] imem [0:3][0:15];

    integer c_idx, a_idx;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prog_shift <= 22'd0;
            for (c_idx = 0; c_idx < 4; c_idx = c_idx + 1)
                for (a_idx = 0; a_idx < 16; a_idx = a_idx + 1)
                    imem[c_idx][a_idx] <= 16'h0000; // NOP
        end else if (prog_load && prog_clk_rise) begin
            prog_shift <= {prog_shift[20:0], prog_data};
        end else if (!prog_load && prog_clk_rise) begin
            // Commit shifted instruction on first rising edge after prog_load drops
            imem[prog_shift[21:20]][prog_shift[19:16]] <= prog_shift[15:0];
        end
    end

    // ------------------------------------------------------------------------
    // 2. Shared Hardware CRC-8 Engine (Polynomial 0x07 for SMBus/CAN/Framing)
    //    Updated whenever Core 0 executes opcode 4'h7 (CRC_STEP)
    // ------------------------------------------------------------------------
    reg [7:0] crc_reg;

    // ------------------------------------------------------------------------
    // 3. Four Independent Cycle-Deterministic Protocol Sequencer Cores
    //    ISA Format (16-bit):
    //      [15:12] Opcode:
    //        0: NOP   - Idle for delay cycles
    //        1: SET   - Drive core output pin = imm[0], OE = imm[1]
    //        2: WAIT  - Stall until selected input pin == imm[0] (edge/level sync)
    //        3: JMP   - Unconditional jump to addr = imm[3:0]
    //        4: JPIN  - Jump to imm[3:0] if selected input pin == imm[4]
    //        5: LOAD  - Load 8-bit shift register (OSR) with imm[7:0]
    //        6: SHFTO - Shift out 1 bit of OSR (LSB first) onto core output pin
    //        7: SHFTI - Sample 1 bit from selected input pin into ISR & CRC-8
    //        8: OUTB  - Output low nibble of ISR onto uo_out[3:0] (Core 0)
    //        9: IRQ   - Pulse uo_out[7] interrupt flag for host synchronization
    //      [11:8]  Delay cycles (0..15 extra clock cycles after execution)
    //      [7:0]   Immediate / Pin select / Jump target
    // ------------------------------------------------------------------------
    reg [3:0] pc        [0:3];
    reg [3:0] delay_cnt [0:3];
    reg [7:0] osr       [0:3];
    reg [7:0] isr       [0:3];
    reg [3:0] core_out;
    reg [3:0] core_oe;
    reg [3:0] core_irq;
    reg [3:0] out_nibble;

    wire [7:0] combined_in = {uio_in[3:0], ui_in[7:4]};

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 4; i = i + 1) begin
                pc[i]        <= 4'd0;
                delay_cnt[i] <= 4'd0;
                osr[i]       <= 8'd0;
                isr[i]       <= 8'd0;
            end
            core_out   <= 4'b1111; // Default idle-high (UART/I2C safe)
            core_oe    <= 4'b0000;
            core_irq   <= 4'b0000;
            out_nibble <= 4'd0;
            crc_reg    <= 8'h00;
        end else if (ena && core_en && !prog_load) begin
            core_irq <= 4'b0000;
            for (i = 0; i < 4; i = i + 1) begin
                if (delay_cnt[i] != 4'd0) begin
                    delay_cnt[i] <= delay_cnt[i] - 4'd1;
                end else begin
                    // Fetch current instruction
                    reg [15:0] inst;
                    reg [3:0]  op;
                    reg [3:0]  dly;
                    reg [7:0]  imm;
                    reg        sel_in;

                    inst   = imem[i][pc[i]];
                    op     = inst[15:12];
                    dly    = inst[11:8];
                    imm    = inst[7:0];
                    sel_in = combined_in[imm[7:5]];

                    case (op)
                        4'h0: begin // NOP
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h1: begin // SET pin & OE
                            core_out[i]  <= imm[0];
                            core_oe[i]   <= imm[1];
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h2: begin // WAIT for pin state
                            if (sel_in == imm[0]) begin
                                pc[i]        <= pc[i] + 4'd1;
                                delay_cnt[i] <= dly;
                            end
                        end
                        4'h3: begin // JMP
                            pc[i]        <= imm[3:0];
                            delay_cnt[i] <= dly;
                        end
                        4'h4: begin // JPIN (Conditional branch on pin)
                            if (sel_in == imm[4])
                                pc[i] <= imm[3:0];
                            else
                                pc[i] <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h5: begin // LOAD OSR
                            osr[i]       <= imm;
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h6: begin // SHFTO (Shift out LSB)
                            core_out[i]  <= osr[i][0];
                            core_oe[i]   <= 1'b1;
                            osr[i]       <= {1'b0, osr[i][7:1]};
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h7: begin // SHFTI (Shift in LSB + update CRC-8)
                            isr[i]       <= {sel_in, isr[i][7:1]};
                            if (i == 0)
                                crc_reg <= {crc_reg[6:0], 1'b0} ^ ((crc_reg[7] ^ sel_in) ? 8'h07 : 8'h00);
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h8: begin // OUTB (Expose received byte/CRC nibble)
                            if (i == 0)
                                out_nibble <= imm[0] ? crc_reg[3:0] : isr[0][3:0];
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        4'h9: begin // IRQ pulse
                            core_irq[i]  <= 1'b1;
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                        default: begin
                            pc[i]        <= pc[i] + 4'd1;
                            delay_cnt[i] <= dly;
                        end
                    endcase
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 4. Pin Assignments (Open-drain capable bidirectional pins on uio[3:0])
    // ------------------------------------------------------------------------
    assign uo_out  = {|core_irq, core_out[2:0], out_nibble};
    assign uio_out = {4'b0000, core_out};
    assign uio_oe  = {4'b0000, core_oe};

    // Unused inputs tie-off to prevent lint warnings
    wire _unused = &{uio_in[7:4], 1'b0};

endmodule
