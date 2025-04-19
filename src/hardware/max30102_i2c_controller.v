`timescale 1ns/1ps
module max30102_i2c_controller #(
    parameter integer PRESCALE   = 16'd125,    // = Fclk/(4·FI2Cclk); e.g. 50 MHz→100 kHz ⇒ 50e6/(4·100e3)=125
    parameter         STOP_ON_IDLE = 1         // leave bus idle when done
)(
    input  wire        clk,
    input  wire        rst_n,    // active low reset

    // MAX30102 interrupt (active‑low)
    input  wire        irq_n,    

    // sample outputs
    output reg  [17:0] red_sample,
    output reg  [17:0] ir_sample,
    output reg         sample_valid,

    // I2C physical pins
    inout  wire        i2c_scl,
    inout  wire        i2c_sda
);

    // Internal command/data streams to i2c_master
    reg         cmd_start, cmd_read, cmd_write, cmd_write_multiple, cmd_stop, cmd_valid;
    wire        cmd_ready;
    reg  [6:0]  cmd_addr;

    reg  [7:0]  data_tdata;
    reg         data_tvalid, data_tlast;
    wire        data_tready;

    wire [7:0]  rx_tdata;
    wire        rx_tvalid, rx_tlast;
    reg         rx_tready;

    // Instantiate the I2C master
    i2c_master i2c_m (
        .clk                  (clk),
        .rst                  (!rst_n),
        .s_axis_cmd_address   (cmd_addr),
        .s_axis_cmd_start     (cmd_start),
        .s_axis_cmd_read      (cmd_read),
        .s_axis_cmd_write     (cmd_write),
        .s_axis_cmd_write_multiple(cmd_write_multiple),
        .s_axis_cmd_stop      (cmd_stop),
        .s_axis_cmd_valid     (cmd_valid),
        .s_axis_cmd_ready     (cmd_ready),
        .s_axis_data_tdata    (data_tdata),
        .s_axis_data_tvalid   (data_tvalid),
        .s_axis_data_tready   (data_tready),
        .s_axis_data_tlast    (data_tlast),
        .m_axis_data_tdata    (rx_tdata),
        .m_axis_data_tvalid   (rx_tvalid),
        .m_axis_data_tready   (rx_tready),
        .m_axis_data_tlast    (rx_tlast),
        .scl_i                (i2c_scl),
        .scl_o                (),                // we’ll use tristate
        .scl_t                (), 
        .sda_i                (i2c_sda),
        .sda_o                (), 
        .sda_t                (),
        .prescale             (PRESCALE),
        .stop_on_idle         (STOP_ON_IDLE)
    );

    //------------------------------------------------------------------------
    // State machine: INIT → IDLE → WAIT_IRQ → READ_FIFO → IDLE
    //------------------------------------------------------------------------
    localparam [2:0]
        S_INIT        = 3'd0,
        S_IDLE        = 3'd1,
        S_WAIT_IRQ    = 3'd2,
        S_READ_PTR    = 3'd3,
        S_READ_FIFO   = 3'd4,
        S_READ_PTR_UP = 3'd5;

    reg [2:0] state, next_state;
    reg [3:0] init_idx;       // which register we’re configuring
    reg [3:0] read_cnt;       // count bytes 0..5

    // Configuration list: (reg_addr, reg_data)
    // — see register map :contentReference[oaicite:0]{index=0}
    localparam CFG_LEN = 7;
    reg [7:0] cfg_addr [0:CFG_LEN-1];
    reg [7:0] cfg_data [0:CFG_LEN-1];
    initial begin
        // 0x09 = Mode: SHDN=0, RESET=0, MODE=0b011 (SpO2+HR) :contentReference[oaicite:1]{index=1}
        cfg_addr[0] = 8'h09; cfg_data[0] = 8'b0000_0011;
        // 0x0A = SPO2_CFG: ADC_RGE=0b11(16µA), SR=100sps, PW=411µs :contentReference[oaicite:2]{index=2}
        cfg_addr[1] = 8'h0A; cfg_data[1] = 8'b11_001_11;
        // 0x0C = LED1_PA (Red current) = 0x7F (~25mA) :contentReference[oaicite:3]{index=3}
        cfg_addr[2] = 8'h0C; cfg_data[2] = 8'h7F;
        // 0x0D = LED2_PA (IR current) = 0x7F :contentReference[oaicite:4]{index=4}
        cfg_addr[3] = 8'h0D; cfg_data[3] = 8'h7F;
        // 0x08 = FIFO_CFG: SMP_AVE=0(no avg), ROLLOVER=1, A_FULL=15 :contentReference[oaicite:5]{index=5}
        cfg_addr[4] = 8'h08; cfg_data[4] = 8'b0001_1111;
        // 0x02 = INT_EN1: A_FULL_EN=1, PPG_RDY_EN=1 :contentReference[oaicite:6]{index=6}
        cfg_addr[5] = 8'h02; cfg_data[5] = 8'b1100_0000;
        // 0x03 = INT_EN2: DIE_TEMP_RDY_EN=1 :contentReference[oaicite:7]{index=7}
        cfg_addr[6] = 8'h03; cfg_data[6] = 8'b0000_0001;
    end

    // Drive the I2C master with simple one‑shot commands
    reg        cmd_fire;
    always @(*) begin
        // default: nothing
        cmd_valid       = 1'b0;
        cmd_start       = 1'b0;
        cmd_read        = 1'b0;
        cmd_write       = 1'b0;
        cmd_write_multiple = 1'b0;
        cmd_stop        = 1'b0;
        cmd_addr        = 7'h00;
        data_tdata      = 8'h00;
        data_tvalid     = 1'b0;
        data_tlast      = 1'b0;

        if (cmd_fire && cmd_ready) begin
            cmd_valid   = 1'b1;
            cmd_addr    = cmd_addr;     // already set
            cmd_stop    = 1'b1;
            if (state == S_INIT) begin
                cmd_write = 1'b1;
                data_tdata  = cfg_data[init_idx];
                data_tvalid = 1'b1;
                data_tlast  = 1'b1;
            end else if (state == S_READ_PTR) begin
                // clear FIFO_RD_PTR = 0
                cmd_write = 1'b1;
                data_tdata  = 8'h00;
                data_tvalid = 1'b1;
                data_tlast  = 1'b1;
            end else if (state == S_READ_FIFO) begin
                cmd_read  = 1'b1;
            end
        end
    end

    // FSM for sequencing
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_INIT;
            init_idx      <= 0;
            sample_valid  <= 1'b0;
            red_sample    <= 18'd0;
            ir_sample     <= 18'd0;
            rx_tready     <= 1'b0;
            read_cnt      <= 4'd0;
        end else begin
            state <= next_state;
            // capture reads
            if (state == S_READ_FIFO && rx_tvalid) begin
                // bytes 5:0 come MSB first, left‑justified 18‑bit
                case (read_cnt)
                    4'd5: ir_sample[17:16] <= rx_tdata[7:6];
                    4'd4: ir_sample[15:8]  <= rx_tdata;
                    4'd3: ir_sample[7:0]   <= rx_tdata;
                    4'd2: red_sample[17:16]<= rx_tdata[7:6];
                    4'd1: red_sample[15:8] <= rx_tdata;
                    4'd0: red_sample[7:0]  <= rx_tdata;
                endcase
                read_cnt <= read_cnt - 1;
            end
            // flag valid at last byte
            if (state == S_READ_FIFO && rx_tvalid && read_cnt==4'd0)
                sample_valid <= 1'b1;
            else if (state == S_IDLE)
                sample_valid <= 1'b0;
        end
    end

    // Next‑state and cmd_fire logic
    integer i;
    always @(*) begin
        next_state = state;
        cmd_fire   = 1'b0;
        rx_tready  = 1'b0;

        case (state)
            // write out all config registers one by one
            S_INIT: begin
                if (init_idx < CFG_LEN) begin
                    // issue a write to cfg_addr[init_idx]
                    cmd_addr = cfg_addr[init_idx][6:0];
                    cmd_fire = 1'b1;
                    if (cmd_ready && cmd_valid)
                        next_state = S_INIT; // wait one cycle
                    else if (cmd_ready)
                        next_state = S_INIT + 1'b1; // go configure data
                end else begin
                    next_state = S_IDLE;
                end
            end

            S_IDLE: begin
                // move on to waiting for IRQ
                for (i=0; i<CFG_LEN; i=i+1) ; // no-op
                next_state = S_WAIT_IRQ;
            end

            S_WAIT_IRQ: begin
                // INT is active‑low
                if (!irq_n) begin
                    next_state = S_READ_PTR;
                end
            end

            S_READ_PTR: begin
                // clear FIFO read pointer ← 0x06/0x00
                cmd_addr = 7'h06;
                cmd_fire = 1'b1;
                if (cmd_ready && cmd_valid)
                    next_state = S_READ_FIFO;
            end

            S_READ_FIFO: begin
                // send read to FIFO_DATA (0x07)
                // then consume 6 bytes
                cmd_addr   = 7'h07;
                cmd_fire   = 1'b1;
                rx_tready  = 1'b1;
                if (rx_tvalid && read_cnt==4'd0)
                    next_state = S_IDLE;
            end
        endcase
    end

endmodule
