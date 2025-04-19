`timescale 1ns/1ps
module max30102_i2c_controller #(
    parameter integer PRESCALE       = 16'd125,    // = Fclk/(4·FI2Cclk); e.g. 50 MHz→100 kHz ⇒ 50e6/(4·100e3)=125
    parameter         STOP_ON_IDLE   = 1           // leave bus idle when done
)(
    input  wire        clk,
    input  wire        rst_n,        // active low reset

    // MAX30102 interrupt (active‑low)
    input  wire        int_n,        

    // sample outputs
    output reg  [17:0] sample_red_out,
    output reg  [17:0] sample_ir_out,
    output reg         sample_valid_out,

    // I2C physical pins
    inout  wire        i2c_scl,
    inout  wire        i2c_sda
);

    // Internal command/data streams to i2c_master
    reg         i2c_cmd_start, i2c_cmd_read, i2c_cmd_write, i2c_cmd_write_multiple, i2c_cmd_stop, i2c_cmd_valid;
    wire        i2c_cmd_ready;
    reg  [6:0]  i2c_cmd_address;

    reg  [7:0]  tx_data_byte;
    reg         tx_data_valid, tx_data_last;
    wire        tx_data_ready;

    wire [7:0]  rx_data_byte;
    wire        rx_data_valid, rx_data_last;
    reg         rx_data_ready;

    // Instantiate the I2C master
    i2c_master i2c_m (
        .clk                  (clk),
        .rst                  (!rst_n),
        .s_axis_cmd_address   (i2c_cmd_address),
        .s_axis_cmd_start     (i2c_cmd_start),
        .s_axis_cmd_read      (i2c_cmd_read),
        .s_axis_cmd_write     (i2c_cmd_write),
        .s_axis_cmd_write_multiple(i2c_cmd_write_multiple),
        .s_axis_cmd_stop      (i2c_cmd_stop),
        .s_axis_cmd_valid     (i2c_cmd_valid),
        .s_axis_cmd_ready     (i2c_cmd_ready),
        .s_axis_data_tdata    (tx_data_byte),
        .s_axis_data_tvalid   (tx_data_valid),
        .s_axis_data_tready   (tx_data_ready),
        .s_axis_data_tlast    (tx_data_last),
        .m_axis_data_tdata    (rx_data_byte),
        .m_axis_data_tvalid   (rx_data_valid),
        .m_axis_data_tready   (rx_data_ready),
        .m_axis_data_tlast    (rx_data_last),
        .scl_i                (i2c_scl),
        .scl_o                (),                // we’ll use tristate
        .scl_t                (), 
        .sda_i                (i2c_sda),
        .sda_o                (), 
        .sda_t                (),
        .prescale             (PRESCALE),
        .stop_on_idle         (STOP_ON_IDLE)
    );

    localparam [2:0]
        STATE_INIT_CONFIG     = 3'd0,
        STATE_IDLE            = 3'd1,
        STATE_WAIT_FOR_INT    = 3'd2,
        STATE_CLEAR_READ_PTR  = 3'd3,
        STATE_READ_FIFO_BYTES = 3'd4,
        STATE_UPDATE_READ_PTR = 3'd5;

    reg [2:0] state_reg, next_state_reg;
    reg [3:0] init_config_index;
    reg [3:0] fifo_read_byte_count;

    localparam CONFIG_TABLE_SIZE = 7;
    reg [7:0] config_register_addr [0:CONFIG_TABLE_SIZE-1];
    reg [7:0] config_register_data [0:CONFIG_TABLE_SIZE-1];
    initial begin
        config_register_addr[0] = 8'h09; config_register_data[0] = 8'b0000_0011;
        config_register_addr[1] = 8'h0A; config_register_data[1] = 8'b11_001_11;
        config_register_addr[2] = 8'h0C; config_register_data[2] = 8'h7F;
        config_register_addr[3] = 8'h0D; config_register_data[3] = 8'h7F;
        config_register_addr[4] = 8'h08; config_register_data[4] = 8'b0001_1111;
        config_register_addr[5] = 8'h02; config_register_data[5] = 8'b1100_0000;
        config_register_addr[6] = 8'h03; config_register_data[6] = 8'b0000_0001;
    end

    reg i2c_cmd_issue;
    always @(*) begin
        i2c_cmd_valid       = 1'b0;
        i2c_cmd_start       = 1'b0;
        i2c_cmd_read        = 1'b0;
        i2c_cmd_write       = 1'b0;
        i2c_cmd_write_multiple = 1'b0;
        i2c_cmd_stop        = 1'b0;
        i2c_cmd_address     = 7'h00;
        tx_data_byte        = 8'h00;
        tx_data_valid       = 1'b0;
        tx_data_last        = 1'b0;

        if (i2c_cmd_issue && i2c_cmd_ready) begin
            i2c_cmd_valid   = 1'b1;
            i2c_cmd_address = i2c_cmd_address;
            i2c_cmd_stop    = 1'b1;
            if (state_reg == STATE_INIT_CONFIG) begin
                i2c_cmd_write = 1'b1;
                tx_data_byte  = config_register_data[init_config_index];
                tx_data_valid = 1'b1;
                tx_data_last  = 1'b1;
            end else if (state_reg == STATE_CLEAR_READ_PTR) begin
                i2c_cmd_write = 1'b1;
                tx_data_byte  = 8'h00;
                tx_data_valid = 1'b1;
                tx_data_last  = 1'b1;
            end else if (state_reg == STATE_READ_FIFO_BYTES) begin
                i2c_cmd_read  = 1'b1;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state_reg         <= STATE_INIT_CONFIG;
            init_config_index <= 0;
            sample_valid_out  <= 1'b0;
            sample_red_out    <= 18'd0;
            sample_ir_out     <= 18'd0;
            rx_data_ready     <= 1'b0;
            fifo_read_byte_count <= 4'd0;
        end else begin
            state_reg <= next_state_reg;
            if (state_reg == STATE_READ_FIFO_BYTES && rx_data_valid) begin
                case (fifo_read_byte_count)
                    4'd5: sample_ir_out[17:16] <= rx_data_byte[7:6];
                    4'd4: sample_ir_out[15:8]  <= rx_data_byte;
                    4'd3: sample_ir_out[7:0]   <= rx_data_byte;
                    4'd2: sample_red_out[17:16]<= rx_data_byte[7:6];
                    4'd1: sample_red_out[15:8] <= rx_data_byte;
                    4'd0: sample_red_out[7:0]  <= rx_data_byte;
                endcase
                fifo_read_byte_count <= fifo_read_byte_count - 1;
            end
            if (state_reg == STATE_READ_FIFO_BYTES && rx_data_valid && fifo_read_byte_count==4'd0)
                sample_valid_out <= 1'b1;
            else if (state_reg == STATE_IDLE)
                sample_valid_out <= 1'b0;
        end
    end

    integer i;
    always @(*) begin
        next_state_reg = state_reg;
        i2c_cmd_issue  = 1'b0;
        rx_data_ready  = 1'b0;

        case (state_reg)
            STATE_INIT_CONFIG: begin
                if (init_config_index < CONFIG_TABLE_SIZE) begin
                    i2c_cmd_address = config_register_addr[init_config_index][6:0];
                    i2c_cmd_issue   = 1'b1;
                    if (i2c_cmd_ready && i2c_cmd_valid)
                        next_state_reg = STATE_INIT_CONFIG;
                    else if (i2c_cmd_ready)
                        next_state_reg = STATE_INIT_CONFIG + 1'b1;
                end else begin
                    next_state_reg = STATE_IDLE;
                end
            end
            STATE_IDLE: begin
                for (i=0; i<CONFIG_TABLE_SIZE; i=i+1) ;
                next_state_reg = STATE_WAIT_FOR_INT;
            end
            STATE_WAIT_FOR_INT: begin
                if (!int_n) begin
                    next_state_reg = STATE_CLEAR_READ_PTR;
                end
            end
            STATE_CLEAR_READ_PTR: begin
                i2c_cmd_address = 7'h06;
                i2c_cmd_issue   = 1'b1;
                if (i2c_cmd_ready && i2c_cmd_valid)
                    next_state_reg = STATE_READ_FIFO_BYTES;
            end
            STATE_READ_FIFO_BYTES: begin
                i2c_cmd_address = 7'h07;
                i2c_cmd_issue   = 1'b1;
                rx_data_ready   = 1'b1;
                if (rx_data_valid && fifo_read_byte_count==4'd0)
                    next_state_reg = STATE_IDLE;
            end
        endcase
    end

endmodule
