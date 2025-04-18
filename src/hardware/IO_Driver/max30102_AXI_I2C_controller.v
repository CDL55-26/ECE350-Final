`timescale 1ns / 1ps
module max30102_axi_controller #(
    parameter C_S_AXI_ADDR_WIDTH = 32, //standard addy and data widths for AXI
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter IIC_BASE_ADDR      = 32'h44A0_0000, //Base address for comms with core via CPU, directly instantiating, so set to zero
    parameter ADDR_WIDTH  = 12, //RAM address width
    parameter DATA_WIDTH  = 32, //RAM data width
    parameter NUM_SAMPLES = 1000 //Number of 3 byte samples to read (500 Red + 500 IR)
)(
    input  wire                           clk, //System clock
    input  wire                           rst, //System reset

    input  wire                           start, //start button from wrapper IO
    output reg                            is_busy, //Flag for "currently collecting ADC data"
    output reg                            data_ready, //All samples have been collected

    output reg  [ADDR_WIDTH-1:0]          ram_write_addr, //RAM addy for sample data
    output reg  [DATA_WIDTH-1:0]          ram_write_data, //ADC data to write to RAM
    output reg                            ram_write_enable, //RAM we

    output wire [15:0]                    debug_leds, //Array of LEDs for debugging

    output reg  [C_S_AXI_ADDR_WIDTH-1:0]  axi_awaddr, //axi register address to write to
    output reg                            axi_awvalid, //flag letting axi engine know write address is valid
    input  wire                           axi_awready, //flag from axi engine saying ready to recieve HS occurs when valid && ready

    output reg  [C_S_AXI_DATA_WIDTH-1:0]  axi_wdata, //actual word of data to write to the core
    output reg                            axi_wvalid, //flag letting axi engine know data ready
    input  wire                           axi_wready, //flag from engine saying ready to recieve

    input  wire  [1:0]                    axi_bresp, //2 bit message from slave -> 00 = write success, 01 = failed
    input  wire                           axi_bvalid, //set high when bresp is valid (write succeeded)
    output reg                            axi_bready, //flag sent to axi engine to acknowledge their write response (i see you rec/fail)

    output reg  [C_S_AXI_ADDR_WIDTH-1:0]  axi_araddr, //32 bit address to read from: 0x10C means read from RX FIFO
    output reg                            axi_arvalid, //master asserts when addy is ready to be read
    input  wire                           axi_arready, //slave asserts when its ready to recieve the addy

    input  wire  [C_S_AXI_DATA_WIDTH-1:0] axi_rdata, //read data from slave
    input  wire  [1:0]                    axi_rresp, //2 bit status code from slave, valid or fail
    input  wire                           axi_rvalid, //asserted by slave if send was valid
    output reg                            axi_rready //asserted by master to say im ready to recieve read-data
);

    //DEBUG
    reg state_marker;

    function integer clog2;
        input integer value;
        integer i;
        begin
            clog2 = 0;
            for (i = value-1; i > 0; i = i >> 1)
                clog2 = clog2 + 1;
        end
    endfunction

    localparam REG_CONTROL        = 32'h100, //register that initiates i2c connection and cntrls core behavior
               REG_STATUS         = 32'h104, //monitors iic core status, poll to know if bus is busy
               REG_TX_FIFO        = 32'h108, //Buffer to hold bytes to write
               REG_RX_FIFO        = 32'h10C; //Buffer that holds bytes read from slave

    localparam SENSOR_FIFO_WR_PTR = 8'h04, //Address of reg getting next write (usually just cleared 0x00)
               SENSOR_FIFO_RD_PTR = 8'h06, //addy of reg to read from next(usually just cleared 0x00)
               SENSOR_FIFO_DATA   = 8'h07, //addy of FIFO register to pull ADC samples from
               SENSOR_MODE_CONFIG = 8'h09, //register to configure pulseOx mode
               SENSOR_SPO2_CONFIG = 8'h0A, //SpO2 specific settings, LED pulse width 0x27 = 100 sps, 18-bit resolution
               SENSOR_LED1_PA     = 8'h0C, //LED1 pulse amplitude
               SENSOR_LED2_PA     = 8'h0D; //LED2 pulse amplitude

    localparam CONFIG_COUNT = 6; //number of configurations to do
    reg [7:0] config_reg_addr [0:CONFIG_COUNT-1];
    reg [7:0] config_reg_data [0:CONFIG_COUNT-1];

    initial begin //Pseudo-ROM block of MAX chip configurations 
        config_reg_addr[0] = SENSOR_MODE_CONFIG; config_reg_data[0] = 8'h03;
        config_reg_addr[1] = SENSOR_SPO2_CONFIG; config_reg_data[1] = 8'h27;
        config_reg_addr[2] = SENSOR_LED1_PA;     config_reg_data[2] = 8'h24;
        config_reg_addr[3] = SENSOR_LED2_PA;     config_reg_data[3] = 8'h24;
        config_reg_addr[4] = SENSOR_FIFO_WR_PTR; config_reg_data[4] = 8'h00;
        config_reg_addr[5] = SENSOR_FIFO_RD_PTR; config_reg_data[5] = 8'h00;
    end

    localparam BYTES_PER_SAMPLE = 3; //number of bytes per Red/IR sample

    localparam [4:0] STATE_IDLE        = 5'd0,
                 STATE_CFG_I2C_ADDR    = 5'd1,
                 STATE_CFG_I2C_DATA    = 5'd2,
                 STATE_CFG_SLV_ADDR    = 5'd3,
                 STATE_CFG_NEW_CYCLE   = 5'd4,
                 STATE_CFG_SLV_DATA    = 5'd5,
                 STATE_CFG_REG_ADDR    = 5'd6,
                 STATE_CFG_REG_DATA    = 5'd7,
                 STATE_CFG_CTRL_ADDR   = 5'd8,
                 STATE_CFG_CTRL_DATA   = 5'd9,
                 STATE_CFG_WAIT        = 5'd10,
                 STATE_POLL_READY      = 5'd11,
                 STATE_POLL_DATA       = 5'd12,
                 STATE_START_READ      = 5'd13,
                 STATE_START_DATA      = 5'd14,
                 STATE_READ_FIFO       = 5'd15,
                 STATE_WAIT_BYTE       = 5'd16,
                 STATE_STORE_RAM       = 5'd17,
                 STATE_DONE            = 5'd18;


    reg [3:0] state, next_state; //state reg

    reg [2:0] config_index, config_index_next; //index for config ROM block
    reg [1:0] sample_byte_idx, sample_byte_idx_next; // Added _next for consistency
    reg [clog2(NUM_SAMPLES)-1:0] sample_count; //counter for samples, LOG 2 of # of samples
    reg [23:0] sample_shift; //shift register for samples -> 3 Bytes

    reg        axi_write_addr_request, axi_write_data_request, axi_read_addr_request;
    reg [31:0] axi_write_addr_value, axi_read_addr_value, axi_write_data_value;

    // -------------------------------------------------------------------------
    // Sequential logic remains unchanged
    // -------------------------------------------------------------------------

    // Combinational: reorganized FSM to use explicit request and wait states
    always @(*) begin
        axi_write_addr_request = 0;
        axi_write_data_request = 0;
        axi_read_addr_request  = 0;

        next_state = state;
        config_index_next = config_index;
        sample_byte_idx_next = sample_byte_idx;

        is_busy = (state != STATE_IDLE && state != STATE_DONE);

        case (state)
            STATE_IDLE: begin
                    is_busy = 1'b0;
                    if (start)
                        next_state = STATE_CFG_I2C_ADDR;
            end

            STATE_CFG_I2C_ADDR: begin
                    axi_write_addr_request = 1'b1;
                    axi_write_addr_value   = IIC_BASE_ADDR + REG_TX_FIFO;

                    next_state = STATE_CFG_I2C_DATA;
            end


            STATE_CFG_I2C_DATA: begin
                if (axi_awready) begin
                    axi_write_data_request = 1'b1;
                    axi_write_data_value   = {24'h0, 8'hAE};

                    next_state = STATE_CFG_SLV_ADDR;
                end
            end

            //STATE TO COME BACK TO AFTER 1 ROUND OF REGISTER WRITE
            STATE_CFG_NEW_CYCLE: begin
                axi_write_addr_request = 1'b1;
                axi_write_addr_value   = IIC_BASE_ADDR + REG_TX_FIFO;

                next_state = STATE_CFG_SLV_DATA;
            end

            STATE_CFG_SLV_ADDR: begin
                if (axi_wready) begin
                    axi_write_addr_request = 1'b1;
                    axi_write_addr_value   = IIC_BASE_ADDR + REG_TX_FIFO;
                    next_state = STATE_CFG_SLV_DATA;
                end
            end

            STATE_CFG_SLV_DATA: begin
                if (axi_awready) begin
                    axi_write_data_request = 1'b1;
                    axi_write_data_value   = {24'h0, config_reg_addr[config_index]};

                    next_state = STATE_CFG_REG_ADDR;
                end
            end

            STATE_CFG_REG_ADDR: begin
                if (axi_wready) begin
                    axi_write_addr_request = 1'b1;
                    axi_write_addr_value   = IIC_BASE_ADDR + REG_TX_FIFO;

                    next_state = STATE_CFG_REG_DATA;
                end
            end

            STATE_CFG_REG_DATA: begin
                if (axi_awready) begin
                    axi_write_data_request = 1'b1;
                    axi_write_data_value   = {24'h0, config_reg_data[config_index]};

                    next_state = STATE_CFG_CTRL_ADDR;
                end
            end

            STATE_CFG_CTRL_ADDR: begin
                if (axi_wready) begin
                    axi_write_addr_request = 1'b1;
                    axi_write_addr_value   = IIC_BASE_ADDR + REG_CONTROL;

                    next_state = STATE_CFG_CTRL_DATA;
                end
            end

            STATE_CFG_CTRL_DATA: begin
                if (axi_awready) begin
                    axi_write_data_request = 1'b1;
                    axi_write_data_value   = 32'h0000_00C2; // enable, start, no reset

                    next_state = STATE_CFG_WAIT;
                end
            end

            STATE_CFG_WAIT: begin
                if (axi_wready) begin

                    axi_read_addr_request = 1;
                    axi_read_addr_value   = IIC_BASE_ADDR + REG_STATUS;
                    
                    if (axi_rvalid && (axi_rdata[4]==0)) begin  // BA bit clear?
                    
                        if (config_index == CONFIG_COUNT-1)
                            next_state = STATE_POLL_READY;
                        else begin
                            config_index_next = config_index + 1; // FIXED: Ensure index increments
                            next_state = STATE_CFG_NEW_CYCLE;
                        end
                    end
                end
            end

            // Poll ready request/wait
            STATE_POLL_READY: begin
                axi_read_addr_request = 1'b1;
                axi_read_addr_value = IIC_BASE_ADDR + REG_STATUS;
                next_state = STATE_POLL_DATA;
            end

            STATE_POLL_DATA: begin
                if (axi_rvalid && axi_rdata[4] == 0) begin  // Wait for bus to be IDLE
                    axi_write_addr_request = 1'b1;
                    axi_write_addr_value = IIC_BASE_ADDR + REG_TX_FIFO;
                    next_state = STATE_START_READ;
                end
            end

            STATE_START_READ: begin
                if (axi_awready) begin
                    axi_write_data_request = 1'b1;
                    axi_write_data_value = {24'h0, 8'hAF};  // Slave address with read bit
                    next_state = STATE_START_DATA;
                    sample_byte_idx_next = 0;
                end
            end

            STATE_START_DATA: begin
                if (axi_wready) begin
                    axi_write_addr_request = 1'b1;
                    axi_write_addr_value = IIC_BASE_ADDR + REG_CONTROL;
                    next_state = STATE_READ_FIFO;
                end
            end

            STATE_READ_FIFO: begin
                axi_read_addr_request = 1'b1; 
                axi_read_addr_value = IIC_BASE_ADDR + REG_RX_FIFO; //specify read from AXI core's read buffer -> should have ADC values

                if (axi_rvalid)
                    next_state = STATE_WAIT_BYTE;
            end
            
            

            STATE_WAIT_BYTE: begin //wait for AXI IIC core to indicate a read byte is available
                if (sample_byte_idx == BYTES_PER_SAMPLE-1) //if recieved 3 bytes, move to store_ram
                    next_state = STATE_STORE_RAM;
                else begin
                    sample_byte_idx_next = sample_byte_idx + 1'b1; // FIXED: Use _next version
                    next_state = STATE_READ_FIFO; //go back and request another byte from RX buffer
                end
            end

            STATE_STORE_RAM: begin
                if (sample_count == NUM_SAMPLES-1) //If reached total sample count, go to Done
                    next_state = STATE_DONE;
                else begin
                    sample_byte_idx_next = 0; // FIXED: Use _next version
                    next_state = STATE_READ_FIFO;
                end
            end

            

            STATE_DONE: begin
                is_busy = 1'b0;
                data_ready = 1'b1;
                if (!start)
                    next_state = STATE_IDLE;
            end

            default: next_state = STATE_IDLE;
        endcase
    end

    reg [15:0] state_onehot;
    always @(*) begin
        state_onehot = 16'd0;
        state_onehot[state] = 1'b1;
    end

    assign debug_leds[15]   = state_marker;
    assign debug_leds[14]   = hit_cfg_data;
    assign debug_leds[13]   = hit_reg_control;
    assign debug_leds[12:8] = 5'd0;
    assign debug_leds[7:3]  = config_index;
    assign debug_leds[4:0]  = state;
endmodule
