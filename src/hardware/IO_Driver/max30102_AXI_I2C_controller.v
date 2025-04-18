`timescale 1ns / 1ps
module max30102_axi_i2c_controller #(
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
               SENSOR_SPO2_CONFIG = 8'h0A, //SpO2 specific settings, LED pulse width 0x27 = 100 sps, 18-bit resolution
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

    localparam [3:0] STATE_IDLE        = 4'd0,
                     STATE_CFG_SLV     = 4'd1,
                     STATE_CFG_REG     = 4'd2,
                     STATE_CFG_DATA    = 4'd3,
                     STATE_CFG_CR      = 4'd4,
                     STATE_POLL_READY  = 4'd5,
                     STATE_READ_FIFO   = 4'd6,
                     STATE_WAIT_BYTE   = 4'd7,
                     STATE_STORE_RAM   = 4'd8,
                     STATE_DONE        = 4'd9;

    reg [3:0] state, next_state; //state reg

    reg [2:0] config_index; //index for config ROM block
    reg [1:0] sample_byte_idx;
    reg [clog2(NUM_SAMPLES)-1:0] sample_count; //counter for samples, LOG 2 of # of samples
    reg [23:0] sample_shift; //shift register for samples -> 3 Bytes

    reg        axi_write_addr_request, axi_write_data_request, axi_read_addr_request;
    reg [31:0] axi_write_addr_value, axi_read_addr_value, axi_write_data_value;

    always @(posedge clk or posedge rst) begin
        if (rst) begin //on reset, clear all outgoing/incoming control/data signals
            axi_awvalid <= 1'b0; axi_wvalid <= 1'b0; axi_arvalid <= 1'b0;
            axi_awaddr  <= 0;    axi_wdata  <= 0;    axi_araddr  <= 0;
        end 
        
        else begin
            if (!axi_awvalid || axi_awready) //update if addy valid not asserted or address handshake asserted
                axi_awvalid <= axi_write_addr_request;

            if (axi_write_addr_request) //if write address request asserted, latch addy into awaddr
                axi_awaddr <= axi_write_addr_value;
           
            if (!axi_wvalid || axi_wready)  //update if write valid not asserted or write handshake asserted
                axi_wvalid <= axi_write_data_request;
            
            if (axi_write_data_request)   //if write data request, latch write data into wdata
                axi_wdata  <= axi_write_data_value;
            
            if (!axi_arvalid || axi_arready) //update if read valid not asserted or read handshake asserted
                axi_arvalid <= axi_read_addr_request;
            
            if (axi_read_addr_request) //if read data request, latch read address into araddr
                axi_araddr <= axi_read_addr_value;
        end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin //reset signals on reset button
            axi_bready <= 1'b0; axi_rready <= 1'b0;
        end 
        else begin
            axi_bready <= 1'b1; //if not reset, always ready to ack slave write
            axi_rready <= (state == STATE_WAIT_BYTE); //only ready to accept read data if in wait_byte state
        end
    end

    always @(posedge clk or posedge rst) begin //Sequential state machine
        if (rst) begin
            state <= STATE_IDLE; //go to idle on reset
            is_busy <= 1'b0; data_ready <= 1'b0; //reset busy and data_ready flags
            
            ram_write_enable <= 1'b0; ram_write_addr <= 0; ram_write_data <= 0; //set RAM address, data, enable all to 0
            
            config_index <= 0; sample_byte_idx <= 0; //Reset ROM and byte index
            
            sample_count <= 0;  //reset sample count and shift register
            sample_shift <= 0;
        end 
        
        else begin
            state <= next_state;
            ram_write_enable <= 1'b0; data_ready <= 1'b0;
            
            if (state == STATE_WAIT_BYTE && axi_rvalid) //if in wait_byte state and read is valid, latch byte into shift reg
                sample_shift <= {sample_shift[15:0], axi_rdata[7:0]};
            
            if (state == STATE_STORE_RAM) begin //if state is store_ram
                ram_write_enable <= 1'b1; //enable RAM we
                ram_write_addr   <= sample_count; //set addy to sample counter **** NEED TO ADJUST. NEED TO SPLIT THE POINTERS (R/IR)
                ram_write_data   <= {8'd0, sample_shift}; //data is shift reg padded with a byte of 0
                sample_count     <= sample_count + 1'b1; //increase the sample count
            end
        end
    end

    always @(*) begin
        //r/w/ra requests all default to zero
        axi_write_addr_request = 1'b0; axi_write_data_request = 1'b0; axi_read_addr_request = 1'b0;
        axi_write_addr_value = 0; axi_read_addr_value = 0; axi_write_data_value = 0;

        next_state = state;

        is_busy = (state != STATE_IDLE && state != STATE_DONE) ? 1'b1 : 1'b0; //if not in Idle or Done, set busy flag high

        case (state)

        STATE_IDLE: begin
            is_busy = 1'b0; //explicitly set is_busy to zero
            if (start) begin //if start flag
                axi_write_addr_request  = 1'b1; //set write addy request high
                axi_write_addr_value = IIC_BASE_ADDR + REG_TX_FIFO; //Specify write to write_buffer 

                axi_write_data_request   = 1'b1; //set write data flag high, 
                axi_write_data_value  = {24'h0, 8'hAE}; //actual byte to write, padded with zeros

                next_state = STATE_CFG_SLV; //move to Configure Slave state
            end
        end

        STATE_CFG_SLV: if (axi_wready) begin //wait for axi to be ready for new data
            axi_write_addr_request = 1'b1; //set write addy request high
            axi_write_addr_value = IIC_BASE_ADDR + REG_TX_FIFO; //specify write to write_buffer

            axi_write_data_request  = 1'b1; //set write data flag high
            axi_write_data_value = {24'h0, config_reg_addr[config_index]};// write config register address from ROM 

            next_state = STATE_CFG_REG;
        end

        STATE_CFG_REG: if (axi_wready) begin //wait for axi to be ready for new data
            axi_write_addr_request = 1'b1; 
            axi_write_addr_value = IIC_BASE_ADDR + REG_TX_FIFO;
            
            axi_write_data_request  = 1'b1; 
            axi_write_data_value = {24'h0, config_reg_data[config_index]}; //write config data from ROM

            next_state = STATE_CFG_DATA;
        end

        //Transmit 3 bytes stored in TX (1.Slave address, 2.Register Address, 3.Register val)
        STATE_CFG_DATA: if (axi_wready) begin //wait for axi to be ready for new data
            axi_write_addr_request = 1'b1; 
            axi_write_addr_value = IIC_BASE_ADDR + REG_CONTROL; //write to control register, prepping to transmit 3 bytes queued
            
            axi_write_data_request  = 1'b1; 
            axi_write_data_value = 32'h0000_00C2; //bit7->enable IIC core, bit6->generate start, bit2 = 0-> dont reset TX
            
            if (config_index == CONFIG_COUNT-1)//If configured all ROM entries, go to poll_ready
                next_state = STATE_POLL_READY;
            else begin
                next_state = STATE_CFG_SLV; //else start another config and iterate counter 
                config_index = config_index + 1'b1;
            end
        end

        STATE_POLL_READY: begin
            axi_read_addr_request = 1'b1; //read addy request
            axi_read_addr_value = IIC_BASE_ADDR + REG_STATUS; //want to read status reg

            if (axi_rvalid && axi_rdata[4]) begin //if slave read was valid and bus not busy
                axi_write_addr_request = 1'b1; 
                axi_write_addr_value = IIC_BASE_ADDR + REG_TX_FIFO;

                axi_write_data_request  = 1'b1; 
                axi_write_data_value = {24'h0, 8'hAF}; //repeated start with read bit set 

                next_state = STATE_READ_FIFO;
                sample_byte_idx = 0; //hard set sample byte index to zero 
            end
        end

        STATE_READ_FIFO: begin
            axi_read_addr_request = 1'b1; 
            axi_read_addr_value = IIC_BASE_ADDR + REG_RX_FIFO; //specify read from AXI core's read buffer -> should have ADC values

            next_state = STATE_WAIT_BYTE;
        end

        STATE_WAIT_BYTE: if (axi_rvalid) begin //wait for AXI IIC core to indicate a read byte is available
            if (sample_byte_idx == BYTES_PER_SAMPLE-1) //if recieved 3 bytes, move to store_ram
                next_state = STATE_STORE_RAM;
            else 
            begin
                sample_byte_idx = sample_byte_idx + 1'b1; //increase sample index counter
                next_state = STATE_READ_FIFO; //go back and request another byte from RX buffer
            end
        end

        STATE_STORE_RAM: begin
            if (sample_count == NUM_SAMPLES-1) //If reached total sample count, go to Done
                next_state = STATE_DONE;
            else 
            begin
                sample_byte_idx = 0; //hard reset byte index counter
                next_state = STATE_READ_FIFO;
            end
        end

        STATE_DONE: begin
            is_busy = 1'b0;
            data_ready = 1'b1;
            if (!start) next_state = STATE_IDLE;
        end

        default: next_state = STATE_IDLE;

        endcase
    end

    assign debug_leds = {11'd0, state}; //Leds correspond to current state

endmodule