module i2c_controller #(
    parameter integer PRESCALE       = 16'd125,    // = Fclk/(4·FI2Cclk); e.g. 50 MHz→100 kHz ⇒ 50e6/(4·100e3)=125
    parameter         STOP_ON_IDLE   = 1   
)(
    input              start;
    input  wire        clk,
    input  wire        rst,  

    output reg  [23:0] sample_red_out,
    output reg  [23:0] sample_ir_out,

    inout  wire        i2c_scl,
    inout  wire        i2c_sda
);

    i2c_master i2c_m (
        .clk                  (clk),    // O: system clock
        .rst                  (rst),    // O: synchronous reset

        .s_axis_cmd_address   (),       // O: 7-bit I2C slave address
        .s_axis_cmd_start     (),       // O: assert to send START
        .s_axis_cmd_read      (),       // O: assert to read
        .s_axis_cmd_write     (),       // O: assert to write one byte
        .s_axis_cmd_write_multiple (),  // O: assert to write multiple bytes
        .s_axis_cmd_stop      (),       // O: assert to send STOP
        .s_axis_cmd_valid     (),       // O: assert when command is valid
        .s_axis_cmd_ready     (),       // I: high when command is accepted

        .s_axis_data_tdata    (),       // O: byte to write
        .s_axis_data_tvalid   (),       // O: assert when write byte is valid
        .s_axis_data_tready   (),       // I: high when ready for byte
        .s_axis_data_tlast    (),       // O: assert with final byte

        .m_axis_data_tdata    (),       // I: byte read from slave
        .m_axis_data_tvalid   (),       // I: high when read byte is valid
        .m_axis_data_tready   (),       // O: assert to accept read byte
        .m_axis_data_tlast    (),       // I: high with final read byte

        .scl_i                (scl_i),       // I: input from SCL pin
        .scl_o                (scl_o),       // O: drives SCL low
        .scl_t                (scl_t),       // O: tristate control for SCL
        .sda_i                (sda_i),       // I: input from SDA pin
        .sda_o                (sda_o),       // O: drives SDA low
        .sda_t                (sda_t),       // O: tristate control for SDA

        .prescale             (PRESCALE),           // O: clock divider for SCL speed
        .stop_on_idle         (STOP_ON_IDLE)        // O: auto STOP if idle
    );

    //ROM block

        //i2c address
        localparam [6:0] MAX30102_ADDR = 7'h57;
        localparam [7:0] FIFO_DATA_REG = 8'h07; //FIFO register on the max chip
        //Reg-wires
        reg[2:0] config_index;
    
        // Register addresses
        localparam [7:0] REG_MODE_CONFIG        = 8'h09;
        localparam [7:0] REG_SPO2_CONFIG        = 8'h0A;
        localparam [7:0] REG_LED1_PA            = 8'h0C;
        localparam [7:0] REG_LED2_PA            = 8'h0D;
        localparam [7:0] FIFO_CFG_ROLLOVER      = 8'h10;


        // Register values
        localparam [7:0] MODE_SPO2_EN               = 8'h03; // MODE[2:0]=011 (SpO2 mode)
        localparam [7:0] SPO2_CFG_16UA_100SPS_18BIT = 8'hC7; // ADC_RGE=11, SR=100sps, PW=411us (18-bit)
        localparam [7:0] LED_CURRENT_25MA           = 8'h7F; // ~25.4 mA
        localparam [7:0] FIFO_CFG_ROLLOVER_NOINT    = 8'h1F; // SMP_AVE=0, ROLLOVER_EN=1, A_FULL=15
        
        localparam CONFIG_TABLE_SIZE = 5;
        reg [7:0] config_register_addr [0:CONFIG_TABLE_SIZE-1];
        reg [7:0] config_register_data [0:CONFIG_TABLE_SIZE-1];
        initial begin
            config_register_addr[0] = REG_MODE_CONFIG;       config_register_data[0] = MODE_SPO2_EN;
            config_register_addr[1] = REG_SPO2_CONFIG;       config_register_data[1] = SPO2_CFG_16UA_100SPS_18BIT;
            config_register_addr[2] = REG_LED1_PA;           config_register_data[2] = LED_CURRENT_25MA;
            config_register_addr[3] = REG_LED2_PA;           config_register_data[3] = LED_CURRENT_25MA;
            config_register_addr[4] = FIFO_CFG_ROLLOVER;     config_register_data[4] = FIFO_CFG_ROLLOVER_NOINT;
            config_register_addr[5] = FIFO_DATA_REG; //ONLY WRITE addy
        end

    //IO BUFF
        //wires
        wire scl_o, scl_t, scl_i;
        wire sda_o, sda_t, sda_i;

        IOBUF scl_buf (
            .IO  (i2c_scl),
            .I   (scl_o),      
            .T   (scl_t),      
            .O   (scl_i)  
        );
        IOBUF sda_buf (
            .IO  (i2c_sda),
            .I   (sda_o),
            .T   (sda_t),
            .O   (sda_i)
        );

    //States

    reg [4:0] state; wire [4:0] next_state;

    always @(posedge clk or posedge rst) begin
        if(rst) begin
            //reset all the cmd reg
            ctrl_cmd_address <=0;
            ctrl_cmd_start <=0;
            ctrl_cmd_read <=0;
            ctrl_cmd_write <=0;
            ctrl_cmd_write_multiple <=0;
            ctrl_cmd_stop <=0;
            ctrl_cmd_valid <=0;
            ctrls_cmd_ready <=0;

            //reset write reg
            ctrl_data_tdata <=0;
            ctrl_data_tvalid <=0;
            ctrl_data_tlast <=0;

            //reset read reg
            ctrl_data_tready <=0;

            //reset ROM
            config_index <= 0;

            //Move to idle
            state <= IDLE;
        end
        else begin
            state <= next_state;
            case (state)
                IDLE: begin
                    ctrl_cmd_valid <= 0; //make sure cmd valid is zero
                end

                START_TRANSAC: begin
                    //If config index = 0, on first startup, else check end ready flag

                        ctrl_cmd_address <= MAX30102_ADDR; //i2c slave address
                        
                        ctrl_cmd_start   <= 1; //start signal
                        ctrl_cmd_stop    <= 0; //make sure stop is off
                        
                        ctrl_cmd_write_multiple <= 1; //going to write multiple bits
                        ctrl_cmd_valid <= 1; //start a command
                end

                WRITE_ADDRESS: begin
                        ctrl_cmd_valid <= 0; //no new commands
                        ctrl_data_tdata <= config_register_addr[config_index]; //data on line
                        ctrl_data_tvalid <= 1; //write data ready
                end

                WRITE_DATA: begin
                        ctrl_cmd_valid <= 0; //no new commands
                        ctrl_data_tdata <= config_register_data[config_index]; //data on line
                        ctrl_data_tvalid <= 1; //write data read
                end

                END_TRANSAC: begin
                        ctrl_cmd_start   <= 0; //make sure start signal OFF
                        ctrl_cmd_stop    <= 1; //stop signal on
                        ctrl_cmd_valid   <= 1;
                end

                RESTART_TRANSAC: begin
                        ctrl_cmd_address <= MAX30102_ADDR; //i2c slave address
                        ctrl_cmd_start   <= 1; //start signal
                        ctrl_cmd_read <= 1; //going to read multiple bits
                        ctrl_cmd_valid <= 1; //start a command
                end
                default: IDLE
            endcase
            
        end

        always @(*) begin
            case (sate)

                IDLE: begin
                    if (start)
                        next_state = START_TRANSAC; 
                end
                
                START_TRANSAC: begin
                    if(i2cm_cmd_ready):
                        next_state = WRITE_ADDRESS;
                end

                WRITE_ADDRESS: begin
                    if ((i2cm_data_tready) && (config_index == CONFIG_TABLE_SIZE - 1 )) //Last index is FIFO buffer
                        next_state = RESTART_TRANSAC;
                    
                    else if ((i2cm_data_tready) && (config_index == CONFIG_TABLE_SIZE - 1 ))
                        next_state = WRITE_DATA;
                end

                WRITE_DATA: begin
                    if (i2cm_data_tready)
                        next_state = END_TRANSAC; 
                end

                END_TRANSAC: begin
                    //for this FSM, loop of write transactions until break out in write address for restart
                    if (i2cm_cmd_ready && (config_index != CONFIG_TABLE_SIZE - 1 )) begin//written out for clarity
                        config_index = config_index + 1; //increase rom index
                        next_state == START_TRANSAC; 
                    end
                end

                RESTART_TRANSAC: begin
                    if(i2cm_cmd_ready):
                        next_state = IDLE; // ***** DUMMY NEXT state, just want to turn on the freaking LED
                end

                default: IDLE
            endcase
            
        end
    end
endmodule