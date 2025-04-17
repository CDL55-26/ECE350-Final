`timescale 1ns / 1ps
module i2c_master(
    input  clk, //system clock
    input  rst, //glb reset
    input  start, //start flag
    input  read, //1 if read op, 0 if write op
    input  [6:0] device_addr, //i2c device add, 0x57 for max chip
    input  [7:0] reg_addr, //reg spec for setup and FIFO read choice
    input  [7:0] byte_count, //number of bytes to read/write
    input  [7:0] data_in, //data to write -- coming from max30102_controller.v
    output reg [7:0] data_out, //data read from the ADC - byte at a time
    output reg       done, //comms done
    output reg       ack_error, //unintentional ACK during comm
    output reg       busy, //transaction currently going

    // Need to figure out how to connect these directly to IO pins, dont want to run through higher level modules
    
    output reg       scl, //scl pass to slave device via wire ****Will need to specify with IO pins somehow...***
    inout            sda //sda, can be spec as input and output, needs to be shared with ADC to communicate 
);

parameter CLK_DIV = 250; // div factor for scl_tick clock, 10mHz/250 = 100kHz -- slow but what can we do

localparam Idle                    = 5'd0, //param names for states
           Start                   = 5'd1,
           Trans_Bit_Setup         = 5'd2,
           Trans_Bit_Clock         = 5'd3,
           Trans_Bit_Hold          = 5'd4,
           Trans_Ack_Setup         = 5'd5,
           Trans_Ack_Clock         = 5'd6,
           Trans_Ack_Hold          = 5'd7,
           Receive_Bit_Setup       = 5'd8,
           Receive_Bit_Clock       = 5'd9,
           Receive_Bit_Hold        = 5'd10,
           Receive_Ack_Setup       = 5'd11,
           Receive_Ack_Clock       = 5'd12,
           Receive_Ack_Hold        = 5'd13,
           Repeat_Start            = 5'd14,
           Stop                    = 5'd15,
           Done                    = 5'd16,

localparam TRANS_SEND_WADDR   = 3'd0, //names for Transmission states
           TRANS_SEND_REG     = 3'd1,
           TRANS_WRITE_DATA   = 3'd2,
           TRANS_REPEAT_START = 3'd3,
           TRANS_SEND_RADDR   = 3'd4,
           TRANS_READ_DATA    = 3'd5,
           TRANS_NONE         = 3'd6;

reg [4:0] state;
reg [2:0] bit_counter; //tracks the 8 bits sent per session 
reg [7:0] current_byte; //Current byte being read or sent during read/transmission 
reg [7:0] byte_counter; 
reg [2:0] trans_phase;

reg sda_oe; //sda out enable, if 0, sda floats HIGH
reg sda_out; //enabled when sda_oe high, allows us to drive low

assign sda = sda_oe ? sda_out : 1'bz;

reg  [7:0] clk_div_count;
wire       scl_tick = (clk_div_count == 0); //tick every 250 cycles of the system clk

always @(posedge clk or posedge rst) begin
    if (rst)
        clk_div_count <= 0;
    else
        clk_div_count <= (scl_tick ? CLK_DIV : clk_div_count - 1); //reset clock after 250 system ticks
end

always @(posedge clk or posedge rst) begin
    if (rst) begin //sync reset 
        state        <= Idle;
        trans_phase  <= TRANS_NONE; //start with no Transfer spec
        busy         <= 0;
        done         <= 0;
        ack_error    <= 0;
        scl          <= 1;
        sda_oe       <= 0;
        sda_out      <= 1;
        byte_counter <= 0;
        bit_counter  <= 0;
        current_byte <= 0;
        data_out     <= 0;
    end 
    else if (scl_tick) begin //FSM switches on scl_tick
        case (state)

        Idle: begin
            done      <= 0; //idle parameters
            ack_error <= 0;
            busy      <= 0;
            scl       <= 1;
            sda_oe    <= 0;
            if (start) begin //idle exit
                busy         <= 1;
                byte_counter <= byte_count;
                trans_phase  <= TRANS_SEND_WADDR; //transmit type going to be i2c write address
                current_byte <= {device_addr, 1'b0}; //byte to be sent during transmission
                state        <= Start;
            end
        end

        Start: begin
            scl     <= 1;
            sda_oe  <= 1;
            sda_out <= 0; //drive sda low while scl is high, indicates start 
            bit_counter <= 3'd7;
            state   <= Trans_Bit_Setup;
        end

        Trans_Bit_Setup: begin //load MSB of val in current_byte
            scl <= 0;
            if (current_byte[bit_counter])
                sda_oe <= 0;
            else begin
                sda_oe  <= 1;
                sda_out <= 0;
            end
            state <= Trans_Bit_Clock;
        end

        Trans_Bit_Clock: begin //set scl high, latching in the data bit
            scl   <= 1;
            state <= Trans_Bit_Hold;
        end

        Trans_Bit_Hold: begin
            scl <= 0;
            if (bit_counter == 0)
                state <= Trans_Ack_Setup; //start wait for slave ack
            else begin
                bit_counter <= bit_counter - 1; //if not done with byte, go back to load phase
                state       <= Trans_Bit_Setup;
            end
        end

        Trans_Ack_Setup: begin
            sda_oe <= 0; //let sda float high, gives slave control over sda
            state  <= Trans_Ack_Clock;
        end

        Trans_Ack_Clock: begin //latch in sda value
            scl   <= 1;
            state <= Trans_Ack_Hold;
        end

        Trans_Ack_Hold: begin
            scl <= 0;
            if (sda == 1'b1) begin //if sda still high, trans error, NACK, move to STOP
                ack_error <= 1;
                state     <= Stop;
            end 
            else begin
                case (trans_phase) //move to specified transmission routine 
                    TRANS_SEND_WADDR: begin //just sent WADD, moving to reg ADD
                        trans_phase  <= TRANS_SEND_REG; 
                        current_byte <= reg_addr;
                        bit_counter  <= 3'd7;
                        state        <= Trans_Bit_Setup;
                    end

                    TRANS_SEND_REG: begin
                        if (read) begin
                            trans_phase <= TRANS_REPEAT_START; //if its a read, we need to restart with read bit
                            state       <= Repeat_Start;
                        end 
                        else if (byte_counter > 0) begin //if there are bytes left to write
                            trans_phase  <= TRANS_WRITE_DATA; //setup Transfer data write
                            current_byte <= data_in; //load data in to current byte
                            bit_counter  <= 3'd7;
                            state        <= Trans_Bit_Setup; //move to send data
                        end 
                        else begin
                            state <= Stop;
                        end
                    end

                    TRANS_WRITE_DATA: begin
                        if (byte_counter > 1) begin //check to see if there are more bytes after one being currently sent
                            byte_counter <= byte_counter - 1;
                            current_byte <= data_in;
                            bit_counter  <= 3'd7;
                            state        <= Trans_Bit_Setup;
                        end 
                        else begin //if no more bytes after current, next stop is STOP
                            state <= Stop;
                        end
                    end

                    TRANS_SEND_RADDR: begin
                        trans_phase  <= TRANS_READ_DATA; //place holder name for clarity 
                        byte_counter <= byte_count;
                        bit_counter  <= 3'd7;
                        state        <= Receive_Bit_Setup; //move to read setup, dont need transmit routines
                    end

                    default: state <= Stop;
                endcase
            end
        end

        Repeat_Start: begin
            scl         <= 1;
            sda_oe      <= 0;
            state       <= Start;
            trans_phase <= TRANS_SEND_RADDR; //assuming read after any repeat, else could just keep writing
            current_byte<= {device_addr, 1'b1}; //re-specify addy
            bit_counter <= 3'd7;
        end

        Receive_Bit_Setup: begin
            scl    <= 0;
            sda_oe <= 0; //release sda to slave
            state  <= Receive_Bit_Clock;
        end

        Receive_Bit_Clock: begin
            scl <= 1; //drive scl high, latching data from slave to master
            current_byte[bit_counter] <= sda; //load data bit into current byte, MSB first
            state <= Receive_Bit_Hold;
        end

        Receive_Bit_Hold: begin
            scl <= 0;
            if (bit_counter == 0)
                state <= Receive_Ack_Setup; //if bit counter is zero, weve read a byte, move to ack
            else begin
                bit_counter <= bit_counter - 1;
                state       <= Receive_Bit_Setup; //not done with byte yet
            end
        end

        Receive_Ack_Setup: begin
            if (byte_counter > 1) begin //if more than one byte left to read, send ACK signal
                sda_oe  <= 1;
                sda_out <= 0;
            end 
            else begin //else just read the last byte, 
                sda_oe <= 0;
            end
            state <= Receive_Ack_Clock;
        end

        Receive_Ack_Clock: begin
            scl <= 1; //send ack-nack signal
            state <= Receive_Ack_Hold;
        end

        Receive_Ack_Hold: begin
            scl <= 0;
            if (byte_counter > 1) begin //if another byte to be read, go back to read setup
                byte_counter <= byte_counter - 1;
                bit_counter  <= 3'd7;
                state        <= Receive_Bit_Setup;
            end 
            else begin
                state <= Stop; //else, go to stop
            end
            data_out <= current_byte; //set the byte just read to data out
        end

        Stop: begin //drive scl high and sda low, signaling stop
            scl     <= 1;
            sda_oe  <= 1;
            sda_out <= 0;
            state   <= Done;
        end

        Done: begin
            busy  <= 0; //disable busy flag and set done flag, go back to idle
            done  <= 1;
            state <= Idle;
        end

        default: state <= Idle;
        endcase
    end
end

endmodule
