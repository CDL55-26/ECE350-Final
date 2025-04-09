module i2c_master (
    input              clk,       //system clock
    input              rst,       //global reset

    input              start,     //flag to start a transaction
    input [7:0]        data_in,   //1 byte of data
    input              read,      //1 if read flag, 0 if write flag

    input              next_read,
    input              next_restart,
    input              next_stop,

    output reg [7:0]   data_out,  //byte from ADC
    output reg         done,      //completed transaction
    output reg         ack_error, //Nack received
    output reg         busy,      //module being used

    output reg         scl,       //master clock line 
    inout              sda        //sda line, input and output
);

//fsm states
reg [3:0] state;
parameter IDLE             = 4'd0,
          START            = 4'd1,
          SEND_PREP        = 4'd2,
          SEND_CLOCK       = 4'd3,
          SEND_NEXT        = 4'd4,
          SENDER_ACK_PREP  = 4'd5,
          SENDER_ACK_CLOCK = 4'd6,
          STOP             = 4'd7,  // placeholder
          DONE             = 4'd8,  // placeholder
          READ_PREP        = 4'd9,
          READ_CLOCK       = 4'd10,
          READ_NEXT        = 4'd11,
          RECEIVER_ACK_PREP  = 4'd12,
          RECEIVER_ACK_CLOCK = 4'd13;

reg [3:0] bit_cnt;        //count 8 transfer bits
reg [7:0] shifter;        //shift register for bits
reg       sda_out;        //sda output
reg       sda_enable;     //sda output enable

reg       read_mode;
reg       restart_mode;
reg       stop_mode;
reg       send_nack;      // 1 = send NACK, 0 = send ACK (for receiver role)

assign sda = sda_enable ? sda_out : 1'bz; //if enable high, assign sda out, else high Z

parameter CLK_DIV = 250; //divide 25 mHz to 100 kHz

reg [7:0] clk_div_count;
wire scl_tick = (clk_div_count == 0); //if count is zero, set scl_tick high

always @(posedge clk or posedge rst) begin
    if (rst)
        clk_div_count <= 0; //sync reset
    else
        clk_div_count <= (scl_tick ? CLK_DIV : clk_div_count - 1); //if scl_tick is high, reset the count to CLK_DIV, else dec 
                                                                   //clk_div_count
end

always @(posedge clk or posedge rst) begin

    if (rst) begin //sync reset
        state      <= IDLE;
        busy       <= 0;
        scl        <= 1;
        sda_enable <= 0;
        sda_out    <= 1;
        ack_error  <= 0;
        done       <= 0;
        send_nack  <= 1;
    end

    else begin
        done <= 0; //make sure done flag set to zero

        if (scl_tick) begin

            case (state)
                IDLE: begin

                    if (start) begin //start flag sent
                        busy        <= 1; //set module to busy
                        shifter     <= data_in; //add byte data to shift reg
                        bit_cnt     <= 7; //initialize counter to 8 (8 bits of data)
                        read_mode   <= next_read;
                        restart_mode<= next_restart;
                        stop_mode   <= next_stop;
                        send_nack   <= next_stop; // if stop after this read, send NACK
                        state       <= START; //set state to START
                    end
                end

                START: begin
                    //set sda output enabled and out to zero while scl is high, indicates start condition
                    sda_enable  <= 1;
                    sda_out     <= 0;  
                    scl         <= 1;
                    if (scl_tick) begin
                        if (read_mode)
                            state <= READ_PREP; //branch to read path
                        else
                            state <= SEND_PREP; //branch to write path
                    end
                end

                SEND_PREP: begin
                    scl <= 0; //drive scl low in prep for data send
                    if (shifter[bit_cnt] == 1'b0) begin
                        sda_enable  <= 1; //if data is a zero, set we high and drive sda low
                        sda_out     <= 0;
                    end 
                    else begin //if the data is a 1, set enable to 0, letting sda data float (gets pulled up to HIGH)
                        sda_enable  <= 0; 
                    end
                    state <= SEND_CLOCK;
                end

                SEND_CLOCK: begin
                    scl <= 1;  //raise SCL to latch data
                    if (scl_tick) begin //wait a tick
                        state <= SEND_NEXT; 
                    end
                end

                SEND_NEXT: begin
                    scl <= 0;
                    if (bit_cnt == 0) //if bit count is 0, transferred 8 bits, move to ACK
                        state <= SENDER_ACK_PREP;
                    else begin
                        bit_cnt <= bit_cnt - 1; //if not out of data, reset send state
                        shifter <= {shifter[6:0], 1'b0}; //shift left
                        state   <= SEND_PREP;
                    end
                end

                SENDER_ACK_PREP: begin
                    scl         <= 0; //drop scl 
                    sda_enable  <= 0; //release sda, letting receiver ACK
                    state       <= SENDER_ACK_CLOCK;
                end

                SENDER_ACK_CLOCK: begin
                    scl <= 1; //set scl high, letting slave latch 
                    if (scl_tick) begin
                        ack_error <= sda; //if sda is high, nack
                        if (restart_mode)
                            state <= START;
                        else
                            state <= STOP;
                    end
                end

                READ_PREP: begin
                    scl        <= 0;
                    sda_enable <= 0;
                    state      <= READ_CLOCK;
                end

                READ_CLOCK: begin
                    scl <= 1;
                    if (scl_tick) begin
                        shifter[bit_cnt] <= sda;
                        state <= READ_NEXT;
                    end
                end

                READ_NEXT: begin
                    scl <= 0;
                    if (bit_cnt == 0) begin
                        data_out <= shifter;
                        state <= RECEIVER_ACK_PREP;
                    end 
                    
                    else begin
                        bit_cnt <= bit_cnt - 1;
                        state   <= READ_PREP;
                    end
                end

                RECEIVER_ACK_PREP: begin
                    scl        <= 0;
                    sda_enable <= (send_nack ? 0 : 1); // ACK = drive low, NACK = float
                    sda_out    <= 0;
                    state      <= RECEIVER_ACK_CLOCK;
                end

                RECEIVER_ACK_CLOCK: begin
                    scl <= 1;
                    if (scl_tick) begin
                        if (restart_mode)
                            state <= START;
                        else
                            state <= STOP;
                    end
                end

                STOP: begin
                    scl        <= 1;
                    sda_enable <= 1;
                    sda_out    <= 1;
                    state      <= DONE;
                end

                DONE: begin
                    done       <= 1;
                    busy       <= 0;
                    state      <= IDLE;
                end

            endcase
        end
    end
end

endmodule
