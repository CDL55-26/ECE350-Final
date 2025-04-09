module i2c_master (
    input              clk,       //system clock
    input              rst,       //global reset
    
    input              start,     //flag to start a transaction
    input [7:0]        data_in,   //1 byte of data
    input              read,      //1 if read flag, 0 if write flag
    
    output reg [7:0]   data_out,  //byte from ADC
    output reg         done,      //completed transaction
    output reg         ack_error, //Nack recieved
    output reg         busy,      //module being used

    output reg         scl,       //master clock line 
    inout              sda        //sda line, input and output
);

reg [3:0] bit_cnt;      //count 8 transfer bits
reg [7:0] shifter;      //shift register for bits
reg       sda_out;      //sda output
reg       sda_enable;   //sda output enable

assign sda = sda_enable ? sda_out : 1'bz; //if enable high, assign sda out, else high Z

parameter CLK_DIV = 250 //divide 25 mHz to 100 kHz

reg [7:0] clk_div_count;
wire scl_tick = (clk_div_count == 0); //if count is zero, set scl_tick high

always @(posedge clk or posedge rst) begin
    if (rst)
        clk_div_count <= 0; //sync reset
    else
        clk_div_count <= (scl_tick ? CLK_DIV : clk_div_count - 1); //if scl_tick is high, reset the count to CLK_DIV, else dec 
                                                                   //clk_div_count
end







endmodule