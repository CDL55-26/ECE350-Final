module max30102_setup_controller (
    input            clk,         // system clock
    input            global_rst,         // global reset
    input            start,       // start configuration sequence flag
    input            scl_tick,    // reduced-rate clock tick for FSM updates
    output reg       done_flag,
    output reg [7:0] data_out,    // for eventual read-back data, dont think ill need for this module, just config for regs
    output reg       error        // indicates if an ACK error occurred
);

   localparam I2C_ADD = 7'h57;

   // State definitions for the configuration FSM
   localparam STATE_IDLE             = 5'd0,
              STATE_CONFIG_PPG_RDY   = 5'd1,
              STATE_WAIT_PPG_RDY     = 5'd2,
              STATE_CONFIG_PROX      = 5'd3,
              STATE_WAIT_PROX        = 5'd4,
              STATE_CONFIG_FIFO_WR   = 5'd5,
              STATE_WAIT_FIFO_WR     = 5'd6,
              STATE_CONFIG_OVF       = 5'd7,
              STATE_WAIT_OVF         = 5'd8,
              STATE_CONFIG_FIFO_RD   = 5'd9,
              STATE_WAIT_FIFO_RD     = 5'd10,
              STATE_CONFIG_FIFO      = 5'd11,
              STATE_WAIT_FIFO        = 5'd12,
              STATE_CONFIG_MODE      = 5'd13,
              STATE_WAIT_MODE        = 5'd14,
              STATE_CONFIG_SPO2      = 5'd15,
              STATE_WAIT_SPO2        = 5'd16,
              STATE_CONFIG_IR        = 5'd17,
              STATE_WAIT_IR          = 5'd18,
              STATE_CONFIG_RED       = 5'd19,
              STATE_WAIT_RED         = 5'd20,
              STATE_DONE             = 5'd21,
              STATE_ERROR            = 5'd22;

   reg [4:0] state;

   // -------------------------------------------------------------------
   // Control signals for the i2c_master instance.
   // (For configuration, we always perform a write operation: read = 0)
   reg         i2c_start;         // pulse to initiate an I²C transaction
   reg         i2c_read;          // read flag (always 0 for config writes)
   reg [6:0]   i2c_device_addr;   // target device address
   reg [7:0]   i2c_reg_addr;      // register address to write
   reg [11:0]   i2c_byte_count;    // number of bytes to transfer (always 1 here)
   reg [7:0]   i2c_data_in;       // data value to be written

   reg         local_rst;         //local flag to reset after error or done

   // Wires from i2c_master instance
   wire [7:0]  i2c_data_out;
   wire        i2c_done;
   wire        i2c_ack_error;
   wire        i2c_busy;

   // -------------------------------------------------------------------
   // Instantiate the i2c_master module.
   // (The scl and sda pins from the i2c_master are not connected here;
   //  you can route them as needed at the top level.)
   i2c_master i2c_inst (
       .clk(clk),
       .rst(rst),
       .start(i2c_start),
       .read(i2c_read),
       .device_addr(i2c_device_addr),
       .reg_addr(i2c_reg_addr),
       .byte_count(i2c_byte_count),
       .data_in(i2c_data_in),
       .data_out(i2c_data_out),
       .done(i2c_done),
       .ack_error(i2c_ack_error),
       .busy(i2c_busy),
       .scl(), 
       .sda()
   );

always @(posedge clk or posedge rst) begin
      if (global_rst or local_rst) begin
         state           <= STATE_IDLE;
         local_rst       <= 0;
         done_flag       <= 0;
         i2c_start       <= 0;
         i2c_read        <= 0;
         i2c_device_addr <= I2C_ADD;
         i2c_reg_addr    <= 8'd0;
         i2c_byte_count  <= 8'd0;
         i2c_data_in     <= 8'd0;
         data_out        <= 8'd0;
         error           <= 0;
      end 
      else if (scl_tick) begin
         case (state)
           STATE_IDLE: begin
              if (start) begin
                 // Begin configuration by writing 0x40 to register 0x02
                 i2c_read        <= 1;
                 i2c_device_addr <= I2C_ADD;
                 i2c_reg_addr    <= 8'h07;
                 i2c_data_in     <= 8'h0; //doesnt really matter here
                 i2c_byte_count  <= 12'd3000; //500 samples of 6 bytes each
                 i2c_start       <= 1;
                 state           <= STATE_CONFIG_ADC_READ;
              end
           end

           STATE_CONFIG_ADC_READ: begin
              i2c_start <= 0; // Clear start pulse
              state <= STATE_WAIT_PPG_RDY;
           end

           STATE_WAIT_ADC_READ: begin
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    local_rst <= 1;
              end
           end

           STATE_ERROR: begin
              error     <= 1;
              local_rst <= 1;
           end
        endcase
      end
end

endmodule