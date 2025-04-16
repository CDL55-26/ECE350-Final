module max30102_setup_controller (
    input            clk,         // system clock
    input            global_rst,         // global reset
    input            start,       // start configuration sequence flag
    input            scl_tick,    // reduced-rate clock tick for FSM updates
    output reg       done_flag,
    output reg [7:0] data_out,    // for eventual read-back data, dont think ill need for this module, just config for regs
    output reg       error        // indicates if an ACK error occurred
);

   // I2C device address (7-bit); MAX30102 default is 0x57.
   localparam I2C_ADD = 7'h57;

   // State definitions for the configuration FSM
   localparam STATE_IDLE           = 5'd0,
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
   reg [7:0]   i2c_byte_count;    // number of bytes to transfer (always 1 here)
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

   // -------------------------------------------------------------------
   // FSM for configuring the MAX30102 registers.
   // The following transactions are performed in sequence:
   //   write(0x02, 0x40); // Enable PPG_RDY interrupt
   //   write(0x03, 0x00); // Disable proximity interrupt
   //   write(0x04, 0x00); // Reset FIFO_WR_PTR
   //   write(0x05, 0x00); // Reset OVF_COUNTER
   //   write(0x06, 0x00); // Reset FIFO_RD_PTR
   //   write(0x08, 0x4F); // FIFO: avg = 4, rollover enabled
   //   write(0x09, 0x03); // MODE: SpO2 mode
   //   write(0x0A, 0x47); // SpO2 config: 100 Hz, 411us, 18-bit
   //   write(0x0C, 0x24); // IR LED power
   //   write(0x0D, 0x24); // RED LED power
   // -------------------------------------------------------------------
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
                 i2c_read        <= 0;
                 i2c_device_addr <= I2C_ADD;
                 i2c_reg_addr    <= 8'h02;
                 i2c_data_in     <= 8'h40;
                 i2c_byte_count  <= 8'd1;
                 i2c_start       <= 1;
                 state           <= STATE_CONFIG_PPG_RDY;
              end
           end

           STATE_CONFIG_PPG_RDY: begin
              i2c_start <= 0; // Clear start pulse
              state <= STATE_WAIT_PPG_RDY;
           end

           STATE_WAIT_PPG_RDY: begin
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_PROX;
              end
           end

           STATE_CONFIG_PROX: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h03;  // Disable proximity interrupt
              i2c_data_in     <= 8'h00;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_PROX;
           end

           STATE_WAIT_PROX: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_FIFO_WR;
              end
           end

           STATE_CONFIG_FIFO_WR: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h04;  // Reset FIFO_WR_PTR
              i2c_data_in     <= 8'h00;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_FIFO_WR;
           end

           STATE_WAIT_FIFO_WR: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_OVF;
              end
           end

           STATE_CONFIG_OVF: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h05;  // Reset OVF_COUNTER
              i2c_data_in     <= 8'h00;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_OVF;
           end

           STATE_WAIT_OVF: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_FIFO_RD;
              end
           end

           STATE_CONFIG_FIFO_RD: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h06;  // Reset FIFO_RD_PTR
              i2c_data_in     <= 8'h00;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_FIFO_RD;
           end

           STATE_WAIT_FIFO_RD: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_FIFO;
              end
           end

           STATE_CONFIG_FIFO: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h08;  // FIFO: avg = 4, rollover enabled
              i2c_data_in     <= 8'h4F;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_FIFO;
           end

           STATE_WAIT_FIFO: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_MODE;
              end
           end

           STATE_CONFIG_MODE: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h09;  // MODE: SpO2 mode
              i2c_data_in     <= 8'h03;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_MODE;
           end

           STATE_WAIT_MODE: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_SPO2;
              end
           end

           STATE_CONFIG_SPO2: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h0A;  // SpO2 config: 100 Hz, 411us, 18-bit
              i2c_data_in     <= 8'h47;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_SPO2;
           end

           STATE_WAIT_SPO2: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_IR;
              end
           end

           STATE_CONFIG_IR: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h0C;  // IR LED power
              i2c_data_in     <= 8'h24;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_IR;
           end

           STATE_WAIT_IR: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                    state <= STATE_ERROR;
                 else
                    state <= STATE_CONFIG_RED;
              end
           end

           STATE_CONFIG_RED: begin
              i2c_read        <= 0;
              i2c_device_addr <= I2C_ADD;
              i2c_reg_addr    <= 8'h0D;  // RED LED power
              i2c_data_in     <= 8'h24;
              i2c_byte_count  <= 8'd1;
              i2c_start       <= 1;
              state           <= STATE_WAIT_RED;
           end

           STATE_WAIT_RED: begin
              i2c_start <= 0;
              if (i2c_done) begin
                 if (i2c_ack_error)
                 begin
                    state     <= STATE_ERROR;
                    ack_error <= 1;
                 end
                 else begin
                    state    <= STATE_DONE;
                    data_out <= i2c_data_out;  // final read data if needed
                 end
              end
           end

           STATE_DONE: begin
              done_flag <= 1;
              local_rst <= 1; 
              // return to Idle set
           end

           STATE_ERROR: begin
              error     <= 1;
              local_rst <= 1;
           end

           default: state <= STATE_IDLE;
         endcase
      end
   end

endmodule
