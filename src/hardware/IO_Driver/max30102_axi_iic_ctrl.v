`timescale 1ns / 1ps
module max30102_axi_iic_ctrl #(
    //------------------------------------------------------------------
    // AXI‑Lite parameters (match the IIC IP generics)
    //------------------------------------------------------------------
    parameter C_S_AXI_ADDR_WIDTH = 32,
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter IIC_BASE_ADDR      = 32'h44A0_0000,    // optional

    //------------------------------------------------------------------
    // Sensor‑side / RAM parameters
    //------------------------------------------------------------------
    parameter ADDR_WIDTH  = 12,
    parameter DATA_WIDTH  = 32,
    parameter NUM_SAMPLES = 1000
)(
    input  wire                           clk,
    input  wire                           rst,

    // user control
    input  wire                           start,
    output reg                            busy,
    output reg                            data_ready,

    // BRAM / FIFO interface
    output reg  [ADDR_WIDTH-1:0]          ram_addr,
    output reg  [DATA_WIDTH-1:0]          ram_data,
    output reg                            ram_we,

    // debug
    output wire [15:0]                    LED,

    //------------------------------------------------------------------
    // AXI‑Lite master interface (to AXI IIC)
    //------------------------------------------------------------------
    output reg  [C_S_AXI_ADDR_WIDTH-1:0]  m_awaddr,
    output reg                            m_awvalid,
    input  wire                           m_awready,

    output reg  [C_S_AXI_DATA_WIDTH-1:0]  m_wdata,
    output reg                            m_wvalid,
    input  wire                           m_wready,

    input  wire  [1:0]                    m_bresp,
    input  wire                           m_bvalid,
    output reg                            m_bready,

    output reg  [C_S_AXI_ADDR_WIDTH-1:0]  m_araddr,
    output reg                            m_arvalid,
    input  wire                           m_arready,

    input  wire  [C_S_AXI_DATA_WIDTH-1:0] m_rdata,
    input  wire  [1:0]                    m_rresp,
    input  wire                           m_rvalid,
    output reg                            m_rready
);
    // ---------------------------------------------------------------
    //  Constants – offsets inside AXI IIC register map
    // ---------------------------------------------------------------
    localparam CR_OFF      = 32'h100,
               SR_OFF      = 32'h104,
               TXFIFO_OFF  = 32'h108,
               RXFIFO_OFF  = 32'h10C;

    // MAX30102 register map
    localparam REG_FIFO_WR_PTR = 8'h04,
               REG_FIFO_RD_PTR = 8'h06,
               REG_FIFO_DATA   = 8'h07,
               REG_MODE_CONFIG = 8'h09,
               REG_SPO2_CONFIG = 8'h0A,
               REG_LED1_PA     = 8'h0C,
               REG_LED2_PA     = 8'h0D;

    // ----------------------------------------------------------------
    //  Configuration table (simple ROM)
    // ----------------------------------------------------------------
    localparam CFG_COUNT = 6;
    reg [7:0] cfg_addr [0:CFG_COUNT-1];
    reg [7:0] cfg_data [0:CFG_COUNT-1];
    initial begin
        cfg_addr[0] = REG_MODE_CONFIG; cfg_data[0] = 8'h03; // SpO2 mode
        cfg_addr[1] = REG_SPO2_CONFIG; cfg_data[1] = 8'h27; // 18‑bit, 100 sps
        cfg_addr[2] = REG_LED1_PA;     cfg_data[2] = 8'h24; // ~7 mA
        cfg_addr[3] = REG_LED2_PA;     cfg_data[3] = 8'h24;
        cfg_addr[4] = REG_FIFO_WR_PTR; cfg_data[4] = 8'h00; // clear FIFO
        cfg_addr[5] = REG_FIFO_RD_PTR; cfg_data[5] = 8'h00;
    end

    localparam SAMPLE_BYTES = 3;

    // ----------------------------------------------------------------
    //  Top‑level state machine
    // ----------------------------------------------------------------
    typedef enum logic [3:0] {
        S_IDLE      = 4'd0,
        S_CFG_REQ   = 4'd1,
        S_CFG_WAIT  = 4'd2,
        S_CFG_NEXT  = 4'd3,
        S_BUS_FREE  = 4'd4,
        S_RD_FIFO   = 4'd5,
        S_RD_WAIT   = 4'd6,
        S_STORE     = 4'd7,
        S_DONE      = 4'd8
    } state_t;

    state_t state, n_state;

    // counters / buffers
    reg  [2:0] cfg_idx;
    reg  [1:0] byte_cnt;
    reg  [$clog2(NUM_SAMPLES)-1:0] sample_cnt;
    reg  [23:0] shreg;

    // ---------------------------------------------------------------
    //  AXI‑Lite single‑beat helper strobes
    // ---------------------------------------------------------------
    reg do_aw, do_w, do_ar;
    reg [31:0] aw_addr, ar_addr, w_data;

    // AXI‑Lite address & data channel generation
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            m_awvalid <= 1'b0; m_arvalid <= 1'b0; m_wvalid <= 1'b0;
            m_awaddr  <= '0;   m_araddr  <= '0;   m_wdata  <= '0;
        end else begin
            // AW
            if (!m_awvalid || m_awready)  m_awvalid <= do_aw;
            if (do_aw)  m_awaddr <= aw_addr;

            // W
            if (!m_wvalid || m_wready)    m_wvalid <= do_w;
            if (do_w)   m_wdata  <= w_data;

            // AR
            if (!m_arvalid || m_arready)  m_arvalid <= do_ar;
            if (do_ar)  m_araddr <= ar_addr;
        end
    end

    // BRESP / RRESP handshakes (simple “always ready”)
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            m_bready <= 1'b0; m_rready <= 1'b0;
        end else begin
            m_bready <= 1'b1;               // instantly accept writes
            m_rready <= (state == S_RD_WAIT); // pull data during FIFO read
        end
    end

    // ---------------------------------------------------------------
    //  State register / outputs
    // ---------------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state       <= S_IDLE;
            busy        <= 1'b0;
            data_ready  <= 1'b0;
            ram_we      <= 1'b0;
            ram_addr    <= '0;
            ram_data    <= '0;
            cfg_idx     <= '0;
            byte_cnt    <= '0;
            sample_cnt  <= '0;
            shreg       <= '0;
        end else begin
            state <= n_state;

            // default single‑cycle strobes
            ram_we <= 1'b0;
            data_ready <= 1'b0;

            // store FIFO byte when it arrives
            if (state == S_RD_WAIT && m_rvalid) begin
                shreg <= {shreg[15:0], m_rdata[7:0]};
            end

            // finish one 3‑byte sample
            if (state == S_STORE) begin
                ram_we   <= 1'b1;
                ram_addr <= sample_cnt;
                ram_data <= {8'd0, shreg};
                sample_cnt <= sample_cnt + 1'b1;
            end
        end
    end

    // ---------------------------------------------------------------
    //  Combinational next‑state logic & AXI command generation
    // ---------------------------------------------------------------
    always @(*) begin
        // default strobe values
        do_aw = 1'b0; do_w = 1'b0; do_ar = 1'b0;
        aw_addr = '0; ar_addr = '0; w_data = '0;
        n_state = state;

        case (state)
        //------------------------------------------------------------------
        //  IDLE  -> wait for user start
        //------------------------------------------------------------------
        S_IDLE: begin
            if (start) begin
                busy    = 1'b1;
                // request first cfg byte
                do_aw   = 1'b1; aw_addr = IIC_BASE_ADDR + TXFIFO_OFF;
                do_w    = 1'b1; w_data  = {24'h0, 8'hAE}; // slave + W
                n_state = S_CFG_WAIT;
            end
        end
        //------------------------------------------------------------------
        //  S_CFG_WAIT : push cfg register address / data
        //------------------------------------------------------------------
        S_CFG_WAIT: begin
            // after first (slave addr) accepted, push reg addr
            if (m_wready) begin
                do_aw   = 1'b1; aw_addr = IIC_BASE_ADDR + TXFIFO_OFF;
                do_w    = 1'b1; w_data  = {24'h0, cfg_addr[cfg_idx]};
                n_state = S_CFG_REQ;
            end
        end
        S_CFG_REQ: begin
            if (m_wready) begin
                // push data byte
                do_aw   = 1'b1; aw_addr = IIC_BASE_ADDR + TXFIFO_OFF;
                do_w    = 1'b1; w_data  = {24'h0, cfg_data[cfg_idx]};
                n_state = S_CFG_NEXT;
            end
        end
        S_CFG_NEXT: begin
            if (m_wready) begin
                // fire START (CR write)
                do_aw   = 1'b1; aw_addr = IIC_BASE_ADDR + CR_OFF;
                do_w    = 1'b1; w_data  = 32'h0000_00C2; // EN|MSMS
                // advance cfg
                if (cfg_idx == CFG_COUNT-1) n_state = S_BUS_FREE;
                else begin
                    n_state = S_CFG_WAIT;
                    cfg_idx = cfg_idx + 1'b1;
                end
            end
        end
        //------------------------------------------------------------------
        //  Poll SR[4] Bus Not Busy before doing FIFO reads
        //------------------------------------------------------------------
        S_BUS_FREE: begin
            do_ar   = 1'b1; ar_addr = IIC_BASE_ADDR + SR_OFF;
            n_state = S_BUS_FREE; // stay until SR comes
            if (m_rvalid && m_rdata[4]) begin
                // queue first read from FIFO
                do_aw   = 1'b1; aw_addr = IIC_BASE_ADDR + TXFIFO_OFF;
                do_w    = 1'b1; w_data  = {24'h0, 8'hAF}; // slave + R (restart)
                n_state = S_RD_FIFO;
                byte_cnt = 2'd0;
            end
        end
        //------------------------------------------------------------------
        //  Issue AR to RXFIFO, collect 3 bytes / sample
        //------------------------------------------------------------------
        S_RD_FIFO: begin
            // start an AR to RX FIFO
            do_ar   = 1'b1; ar_addr = IIC_BASE_ADDR + RXFIFO_OFF;
            n_state = S_RD_WAIT;
        end
        S_RD_WAIT: begin
            if (m_rvalid) begin
                if (byte_cnt == SAMPLE_BYTES-1) n_state = S_STORE;
                else begin
                    byte_cnt = byte_cnt + 1'b1;
                    n_state  = S_RD_FIFO; // next byte
                end
            end
        end
        //------------------------------------------------------------------
        //  Store sample into RAM, loop until NUM_SAMPLES collected
        //------------------------------------------------------------------
        S_STORE: begin
            if (sample_cnt == NUM_SAMPLES-1) n_state = S_DONE;
            else begin
                byte_cnt = 2'd0;
                n_state  = S_RD_FIFO;
            end
        end
        //------------------------------------------------------------------
        //  DONE → wait for start to deassert
        //------------------------------------------------------------------
        S_DONE: begin
            busy       = 1'b0;
            data_ready = 1'b1;
            if (!start) n_state = S_IDLE;
        end
        default: n_state = S_IDLE;
        endcase
    end

    // ---------------------------------------------------------------
    //  Debug LEDs (state encoding in lower 4 bits)
    // ---------------------------------------------------------------
    assign LED = {11'd0, state};

endmodule
