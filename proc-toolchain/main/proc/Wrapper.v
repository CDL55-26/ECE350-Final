`timescale 1ns / 1ps
/**
 * 
 * READ THIS DESCRIPTION:
 *
 * This is the Wrapper module that will serve as the header file combining your processor, 
 * RegFile and Memory elements together.
 *
 * This file will be used to generate the bitstream to upload to the FPGA.
 * We have provided a sibling file, Wrapper_tb.v so that you can test your processor's functionality.
 * 
 * We will be using our own separate Wrapper_tb.v to test your code. You are allowed to make changes to the Wrapper files 
 * for your own individual testing, but we expect your final processor.v and memory modules to work with the 
 * provided Wrapper interface.
 * 
 * Refer to Lab 5 documents for detailed instructions on how to interface 
 * with the memory elements. Each imem and dmem modules will take 12-bit 
 * addresses and will allow for storing of 32-bit values at each address. 
 * Each memory module should receive a single clock. At which edges, is 
 * purely a design choice (and thereby up to you). 
 * 
 * You must change line 36 to add the memory file of the test you created using the assembler
 * For example, you would add sample inside of the quotes on line 38 after assembling sample.s
 *
 **/

module Wrapper (
	input clock,
	input reset,

	// AXI-Lite master interface (to AXI IIC IP)
	output [31:0] s_axi_awaddr,
	output        s_axi_awvalid,
	input         s_axi_awready,

	output [31:0] s_axi_wdata,
	output        s_axi_wvalid,
	input         s_axi_wready,

	input  [1:0]  s_axi_bresp,
	input         s_axi_bvalid,
	output        s_axi_bready,

	output [31:0] s_axi_araddr,
	output        s_axi_arvalid,
	input         s_axi_arready,

	input  [31:0] s_axi_rdata,
	input  [1:0]  s_axi_rresp,
	input         s_axi_rvalid,
	output        s_axi_rready
);

	wire rwe, mwe;
	wire[4:0] rd, rs1, rs2;
	wire[31:0] instAddr, instData, 
		rData, regA, regB,
		memAddr, memDataIn, memDataOut;
	
	
/*Wires for max Interface*/

	localparam MMREG = 5'd9;
	//wires for axi adapter
	wire        axi_iic_valid;
	wire        axi_iic_write;
	wire        axi_iic_read;
	wire [7:0]  axi_iic_addr;
	wire [7:0]  axi_iic_wdata;
	wire [7:0]  axi_iic_rdata;
	wire        axi_iic_ready;

	// RAM interface
	wire [11:0]  interface_ram_addr;  //RAM addy from max interface 
	wire [31:0]  interface_ram_data;   //RAM data from max interface
	wire         interface_ram_we;	  //RAM we from max interface

	wire 		 interface_busy;
	wire         data_ready;
	wire         start_signal;

/*End Wires for max interface*/


	// ADD YOUR MEMORY FILE HERE
	localparam INSTR_FILE = "";
	
	// Main Processing Unit
	processor CPU(.clock(clock), .reset(reset), 
								
		// ROM
		.address_imem(instAddr), .q_imem(instData),
									
		// Regfile
		.ctrl_writeEnable(rwe),     .ctrl_writeReg(rd),
		.ctrl_readRegA(rs1),     .ctrl_readRegB(rs2), 
		.data_writeReg(rData), .data_readRegA(regA), .data_readRegB(regB),
									
		// RAM
		.wren(mwe), .address_dmem(memAddr), 
		.data(memDataIn), .q_dmem(memDataOut)); 
	
	// Instruction Memory (ROM)
	ROM #(.MEMFILE({INSTR_FILE, ".mem"}))
	InstMem(.clk(clock), 
		.addr(instAddr[11:0]), 
		.dataOut(instData));
	
	// Register File
	regfile RegisterFile(.clock(clock), // **** Going to eventually need also MUX this john to write a ready flag to $r9
		.ctrl_writeEnable(data_ready ? 1'b1 : rwe), .ctrl_reset(reset), 
		.ctrl_writeReg(data_ready ? MMREG : rd), //if data is ready, turn on we, write a 1 to register 9
		.ctrl_readRegA(rs1), .ctrl_readRegB(rs2), 
		.data_writeReg(data_ready ? 32'd1 : rData), .data_readRegA(regA), .data_readRegB(regB));
						
	// Processor Memory (RAM)
	RAM ProcMem(.clk(clock), 
		.wEn(interface_busy ? interface_ram_we : mwe), //if busy, choose the interface ram_we
		.addr(interface_busy ? interface_ram_addr : memAddr[11:0]), //if interface_busy is high, data into ram will be from intf
		.dataIn(interface_busy ? interface_ram_data : memDataIn), 
		.dataOut(memDataOut));

	max30102_interface #(
		.ADDR_WIDTH(12), //RAM address width
		.DATA_WIDTH(32), //RAM data width
		.NUM_SAMPLES(1000)  //500 red + 500 IR
	) max_if (
		.clk(clock),
		.rst(reset),
		.start(start_signal), // *** TODO, need to integrate with IO button press
		.busy(interface_busy), //interface configuring/collecting/writing data
		.data_ready(data_ready),

		// I2C adapter interface
		.axi_iic_valid (axi_iic_valid),
		.axi_iic_write (axi_iic_write),
		.axi_iic_read  (axi_iic_read),
		.axi_iic_addr  (axi_iic_addr),
		.axi_iic_wdata (axi_iic_wdata),
		.axi_iic_rdata (axi_iic_rdata),
		.axi_iic_ready (axi_iic_ready),

		// RAM interface
		.ram_addr  (interface_ram_addr),
		.ram_data  (interface_ram_data),
		.ram_we    (interface_ram_we)
	);

	// AXI-Lite Adapter
	axi_lite_iic_adapter #(
		.C_S_AXI_ADDR_WIDTH(32),
		.C_S_AXI_DATA_WIDTH(32),
		.IIC_BASE_ADDR(32'h44A00000) // <-- Adjust this if needed
	) axi_adapter (
		.clk(clock),
		.rst(reset),

		// Interface from max30102_interface FSM
		.axi_iic_valid (axi_iic_valid),
		.axi_iic_write (axi_iic_write),
		.axi_iic_read  (axi_iic_read),
		.axi_iic_addr  (axi_iic_addr),
		.axi_iic_wdata (axi_iic_wdata),
		.axi_iic_rdata (axi_iic_rdata),
		.axi_iic_ready (axi_iic_ready),

		// AXI-Lite interface to AXI IIC IP (forwarded to Wrapper top-level)
		.s_axi_awaddr  (s_axi_awaddr),
		.s_axi_awvalid (s_axi_awvalid),
		.s_axi_awready (s_axi_awready),

		.s_axi_wdata   (s_axi_wdata),
		.s_axi_wvalid  (s_axi_wvalid),
		.s_axi_wready  (s_axi_wready),

		.s_axi_bresp   (s_axi_bresp),
		.s_axi_bvalid  (s_axi_bvalid),
		.s_axi_bready  (s_axi_bready),

		.s_axi_araddr  (s_axi_araddr),
		.s_axi_arvalid (s_axi_arvalid),
		.s_axi_arready (s_axi_arready),

		.s_axi_rdata   (s_axi_rdata),
		.s_axi_rresp   (s_axi_rresp),
		.s_axi_rvalid  (s_axi_rvalid),
		.s_axi_rready  (s_axi_rready)
	);

endmodule
