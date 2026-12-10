`default_nettype none

// The official linter defines SIMULATION, while Vivado synthesis does not.
// These declarations let Verilator resolve the two directly instantiated
// Xilinx primitives without adding any module to the synthesized design.
`ifdef SIMULATION
module MMCME2_BASE #(
    parameter BANDWIDTH = "OPTIMIZED",
    parameter CLKIN1_PERIOD = 0.0,
    parameter CLKFBOUT_MULT_F = 5.0,
    parameter CLKOUT0_DIVIDE_F = 1.0,
    parameter DIVCLK_DIVIDE = 1
) (
    input  wire CLKIN1,
    input  wire CLKFBIN,
    output wire CLKFBOUT,
    output wire CLKOUT0,
    output wire LOCKED,
    input  wire PWRDWN,
    input  wire RST
);
    assign CLKFBOUT = CLKIN1;
    assign CLKOUT0 = CLKIN1;
    assign LOCKED = ~(PWRDWN | RST);
    wire unused_clkfbin = CLKFBIN;
endmodule

module BUFG (
    input  wire I,
    output wire O
);
    assign O = I;
endmodule

module LUT1 #(
    parameter [1:0] INIT = 2'h0
) (
    input  wire I0,
    output wire O
);
    assign O = INIT[I0];
endmodule

module LUT3 #(
    parameter [7:0] INIT = 8'h00
) (
    input  wire I0,
    input  wire I1,
    input  wire I2,
    output wire O
);
    assign O = INIT[{I2, I1, I0}];
endmodule
`endif

`default_nettype wire
