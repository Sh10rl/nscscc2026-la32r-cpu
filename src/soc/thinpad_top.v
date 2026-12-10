`default_nettype none

// thinpad_top: competition board top wired to thinpad_core (Chisel).
// Only glue lives here: clocking, reset sync, UART bit engines (async.v) and
// the SRAM data-bus tristates. cpu_clk comes from an MMCM off clk_50M:
// cpu_clk = 50MHz * PLL_MULT / PLL_DIV (VCO = 50M*PLL_MULT must stay within
// 600..1200MHz on the -1 part). Tiers: 17/12.5=68, 18/12=75, 18/10=90,
// 20/10=100, 22/10=110 MHz. This official-default candidate uses
// 18.375/6.25=147 MHz (918.75 MHz VCO).
// CPU_FREQ_HZ MUST track cpu_clk or the UART baud is wrong.
// Port list matches the official template / pin constraints.
/* default:
 * parameter UART_BAUD = 115200,
 * parameter PLL_MULT = 17.0,
 * parameter PLL_DIV  = 12.5,
 * parameter CPU_FREQ_HZ = 68_000_000
 */
module thinpad_top #(
    parameter UART_BAUD = 115200,
    parameter PLL_MULT = 18.375,
    parameter PLL_DIV  = 6.25,
    parameter CPU_FREQ_HZ = 147_000_000
) (
    input wire clk_50M,           //50MHz 时钟输入
    input wire clk_11M0592,       //11.0592MHz 时钟输入（备用，可不用）

    input wire clock_btn,         //BTN5手动时钟按钮开关，带消抖电路，按下时为1
    input wire reset_btn,         //BTN6手动复位按钮开关，带消抖电路，按下时为1

    input  wire[3:0]  touch_btn,  //BTN1~BTN4，按钮开关，按下时为1
    input  wire[31:0] dip_sw,     //32位拨码开关，拨到“ON”时为1
    output wire[15:0] leds,       //16位LED，输出时1点亮
    output wire[7:0]  dpy0,       //数码管低位信号，包括小数点，输出1点亮
    output wire[7:0]  dpy1,       //数码管高位信号，包括小数点，输出1点亮

    //BaseRAM信号
    inout wire[31:0] base_ram_data,  //BaseRAM数据，低8位与CPLD串口控制器共享
    output wire[19:0] base_ram_addr, //BaseRAM地址
    output wire[3:0] base_ram_be_n,  //BaseRAM字节使能，低有效
    output wire base_ram_ce_n,       //BaseRAM片选，低有效
    output wire base_ram_oe_n,       //BaseRAM读使能，低有效
    output wire base_ram_we_n,       //BaseRAM写使能，低有效

    //ExtRAM信号
    inout wire[31:0] ext_ram_data,  //ExtRAM数据
    output wire[19:0] ext_ram_addr, //ExtRAM地址
    output wire[3:0] ext_ram_be_n,  //ExtRAM字节使能，低有效
    output wire ext_ram_ce_n,       //ExtRAM片选，低有效
    output wire ext_ram_oe_n,       //ExtRAM读使能，低有效
    output wire ext_ram_we_n,       //ExtRAM写使能，低有效

    //直连串口信号
    output wire txd,  //直连串口发送端
    input  wire rxd,  //直连串口接收端

    //Flash存储器信号，参考 JS28F640 芯片手册
    output wire [22:0]flash_a,      //Flash地址
    inout  wire [15:0]flash_d,      //Flash数据
    output wire flash_rp_n,         //Flash复位信号，低有效
    output wire flash_vpen,         //Flash写保护信号
    output wire flash_ce_n,         //Flash片选信号，低有效
    output wire flash_oe_n,         //Flash读使能信号，低有效
    output wire flash_we_n,         //Flash写使能信号，低有效
    output wire flash_byte_n,       //Flash 8bit模式选择，低有效。16位模式时保持为1

    //图像输出信号
    output wire[2:0] video_red,    //红色像素，3位
    output wire[2:0] video_green,  //绿色像素，3位
    output wire[1:0] video_blue,   //蓝色像素，2位
    output wire video_hsync,       //行同步（水平同步）信号
    output wire video_vsync,       //场同步（垂直同步）信号
    output wire video_clk,         //像素时钟输出
    output wire video_de           //行数据有效信号，用于区分消隐区
);

// cpu_clk: MMCM from the 50MHz oscillator.
wire cpu_clk_raw, cpu_clk, pll_fb, pll_locked;
MMCME2_BASE #(
    .BANDWIDTH("OPTIMIZED"),
    .CLKIN1_PERIOD(20.000),
    .CLKFBOUT_MULT_F(PLL_MULT),
    .CLKOUT0_DIVIDE_F(PLL_DIV),
    .DIVCLK_DIVIDE(1)
) u_pll (
    .CLKIN1(clk_50M),
    .CLKFBIN(pll_fb),
    .CLKFBOUT(pll_fb),
    .CLKOUT0(cpu_clk_raw),
    .LOCKED(pll_locked),
    .PWRDWN(1'b0),
    .RST(1'b0)
);
BUFG u_bufg_cpu (.I(cpu_clk_raw), .O(cpu_clk));

// Reset: button (active high) OR PLL not locked, synchronized into the cpu
// clock domain.
reg [1:0] rst_sync = 2'b11;
always @(posedge cpu_clk) rst_sync <= {rst_sync[0], reset_btn | ~pll_locked};
wire resetn = ~rst_sync[1];

// UART bit engines (template async.v), fixed 8N1.
wire        uart_tx_start;
wire [7:0]  uart_tx_data;
wire        uart_tx_busy;
wire        uart_rx_ready;
wire        uart_rx_clear;
wire [7:0]  uart_rx_data;

async_transmitter #(.ClkFrequency(CPU_FREQ_HZ), .Baud(UART_BAUD)) uart_tx (
    .clk(cpu_clk),
    .TxD_start(uart_tx_start),
    .TxD_data(uart_tx_data),
    .TxD(txd),
    .TxD_busy(uart_tx_busy)
);

async_receiver #(.ClkFrequency(CPU_FREQ_HZ), .Baud(UART_BAUD)) uart_rx (
    .clk(cpu_clk),
    .RxD(rxd),
    .RxD_data_ready(uart_rx_ready),
    .RxD_clear(uart_rx_clear),
    .RxD_data(uart_rx_data)
);

// Core + SoC (bus, SRAM controllers, UART register shell).
wire [19:0] base_addr;
wire [31:0] base_dout;
wire        base_data_oe;
wire [19:0] ext_addr;
wire [31:0] ext_dout;
wire        ext_data_oe;
wire [31:0] debug_wb_pc;

thinpad_core core (
    .clk(cpu_clk),
    .resetn(resetn),

    .base_ram_addr(base_addr),
    .base_ram_dout(base_dout),
    .base_ram_din(base_ram_data),
    .base_ram_data_oe(base_data_oe),
    .base_ram_ce_n(base_ram_ce_n),
    .base_ram_oe_n(base_ram_oe_n),
    .base_ram_we_n(base_ram_we_n),
    .base_ram_be_n(base_ram_be_n),

    .ext_ram_addr(ext_addr),
    .ext_ram_dout(ext_dout),
    .ext_ram_din(ext_ram_data),
    .ext_ram_data_oe(ext_data_oe),
    .ext_ram_ce_n(ext_ram_ce_n),
    .ext_ram_oe_n(ext_ram_oe_n),
    .ext_ram_we_n(ext_ram_we_n),
    .ext_ram_be_n(ext_ram_be_n),

    .uart_tx_start(uart_tx_start),
    .uart_tx_data(uart_tx_data),
    .uart_tx_busy(uart_tx_busy),
    .uart_rx_ready(uart_rx_ready),
    .uart_rx_clear(uart_rx_clear),
    .uart_rx_data(uart_rx_data),

    .debug_wb_pc(debug_wb_pc)
);

assign base_ram_addr = base_addr;
assign ext_ram_addr = ext_addr;
assign base_ram_data = base_data_oe ? base_dout : 32'hzzzzzzzz;
assign ext_ram_data  = ext_data_oe  ? ext_dout  : 32'hzzzzzzzz;

// Board bring-up aid: low PC bits on the LEDs.
assign leds = debug_wb_pc[15:0];
assign dpy0 = 8'h0;
assign dpy1 = 8'h0;

// Flash held in safe 16-bit idle state (tb's flash model $stops on byte_n=0).
assign flash_a = 23'h0;
assign flash_rp_n = 1'b1;
assign flash_vpen = 1'b0;
assign flash_ce_n = 1'b1;
assign flash_oe_n = 1'b1;
assign flash_we_n = 1'b1;
assign flash_byte_n = 1'b1;

// VGA unused.
assign video_red = 3'b0;
assign video_green = 3'b0;
assign video_blue = 2'b0;
assign video_hsync = 1'b0;
assign video_vsync = 1'b0;
assign video_clk = 1'b0;
assign video_de = 1'b0;

endmodule

`default_nettype wire
