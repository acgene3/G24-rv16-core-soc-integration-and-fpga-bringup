`default_nettype none
`include "rv16_defs.vh"
// =============================================================================
// fpga_top.v -- Basys 3 board top level (Task 24, Group G24)
// 100 MHz -> 50 MHz clock (MMCM), reset synchroniser, rv16_soc instance.
// Compile with -DRV16_SIM to replace the Xilinx clocking primitives by a pass-through.
// =============================================================================
module fpga_top (
    input  wire        clk100,
    input  wire        btnC, btnU, btnL, btnR, btnD,
    input  wire [15:0] sw,
    output wire [15:0] led,
    output wire [6:0]  seg,
    output wire        dp,
    output wire [3:0]  an,
    input  wire        RsRx,
    output wire        RsTx
);

    // -------------------------------------------------------------------------
    // Clocking: 100 MHz -> 50 MHz
    // -------------------------------------------------------------------------
    wire clk;
    wire locked;

`ifdef RV16_SIM
    assign clk    = clk100;
    assign locked = 1'b1;
`else
    wire clk_mmcm;
    wire clkfb_out;
    wire clkfb_in;

    MMCME2_BASE #(
        .BANDWIDTH          ("OPTIMIZED"),
        .DIVCLK_DIVIDE      (1),
        .CLKFBOUT_MULT_F    (10.0),
        .CLKFBOUT_PHASE     (0.0),
        .CLKIN1_PERIOD      (10.0),
        .CLKOUT0_DIVIDE_F   (20.0),
        .CLKOUT0_DUTY_CYCLE (0.5),
        .CLKOUT0_PHASE      (0.0),
        .REF_JITTER1        (0.010),
        .STARTUP_WAIT       ("FALSE")
    ) u_mmcm (
        .CLKIN1   (clk100),
        .CLKFBIN  (clkfb_in),
        .CLKFBOUT (clkfb_out),
        .CLKFBOUTB(),
        .CLKOUT0  (clk_mmcm),
        .CLKOUT0B (),
        .CLKOUT1  (), .CLKOUT1B (),
        .CLKOUT2  (), .CLKOUT2B (),
        .CLKOUT3  (), .CLKOUT3B (),
        .CLKOUT4  (),
        .CLKOUT5  (),
        .CLKOUT6  (),
        .LOCKED   (locked),
        .PWRDWN   (1'b0),
        .RST      (1'b0)
    );

    BUFG u_bufg_fb  (.I(clkfb_out), .O(clkfb_in));
    BUFG u_bufg_clk (.I(clk_mmcm),  .O(clk));
`endif

    // -------------------------------------------------------------------------
    // Reset synchroniser
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg rst_s1;
    (* ASYNC_REG = "TRUE" *) reg rst_s2;
    wire rst_async;
    assign rst_async = btnC | ~locked;

    always @(posedge clk or posedge rst_async) begin
        if (rst_async) begin
            rst_s1 <= 1'b1;
            rst_s2 <= 1'b1;
        end else begin
            rst_s1 <= 1'b0;
            rst_s2 <= rst_s1;
        end
    end

    // -------------------------------------------------------------------------
    // System on chip
    // -------------------------------------------------------------------------
    rv16_soc u_soc (
        .clk(clk), .rst(rst_s2),
        .boot_sw(sw[15]),
        .uart_rx(RsRx), .uart_tx(RsTx),
        .sw(sw), .btn({btnD, btnR, btnL, btnU, 1'b0}),
        .led(led), .seg(seg), .dp(dp), .an(an)
    );

endmodule
`default_nettype wire
