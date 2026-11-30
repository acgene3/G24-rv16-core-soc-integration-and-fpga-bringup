`default_nettype none
`include "rv16_defs.vh"
// =============================================================================
// rv16_soc.v -- RV16 system-on-chip (Task 24, Group G24)
// Boot loader, instruction memory, core, system bus, data cache/RAM and peripherals.
// All board outputs (led, seg, dp, an) are registered.
// =============================================================================
module rv16_soc #(
    parameter IMEM_HEX        = "imem.hex",
    parameter DMEM_HEX        = "dmem.hex",
    parameter PRED_EN         = 1,
    parameter CACHE_EN        = 1,
    parameter RF_IMPL         = "FF",
    parameter DEBOUNCE_CYCLES = 500000,
    parameter REFRESH_CYCLES  = 50000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        boot_sw,
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire [15:0] sw,
    input  wire [4:0]  btn,
    output reg  [15:0] led,
    output reg  [6:0]  seg,
    output reg         dp,
    output reg  [3:0]  an
);

    // -------------------------------------------------------------------------
    // Internal wires
    // -------------------------------------------------------------------------
    // boot loader and instruction memory
    wire        core_hold;
    wire        imem_we;
    wire [11:0] imem_waddr;
    wire [31:0] imem_wdata;
    wire        bl_busy;
    wire        bl_done;
    wire        bl_error;
    wire [11:0] imem_addr;
    wire        imem_en;
    wire [31:0] imem_rdata;
    wire        sys_rst;

    // core <-> bus (master side, physical addresses)
    wire        m_req;
    wire        m_we;
    wire [15:0] m_addr;
    wire [15:0] m_wdata;
    wire [1:0]  m_be;
    wire [15:0] m_rdata;
    wire        m_ready;
    wire        m_err;

    // bus slave side (broadcast signals and per-slave returns)
    wire [5:0]  s_req;
    wire        s_we;
    wire [15:0] s_addr;
    wire [15:0] s_wdata;
    wire [1:0]  s_be;
    wire [15:0] s0_rdata;
    wire [15:0] s1_rdata;
    wire [15:0] s2_rdata;
    wire [15:0] s3_rdata;
    wire [15:0] s4_rdata;
    wire [15:0] s5_rdata;
    wire        s0_ready;
    wire        s1_ready;
    wire        s2_ready;
    wire        s3_ready;
    wire        s4_ready;
    wire        s5_ready;
    wire [5:0]  s_ready;

    // data cache <-> data RAM
    wire        ram_req;
    wire        ram_we;
    wire [15:0] ram_addr;
    wire [15:0] ram_wdata;
    wire [1:0]  ram_be;
    wire [15:0] ram_rdata;
    wire        ram_ready;

    // peripherals and interrupts
    wire [15:0] gpio_led;
    wire [6:0]  gpio_seg;
    wire        gpio_dp;
    wire [3:0]  gpio_an;
    wire        irq_gpio;
    wire        irq_uart_rx;
    wire        irq_uart_tx;
    wire        irq_timer;
    wire        irq_ext;
    wire [7:0]  irq_src;

    // core debug port
    wire [3:0]  dbg_addr;
    wire [15:0] dbg_data;

    // Signals that exist for the testbench (read hierarchically by tb_soc), unused in the SoC
    // verilator lint_off UNUSED
    wire [1:0]  core_priv;
    wire        core_mmu_en;
    wire [2:0]  core_stall_cause;
    wire        rt_valid;
    wire [15:0] rt_pc;
    wire [15:0] rt_wdata;
    wire [31:0] rt_inst;
    wire        rt_rf_wen;
    wire [3:0]  rt_rd;
    wire        tr_take;
    wire [15:0] tr_epc;
    wire [15:0] tr_cause;
    wire [15:0] tr_tval;
    wire        dc_stat_hit;
    wire        dc_stat_miss;
    wire        timer_tick;
    // verilator lint_on UNUSED

    // -------------------------------------------------------------------------
    // Reset and interrupt wiring
    // -------------------------------------------------------------------------
    assign sys_rst = rst | core_hold;

    assign irq_src[`IRQ_UART_RX] = irq_uart_rx;
    assign irq_src[`IRQ_UART_TX] = irq_uart_tx;
    assign irq_src[`IRQ_GPIO]    = irq_gpio;
    assign irq_src[7:3]          = 5'b00000;

    assign s_ready = {s5_ready, s4_ready, s3_ready, s2_ready, s1_ready, s0_ready};

    // -------------------------------------------------------------------------
    // Boot loader and instruction memory
    // -------------------------------------------------------------------------
    boot_loader u_boot_loader (
        .clk(clk), .rst(rst),
        .boot_sw(boot_sw), .rx(uart_rx),
        .core_hold(core_hold),
        .imem_we(imem_we), .imem_waddr(imem_waddr), .imem_wdata(imem_wdata),
        .busy(bl_busy), .done(bl_done), .error(bl_error)
    );

    imem #(.INIT_FILE(IMEM_HEX)) u_imem (
        .clk(clk),
        .en(imem_en), .addr(imem_addr), .rdata(imem_rdata),
        .we(imem_we), .waddr(imem_waddr), .wdata(imem_wdata)
    );

    // -------------------------------------------------------------------------
    // Processor core
    // -------------------------------------------------------------------------
    rv16_core #(.PRED_EN(PRED_EN), .RF_IMPL(RF_IMPL)) u_core (
        .clk(clk), .rst(sys_rst),
        .imem_addr(imem_addr), .imem_en(imem_en), .imem_rdata(imem_rdata),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr),
        .m_wdata(m_wdata), .m_be(m_be),
        .m_rdata(m_rdata), .m_ready(m_ready), .m_err(m_err),
        .mmu_s_req(s_req[`SLV_MMU]), .mmu_s_we(s_we), .mmu_s_addr(s_addr),
        .mmu_s_wdata(s_wdata), .mmu_s_be(s_be),
        .mmu_s_rdata(s5_rdata), .mmu_s_ready(s5_ready),
        .irq_timer(irq_timer), .irq_ext(irq_ext),
        .dbg_addr(dbg_addr), .dbg_data(dbg_data),
        .priv(core_priv), .mmu_en(core_mmu_en), .stall_cause(core_stall_cause),
        .rt_valid(rt_valid), .rt_pc(rt_pc), .rt_wdata(rt_wdata),
        .rt_inst(rt_inst), .rt_rf_wen(rt_rf_wen), .rt_rd(rt_rd),
        .tr_take(tr_take), .tr_epc(tr_epc), .tr_cause(tr_cause), .tr_tval(tr_tval)
    );

    // -------------------------------------------------------------------------
    // System bus and slave 0 (data cache + data RAM)
    // -------------------------------------------------------------------------
    bus u_bus (
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr),
        .m_wdata(m_wdata), .m_be(m_be),
        .m_rdata(m_rdata), .m_ready(m_ready), .m_err(m_err),
        .s_req(s_req), .s_we(s_we), .s_addr(s_addr),
        .s_wdata(s_wdata), .s_be(s_be),
        .s0_rdata(s0_rdata), .s1_rdata(s1_rdata), .s2_rdata(s2_rdata),
        .s3_rdata(s3_rdata), .s4_rdata(s4_rdata), .s5_rdata(s5_rdata),
        .s_ready(s_ready)
    );

    dcache #(.ENABLE(CACHE_EN)) u_dcache (
        .clk(clk), .rst(sys_rst), .inv(1'b0),
        .s_req(s_req[`SLV_RAM]), .s_we(s_we), .s_addr(s_addr),
        .s_wdata(s_wdata), .s_be(s_be),
        .s_rdata(s0_rdata), .s_ready(s0_ready),
        .m_req(ram_req), .m_we(ram_we), .m_addr(ram_addr),
        .m_wdata(ram_wdata), .m_be(ram_be),
        .m_rdata(ram_rdata), .m_ready(ram_ready),
        .stat_hit(dc_stat_hit), .stat_miss(dc_stat_miss)
    );

    dmem #(.INIT_FILE(DMEM_HEX)) u_dmem (
        .clk(clk), .rst(sys_rst),
        .req(ram_req), .we(ram_we), .addr(ram_addr),
        .wdata(ram_wdata), .be(ram_be),
        .rdata(ram_rdata), .ready(ram_ready)
    );

    // -------------------------------------------------------------------------
    // Peripherals: slaves 1 to 4 (slave 5 is the MMU inside the core)
    // -------------------------------------------------------------------------
    gpio #(.DEBOUNCE_CYCLES(DEBOUNCE_CYCLES), .REFRESH_CYCLES(REFRESH_CYCLES)) u_gpio (
        .clk(clk), .rst(sys_rst),
        .req(s_req[`SLV_GPIO]), .we(s_we), .addr(s_addr),
        .wdata(s_wdata), .be(s_be),
        .rdata(s1_rdata), .ready(s1_ready),
        .sw(sw), .btn(btn),
        .led(gpio_led), .seg(gpio_seg), .dp(gpio_dp), .an(gpio_an),
        .irq(irq_gpio)
    );

    uart u_uart (
        .clk(clk), .rst(sys_rst),
        .req(s_req[`SLV_UART]), .we(s_we), .addr(s_addr),
        .wdata(s_wdata), .be(s_be),
        .rdata(s2_rdata), .ready(s2_ready),
        .rx(uart_rx), .tx(uart_tx),
        .irq_rx(irq_uart_rx), .irq_tx(irq_uart_tx)
    );

    timer u_timer (
        .clk(clk), .rst(sys_rst),
        .req(s_req[`SLV_TIMER]), .we(s_we), .addr(s_addr),
        .wdata(s_wdata), .be(s_be),
        .rdata(s3_rdata), .ready(s3_ready),
        .irq_timer(irq_timer), .tick(timer_tick)
    );

    intc u_intc (
        .clk(clk), .rst(sys_rst),
        .req(s_req[`SLV_INTC]), .we(s_we), .addr(s_addr),
        .wdata(s_wdata), .be(s_be),
        .rdata(s4_rdata), .ready(s4_ready),
        .irq_src(irq_src), .irq_ext(irq_ext)
    );

    // -------------------------------------------------------------------------
    // Register view on the display (SW14 = 1, register number = SW3..SW0)
    // -------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg [4:0] dbg_sync1;
    (* ASYNC_REG = "TRUE" *) reg [4:0] dbg_sync2;
    always @(posedge clk) begin
        if (rst) begin
            dbg_sync1 <= 5'd0;
            dbg_sync2 <= 5'd0;
        end else begin
            dbg_sync1 <= {sw[14], sw[3:0]};
            dbg_sync2 <= dbg_sync1;
        end
    end
    wire dbg_view;
    assign dbg_view = dbg_sync2[4];
    assign dbg_addr = dbg_sync2[3:0];

    // Digit scanner
    localparam [19:0] SCAN_LAST = REFRESH_CYCLES - 1;
    reg [19:0] scan_cnt;
    reg [1:0]  scan_dig;
    always @(posedge clk) begin
        if (rst) begin
            scan_cnt <= 20'd0;
            scan_dig <= 2'd0;
        end else if (scan_cnt == SCAN_LAST) begin
            scan_cnt <= 20'd0;
            scan_dig <= scan_dig + 2'd1;
        end else begin
            scan_cnt <= scan_cnt + 20'd1;
        end
    end

    reg [3:0] dbg_nib;
    reg [3:0] dbg_an;
    always @* begin
        dbg_nib = dbg_data[3:0];
        dbg_an  = 4'b1110;
        case (scan_dig)
            2'd0:    begin dbg_nib = dbg_data[3:0];   dbg_an = 4'b1110; end
            2'd1:    begin dbg_nib = dbg_data[7:4];   dbg_an = 4'b1101; end
            2'd2:    begin dbg_nib = dbg_data[11:8];  dbg_an = 4'b1011; end
            default: begin dbg_nib = dbg_data[15:12]; dbg_an = 4'b0111; end
        endcase
    end

    // Hex digit to segments {g,f,e,d,c,b,a}, active low
    reg [6:0] dbg_seg;
    always @* begin
        case (dbg_nib)
            4'h0:    dbg_seg = 7'b1000000;
            4'h1:    dbg_seg = 7'b1111001;
            4'h2:    dbg_seg = 7'b0100100;
            4'h3:    dbg_seg = 7'b0110000;
            4'h4:    dbg_seg = 7'b0011001;
            4'h5:    dbg_seg = 7'b0010010;
            4'h6:    dbg_seg = 7'b0000010;
            4'h7:    dbg_seg = 7'b1111000;
            4'h8:    dbg_seg = 7'b0000000;
            4'h9:    dbg_seg = 7'b0010000;
            4'hA:    dbg_seg = 7'b0001000;
            4'hB:    dbg_seg = 7'b0000011;
            4'hC:    dbg_seg = 7'b1000110;
            4'hD:    dbg_seg = 7'b0100001;
            4'hE:    dbg_seg = 7'b0000110;
            default: dbg_seg = 7'b0001110;
        endcase
    end

    // -------------------------------------------------------------------------
    // Board outputs (registered)
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            led <= 16'd0;
            seg <= 7'h7F;
            dp  <= 1'b1;
            an  <= 4'hF;
        end else begin
            if (core_hold) led <= {1'b1, 12'd0, bl_error, bl_done, bl_busy};
            else           led <= gpio_led;
            if (dbg_view) begin
                seg <= dbg_seg;
                dp  <= 1'b1;
                an  <= dbg_an;
            end else begin
                seg <= gpio_seg;
                dp  <= gpio_dp;
                an  <= gpio_an;
            end
        end
    end

endmodule
`default_nettype wire
