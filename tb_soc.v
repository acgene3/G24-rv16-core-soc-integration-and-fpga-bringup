`timescale 1ns/1ps
`default_nettype none
`include "rv16_defs.vh"
// =============================================================================
// tb_soc.v -- system testbench for rv16_soc (Task 24, Group G24)
// Runs a program until the TOHOST store (0x80FE) retires or MAX_CYCLES, writes rtl.trace
// (R/S/T lines), prints the UART output, checks the bus protocol and ends with exactly
// one line: PASS or FAIL: <n> errors.
//
// Plusargs: +VCDFULL  +UARTIN=<file>  +BTN_AT=<cycle> +BTN_MASK=<hex>
// Compile with -DNO_PIPE_MONITOR if pipe_monitor.v is not available.
// =============================================================================
module tb_soc;

    parameter IMEM_HEX        = "imem.hex";
    parameter DMEM_HEX        = "dmem.hex";
    parameter MAX_CYCLES      = 2000000;
    parameter PRED_EN         = 1;
    parameter CACHE_EN        = 1;
    parameter RF_IMPL         = "FF";
    parameter DEBOUNCE_CYCLES = 16;
    parameter REFRESH_CYCLES  = 16;
    parameter RTL_TRACE       = "rtl.trace";
    parameter PIPE_LOG        = "pipe.log";
    parameter BAUD_DIV        = `BAUD_DIV_RESET;
    parameter UART_IN_DELAY   = 20000;
    parameter BTN_HOLD        = 400;
    parameter LED_LOG         = 0;
    parameter DRAIN_CYCLES    = 2000;
    parameter DUMP_CYCLES     = 4000;
    parameter UART_DRAIN_MAX  = 150000;

    // -------------------------------------------------------------------------
    // Clock, reset, board inputs
    // -------------------------------------------------------------------------
    reg         clk;
    reg         rst;
    reg         boot_sw;
    reg         uart_rx;
    wire        uart_tx;
    reg  [15:0] sw;
    reg  [4:0]  btn;
    wire [15:0] led;
    wire [6:0]  seg;
    wire        dp;
    wire [3:0]  an;

    initial clk = 1'b0;
    always #10 clk = ~clk;

    initial begin
        rst     = 1'b1;
        boot_sw = 1'b0;
        uart_rx = 1'b1;
        sw      = 16'd0;
        btn     = 5'd0;
        repeat (5) @(posedge clk);
        #1 rst  = 1'b0;
    end

    // -------------------------------------------------------------------------
    // Device under test
    // -------------------------------------------------------------------------
    rv16_soc #(
        .IMEM_HEX(IMEM_HEX), .DMEM_HEX(DMEM_HEX),
        .PRED_EN(PRED_EN), .CACHE_EN(CACHE_EN), .RF_IMPL(RF_IMPL),
        .DEBOUNCE_CYCLES(DEBOUNCE_CYCLES), .REFRESH_CYCLES(REFRESH_CYCLES)
    ) u_soc (
        .clk(clk), .rst(rst), .boot_sw(boot_sw),
        .uart_rx(uart_rx), .uart_tx(uart_tx),
        .sw(sw), .btn(btn),
        .led(led), .seg(seg), .dp(dp), .an(an)
    );

    // -------------------------------------------------------------------------
    // Bus protocol checkers: core bus and the six slave ports
    // -------------------------------------------------------------------------
    wire [31:0] err_core;
    wire [31:0] err_s0, err_s1, err_s2, err_s3, err_s4, err_s5;

    bus_checker #(.NAME("core_bus")) u_chk_core (
        .clk(clk), .rst(rst),
        .req(u_soc.m_req), .we(u_soc.m_we),
        .addr(u_soc.m_addr), .wdata(u_soc.m_wdata), .be(u_soc.m_be),
        .rdata(u_soc.m_rdata), .ready(u_soc.m_ready), .err(u_soc.m_err),
        .error_count(err_core)
    );
    bus_checker #(.NAME("slave0_ram")) u_chk_s0 (
        .clk(clk), .rst(rst),
        .req(u_soc.s_req[0]), .we(u_soc.s_we),
        .addr(u_soc.s_addr), .wdata(u_soc.s_wdata), .be(u_soc.s_be),
        .rdata(u_soc.s0_rdata), .ready(u_soc.s0_ready), .err(1'b0),
        .error_count(err_s0)
    );
    bus_checker #(.NAME("slave1_gpio")) u_chk_s1 (
        .clk(clk), .rst(rst),
        .req(u_soc.s_req[1]), .we(u_soc.s_we),
        .addr(u_soc.s_addr), .wdata(u_soc.s_wdata), .be(u_soc.s_be),
        .rdata(u_soc.s1_rdata), .ready(u_soc.s1_ready), .err(1'b0),
        .error_count(err_s1)
    );
    bus_checker #(.NAME("slave2_uart")) u_chk_s2 (
        .clk(clk), .rst(rst),
        .req(u_soc.s_req[2]), .we(u_soc.s_we),
        .addr(u_soc.s_addr), .wdata(u_soc.s_wdata), .be(u_soc.s_be),
        .rdata(u_soc.s2_rdata), .ready(u_soc.s2_ready), .err(1'b0),
        .error_count(err_s2)
    );
    bus_checker #(.NAME("slave3_timer")) u_chk_s3 (
        .clk(clk), .rst(rst),
        .req(u_soc.s_req[3]), .we(u_soc.s_we),
        .addr(u_soc.s_addr), .wdata(u_soc.s_wdata), .be(u_soc.s_be),
        .rdata(u_soc.s3_rdata), .ready(u_soc.s3_ready), .err(1'b0),
        .error_count(err_s3)
    );
    bus_checker #(.NAME("slave4_intc")) u_chk_s4 (
        .clk(clk), .rst(rst),
        .req(u_soc.s_req[4]), .we(u_soc.s_we),
        .addr(u_soc.s_addr), .wdata(u_soc.s_wdata), .be(u_soc.s_be),
        .rdata(u_soc.s4_rdata), .ready(u_soc.s4_ready), .err(1'b0),
        .error_count(err_s4)
    );
    bus_checker #(.NAME("slave5_mmu")) u_chk_s5 (
        .clk(clk), .rst(rst),
        .req(u_soc.s_req[5]), .we(u_soc.s_we),
        .addr(u_soc.s_addr), .wdata(u_soc.s_wdata), .be(u_soc.s_be),
        .rdata(u_soc.s5_rdata), .ready(u_soc.s5_ready), .err(1'b0),
        .error_count(err_s5)
    );

    wire [31:0] bus_errors;
    assign bus_errors = err_core + err_s0 + err_s1 + err_s2 + err_s3 + err_s4 + err_s5;

    // -------------------------------------------------------------------------
    // Pipeline monitor (pipe.log)
    // -------------------------------------------------------------------------
`ifndef NO_PIPE_MONITOR
    pipe_monitor #(.LOGFILE(PIPE_LOG), .VERBOSE(0)) u_pipe_monitor (
        .clk(clk), .rst(rst),
        .if_pc(u_soc.u_core.if_pc),
        .id_valid(u_soc.u_core.id_valid), .id_pc(u_soc.u_core.id_pc),
        .id_inst(u_soc.u_core.id_inst),
        .ex_valid(u_soc.u_core.ex_valid), .ex_pc(u_soc.u_core.ex_pc),
        .ex_inst(u_soc.u_core.ex_inst),
        .mem_valid(u_soc.u_core.mem_valid), .mem_pc(u_soc.u_core.mem_pc),
        .mem_inst(u_soc.u_core.mem_inst),
        .wb_valid(u_soc.u_core.wb_valid), .wb_pc(u_soc.u_core.wb_pc),
        .wb_inst(u_soc.u_core.wb_inst),
        .load_use(u_soc.u_core.load_use), .md_stall(u_soc.u_core.md_stall),
        .mem_stall(u_soc.u_core.mem_stall),
        .ex_redirect(u_soc.u_core.ex_redirect),
        .trap_take(u_soc.u_core.trap_take), .mret_take(u_soc.u_core.mret_take)
    );
`endif

    // -------------------------------------------------------------------------
    // Trace writer, TOHOST detection, statistics, end of test
    // -------------------------------------------------------------------------
    integer        f_trace;
    integer        cycle;
    integer        retired;
    integer        n_redirect;
    integer        n_load_use;
    integer        n_md_stall;
    integer        n_bus_stall;
    integer        n_trap;
    integer        n_hit;
    integer        n_miss;
    integer        drain;
    reg            tohost_seen;
    reg [15:0]     tohost_val;
    reg [15:0]     tohost_pc;
    reg            finished;
    reg [15:0]     led_prev;

    initial begin
        f_trace     = $fopen(RTL_TRACE, "w");
        cycle       = 0;
        retired     = 0;
        n_redirect  = 0;
        n_load_use  = 0;
        n_md_stall  = 0;
        n_bus_stall = 0;
        n_trap      = 0;
        n_hit       = 0;
        n_miss      = 0;
        drain       = 0;
        tohost_seen = 1'b0;
        tohost_val  = 16'd0;
        tohost_pc   = 16'd0;
        finished    = 1'b0;
        led_prev    = 16'd0;
        $dumpfile("tb_soc.vcd");
        $dumpvars(0, tb_soc);
        if (!$test$plusargs("VCDFULL")) begin
            #(DUMP_CYCLES * 20);
            $dumpoff;
        end
    end

    reg            uart_busy;
    reg            end_req;
    reg            end_timeout;
    integer        idle_cnt;
    integer        wait_cnt;

    // End of test: statistics and verdict
    task end_test;
        input      timeout;
        integer    cpi_x1000;
        integer    fail_n;
        integer    n_err;
        begin
            finished = 1'b1;
            $fclose(f_trace);
            idle_cnt = 0;
            wait_cnt = 0;
            while ((idle_cnt < 12 * BAUD_DIV) && (wait_cnt < UART_DRAIN_MAX)) begin
                @(posedge clk);
                wait_cnt = wait_cnt + 1;
                if ((uart_tx === 1'b1) && !uart_busy) idle_cnt = idle_cnt + 1;
                else                                  idle_cnt = 0;
            end
            if (retired > 0) cpi_x1000 = (cycle * 1000) / retired;
            else             cpi_x1000 = 0;
            $display("");
            $display("STATS cycles=%0d retired=%0d CPI=%0d.%03d redirects=%0d load_use=%0d md_stall=%0d bus_stall=%0d traps=%0d dcache_hit=%0d dcache_miss=%0d bus_errors=%0d",
                     cycle, retired, cpi_x1000 / 1000, cpi_x1000 % 1000, n_redirect,
                     n_load_use, n_md_stall, n_bus_stall, n_trap, n_hit, n_miss, bus_errors);
            n_err = bus_errors;
            if (timeout) begin
                $display("INFO: timeout after %0d cycles, no TOHOST write retired", cycle);
                n_err = n_err + 1;
            end else if (tohost_val != `TOHOST_PASS) begin
                if (tohost_val >= 16'hBAD0) begin
                    fail_n = tohost_val - 16'hBAD0;
                    $display("INFO: the program reported failing test number %0d (TOHOST=%04h)", fail_n, tohost_val);
                end else begin
                    $display("INFO: unexpected TOHOST value %04h", tohost_val);
                end
                n_err = n_err + 1;
            end
            if (bus_errors == 0) $display("T24-5 bus_checker error_count = 0 : PASS");
            else                 $display("T24-5 bus_checker error_count = %0d : FAIL (see BUSCHK lines)", bus_errors);
            if (n_err == 0) $display("PASS");
            else            $display("FAIL: %0d errors", n_err);
            $finish;
        end
    endtask

    initial begin
        uart_busy   = 1'b0;
        end_req     = 1'b0;
        end_timeout = 1'b0;
    end

    always @(posedge clk) begin
        if (!rst && !finished) begin
            cycle       = cycle + 1;
            end_req     = 1'b0;
            end_timeout = 1'b0;

            // ---- R : retired instruction (WB stage) ----
            if (u_soc.rt_valid) begin
                retired = retired + 1;
                if (u_soc.rt_rf_wen && (u_soc.rt_rd != 4'd0))
                    $fdisplay(f_trace, "R %04h %08h x%02d =%04h",
                              u_soc.rt_pc, u_soc.rt_inst, u_soc.rt_rd, u_soc.rt_wdata);
                else
                    $fdisplay(f_trace, "R %04h %08h -", u_soc.rt_pc, u_soc.rt_inst);
                if (tohost_seen && (u_soc.rt_pc == tohost_pc)) end_req = 1'b1;
            end

            if (!end_req) begin
                // ---- S : store completing on the core bus (physical address) ----
                if (u_soc.m_req && u_soc.m_we && u_soc.m_ready) begin
                    $fdisplay(f_trace, "S %04h %1h %04h", u_soc.m_addr, u_soc.m_be, u_soc.m_wdata);
                    if ((u_soc.m_addr == `TOHOST_ADDR) && !tohost_seen) begin
                        tohost_seen = 1'b1;
                        tohost_val  = u_soc.m_wdata;
                        tohost_pc   = u_soc.u_core.mem_pc;
                    end
                end

                // ---- T : trap taken ----
                if (u_soc.tr_take) begin
                    n_trap = n_trap + 1;
                    $fdisplay(f_trace, "T %04h %04h %04h", u_soc.tr_epc, u_soc.tr_cause, u_soc.tr_tval);
                end

                // ---- statistics for the report ----
                if (u_soc.u_core.ex_redirect) n_redirect  = n_redirect + 1;
                if (u_soc.u_core.load_use)    n_load_use  = n_load_use + 1;
                if (u_soc.u_core.md_stall)    n_md_stall  = n_md_stall + 1;
                if (u_soc.u_core.mem_stall)   n_bus_stall = n_bus_stall + 1;
                if (u_soc.dc_stat_hit)        n_hit       = n_hit + 1;
                if (u_soc.dc_stat_miss)       n_miss      = n_miss + 1;

                // ---- optional LED log ----
                if (LED_LOG != 0) begin
                    if (u_soc.gpio_led !== led_prev) begin
                        $display("LED %04h (cycle %0d)", u_soc.gpio_led, cycle);
                        led_prev = u_soc.gpio_led;
                    end
                end

                // ---- end conditions ----
                if (tohost_seen) begin
                    drain = drain + 1;
                    if (drain > DRAIN_CYCLES) end_req = 1'b1;
                end
                if (cycle >= MAX_CYCLES) begin
                    end_req     = 1'b1;
                    end_timeout = !tohost_seen;
                end
            end

            if (end_req) end_test(end_timeout);
        end
    end

    // -------------------------------------------------------------------------
    // UART transmitter monitor: prints what the program sends
    // -------------------------------------------------------------------------
    reg [7:0] ur_byte;
    integer   ur_i;
    initial begin : uart_monitor
        wait (rst == 1'b0);
        forever begin
            @(negedge uart_tx);
            uart_busy = 1'b1;
            repeat (BAUD_DIV / 2) @(posedge clk);
            if (uart_tx == 1'b0) begin
                for (ur_i = 0; ur_i < 8; ur_i = ur_i + 1) begin
                    repeat (BAUD_DIV) @(posedge clk);
                    ur_byte[ur_i] = uart_tx;
                end
                repeat (BAUD_DIV) @(posedge clk);
                $write("%c", ur_byte);
            end
            uart_busy = 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // Optional stimulus: UART RX from a file (+UARTIN=file) and a button press
    // -------------------------------------------------------------------------
    reg [8*256-1:0] uin_name;
    integer         fin;
    integer         uc;
    integer         ub;

    task send_uart_byte;
        input [7:0] b;
        begin
            uart_rx = 1'b0;
            repeat (BAUD_DIV) @(posedge clk);
            for (ub = 0; ub < 8; ub = ub + 1) begin
                uart_rx = b[ub];
                repeat (BAUD_DIV) @(posedge clk);
            end
            uart_rx = 1'b1;
            repeat (BAUD_DIV) @(posedge clk);
        end
    endtask

    initial begin : uart_stimulus
        if ($value$plusargs("UARTIN=%s", uin_name)) begin
            fin = $fopen(uin_name, "r");
            if (fin == 0) begin
                $display("tb_soc: cannot open UART input file");
            end else begin
                wait (rst == 1'b0);
                repeat (UART_IN_DELAY) @(posedge clk);
                uc = $fgetc(fin);
                while (uc != -1) begin
                    send_uart_byte(uc[7:0]);
                    uc = $fgetc(fin);
                end
                $fclose(fin);
            end
        end
    end

    integer btn_at;
    integer btn_mask;
    initial begin : button_stimulus
        if ($value$plusargs("BTN_AT=%d", btn_at)) begin
            if (!$value$plusargs("BTN_MASK=%h", btn_mask)) btn_mask = 2;
            wait (rst == 1'b0);
            repeat (btn_at) @(posedge clk);
            btn = btn_mask[4:0];
            repeat (BTN_HOLD) @(posedge clk);
            btn = 5'd0;
        end
    end

endmodule
`default_nettype wire
