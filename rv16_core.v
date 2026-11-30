`default_nettype none
`include "rv16_defs.vh"
// =============================================================================
// rv16_core.v -- RV16 processor core (Task 24, Group G24)
// Structural top level: instantiates the pipeline modules and wires them together.
// =============================================================================
module rv16_core #(
    parameter PRED_EN = 1,
    parameter RF_IMPL = "FF"
) (
    input  wire        clk,
    input  wire        rst,
    // instruction memory
    output wire [11:0] imem_addr,
    output wire        imem_en,
    input  wire [31:0] imem_rdata,
    // data bus master (physical addresses)
    output wire        m_req,
    output wire        m_we,
    output wire [15:0] m_addr,
    output wire [15:0] m_wdata,
    output wire [1:0]  m_be,
    input  wire [15:0] m_rdata,
    input  wire        m_ready,
    input  wire        m_err,
    // MMU register slave port (bus slave 5)
    input  wire        mmu_s_req,
    input  wire        mmu_s_we,
    input  wire [15:0] mmu_s_addr,
    input  wire [15:0] mmu_s_wdata,
    input  wire [1:0]  mmu_s_be,
    output wire [15:0] mmu_s_rdata,
    output wire        mmu_s_ready,
    // interrupts and debug
    input  wire        irq_timer,
    input  wire        irq_ext,
    input  wire [3:0]  dbg_addr,
    output wire [15:0] dbg_data,
    output wire [1:0]  priv,
    output wire        mmu_en,
    output wire [2:0]  stall_cause,
    // retirement and trap trace
    output wire        rt_valid,
    output wire [15:0] rt_pc,
    output wire [15:0] rt_wdata,
    output wire [31:0] rt_inst,
    output wire        rt_rf_wen,
    output wire [3:0]  rt_rd,
    output wire        tr_take,
    output wire [15:0] tr_epc,
    output wire [15:0] tr_cause,
    output wire [15:0] tr_tval
);

    // -------------------------------------------------------------------------
    // Internal wires
    // -------------------------------------------------------------------------
    // IF stage
    wire [15:0]        if_pc;
    wire               if_valid;
    wire [31:0]        if_inst;
    wire               if_pred_taken;
    wire [15:0]        if_pred_target;
    wire               if_exc;
    wire [3:0]         if_exc_cause;
    wire [15:0]        if_exc_tval;
    wire               bht_taken;
    wire [15:0]        bht_target;
    wire               mmu_fetch_fault;

    // IF/ID register outputs
    wire               id_valid;
    wire [15:0]        id_pc;
    wire [31:0]        id_inst;
    wire               id_pred_taken;
    wire               ifid_exc;
    wire [3:0]         ifid_exc_cause;
    wire [15:0]        ifid_exc_tval;

    // ID stage
    wire [5:0]         id_inst_id;
    wire [3:0]         id_rd;
    wire [3:0]         id_rs1;
    wire [3:0]         id_rs2;
    wire [`CTRL_W-1:0] id_ctrl;
    wire [2:0]         id_imm_type;
    wire               id_uses_rs1;
    wire               id_uses_rs2;
    wire               id_exc;
    wire [3:0]         id_exc_cause;
    wire [15:0]        id_exc_tval;
    wire [15:0]        id_imm;
    wire [15:0]        id_rs1_data;
    wire [15:0]        id_rs2_data;

    // ID/EX register outputs
    wire               ex_valid;
    wire [15:0]        ex_pc;
    wire [31:0]        ex_inst;
    wire               ex_pred_taken;
    wire [`CTRL_W-1:0] ex_ctrl;
    wire [15:0]        ex_imm;
    wire [15:0]        ex_rs1_data;
    wire [15:0]        ex_rs2_data;
    wire [3:0]         ex_rs1;
    wire [3:0]         ex_rs2;
    wire [3:0]         ex_rd;
    wire               idex_exc;
    wire [3:0]         idex_exc_cause;
    wire [15:0]        idex_exc_tval;

    // EX stage
    wire [15:0]        ex_result;
    wire [15:0]        ex_store_data;
    wire               ex_redirect;
    wire [15:0]        ex_redirect_pc;
    wire               md_stall;
    wire               ex_exc;
    wire [3:0]         ex_exc_cause;
    wire [15:0]        ex_exc_tval;
    wire               bht_upd_en;
    wire [15:0]        bht_upd_pc;
    wire               bht_upd_taken;

    // EX/MEM register outputs
    wire               mem_valid;
    wire [15:0]        mem_pc;
    wire [31:0]        mem_inst;
    wire [`CTRL_W-1:0] mem_ctrl;
    wire [15:0]        mem_result;
    wire [15:0]        mem_store_data;
    wire [3:0]         mem_rd;
    wire               mem_exc;
    wire [3:0]         mem_exc_cause;
    wire [15:0]        mem_exc_tval;

    // MEM stage: fields cut out of mem_ctrl (glue table)
    wire               mem_rf_wen;
    wire               mem_is_load;
    wire               mem_is_store;
    wire [1:0]         mem_size;
    wire               mem_uns;
    wire               mem_csr_en;
    wire [1:0]         mem_csr_op;
    wire               mem_mret;
    wire [1:0]         mem_wb_sel;
    wire               mem_csr_valid;
    wire [11:0]        mem_csr_addr;

    // MEM stage: load/store unit <-> MMU
    wire               lsu_req;
    wire               lsu_we;
    wire [15:0]        lsu_addr;
    wire [15:0]        lsu_wdata;
    wire [1:0]         lsu_be;
    wire [15:0]        lsu_rdata;
    wire               lsu_ready;
    wire [15:0]        load_data;
    wire               lsu_misaligned;
    wire               mem_stall;
    wire               mmu_fault;
    wire               mmu_bus_err;

    // MEM stage: CSR file and trap controller
    wire [15:0]        csr_rdata;
    wire               csr_illegal;
    wire               csr_commit;
    wire               mstatus_mie;
    wire [15:0]        mie;
    wire [15:0]        mip;
    wire [15:0]        mtvec;
    wire [15:0]        mepc;
    wire               trap_take;
    wire [15:0]        trap_cause;
    wire [15:0]        trap_tval;
    wire [15:0]        trap_epc;
    wire               mret_take;
    wire               trap_redirect;
    wire [15:0]        trap_redirect_pc;
    wire [15:0]        mem_wdata;

    // WB stage (MEM/WB register outputs)
    wire               wb_valid;
    wire [15:0]        wb_pc;
    wire [31:0]        wb_inst;
    wire [3:0]         wb_rd;
    wire               wb_rf_wen;
    wire [15:0]        wb_wdata;

    // Hazard unit outputs
    wire               pc_en;
    wire               ifid_en;
    wire               ifid_flush;
    wire               idex_en;
    wire               idex_flush;
    wire               exmem_en;
    wire               exmem_flush;
    wire               memwb_en;
    wire               memwb_flush;
    wire               ex_advance;
    wire               ex_kill;

    // Signals that are produced for the testbench but not used inside the core
    // verilator lint_off UNUSED
    wire               id_illegal;
    wire               irq_taken;
    wire               load_use;
    // verilator lint_on UNUSED

    // -------------------------------------------------------------------------
    // Glue assignments (Task 24 glue table)
    // -------------------------------------------------------------------------
    assign mem_rf_wen    = mem_ctrl[`C_RF_WEN];
    assign mem_is_load   = mem_ctrl[`C_MEM_RD];
    assign mem_is_store  = mem_ctrl[`C_MEM_WR];
    assign mem_size      = mem_ctrl[`C_MEM_SIZE];
    assign mem_uns       = mem_ctrl[`C_MEM_UNS];
    assign mem_csr_en    = mem_ctrl[`C_CSR_EN];
    assign mem_csr_op    = mem_ctrl[`C_CSR_OP];
    assign mem_mret      = mem_ctrl[`C_MRET];
    assign mem_wb_sel    = mem_ctrl[`C_WB_SEL];
    assign mem_csr_valid = mem_valid & mem_csr_en;
    assign mem_csr_addr  = mem_inst[31:20];

    // Retirement and trap trace
    assign rt_valid  = wb_valid;
    assign rt_pc     = wb_pc;
    assign rt_wdata  = wb_wdata;
    assign rt_inst   = wb_inst;
    assign rt_rf_wen = wb_rf_wen;
    assign rt_rd     = wb_rd;
    assign tr_take   = trap_take;
    assign tr_epc    = trap_epc;
    assign tr_cause  = trap_cause;
    assign tr_tval   = trap_tval;

    // -------------------------------------------------------------------------
    // IF stage
    // -------------------------------------------------------------------------
    pc_unit u_pc_unit (
        .clk(clk), .rst(rst),
        .pc_en(pc_en),
        .trap_redirect(trap_redirect), .trap_redirect_pc(trap_redirect_pc),
        .ex_redirect(ex_redirect),     .ex_redirect_pc(ex_redirect_pc),
        .pred_taken(if_pred_taken),    .pred_target(if_pred_target),
        .pc(if_pc), .imem_addr(imem_addr), .imem_en(imem_en)
    );

    bht #(.PRED_EN(PRED_EN)) u_bht (
        .clk(clk), .rst(rst),
        .pc(if_pc), .inst(imem_rdata),
        .pred_taken(bht_taken), .pred_target(bht_target),
        .upd_en(bht_upd_en), .upd_pc(bht_upd_pc), .upd_taken(bht_upd_taken)
    );

    if_stage u_if_stage (
        .pc(if_pc), .imem_rdata(imem_rdata),
        .mmu_fetch_fault(mmu_fetch_fault),
        .bht_taken(bht_taken), .bht_target(bht_target),
        .if_valid(if_valid), .if_inst(if_inst),
        .if_pred_taken(if_pred_taken), .if_pred_target(if_pred_target),
        .if_exc(if_exc), .if_exc_cause(if_exc_cause), .if_exc_tval(if_exc_tval)
    );

    pipe_if_id u_pipe_if_id (
        .clk(clk), .rst(rst), .en(ifid_en), .flush(ifid_flush),
        .if_valid(if_valid), .if_pc(if_pc), .if_inst(if_inst),
        .if_pred_taken(if_pred_taken),
        .if_exc(if_exc), .if_exc_cause(if_exc_cause), .if_exc_tval(if_exc_tval),
        .id_valid(id_valid), .id_pc(id_pc), .id_inst(id_inst),
        .id_pred_taken(id_pred_taken),
        .id_exc(ifid_exc), .id_exc_cause(ifid_exc_cause), .id_exc_tval(ifid_exc_tval)
    );

    // -------------------------------------------------------------------------
    // ID stage
    // -------------------------------------------------------------------------
    decoder u_decoder (
        .inst(id_inst), .inst_id(id_inst_id),
        .rd(id_rd), .rs1(id_rs1), .rs2(id_rs2), .illegal(id_illegal)
    );

    control u_control (
        .id_valid(id_valid), .id_inst(id_inst), .id_pc(id_pc),
        .inst_id(id_inst_id), .priv(priv),
        .id_exc_in(ifid_exc), .id_exc_cause_in(ifid_exc_cause),
        .id_exc_tval_in(ifid_exc_tval),
        .id_ctrl(id_ctrl), .imm_type(id_imm_type),
        .uses_rs1(id_uses_rs1), .uses_rs2(id_uses_rs2),
        .id_exc(id_exc), .id_exc_cause(id_exc_cause), .id_exc_tval(id_exc_tval)
    );

    immgen u_immgen (
        .inst(id_inst), .imm_type(id_imm_type), .imm(id_imm)
    );

    regfile #(.IMPL(RF_IMPL)) u_regfile (
        .clk(clk), .rst(rst),
        .ra1(id_rs1), .rd1(id_rs1_data),
        .ra2(id_rs2), .rd2(id_rs2_data),
        .we(wb_rf_wen), .wa(wb_rd), .wd(wb_wdata),
        .dbg_addr(dbg_addr), .dbg_data(dbg_data)
    );

    pipe_id_ex u_pipe_id_ex (
        .clk(clk), .rst(rst), .en(idex_en), .flush(idex_flush),
        .id_valid(id_valid), .id_pc(id_pc), .id_inst(id_inst),
        .id_pred_taken(id_pred_taken), .id_ctrl(id_ctrl), .id_imm(id_imm),
        .id_rs1_data(id_rs1_data), .id_rs2_data(id_rs2_data),
        .id_rs1(id_rs1), .id_rs2(id_rs2), .id_rd(id_rd),
        .id_exc(id_exc), .id_exc_cause(id_exc_cause), .id_exc_tval(id_exc_tval),
        .ex_valid(ex_valid), .ex_pc(ex_pc), .ex_inst(ex_inst),
        .ex_pred_taken(ex_pred_taken), .ex_ctrl(ex_ctrl), .ex_imm(ex_imm),
        .ex_rs1_data(ex_rs1_data), .ex_rs2_data(ex_rs2_data),
        .ex_rs1(ex_rs1), .ex_rs2(ex_rs2), .ex_rd(ex_rd),
        .ex_exc(idex_exc), .ex_exc_cause(idex_exc_cause), .ex_exc_tval(idex_exc_tval)
    );

    // -------------------------------------------------------------------------
    // EX stage
    // -------------------------------------------------------------------------
    ex_stage u_ex_stage (
        .clk(clk), .rst(rst),
        .ex_valid(ex_valid), .ex_pc(ex_pc), .ex_ctrl(ex_ctrl), .ex_imm(ex_imm),
        .ex_rs1_data(ex_rs1_data), .ex_rs2_data(ex_rs2_data),
        .ex_rs1(ex_rs1), .ex_rs2(ex_rs2), .ex_pred_taken(ex_pred_taken),
        .ex_exc_in(idex_exc), .ex_exc_cause_in(idex_exc_cause),
        .ex_exc_tval_in(idex_exc_tval),
        .mem_rd(mem_rd), .mem_rf_wen(mem_rf_wen), .mem_result(mem_result),
        .wb_rd(wb_rd), .wb_rf_wen(wb_rf_wen), .wb_wdata(wb_wdata),
        .ex_advance(ex_advance), .ex_kill(ex_kill),
        .ex_result(ex_result), .ex_store_data(ex_store_data),
        .ex_redirect(ex_redirect), .ex_redirect_pc(ex_redirect_pc),
        .md_stall(md_stall),
        .ex_exc(ex_exc), .ex_exc_cause(ex_exc_cause), .ex_exc_tval(ex_exc_tval),
        .bht_upd_en(bht_upd_en), .bht_upd_pc(bht_upd_pc),
        .bht_upd_taken(bht_upd_taken)
    );

    pipe_ex_mem u_pipe_ex_mem (
        .clk(clk), .rst(rst), .en(exmem_en), .flush(exmem_flush),
        .ex_valid(ex_valid), .ex_pc(ex_pc), .ex_inst(ex_inst), .ex_ctrl(ex_ctrl),
        .ex_result(ex_result), .ex_store_data(ex_store_data), .ex_rd(ex_rd),
        .ex_exc(ex_exc), .ex_exc_cause(ex_exc_cause), .ex_exc_tval(ex_exc_tval),
        .mem_valid(mem_valid), .mem_pc(mem_pc), .mem_inst(mem_inst),
        .mem_ctrl(mem_ctrl), .mem_result(mem_result),
        .mem_store_data(mem_store_data), .mem_rd(mem_rd),
        .mem_exc(mem_exc), .mem_exc_cause(mem_exc_cause), .mem_exc_tval(mem_exc_tval)
    );

    // -------------------------------------------------------------------------
    // MEM stage: lsu, mmu
    // -------------------------------------------------------------------------
    lsu u_lsu (
        .mem_valid(mem_valid), .mem_rd(mem_is_load), .mem_wr(mem_is_store),
        .mem_size(mem_size), .mem_uns(mem_uns),
        .addr(mem_result), .store_data(mem_store_data),
        .bus_req(lsu_req), .bus_we(lsu_we), .bus_addr(lsu_addr),
        .bus_wdata(lsu_wdata), .bus_be(lsu_be),
        .bus_rdata(lsu_rdata), .bus_ready(lsu_ready),
        .load_data(load_data), .misaligned(lsu_misaligned),
        .mem_stall(mem_stall)
    );

    mmu u_mmu (
        .clk(clk), .rst(rst), .priv(priv),
        .fetch_pc(if_pc), .fetch_fault(mmu_fetch_fault),
        .c_req(lsu_req), .c_we(lsu_we), .c_addr(lsu_addr),
        .c_wdata(lsu_wdata), .c_be(lsu_be),
        .c_rdata(lsu_rdata), .c_ready(lsu_ready),
        .fault(mmu_fault), .bus_err(mmu_bus_err),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr),
        .m_wdata(m_wdata), .m_be(m_be),
        .m_rdata(m_rdata), .m_ready(m_ready), .m_err(m_err),
        .s_req(mmu_s_req), .s_we(mmu_s_we), .s_addr(mmu_s_addr),
        .s_wdata(mmu_s_wdata), .s_be(mmu_s_be),
        .s_rdata(mmu_s_rdata), .s_ready(mmu_s_ready),
        .mmu_en(mmu_en)
    );

    // -------------------------------------------------------------------------
    // MEM stage: CSR file, trap controller, write-back multiplexer
    // -------------------------------------------------------------------------
    csr_file u_csr_file (
        .clk(clk), .rst(rst),
        .csr_valid(mem_csr_valid), .csr_addr(mem_csr_addr),
        .csr_op(mem_csr_op), .csr_wdata(mem_result),
        .csr_commit(csr_commit),
        .csr_rdata(csr_rdata), .csr_illegal(csr_illegal),
        .trap_take(trap_take), .trap_cause(trap_cause),
        .trap_tval(trap_tval), .trap_epc(trap_epc),
        .mret_take(mret_take),
        .instret_inc(wb_valid),
        .irq_timer(irq_timer), .irq_ext(irq_ext),
        .priv(priv), .mstatus_mie(mstatus_mie),
        .mie(mie), .mip(mip), .mtvec(mtvec), .mepc(mepc)
    );

    trap_ctrl u_trap_ctrl (
        .mem_valid(mem_valid), .mem_pc(mem_pc),
        .mem_exc(mem_exc), .mem_exc_cause(mem_exc_cause),
        .mem_exc_tval(mem_exc_tval),
        .mem_rd(mem_is_load), .mem_wr(mem_is_store),
        .mem_csr_en(mem_csr_en), .mem_mret(mem_mret),
        .mem_addr(mem_result), .mem_stall(mem_stall),
        .lsu_misaligned(lsu_misaligned), .mmu_fault(mmu_fault),
        .bus_err(mmu_bus_err), .csr_illegal(csr_illegal),
        .priv(priv), .mstatus_mie(mstatus_mie),
        .mie(mie), .mip(mip), .mtvec(mtvec), .mepc(mepc),
        .trap_take(trap_take), .trap_cause(trap_cause),
        .trap_tval(trap_tval), .trap_epc(trap_epc),
        .mret_take(mret_take), .csr_commit(csr_commit),
        .trap_redirect(trap_redirect), .trap_redirect_pc(trap_redirect_pc),
        .irq_taken(irq_taken)
    );

    wb_mux u_wb_mux (
        .wb_sel(mem_wb_sel), .mem_result(mem_result),
        .load_data(load_data), .csr_rdata(csr_rdata),
        .wdata(mem_wdata)
    );

    pipe_mem_wb u_pipe_mem_wb (
        .clk(clk), .rst(rst), .en(memwb_en), .flush(memwb_flush),
        .mem_valid(mem_valid), .mem_pc(mem_pc), .mem_inst(mem_inst),
        .mem_rd(mem_rd), .mem_rf_wen(mem_rf_wen), .mem_wdata(mem_wdata),
        .wb_valid(wb_valid), .wb_pc(wb_pc), .wb_inst(wb_inst),
        .wb_rd(wb_rd), .wb_rf_wen(wb_rf_wen), .wb_wdata(wb_wdata)
    );

    // -------------------------------------------------------------------------
    // Hazard unit: the only driver of pipeline enables and flushes
    // -------------------------------------------------------------------------
    hazard_unit u_hazard_unit (
        .id_valid(id_valid), .id_rs1(id_rs1), .id_rs2(id_rs2),
        .id_uses_rs1(id_uses_rs1), .id_uses_rs2(id_uses_rs2),
        .ex_valid(ex_valid), .ex_rd(ex_rd),
        .ex_rf_wen(ex_ctrl[`C_RF_WEN]), .ex_mem_rd(ex_ctrl[`C_MEM_RD]),
        .ex_csr_en(ex_ctrl[`C_CSR_EN]),
        .ex_redirect(ex_redirect), .md_stall(md_stall), .mem_stall(mem_stall),
        .trap_take(trap_take), .mret_take(mret_take),
        .pc_en(pc_en),
        .ifid_en(ifid_en), .ifid_flush(ifid_flush),
        .idex_en(idex_en), .idex_flush(idex_flush),
        .exmem_en(exmem_en), .exmem_flush(exmem_flush),
        .memwb_en(memwb_en), .memwb_flush(memwb_flush),
        .load_use(load_use), .ex_advance(ex_advance), .ex_kill(ex_kill),
        .stall_cause(stall_cause)
    );

endmodule
`default_nettype wire
