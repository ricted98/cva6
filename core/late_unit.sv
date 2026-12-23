// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
//
// Description: Late unit. It executes an ALU op or a branch whose operand comes
//              from a load still in flight. Each entry waits for its load's result on
//              the load write-back port, matched by tag since loads return out
//              of order. The oldest entry holding its data goes through the
//              late ALU and writes back on its own port, so results leave in
//              any order.

`include "common_cells/assertions.svh"

module late_unit #(
    parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
    parameter type fu_data_t = logic,
    parameter type branchpredict_sbe_t = logic,
    parameter type bp_resolve_t = logic,
    parameter type exception_t = logic
) (
    input logic clk_i,
    input logic rst_ni,
    // Empty the queue - CONTROLLER
    input logic flush_i,
    // Virtualization mode state - CSR_REGFILE
    input logic v_i,
    // Debug mode state - CSR_REGFILE
    input logic debug_mode_i,

    // An op enters the queue - ISSUE_STAGE
    input logic valid_i,
    // The op, with the operand known at issue - ISSUE_STAGE
    input fu_data_t fu_data_i,
    // Operand that comes from the load: 0 operand a, 1 operand b - ISSUE_STAGE
    input logic load_operand_i,
    // Tag of that load - ISSUE_STAGE
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] load_tag_i,
    // The queue can take an op issued this cycle, which enters it next cycle - ISSUE_STAGE
    output logic ready_o,
    // PC of the branch entering the queue - ISSUE_STAGE
    input logic [CVA6Cfg.VLEN-1:0] pc_i,
    // Its size in memory, in fragments minus one - ISSUE_STAGE
    input logic [CVA6Cfg.INSTR_FRAGSIZE_BITS-1:0] instr_fragsize_m1_i,
    // Its prediction - ISSUE_STAGE
    input branchpredict_sbe_t branch_predict_i,
    // No late branch is unresolved next cycle - ISSUE_STAGE
    output logic branch_ready_o,

    // Load write-back - LOAD_STORE_UNIT
    input logic load_valid_i,
    // Tag of the load writing back - LOAD_STORE_UNIT
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] load_trans_id_i,
    // Result of the load writing back - LOAD_STORE_UNIT
    input logic [CVA6Cfg.XLEN-1:0] load_result_i,

    // Late result is valid - ISSUE_STAGE
    output logic valid_o,
    // Tag of the late result - ISSUE_STAGE
    output logic [CVA6Cfg.TRANS_ID_BITS-1:0] trans_id_o,
    // Late result - ISSUE_STAGE
    output logic [CVA6Cfg.XLEN-1:0] result_o,
    // The late result is a branch, resolved on resolved_branch_o - EX_STAGE
    output logic branch_valid_o,
    // Resolution of that branch - EX_STAGE
    output bp_resolve_t resolved_branch_o
);

  // Two entries, ordered by one age bit. A larger queue would order its entries with an age matrix.
  localparam int unsigned NrEntries = 2;
  localparam int unsigned IdxBits   = 1;
  localparam int unsigned CountBits = 2;

  typedef struct packed {
    logic valid;  // Holds an op
    logic captured;  // The load's result is in fu_data
    logic load_operand;  // Operand from the load: 0 operand a, 1 operand b
    logic [CVA6Cfg.TRANS_ID_BITS-1:0] load_tag;  // Tag of that load
    fu_data_t fu_data;  // The op, whose load operand is written on capture
    logic [CVA6Cfg.VLEN-1:0] pc;  // Branch: its PC
    logic [CVA6Cfg.INSTR_FRAGSIZE_BITS-1:0] instr_fragsize_m1;  // Branch: its size
    branchpredict_sbe_t branch_predict;  // Branch: its prediction
  } entry_t;

  entry_t [NrEntries-1:0] entry_d, entry_q;
  logic [NrEntries-1:0] entry_valid;
  logic [NrEntries-1:0] entry_captured;
  logic [NrEntries-1:0] entry_is_branch;

  // Allocation of the op entering the queue
  logic [  IdxBits-1:0] alloc_idx;

  // Selection of the oldest entry holding its data
  logic [NrEntries-1:0] grant;  // One-hot: the entry issued to the late ALU
  logic                 issue_valid;
  logic [  IdxBits-1:0] issue_idx;

  for (genvar k = 0; k < NrEntries; k++) begin : gen_entry_state
    assign entry_valid[k] = entry_q[k].valid;
    assign entry_captured[k] = entry_q[k].valid && entry_q[k].captured;
    assign entry_is_branch[k] = entry_q[k].valid &&
        (entry_q[k].fu_data.fu == ariane_pkg::CTRL_FLOW);
  end

  ///////////
  // Queue //
  ///////////

  // Number of valid entries
  logic [CountBits-1:0] count_d, count_q;

  // Ready while an entry is free next cycle
  assign ready_o = (count_d != NrEntries);

  // No branch is in the queue next cycle: none enters now, and none stays in an entry
  assign branch_ready_o = !(valid_i && (fu_data_i.fu == ariane_pkg::CTRL_FLOW)) &&
      ((entry_is_branch & ~grant) == '0);

  always_comb begin : count_comb
    count_d = count_q;
    case ({
      valid_i, issue_valid
    })
      2'b01:   count_d = count_q - 1'b1;
      2'b10:   count_d = count_q + 1'b1;
      default: ;
    endcase
    if (flush_i) begin
      count_d = '0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin : count_regs
    if (!rst_ni) begin
      count_q <= '0;
    end else begin
      count_q <= count_d;
    end
  end

  /////////
  // Age //
  /////////

  // Entry 0 is older than entry 1
  logic entry0_older_d, entry0_older_q;

  // The entry allocated is younger than the other one
  assign entry0_older_d = valid_i ? (alloc_idx == 1'b1) : entry0_older_q;

  always_ff @(posedge clk_i or negedge rst_ni) begin : age_reg
    if (!rst_ni) begin
      entry0_older_q <= 1'b0;
    end else begin
      entry0_older_q <= entry0_older_d;
    end
  end

  // Selection: a captured entry with no older captured entry
  assign grant[0] = entry_captured[0] && !(entry_captured[1] && !entry0_older_q);
  assign grant[1] = entry_captured[1] && !(entry_captured[0] && entry0_older_q);

  assign issue_valid = |grant;
  assign issue_idx = grant[1];

  assign alloc_idx = entry_valid[0];

  always_comb begin : queue_comb
    entry_d = entry_q;

    // TODO: Optionally let a branch wait for a late op. An entry then compares its tag also with the
    // late result (valid_o, trans_id_o, result_o), both while it waits and as it enters, and the
    // issue stage sends late a branch whose producer is on LATE_WB.
    for (int unsigned i = 0; i < NrEntries; i++) begin
      // Wakeup
      if (entry_q[i].valid && !entry_q[i].captured && load_valid_i &&
            (entry_q[i].load_tag == load_trans_id_i)) begin
        entry_d[i].captured = 1'b1;
        if (entry_q[i].load_operand) begin
          entry_d[i].fu_data.operand_b = load_result_i;
        end else begin
          entry_d[i].fu_data.operand_a = load_result_i;
        end
      end
    end

    // The granted entry leaves for the late ALU
    if (issue_valid) begin
      entry_d[issue_idx].valid = 1'b0;
    end

    // Allocation
    if (valid_i) begin
      entry_d[alloc_idx].valid             = 1'b1;
      entry_d[alloc_idx].load_operand      = load_operand_i;
      entry_d[alloc_idx].load_tag          = load_tag_i;
      entry_d[alloc_idx].fu_data           = fu_data_i;
      entry_d[alloc_idx].pc                = pc_i;
      entry_d[alloc_idx].instr_fragsize_m1 = instr_fragsize_m1_i;
      entry_d[alloc_idx].branch_predict    = branch_predict_i;
      entry_d[alloc_idx].captured          = load_valid_i && (load_trans_id_i == load_tag_i);
      if (load_operand_i) begin
        entry_d[alloc_idx].fu_data.operand_b = load_result_i;
      end else begin
        entry_d[alloc_idx].fu_data.operand_a = load_result_i;
      end
    end

    // A flush frees every entry
    if (flush_i) begin
      for (int unsigned i = 0; i < NrEntries; i++) begin
        entry_d[i].valid = 1'b0;
      end
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin : queue_regs
    if (!rst_ni) begin
      entry_q <= '0;
    end else begin
      entry_q <= entry_d;
    end
  end

  //////////////
  // Late ALU //
  //////////////
  fu_data_t                    alu_data;
  logic     [CVA6Cfg.XLEN-1:0] alu_result;
  logic                        alu_branch_res;

  assign alu_data = entry_q[issue_idx].fu_data;

  alu #(
      .CVA6Cfg  (CVA6Cfg),
      .HasBranch(1'b1),
      .fu_data_t(fu_data_t)
  ) i_late_alu (
      .clk_i,
      .rst_ni,
      .fu_data_i       (alu_data),
      .fu_data_cpop_i  (alu_data),
      .result_o        (alu_result),
      .alu_branch_res_o(alu_branch_res)
  );

  /////////////////
  // Late branch //
  /////////////////
  logic [CVA6Cfg.VLEN-1:0] branch_result;  // Link value

  assign branch_valid_o = |(grant & entry_is_branch);

  branch_unit #(
      .CVA6Cfg            (CVA6Cfg),
      .bp_resolve_t       (bp_resolve_t),
      .branchpredict_sbe_t(branchpredict_sbe_t),
      .exception_t        (exception_t),
      .fu_data_t          (fu_data_t)
  ) i_late_branch_unit (
      .clk_i,
      .rst_ni,
      .v_i,
      .debug_mode_i,
      .fu_data_i          (alu_data),
      .pc_i               (entry_q[issue_idx].pc),
      .is_zcmt_i          (1'b0),
      .instr_fragsize_m1_i(entry_q[issue_idx].instr_fragsize_m1),
      .branch_valid_i     (branch_valid_o),
      .branch_comp_res_i  (alu_branch_res),
      .branch_result_o    (branch_result),
      .branch_predict_i   (entry_q[issue_idx].branch_predict),
      .resolved_branch_o,
      .resolve_branch_o   (  /* Unconnected */),
      .branch_exception_o (  /* Unconnected */)
  );

  assign valid_o    = issue_valid;
  assign trans_id_o = alu_data.trans_id;
  assign result_o   = branch_valid_o ? CVA6Cfg.XLEN'(branch_result) : alu_result;

  ////////////////
  // Assertions //
  ////////////////

  // Without compressed instructions a branch may raise a misaligned target exception, which has no
  // path from the late unit.
  `ASSERT_INIT(NoBranchException_A, CVA6Cfg.RVC)

  `ASSERT_KNOWN(ReadyKnown_A, ready_o)
  `ASSERT_KNOWN(BranchReadyKnown_A, branch_ready_o)
  `ASSERT_KNOWN(BranchValidKnown_A, branch_valid_o)
  `ASSERT_KNOWN(ValidKnown_A, valid_o)
  `ASSERT_KNOWN_IF(TransIdKnown_A, trans_id_o, valid_o)
  `ASSERT_KNOWN_IF(ResultKnown_A, result_o, valid_o)

  // The issue stage sends an op only when the queue can take it.
  `ASSERT(EnterWhenReady_A, valid_i |-> $past(ready_o))
  // At most one late branch is unresolved.
  `ASSERT(BranchEnterWhenReady_A, valid_i && (fu_data_i.fu == ariane_pkg::CTRL_FLOW) |-> $past
                                  (branch_ready_o))
  `ASSERT(EnterFreeEntry_A, valid_i |-> !entry_q[alloc_idx].valid)
  // An op leaves only with its load's result.
  `ASSERT(IssueCaptured_A, issue_valid |-> entry_q[issue_idx].valid && entry_q[issue_idx].captured)
  `ASSERT(FlushEmpties_A, flush_i |=> entry_valid == '0)
  // At most one entry is issued, and only a captured one.
  `ASSERT(GrantOneHot_A, $onehot0(grant))
  `ASSERT(GrantCaptured_A, (grant & ~entry_captured) == '0)

  `COVER(Full_C, &entry_valid)
  `COVER(BranchMispredict_C, branch_valid_o && resolved_branch_o.is_mispredict)
  `COVER(WakeOnEnter_C, valid_i && load_valid_i && (load_trans_id_i == load_tag_i))

`ifdef INC_ASSERT
  // The count matches the valid entries
  `ASSERT(CountValid_A, int'(count_q) == $countones(entry_valid))

  // Every op that enters leaves once: one bit per tag, set on entry and cleared on the result.
  logic [CVA6Cfg.NR_SB_ENTRIES-1:0] pending_d, pending_q;

  always_comb begin : pending_comb
    pending_d = pending_q;
    if (valid_o) begin
      pending_d[trans_id_o] = 1'b0;
    end
    if (valid_i) begin
      pending_d[fu_data_i.trans_id] = 1'b1;
    end
    if (flush_i) begin
      pending_d = '0;
    end
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin : pending_regs
    if (!rst_ni) begin
      pending_q <= '0;
    end else begin
      pending_q <= pending_d;
    end
  end

  `ASSERT(EnterOnce_A, valid_i |-> !pending_q[fu_data_i.trans_id])
  `ASSERT(LeaveOnce_A, valid_o |-> pending_q[trans_id_o])

  // Program order of the entries: a sequence number per entry, written on allocation.
  logic [31:0] seq_cnt_q;
  logic [NrEntries-1:0][31:0] seq_q;
  logic issue_oldest, issue_not_first;

  always_ff @(posedge clk_i or negedge rst_ni) begin : seq_regs
    if (!rst_ni) begin
      seq_cnt_q <= '0;
      seq_q     <= '0;
    end else if (valid_i) begin
      seq_cnt_q        <= seq_cnt_q + 32'd1;
      seq_q[alloc_idx] <= seq_cnt_q;
    end
  end

  always_comb begin : issue_order
    issue_oldest    = 1'b1;
    issue_not_first = 1'b0;
    for (int unsigned k = 0; k < NrEntries; k++) begin
      if (entry_q[k].valid && (seq_q[k] < seq_q[issue_idx])) begin
        issue_not_first = 1'b1;
        if (entry_q[k].captured) begin
          issue_oldest = 1'b0;
        end
      end
    end
  end

  // The oldest entry holding its data goes first. A younger entry may pass an older one still
  // waiting for its load.
  `ASSERT(IssueOldestReady_A, issue_valid |-> issue_oldest)
  `COVER(IssuePastWaiting_C, issue_valid && issue_not_first)
`endif

endmodule
