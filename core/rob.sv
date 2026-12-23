// Copyright 2018 ETH Zurich and University of Bologna.
// Copyright and related rights are licensed under the Solderpad Hardware
// License, Version 0.51 (the "License"); you may not use this file except in
// compliance with the License.  You may obtain a copy of the License at
// http://solderpad.org/licenses/SHL-0.51. Unless required by applicable law
// or agreed to in writing, software, hardware and materials distributed under
// this License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
// CONDITIONS OF ANY KIND, either express or implied. See the License for the
// specific language governing permissions and limitations under the License.
//
// Author: Florian Zaruba, ETH Zurich
// Date: 08.04.2017
// Description: Reorder buffer - holds every instruction from allocation to commit, in
//              program order: its state, the rename-table binding it overwrote, the
//              instruction fields the commit stage needs, and its result and exception.

`include "common_cells/assertions.svh"

module rob #(
    parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
    localparam int unsigned WbPortBits = (CVA6Cfg.NrWbPorts > 1) ? $clog2(CVA6Cfg.NrWbPorts) : 1,
    parameter type bp_resolve_t = logic,
    parameter type exception_t = logic,
    parameter type scoreboard_entry_t = logic,
    parameter type forwarding_t = logic,
    parameter type result_bus_t = logic,
    parameter type rs3_len_t = logic
) (
    // Subsystem Clock - SUBSYSTEM
    input  logic                                          clk_i,
    // Asynchronous reset active low - SUBSYSTEM
    input  logic                                          rst_ni,
    // Every entry is allocated - PERF_COUNTERS
    output logic                                          sb_full_o,
    // Prevent from issuing - CONTROLLER
    input  logic                                          flush_unissued_instr_i,
    // Flush every entry - CONTROLLER
    input  logic                                          flush_i,
    // Writeback Handling of CVXIF
    // CVXIF trasaction accepted - ISSUE_READ_OPERANDS
    input  logic                                          x_transaction_accepted_i,
    // CVXIF Issue writeback - ISSUE_READ_OPERANDS
    input  logic                                          x_issue_writeback_i,
    // CVXIF ID - ISSUE_READ_OPERANDS
    input  logic              [CVA6Cfg.TRANS_ID_BITS-1:0] x_id_i,
    // Instructions to commit - COMMIT_STAGE
    output scoreboard_entry_t [CVA6Cfg.NrCommitPorts-1:0] commit_instr_o,
    // Instruction is cancelled - COMMIT_STAGE
    output logic              [CVA6Cfg.NrCommitPorts-1:0] commit_drop_o,
    // Commit acknowledge - COMMIT_STAGE
    input  logic              [CVA6Cfg.NrCommitPorts-1:0] commit_ack_i,

    // Handshake's data with decode stage - ID_STAGE
    input  scoreboard_entry_t [CVA6Cfg.NrIssuePorts-1:0]       decoded_instr_i,
    // instruction value - ID_STAGE
    input  logic              [CVA6Cfg.NrIssuePorts-1:0][31:0] orig_instr_i,
    // Handshake's valid with decode stage - ID_STAGE
    input  logic              [CVA6Cfg.NrIssuePorts-1:0]       decoded_instr_valid_i,
    // Handshake's acknowledge with decode stage - ID_STAGE
    output logic              [CVA6Cfg.NrIssuePorts-1:0]       decoded_instr_ack_o,

    // Entry about the instruction to issue - ISSUE_READ_OPERANDS
    output scoreboard_entry_t [CVA6Cfg.NrIssuePorts-1:0]       issue_instr_o,
    // Instruction to issue - ISSUE_READ_OPERANDS
    output logic              [CVA6Cfg.NrIssuePorts-1:0][31:0] orig_instr_o,
    // Is there an instruction to issue - ISSUE_READ_OPERANDS
    output logic              [CVA6Cfg.NrIssuePorts-1:0]       issue_instr_valid_o,
    // Issue stage acknowledge - ISSUE_READ_OPERANDS
    input  logic              [CVA6Cfg.NrIssuePorts-1:0]       issue_ack_i,
    // Forwarding - ISSUE_READ_OPERANDS
    output forwarding_t                                        fwd_o,

    // Result from branch unit - EX_STAGE
    input bp_resolve_t resolved_branch_i,
    // Tag of the branch resolved - EX_STAGE
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] resolved_trans_id_i,
    // Result bus, one port per writing unit - EX_STAGE
    input result_bus_t [CVA6Cfg.NrWbPorts-1:0] result_bus_i,
    // Cvxif we for writeback - EX_STAGE
    input logic x_we_i,
    // CVXIF destination register - ISSUE_STAGE
    input logic [4:0] x_rd_i,

    // Binding overwritten by each allocated entry, to be stored in it - RENAME_TABLE
    input logic [CVA6Cfg.NrIssuePorts-1:0] prev_producer_valid_i,
    // Tag of that binding - RENAME_TABLE
    input logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] prev_producer_tag_i,
    // Write-back port of that binding - RENAME_TABLE
    input logic [CVA6Cfg.NrIssuePorts-1:0][WbPortBits-1:0] prev_producer_wb_port_i,
    // Entry cancelled on a mispredict - RENAME_TABLE
    output logic cancel_valid_o,
    // Tag of the cancelled entry - RENAME_TABLE
    output logic [CVA6Cfg.TRANS_ID_BITS-1:0] cancel_tag_o,
    // Its destination register - RENAME_TABLE
    output logic [ariane_pkg::REG_ADDR_SIZE-1:0] cancel_rd_o,
    // Its destination is an FPR - RENAME_TABLE
    output logic cancel_rd_is_fpr_o,
    // Binding it overwrote, stored at its allocation - RENAME_TABLE
    output logic cancel_restore_valid_o,
    // Tag of that binding - RENAME_TABLE
    output logic [CVA6Cfg.TRANS_ID_BITS-1:0] cancel_restore_tag_o,
    // Write-back port of that binding - RENAME_TABLE
    output logic [WbPortBits-1:0] cancel_restore_wb_port_o,

    // Entries cancelled by a mispredict, one bit per tag - EX_STAGE
    output logic [CVA6Cfg.NR_SB_ENTRIES-1:0] cancelled_entries_o,

    // Issue pointer - RVFI
    output logic [ CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rvfi_issue_pointer_o,
    // Commit pointer - RVFI
    output logic [CVA6Cfg.NrCommitPorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rvfi_commit_pointer_o
);

  localparam int unsigned NumEntries = CVA6Cfg.NR_SB_ENTRIES;
  localparam int unsigned TagBits = CVA6Cfg.TRANS_ID_BITS;
  localparam int unsigned RegAddrBits = ariane_pkg::REG_ADDR_SIZE;

  // Lifetime of an entry
  typedef struct packed {
    logic allocated;  // holds an instruction, from allocation to commit or flush
    logic cancelled;  // squashed by a mispredict, dropped at commit
    logic completed;  // result and exception written, ready to commit
  } rob_state_t;

  // Rename-table binding the entry overwrote, restored when it is cancelled
  typedef struct packed {
    logic                  rd_is_fpr;
    logic                  prev_producer_valid;
    logic [TagBits-1:0]    prev_producer_tag;
    logic [WbPortBits-1:0] prev_producer_wb_port;
  } rob_rename_t;

  // Instruction, written at allocation
  typedef struct packed {
    logic [CVA6Cfg.VLEN-1:0]                pc;
    ariane_pkg::fu_t                        fu;
    ariane_pkg::fu_op                       op;
    logic [RegAddrBits-1:0]                 rs1;
    logic [RegAddrBits-1:0]                 rs2;
    logic [RegAddrBits-1:0]                 rd;                        // CV-X-IF rewrites it
    logic [CVA6Cfg.VLEN-1:0]                predict_address;           // debug: resolved target
    logic [CVA6Cfg.INSTR_FRAGSIZE_BITS-1:0] fragsize_m1;
    logic                                   is_macro_instr;
    logic                                   is_last_macro_instr;
    logic                                   is_double_rd_macro_instr;
  } rob_instr_t;

  typedef struct packed {
    rob_state_t              state;
    rob_rename_t             rename;
    rob_instr_t              instr;
    logic [CVA6Cfg.XLEN-1:0] result;  // written by the result bus only
    exception_t              ex;      // from decode, then from the result bus
  } rob_entry_t;

  rob_entry_t [NumEntries-1:0] entry_d, entry_q;

  logic [          NumEntries-1:0]                   still_issued;
  logic [CVA6Cfg.NrIssuePorts-1:0]                   issue_full;
  logic [                     1:0][NumEntries/2-1:0] allocated_by_parity;
  logic [CVA6Cfg.NrIssuePorts-1:0]                   allocate;
  logic                                              bmiss;
  logic [             TagBits-1:0]                   after_branch;
  logic [CVA6Cfg.NrIssuePorts-1:0]                   num_issue;
  logic [TagBits-1:0] issue_pointer_d, issue_pointer_q;
  logic [CVA6Cfg.NrIssuePorts:0][TagBits-1:0] issue_pointer;
  logic [CVA6Cfg.NrCommitPorts-1:0][TagBits-1:0] commit_pointer_d, commit_pointer_q;
  logic [$clog2(CVA6Cfg.NrCommitPorts):0] num_commit;

  // Mispredict recovery: the entries younger than the branch are cancelled at once, then the
  // walk restores their rename-table bindings one per cycle, youngest first
  logic walk_active;  // a binding is restored this cycle
  logic walk_active_d;  // the walk goes on after this cycle
  logic walk_active_q;
  logic [TagBits-1:0] walk_pointer_d;  // next entry to restore
  logic [TagBits-1:0] walk_pointer_q;
  logic [TagBits-1:0] walk_last_d;  // oldest entry to restore, after the branch
  logic [TagBits-1:0] walk_last_q;
  logic [TagBits-1:0] walk_entry;  // entry restored this cycle
  logic [TagBits-1:0] speculative_distance;  // entries allocated after the branch

  // Entry as the commit stage and the forwarding logic see it
  function automatic scoreboard_entry_t to_scoreboard_entry(rob_entry_t entry,
                                                            logic [TagBits-1:0] tag);
    scoreboard_entry_t instr;
    instr                          = '0;
    instr.pc                       = entry.instr.pc;
    instr.trans_id                 = tag;
    instr.fu                       = entry.instr.fu;
    instr.op                       = entry.instr.op;
    instr.rs1                      = entry.instr.rs1;
    instr.rs2                      = entry.instr.rs2;
    instr.rd                       = entry.instr.rd;
    instr.result                   = entry.result;
    instr.valid                    = entry.state.completed;
    instr.ex                       = entry.ex;
    instr.bp.predict_address       = entry.instr.predict_address;
    instr.fragsize_m1              = entry.instr.fragsize_m1;
    instr.is_macro_instr           = entry.instr.is_macro_instr;
    instr.is_last_macro_instr      = entry.instr.is_last_macro_instr;
    instr.is_double_rd_macro_instr = entry.instr.is_double_rd_macro_instr;
    return instr;
  endfunction

  ////////////////////
  // Rename support //
  ////////////////////

  always_comb begin : walk_comb
    walk_active    = 1'b0;
    walk_entry     = walk_pointer_q;
    walk_active_d  = walk_active_q;
    walk_pointer_d = walk_pointer_q;
    walk_last_d    = walk_last_q;

    if (!walk_active_q) begin
      if (CVA6Cfg.SpeculativeSb && bmiss && (after_branch != issue_pointer[0])) begin
        walk_active    = 1'b1;
        walk_entry     = TagBits'(issue_pointer[0] - 1'b1);
        walk_pointer_d = TagBits'(issue_pointer[0] - 2'd2);
        walk_last_d    = after_branch;
        walk_active_d  = (after_branch != walk_entry);
      end
    end else begin
      walk_active    = 1'b1;
      walk_pointer_d = TagBits'(walk_pointer_q - 1'b1);
      walk_active_d  = (walk_pointer_q != walk_last_q);
    end

    if (flush_i) begin
      walk_active_d = 1'b0;
    end
  end

  // The entry the walk restores goes to the rename table's cancel port
  assign cancel_valid_o           = walk_active;
  assign cancel_tag_o             = walk_entry;
  assign cancel_rd_o              = entry_q[walk_entry].instr.rd;
  assign cancel_rd_is_fpr_o       = entry_q[walk_entry].rename.rd_is_fpr;
  assign cancel_restore_valid_o   = entry_q[walk_entry].rename.prev_producer_valid;
  assign cancel_restore_tag_o     = entry_q[walk_entry].rename.prev_producer_tag;
  assign cancel_restore_wb_port_o = entry_q[walk_entry].rename.prev_producer_wb_port;

  ///////////////
  // Occupancy //
  ///////////////

  for (genvar i = 0; i < NumEntries; i++) begin : gen_entry_status
    assign still_issued[i] = entry_q[i].state.allocated &&
        !(CVA6Cfg.SpeculativeSb && entry_q[i].state.cancelled);
    assign cancelled_entries_o[i] = CVA6Cfg.SpeculativeSb && entry_q[i].state.allocated &&
        entry_q[i].state.cancelled;
    assign allocated_by_parity[i%2][i/2] = entry_q[i].state.allocated;
  end

  // Full when no entry is free; two issue slots need a free even and a free odd entry
  assign issue_full[0] = (&allocated_by_parity[0]) && (&allocated_by_parity[1]);
  if (CVA6Cfg.SuperscalarEn) begin : gen_issue_full_second
    assign issue_full[1] = (&allocated_by_parity[0]) || (&allocated_by_parity[1]);
  end

  assign sb_full_o = issue_full[0];

  ////////////////////
  // Issue / commit //
  ////////////////////

  always_comb begin : commit_ports
    for (int unsigned i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin
      commit_instr_o[i] = to_scoreboard_entry(entry_q[commit_pointer_q[i]], commit_pointer_q[i]);
      commit_drop_o[i] = entry_q[commit_pointer_q[i]].state.cancelled;
      // A cancelled entry is not dropped while the walk may still restore it
      commit_instr_o[i].valid = entry_q[commit_pointer_q[i]].state.completed &&
          !(entry_q[commit_pointer_q[i]].state.cancelled && walk_active);
    end
  end

  assign issue_pointer[0] = issue_pointer_q;
  for (genvar i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin : gen_issue_pointer
    assign issue_pointer[i+1] = issue_pointer[i] + 1'b1;
  end

  always_comb begin : issue_ports
    issue_instr_o = decoded_instr_i;
    orig_instr_o  = orig_instr_i;
    for (int unsigned i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin
      issue_instr_o[i].trans_id = issue_pointer[i];
      // No issue while the walk restores the rename table
      issue_instr_valid_o[i]    = decoded_instr_valid_i[i] && !issue_full[i] && !walk_active_q;
      decoded_instr_ack_o[i]    = issue_ack_i[i] && !issue_full[i] && !walk_active_q;
    end
  end

  for (genvar i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin : gen_allocate
    assign allocate[i] = decoded_instr_valid_i[i] && decoded_instr_ack_o[i] &&
        !flush_unissued_instr_i;
  end

  /////////////
  // Entries //
  /////////////

  always_comb begin : entry_comb
    entry_d   = entry_q;
    num_issue = '0;

    // Allocation
    for (int unsigned i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin
      if (allocate[i]) begin
        num_issue += 1'b1;
        entry_d[issue_pointer[i]].state = '{
            allocated: 1'b1,
            cancelled: 1'b0,
            completed: decoded_instr_i[i].valid
        };
        entry_d[issue_pointer[i]].rename = '{
            rd_is_fpr: CVA6Cfg.FpPresent && ariane_pkg::is_rd_fpr(decoded_instr_i[i].op),
            prev_producer_valid: prev_producer_valid_i[i],
            prev_producer_tag: prev_producer_tag_i[i],
            prev_producer_wb_port: prev_producer_wb_port_i[i]
        };
        entry_d[issue_pointer[i]].instr = '{
            pc: decoded_instr_i[i].pc,
            fu: decoded_instr_i[i].fu,
            op: decoded_instr_i[i].op,
            rs1: decoded_instr_i[i].rs1,
            rs2: decoded_instr_i[i].rs2,
            rd: decoded_instr_i[i].rd,
            predict_address: CVA6Cfg.DebugEn ? decoded_instr_i[i].bp.predict_address : '0,
            fragsize_m1: decoded_instr_i[i].fragsize_m1,
            is_macro_instr: CVA6Cfg.RVZCMP && decoded_instr_i[i].is_macro_instr,
            is_last_macro_instr: CVA6Cfg.RVZCMP && decoded_instr_i[i].is_last_macro_instr,
            is_double_rd_macro_instr: CVA6Cfg.RVZCMP && decoded_instr_i[i].is_double_rd_macro_instr
        };
        entry_d[issue_pointer[i]].ex = decoded_instr_i[i].ex;
      end
    end

    // Completion without a result
    for (int unsigned i = 0; i < NumEntries; i++) begin
      if ((entry_q[i].instr.fu == ariane_pkg::NONE) && entry_q[i].state.allocated) begin
        entry_d[i].state.completed = 1'b1;
      end
      // A cancelled first Zcmp micro-op is only completed by its last one, which the branch
      // miss kept from issuing: complete it so that the commit stage drops it
      if (CVA6Cfg.SpeculativeSb && CVA6Cfg.RVZCMP && entry_q[i].state.allocated &&
          entry_q[i].state.cancelled && entry_q[i].instr.is_macro_instr &&
          !entry_q[i].instr.is_last_macro_instr) begin
        entry_d[i].state.completed = 1'b1;
      end
    end

    // Write-back
    for (int unsigned i = 0; i < CVA6Cfg.NrWbPorts; i++) begin
      // Results of flushed instructions still in a unit are dropped
      if (result_bus_i[i].valid && entry_q[result_bus_i[i].tag].state.allocated) begin
        if (CVA6Cfg.RVZCMP && entry_q[result_bus_i[i].tag].instr.is_double_rd_macro_instr &&
            entry_q[result_bus_i[i].tag].instr.is_macro_instr) begin
          // The last micro-op completes both; the first one, just before it, waits for it
          if (entry_q[result_bus_i[i].tag].instr.is_last_macro_instr) begin
            entry_d[result_bus_i[i].tag].state.completed = 1'b1;
            entry_d[TagBits'(result_bus_i[i].tag-1'b1)].state.completed = 1'b1;
          end
        end else begin
          entry_d[result_bus_i[i].tag].state.completed = 1'b1;
        end
        entry_d[result_bus_i[i].tag].result = result_bus_i[i].value;
        if (CVA6Cfg.DebugEn) begin
          entry_d[result_bus_i[i].tag].instr.predict_address = resolved_branch_i.target_address;
        end
        if (entry_d[result_bus_i[i].tag].instr.fu == ariane_pkg::CVXIF) begin
          entry_d[result_bus_i[i].tag].instr.rd = x_we_i ? x_rd_i : '0;
        end
        // An exception, or a load data trigger break (timing set, valid clear) that lands on
        // the next instruction
        if (result_bus_i[i].ex.valid || result_bus_i[i].ex.timing) begin
          entry_d[result_bus_i[i].tag].ex = result_bus_i[i].ex;
        end else if (CVA6Cfg.FpPresent &&
                     ((entry_q[result_bus_i[i].tag].instr.fu == ariane_pkg::FPU) ||
                      (entry_q[result_bus_i[i].tag].instr.fu == ariane_pkg::FPU_VEC))) begin
          // The FPU writes its flags in the cause, never a valid exception
          entry_d[result_bus_i[i].tag].ex.cause = result_bus_i[i].ex.cause;
        end
      end
    end

    // Cancel: in the resolve cycle, every entry from after_branch to issue_pointer[0] - 1
    if (walk_active && !walk_active_q) begin
      for (int unsigned i = 0; i < NumEntries; i++) begin
        if (TagBits'(TagBits'(i) - after_branch) < speculative_distance) begin
          entry_d[i].state.cancelled = 1'b1;
          // A cancelled division is aborted and never writes back: complete it for the drop. A
          // multiplication writes back before its entry is free again.
          if (entry_q[i].instr.fu == ariane_pkg::MULT) begin
            entry_d[i].state.completed = 1'b1;
          end
        end
      end
    end

    // Commit
    for (int unsigned i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin
      if (commit_ack_i[i]) begin
        entry_d[commit_pointer_q[i]].state = '0;
      end
    end

    // Flush
    if (flush_i) begin
      for (int unsigned i = 0; i < NumEntries; i++) begin
        entry_d[i].state    = '0;
        entry_d[i].ex.valid = 1'b0;
      end
    end

    // CV-X-IF: an accepted instruction without write-back has no destination
    if (CVA6Cfg.CvxifEn && x_transaction_accepted_i && !x_issue_writeback_i) begin
      entry_d[x_id_i].instr.rd = '0;
    end
  end

  //////////////
  // Pointers //
  //////////////

  assign bmiss = resolved_branch_i.is_mispredict;
  assign after_branch = resolved_trans_id_i + 1'b1;

  if (CVA6Cfg.NrCommitPorts == 2) begin : gen_num_commit_two
    assign num_commit = commit_ack_i[1] + commit_ack_i[0];
  end else begin : gen_num_commit_one
    assign num_commit = commit_ack_i[0];
  end

  assign commit_pointer_d[0] = flush_i ? '0 : commit_pointer_q[0] + TagBits'(num_commit);
  for (genvar k = 1; k < CVA6Cfg.NrCommitPorts; k++) begin : gen_commit_pointer
    assign commit_pointer_d[k] = flush_i ? '0 : commit_pointer_d[0] + TagBits'(k);
  end

  assign issue_pointer_d = flush_i ? '0 : issue_pointer[num_issue];

  assign speculative_distance = TagBits'(issue_pointer[0] - after_branch);

  ////////////////
  // Forwarding //
  ////////////////

  assign fwd_o.still_issued = still_issued;
  assign fwd_o.result_bus = result_bus_i;
  for (genvar i = 0; i < NumEntries; i++) begin : gen_forward_entry
    assign fwd_o.result[i]       = entry_q[i].result;
    assign fwd_o.result_valid[i] = entry_q[i].state.completed && !entry_q[i].ex.valid;
    assign fwd_o.faulted[i]      = entry_q[i].state.completed && entry_q[i].ex.valid;
    assign fwd_o.is_csr[i]       = entry_q[i].instr.fu == ariane_pkg::CSR;
  end

  ///////////////
  // Registers //
  ///////////////

  always_ff @(posedge clk_i or negedge rst_ni) begin : regs
    if (!rst_ni) begin
      entry_q          <= '0;
      commit_pointer_q <= '0;
      issue_pointer_q  <= '0;
      walk_active_q    <= 1'b0;
      walk_pointer_q   <= '0;
      walk_last_q      <= '0;
    end else begin
      entry_q          <= entry_d;
      commit_pointer_q <= commit_pointer_d;
      issue_pointer_q  <= issue_pointer_d;
      walk_active_q    <= walk_active_d;
      walk_pointer_q   <= walk_pointer_d;
      walk_last_q      <= walk_last_d;
    end
  end

  assign rvfi_issue_pointer_o  = issue_pointer[CVA6Cfg.NrIssuePorts-1:0];
  assign rvfi_commit_pointer_o = commit_pointer_q;

  ////////////////
  // Assertions //
  ////////////////

  // issue_instr_o and orig_instr_o pass decode through: wrong-path fetches of uninitialized
  // memory make them X, so they have no known-value assertion
  `ASSERT_KNOWN(SbFullKnown_A, sb_full_o)
  `ASSERT_KNOWN(CommitDropKnown_A, commit_drop_o)
  `ASSERT_KNOWN(DecodedAckKnown_A, decoded_instr_ack_o)
  `ASSERT_KNOWN(IssueValidKnown_A, issue_instr_valid_o)
  `ASSERT_KNOWN(StillIssuedKnown_A, fwd_o.still_issued)
  `ASSERT_KNOWN(ResultValidKnown_A, fwd_o.result_valid)
  `ASSERT_KNOWN(FaultedKnown_A, fwd_o.faulted)
  `ASSERT_KNOWN(IsCsrKnown_A, fwd_o.is_csr)
  `ASSERT_KNOWN(CancelledEntriesKnown_A, cancelled_entries_o)
  `ASSERT_KNOWN(CancelValidKnown_A, cancel_valid_o)
  `ASSERT_KNOWN(RvfiIssuePointerKnown_A, rvfi_issue_pointer_o)
  `ASSERT_KNOWN(RvfiCommitPointerKnown_A, rvfi_commit_pointer_o)
  `ASSERT(CancelKnown_A, cancel_valid_o |-> !$isunknown
                         ({cancel_tag_o, cancel_rd_o, cancel_rd_is_fpr_o, cancel_restore_valid_o,
                           cancel_restore_tag_o, cancel_restore_wb_port_o}), clk_i, !rst_ni)

  // Results and exception details carry load data and addresses, which are X when a load reads
  // uninitialized memory: only the control fields of the commit ports and write-backs are checked
  for (genvar i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin : gen_assert_commit_known
    `ASSERT_KNOWN(CommitInstrKnown_A, {
                  commit_instr_o[i].pc,
                  commit_instr_o[i].trans_id,
                  commit_instr_o[i].fu,
                  commit_instr_o[i].op,
                  commit_instr_o[i].rd,
                  commit_instr_o[i].valid,
                  commit_instr_o[i].ex.valid
                  })
  end

  for (genvar i = 0; i < CVA6Cfg.NrWbPorts; i++) begin : gen_assert_result_bus_known
    `ASSERT(ResultBusKnown_A,
            result_bus_i[i].valid |-> !$isunknown({result_bus_i[i].tag, result_bus_i[i].ex.valid}),
            clk_i, !rst_ni)
  end

  `ASSERT_INIT(NumEntriesPow2_A, NumEntries == 2 ** TagBits,
               "[rob] the number of entries must be a power of two")

  for (genvar i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin : gen_assert_commit
    `ASSERT(CommitCompleted_A, commit_ack_i[i] |-> commit_instr_o[i].valid, clk_i, !rst_ni,
            "[rob] commit acknowledged but the instruction is not completed")
    `ASSERT(NoDropDuringWalk_A,
            walk_active && commit_ack_i[i] |-> !entry_q[commit_pointer_q[i]].state.cancelled, clk_i,
            !rst_ni, "[rob] cancelled entry dropped during the walk")
  end

  for (genvar i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin : gen_assert_issue
    `ASSERT(IssueAckValid_A, issue_ack_i[i] |-> issue_instr_valid_o[i], clk_i, !rst_ni,
            "[rob] issue acknowledged but the instruction is not valid")
  end

  // No two units write back the same entry in one cycle
  for (genvar i = 0; i < CVA6Cfg.NrWbPorts; i++) begin : gen_assert_wb
    for (genvar j = i + 1; j < CVA6Cfg.NrWbPorts; j++) begin : gen_assert_wb_pair
      `ASSERT(UniqueWritebackTag_A,
              result_bus_i[i].valid && result_bus_i[j].valid |->
                  result_bus_i[i].tag != result_bus_i[j].tag,
              clk_i, !rst_ni, "[rob] two units write back the same entry")
    end
  end

  // An entry completed without a result writes no register
  for (genvar i = 0; i < NumEntries; i++) begin : gen_assert_entry
    `ASSERT(NoResultNoDestination_A,
            entry_q[i].state.allocated && (entry_q[i].instr.fu == ariane_pkg::NONE) |->
                (entry_q[i].instr.rd == '0) || entry_q[i].ex.valid,
            clk_i, !rst_ni, "[rob] an entry without a unit has a destination register")
    `ASSERT(NoCancelledAmo_A,
            entry_q[i].state.cancelled |-> !ariane_pkg::is_amo(entry_q[i].instr.op), clk_i, !rst_ni,
            "[rob] a cancelled entry is an AMO")
  end

  // Mispredict recovery
  `ASSERT(NoAllocDuringWalk_A, walk_active |-> (allocate == '0), clk_i, !rst_ni,
          "[rob] allocation during the walk")
  `ASSERT(FlushStopsWalk_A, flush_i |=> !walk_active_q, clk_i, !rst_ni,
          "[rob] walk still running after a flush")
  `ASSERT(NoMispredictDuringWalk_A, walk_active_q |-> !bmiss, clk_i, !rst_ni,
          "[rob] mispredict during the walk")
  `COVER(LongWalk_C, walk_active_q, clk_i, !rst_ni)

endmodule
