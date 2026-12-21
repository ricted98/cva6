// SPDX-License-Identifier: Apache-2.0 WITH SHL-2.1
//
// Description: Rename table - the in-flight producer of every architectural
//              register (32 GPR + 32 FPR), as {producer valid, producer tag}.
//              Written at issue, cleared at commit, restored from the
//              scoreboard on a cancel. Its lookups give the issue stage the
//              producer of each source operand.

`include "common_cells/assertions.svh"

module rename_table #(
    parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
    localparam int unsigned WbPortBits = (CVA6Cfg.NrWbPorts > 1) ? $clog2(CVA6Cfg.NrWbPorts) : 1
) (
    input logic clk_i,
    input logic rst_ni,
    // Clear every binding - CONTROLLER
    input logic flush_i,

    // Allocation at issue - ISSUE_STAGE
    input logic [CVA6Cfg.NrIssuePorts-1:0] alloc_valid_i,
    // Tag of the new entry - SCOREBOARD
    input logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] alloc_tag_i,
    // Destination register - DECODE
    input logic [CVA6Cfg.NrIssuePorts-1:0][ariane_pkg::REG_ADDR_SIZE-1:0] alloc_rd_i,
    // Destination is an FPR - DECODE
    input logic [CVA6Cfg.NrIssuePorts-1:0] alloc_rd_is_fpr_i,
    // Ready time of the new producer - ISSUE_STAGE
    input ariane_pkg::ready_time_t [CVA6Cfg.NrIssuePorts-1:0] alloc_ready_time_i,
    // Write-back port of the new producer - ISSUE_STAGE
    input logic [CVA6Cfg.NrIssuePorts-1:0][WbPortBits-1:0] alloc_wb_port_i,
    // Binding overwritten by the allocation, to be kept in the entry - SCOREBOARD
    output logic [CVA6Cfg.NrIssuePorts-1:0] alloc_prev_producer_valid_o,
    // Tag of the overwritten binding - SCOREBOARD
    output logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] alloc_prev_producer_tag_o,
    // Write-back port of the overwritten binding - SCOREBOARD
    output logic [CVA6Cfg.NrIssuePorts-1:0][WbPortBits-1:0] alloc_prev_producer_wb_port_o,

    // Source registers rs1, rs2, rs3 - SCOREBOARD
    input logic [CVA6Cfg.NrIssuePorts-1:0][2:0][ariane_pkg::REG_ADDR_SIZE-1:0] rs_i,
    // Source is an FPR - ISSUE_STAGE
    input logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rs_is_fpr_i,
    // Source has an in-flight producer - ISSUE_READ_OPERANDS
    output logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rs_producer_valid_o,
    // Tag of that producer - ISSUE_READ_OPERANDS
    output logic [CVA6Cfg.NrIssuePorts-1:0][2:0][CVA6Cfg.TRANS_ID_BITS-1:0] rs_producer_tag_o,
    // That producer's result can be forwarded this cycle - ISSUE_READ_OPERANDS
    output logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rs_producer_ready_o,
    // That producer has an unknown latency - ISSUE_READ_OPERANDS
    output logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rs_producer_unknown_o,
    // Write-back port of that producer - ISSUE_READ_OPERANDS
    output logic [CVA6Cfg.NrIssuePorts-1:0][2:0][WbPortBits-1:0] rs_producer_wb_port_o,
    // That producer's result is in the ROB, no longer on the result bus - ISSUE_READ_OPERANDS
    output logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rs_producer_in_rob_o,

    // Entry cancelled on a mispredict - SCOREBOARD
    input logic cancel_valid_i,
    // Tag of the cancelled entry - SCOREBOARD
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] cancel_tag_i,
    // Its destination register - SCOREBOARD
    input logic [ariane_pkg::REG_ADDR_SIZE-1:0] cancel_rd_i,
    // Its destination is an FPR - SCOREBOARD
    input logic cancel_rd_is_fpr_i,
    // Binding it overwrote, stored at its allocation - SCOREBOARD
    input logic cancel_prev_producer_valid_i,
    // Tag of that binding - SCOREBOARD
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] cancel_prev_producer_tag_i,
    // Write-back port of that binding - SCOREBOARD
    input logic [WbPortBits-1:0] cancel_prev_producer_wb_port_i,

    // Entries still in flight, not cancelled - SCOREBOARD
    input logic [CVA6Cfg.NR_SB_ENTRIES-1:0] still_issued_i,

    // Entry retired - COMMIT_STAGE
    input logic [CVA6Cfg.NrCommitPorts-1:0] commit_valid_i,
    // Its tag - SCOREBOARD
    input logic [CVA6Cfg.NrCommitPorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] commit_tag_i,
    // Its destination register - SCOREBOARD
    input logic [CVA6Cfg.NrCommitPorts-1:0][ariane_pkg::REG_ADDR_SIZE-1:0] commit_rd_i,
    // Its destination is an FPR - SCOREBOARD
    input logic [CVA6Cfg.NrCommitPorts-1:0] commit_rd_is_fpr_i
);

  localparam int unsigned RegAddrBits  = ariane_pkg::REG_ADDR_SIZE;
  localparam int unsigned NumRegisters = 2 ** (RegAddrBits + 1);

  typedef struct packed {
    logic [CVA6Cfg.TRANS_ID_BITS-1:0] producer_tag;
    logic                             producer_valid;
    logic [WbPortBits-1:0]            producer_wb_port;
    ariane_pkg::ready_time_t          ready_time;
    logic                             in_rob;
  } rename_entry_t;

  rename_entry_t [NumRegisters-1:0] entry_d, entry_q;

  logic [ CVA6Cfg.NrIssuePorts-1:0][RegAddrBits:0]                alloc_register;
  logic [ CVA6Cfg.NrIssuePorts-1:0][          2:0][RegAddrBits:0] lookup_register;
  logic [            RegAddrBits:0]                               cancel_register;
  logic [CVA6Cfg.NrCommitPorts-1:0][RegAddrBits:0]                commit_register;
  logic                                                           cancel_prev_producer_commits;
  logic                                                           cancel_prev_producer_live;

  ////////////
  // Lookup //
  ////////////

  for (genvar i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin : gen_issue_port
    assign alloc_register[i] = {alloc_rd_is_fpr_i[i], alloc_rd_i[i]};

    if (i == 0) begin : gen_alloc_prev
      assign alloc_prev_producer_valid_o[i] = entry_q[alloc_register[i]].producer_valid;
      assign alloc_prev_producer_tag_o[i] = entry_q[alloc_register[i]].producer_tag;
      assign alloc_prev_producer_wb_port_o[i] = entry_q[alloc_register[i]].producer_wb_port;
    end else begin : gen_alloc_prev_chain
      // The older slot allocates the same register in the same cycle
      logic same_register_as_older;
      assign same_register_as_older = alloc_valid_i[i-1] &&
          (alloc_register[i] == alloc_register[i-1]);
      assign alloc_prev_producer_valid_o[i] =
          same_register_as_older ? 1'b1 : entry_q[alloc_register[i]].producer_valid;
      assign alloc_prev_producer_tag_o[i] =
          same_register_as_older ? alloc_tag_i[i-1] : entry_q[alloc_register[i]].producer_tag;
      assign alloc_prev_producer_wb_port_o[i] = same_register_as_older ?
          alloc_wb_port_i[i-1] : entry_q[alloc_register[i]].producer_wb_port;
    end

    for (genvar j = 0; j < 3; j++) begin : gen_operand
      assign lookup_register[i][j] = {rs_is_fpr_i[i][j], rs_i[i][j]};
      assign rs_producer_valid_o[i][j] = entry_q[lookup_register[i][j]].producer_valid;
      assign rs_producer_tag_o[i][j] = entry_q[lookup_register[i][j]].producer_tag;
      assign rs_producer_ready_o[i][j] = !entry_q[lookup_register[i][j]].ready_time.unknown &&
          (entry_q[lookup_register[i][j]].ready_time.count == '0);
      assign rs_producer_unknown_o[i][j] = entry_q[lookup_register[i][j]].ready_time.unknown;
      assign rs_producer_wb_port_o[i][j] = entry_q[lookup_register[i][j]].producer_wb_port;
      assign rs_producer_in_rob_o[i][j] = entry_q[lookup_register[i][j]].in_rob;
    end
  end

  for (genvar i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin : gen_commit_port
    assign commit_register[i] = {commit_rd_is_fpr_i[i], commit_rd_i[i]};
  end

  assign cancel_register = {cancel_rd_is_fpr_i, cancel_rd_i};

  ////////////
  // Update //
  ////////////

  // The binding restored by the cancel commits in the same cycle
  always_comb begin : cancel_prev_producer_commits_comb
    cancel_prev_producer_commits = 1'b0;
    for (int unsigned k = 0; k < CVA6Cfg.NrCommitPorts; k++) begin
      if (commit_valid_i[k] && (commit_tag_i[k] == cancel_prev_producer_tag_i)) begin
        cancel_prev_producer_commits = 1'b1;
      end
    end
  end

  // The binding restored by the cancel still names an in-flight producer
  assign cancel_prev_producer_live = cancel_prev_producer_valid_i &&
      still_issued_i[cancel_prev_producer_tag_i] && !cancel_prev_producer_commits;

  // Cancel, then commit, then allocation
  always_comb begin : entry_comb
    entry_d = entry_q;

    // Ready times of known latency count down to zero
    for (int unsigned i = 0; i < NumRegisters; i++) begin
      if (entry_q[i].producer_valid && !entry_q[i].ready_time.unknown) begin
        if (entry_q[i].ready_time.count != '0) begin
          entry_d[i].ready_time.count = entry_q[i].ready_time.count - 1'b1;
        end else begin
          entry_d[i].in_rob = 1'b1;
        end
      end
    end

    if (cancel_valid_i && (entry_q[cancel_register].producer_tag == cancel_tag_i)) begin
      entry_d[cancel_register].producer_tag = cancel_prev_producer_tag_i;
      entry_d[cancel_register].producer_valid = cancel_prev_producer_live;
      entry_d[cancel_register].producer_wb_port = cancel_prev_producer_wb_port_i;
      // The restored producer's ready time was overwritten
      entry_d[cancel_register].ready_time.unknown = 1'b1;
    end

    for (int unsigned i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin
      if (commit_valid_i[i] && (entry_q[commit_register[i]].producer_tag == commit_tag_i[i])) begin
        entry_d[commit_register[i]].producer_valid = 1'b0;
      end
    end

    for (int unsigned i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin
      if (alloc_valid_i[i]) begin
        entry_d[alloc_register[i]].producer_tag     = alloc_tag_i[i];
        entry_d[alloc_register[i]].producer_valid   = 1'b1;
        entry_d[alloc_register[i]].ready_time       = alloc_ready_time_i[i];
        entry_d[alloc_register[i]].producer_wb_port = alloc_wb_port_i[i];
        entry_d[alloc_register[i]].in_rob           = 1'b0;
      end
    end

    // x0 is hardwired
    entry_d[0] = '0;
  end

  for (genvar i = 0; i < NumRegisters; i++) begin : gen_entry
    if (i == 0) begin : gen_entry_x0
      // x0 is hardwired
      assign entry_q[i] = '0;
    end else begin : gen_entry_reg
      always_ff @(posedge clk_i or negedge rst_ni) begin : entry_ff
        if (!rst_ni) begin
          entry_q[i] <= '0;
        end else if (flush_i) begin
          entry_q[i] <= '0;
        end else begin
          entry_q[i] <= entry_d[i];
        end
      end
    end
  end

  ////////////////
  // Assertions //
  ////////////////

  `ASSERT_INIT(NoCvxif_A, !CVA6Cfg.CvxifEn,
               "[rename_table] CV-X-IF changes the destination of an entry after allocation")

  `ASSERT_KNOWN(AllocPrevValidKnown_A, alloc_prev_producer_valid_o)
  `ASSERT_KNOWN(AllocPrevIdKnown_A, alloc_prev_producer_tag_o)
  `ASSERT_KNOWN(AllocPrevWbPortKnown_A, alloc_prev_producer_wb_port_o)
  `ASSERT_KNOWN(RsValidKnown_A, rs_producer_valid_o)
  `ASSERT_KNOWN(RsIdKnown_A, rs_producer_tag_o)
  `ASSERT_KNOWN(RsReadyKnown_A, rs_producer_ready_o)
  `ASSERT_KNOWN(RsUnknownKnown_A, rs_producer_unknown_o)
  `ASSERT_KNOWN(RsWbPortKnown_A, rs_producer_wb_port_o)
  `ASSERT_KNOWN(RsInRobKnown_A, rs_producer_in_rob_o)

  if (CVA6Cfg.NrIssuePorts > 1) begin : gen_cover_chain
    `COVER(AllocChain_C,
           alloc_valid_i[0] && alloc_valid_i[1] && (alloc_register[1] == alloc_register[0]) &&
           (alloc_register[1] != '0))
  end

`ifdef INC_ASSERT
  // A cancel restores the binding it overwrote
  logic cancel_restores_producer;
  assign cancel_restores_producer = cancel_valid_i && cancel_prev_producer_valid_i;

  `COVER(CancelRestoreLive_C, cancel_valid_i && cancel_prev_producer_live)
  `COVER(CancelRestoreRetired_C,
         cancel_restores_producer && !still_issued_i[cancel_prev_producer_tag_i])
  `COVER(CancelRestoreSameCycleCommit_C, cancel_restores_producer && cancel_prev_producer_commits)

  // A commit and an allocation hit the same register in the same cycle
  logic commit_alloc_same_register;
  always_comb begin : commit_alloc_same_register_comb
    commit_alloc_same_register = 1'b0;
    for (int unsigned k = 0; k < CVA6Cfg.NrCommitPorts; k++) begin
      for (int unsigned i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin
        if (commit_valid_i[k] && alloc_valid_i[i] && (commit_register[k] == alloc_register[i]) &&
            (commit_register[k] != '0)) begin
          commit_alloc_same_register = 1'b1;
        end
      end
    end
  end

  `COVER(CommitAllocSame_C, commit_alloc_same_register)
`endif

endmodule
