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
// Date: 21.05.2017
// Description: Issue stage dispatches instructions to the FUs and keeps track of them
//              in a scoreboard like data-structure.

`include "common_cells/assertions.svh"

module issue_stage
  import ariane_pkg::*;
#(
    parameter config_pkg::cva6_cfg_t CVA6Cfg = config_pkg::cva6_cfg_empty,
    parameter type bp_resolve_t = logic,
    parameter type branchpredict_sbe_t = logic,
    parameter type exception_t = logic,
    parameter type fu_data_t = logic,
    parameter type scoreboard_entry_t = logic,
    parameter type result_bus_t = logic,
    parameter type x_issue_req_t = logic,
    parameter type x_issue_resp_t = logic,
    parameter type x_register_t = logic,
    parameter type x_commit_t = logic,
    parameter type regfile_inputs_t = logic
) (
    // Subsystem Clock - SUBSYSTEM
    input logic clk_i,
    // Asynchronous reset active low - SUBSYSTEM
    input logic rst_ni,
    // Is scoreboard full - PERF_COUNTERS
    output logic sb_full_o,
    // Prevent from issuing - CONTROLLER
    input logic flush_unissued_instr_i,
    // Flush whole scoreboard - CONTROLLER
    input logic flush_i,
    // Handshake's data with decode stage - ID_STAGE
    input scoreboard_entry_t [CVA6Cfg.NrIssuePorts-1:0] decoded_instr_i,
    input scoreboard_entry_t [CVA6Cfg.NrIssuePorts-1:0] decoded_instr_i_prev,
    // instruction value - ID_STAGE
    input logic [CVA6Cfg.NrIssuePorts-1:0][31:0] orig_instr_i,
    // Handshake's valid with decode stage - ID_STAGE
    input logic [CVA6Cfg.NrIssuePorts-1:0] decoded_instr_valid_i,
    // Is instruction a control flow instruction - ID_STAGE
    input logic [CVA6Cfg.NrIssuePorts-1:0] is_ctrl_flow_i,
    // Handshake's acknowledge with decode stage - ID_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] decoded_instr_ack_o,
    // rs1 forwarding - EX_STAGE
    output [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.VLEN-1:0] rs1_forwarding_o,
    // rs2 forwarding - EX_STAGE
    output [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.VLEN-1:0] rs2_forwarding_o,
    // FU data useful to execute instruction - EX_STAGE
    output fu_data_t [CVA6Cfg.NrIssuePorts-1:0] fu_data_o,
    // ALU to ALU bypass control - EX_STAGE
    output alu_bypass_t alu_bypass_o,
    // Program Counter - EX_STAGE
    output logic [CVA6Cfg.VLEN-1:0] pc_o,
    // Is zcmt instruction - EX_STAGE
    output logic is_zcmt_o,
    // Size of the instruction in memory, in fragments minus one - EX_STAGE
    output logic [CVA6Cfg.INSTR_FRAGSIZE_BITS-1:0] instr_fragsize_m1_o,
    // Transformed trap instruction - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0][31:0] tinst_o,
    // Fixed Latency Unit is ready - EX_STAGE
    input logic flu_ready_i,
    // ALU output is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] alu_valid_o,
    // AES output is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] aes_valid_o,
    // Branch unit is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] branch_valid_o,
    // Information of branch prediction - EX_STAGE
    output branchpredict_sbe_t branch_predict_o,
    // Signaling that we resolved the branch - EX_STAGE
    input logic resolve_branch_i,
    // Load store unit FU is ready - EX_STAGE
    input logic lsu_ready_i,
    // Load store unit FU is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] lsu_valid_o,
    // Mult FU is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] mult_valid_o,
    // FPU FU is ready - EX_STAGE
    input logic fpu_ready_i,
    // FPU early valid - EX_STAGE
    input logic fpu_early_valid_i,
    // FPU FU is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] fpu_valid_o,
    // FPU fmt field - EX_STAGE
    output logic [1:0] fpu_fmt_o,
    // FPU rm field - EX_STAGE
    output logic [2:0] fpu_rm_o,
    // ALU2 FU is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] alu2_valid_o,
    // The late unit can take an op issued this cycle - EX_STAGE
    input logic late_ready_i,
    // No late branch is unresolved next cycle - EX_STAGE
    input logic late_branch_ready_i,
    // Late unit op is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] late_valid_o,
    // Operand of the late op that comes from a load: 0 operand a, 1 operand b - EX_STAGE
    output logic late_load_operand_o,
    // Tag of that load - EX_STAGE
    output logic [CVA6Cfg.TRANS_ID_BITS-1:0] late_load_tag_o,
    // CSR is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] csr_valid_o,
    // CVXIF FU is valid - EX_STAGE
    output logic [CVA6Cfg.NrIssuePorts-1:0] xfu_valid_o,
    // CVXIF is FU ready - EX_STAGE
    input logic xfu_ready_i,
    // CVXIF offloader instruction value - EX_STAGE
    output logic [31:0] x_off_instr_o,
    // CVA6 Hart ID - SUBSYSTEM
    input logic [CVA6Cfg.XLEN-1:0] hart_id_i,
    // CVXIF Issue interface - EX_STAGE
    input logic x_issue_ready_i,
    // CVXIF Issue interface response - EX_STAGE
    input x_issue_resp_t x_issue_resp_i,
    // CVXIF Issue interface valid - EX_STAGE
    output logic x_issue_valid_o,
    // CVXIF Issue interface request - EX_STAGE
    output x_issue_req_t x_issue_req_o,
    // CVXIF Register interface - EX_STAGE
    input logic x_register_ready_i,
    // CVXIF register interface valid - EX_STAGE
    output logic x_register_valid_o,
    // CVXIF register interface - EX_STAGE
    output x_register_t x_register_o,
    // CVXIF Commit interface - EX_STAGE
    output logic x_commit_valid_o,
    // CVXIF Commit interface - EX_STAGE
    output x_commit_t x_commit_o,
    // CVXIF Transaction rejected -> instruction is illegal - EX_STAGE
    output logic x_transaction_rejected_o,
    // Result from branch unit - EX_STAGE
    input bp_resolve_t resolved_branch_i,
    // Tag of the branch resolved - EX_STAGE
    input logic [CVA6Cfg.TRANS_ID_BITS-1:0] resolved_trans_id_i,
    // Result bus, one port per writing unit - EX_STAGE
    input result_bus_t [CVA6Cfg.NrWbPorts-1:0] result_bus_i,
    // CVXIF write enable - EX_STAGE
    input logic x_we_i,
    // CVXIF destination register - EX_STAGE
    input logic [4:0] x_rd_i,
    // Destination register in register file - COMMIT_STAGE
    input logic [CVA6Cfg.NrCommitPorts-1:0][4:0] waddr_i,
    // Value to write to register file - COMMIT_STAGE
    input logic [CVA6Cfg.NrCommitPorts-1:0][CVA6Cfg.XLEN-1:0] wdata_i,
    // GPR write enable - COMMIT_STAGE
    input logic [CVA6Cfg.NrCommitPorts-1:0] we_gpr_i,
    // FPR write enable - COMMIT_STAGE
    input logic [CVA6Cfg.NrCommitPorts-1:0] we_fpr_i,
    // Instructions to commit - COMMIT_STAGE
    output scoreboard_entry_t [CVA6Cfg.NrCommitPorts-1:0] commit_instr_o,
    // Instruction is cancelled - COMMIT_STAGE
    output logic [CVA6Cfg.NrCommitPorts-1:0] commit_drop_o,
    // Entries cancelled by a mispredict, one bit per tag - EX_STAGE
    output logic [CVA6Cfg.NR_SB_ENTRIES-1:0] cancelled_entries_o,
    // Commit acknowledge - COMMIT_STAGE
    input logic [CVA6Cfg.NrCommitPorts-1:0] commit_ack_i,
    // Issue stall - PERF_COUNTERS
    output logic stall_issue_o,
    // Information dedicated to RVFI - RVFI
    output logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rvfi_issue_pointer_o,
    // Information dedicated to RVFI - RVFI
    output logic [CVA6Cfg.NrCommitPorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rvfi_commit_pointer_o,
    // Information dedicated to RVFI - RVFI
    output logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.XLEN-1:0] rvfi_rs1_o,
    // Information dedicated to RVFI - RVFI
    output logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.XLEN-1:0] rvfi_rs2_o,
    // Original instruction bits for AES
    output logic [5:0] orig_instr_aes_bits,
    // DCLS
    input logic [CVA6Cfg.NrRgprPorts-1:0][CVA6Cfg.XLEN-1:0] dcls_common_regfile_data_i,
    output regfile_inputs_t dcls_common_regfile_ctrl_o
);
  // ---------------------------------------------------
  // Scoreboard (SB) <-> Issue and Read Operands (IRO)
  // ---------------------------------------------------
  typedef logic [(CVA6Cfg.NrRgprPorts == 3 ? CVA6Cfg.XLEN : CVA6Cfg.FLen)-1:0] rs3_len_t;
  typedef struct packed {
    logic [CVA6Cfg.NR_SB_ENTRIES-1:0]                   still_issued;
    result_bus_t [CVA6Cfg.NrWbPorts-1:0]                result_bus;
    logic [CVA6Cfg.NR_SB_ENTRIES-1:0][CVA6Cfg.XLEN-1:0] result;
    logic [CVA6Cfg.NR_SB_ENTRIES-1:0]                   result_valid;
    logic [CVA6Cfg.NR_SB_ENTRIES-1:0]                   faulted;
    logic [CVA6Cfg.NR_SB_ENTRIES-1:0]                   is_csr;
  } forwarding_t;

  forwarding_t                                        fwd;
  scoreboard_entry_t [CVA6Cfg.NrIssuePorts-1:0]       issue_instr_sb_iro;
  logic              [CVA6Cfg.NrIssuePorts-1:0][31:0] orig_instr_sb_iro;
  logic              [CVA6Cfg.NrIssuePorts-1:0]       issue_instr_valid_sb_iro;
  logic              [CVA6Cfg.NrIssuePorts-1:0]       issue_ack_iro_sb;

  logic x_transaction_accepted_iro_sb, x_issue_writeback_iro_sb;
  logic [CVA6Cfg.TRANS_ID_BITS-1:0] x_id_iro_sb;

  logic [CVA6Cfg.NrIssuePorts-1:0] rename_alloc_valid;
  logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rename_alloc_tag;
  logic [CVA6Cfg.NrIssuePorts-1:0][ariane_pkg::REG_ADDR_SIZE-1:0] rename_alloc_rd;
  logic [CVA6Cfg.NrIssuePorts-1:0] rename_alloc_rd_is_fpr;
  ariane_pkg::ready_time_t [CVA6Cfg.NrIssuePorts-1:0] rename_alloc_ready_time;
  logic [CVA6Cfg.NrIssuePorts-1:0] rename_alloc_prev_producer_valid;
  logic [CVA6Cfg.NrIssuePorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rename_alloc_prev_producer_tag;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0][ariane_pkg::REG_ADDR_SIZE-1:0] rename_rs;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rename_rs_is_fpr;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rename_rs_producer_valid;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0][CVA6Cfg.TRANS_ID_BITS-1:0] rename_rs_producer_tag;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rename_rs_producer_ready;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rename_rs_producer_unknown;
  localparam int unsigned WbPortBits = (CVA6Cfg.NrWbPorts > 1) ? $clog2(CVA6Cfg.NrWbPorts) : 1;
  logic [CVA6Cfg.NrIssuePorts-1:0][WbPortBits-1:0] rename_alloc_wb_port;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0][WbPortBits-1:0] rename_rs_producer_wb_port;
  logic [CVA6Cfg.NrIssuePorts-1:0][2:0] rename_rs_producer_in_rob;
  logic [CVA6Cfg.NrIssuePorts-1:0] use_alu2_iro;
  logic [CVA6Cfg.NrIssuePorts-1:0] use_late_iro;
  logic [CVA6Cfg.NrIssuePorts-1:0][WbPortBits-1:0] rename_alloc_prev_producer_wb_port;
  logic [WbPortBits-1:0] rename_cancel_prev_producer_wb_port;
  logic rename_cancel_valid;
  logic [CVA6Cfg.TRANS_ID_BITS-1:0] rename_cancel_tag;
  logic [ariane_pkg::REG_ADDR_SIZE-1:0] rename_cancel_rd;
  logic rename_cancel_rd_is_fpr;
  logic rename_cancel_prev_producer_valid;
  logic [CVA6Cfg.TRANS_ID_BITS-1:0] rename_cancel_prev_producer_tag;
  logic [CVA6Cfg.NrCommitPorts-1:0] rename_commit_valid;
  logic [CVA6Cfg.NrCommitPorts-1:0][CVA6Cfg.TRANS_ID_BITS-1:0] rename_commit_tag;
  logic [CVA6Cfg.NrCommitPorts-1:0][ariane_pkg::REG_ADDR_SIZE-1:0] rename_commit_rd;
  logic [CVA6Cfg.NrCommitPorts-1:0] rename_commit_rd_is_fpr;

  // ---------------------------------------------------------
  // 2. Manage instructions in the reorder buffer
  // ---------------------------------------------------------
  rob #(
      .CVA6Cfg   (CVA6Cfg),
      .rs3_len_t (rs3_len_t),
      .bp_resolve_t(bp_resolve_t),
      .result_bus_t(result_bus_t),
      .forwarding_t(forwarding_t),
      .exception_t(exception_t),
      .scoreboard_entry_t(scoreboard_entry_t)
  ) i_rob (
      .clk_i,
      .rst_ni,
      .sb_full_o               (sb_full_o),
      .flush_unissued_instr_i,
      .flush_i,
      .x_transaction_accepted_i(x_transaction_accepted_iro_sb),
      .x_issue_writeback_i     (x_issue_writeback_iro_sb),
      .x_id_i                  (x_id_iro_sb),
      .commit_instr_o,
      .commit_drop_o,
      .commit_ack_i,
      .decoded_instr_i         (decoded_instr_i),
      .orig_instr_i,
      .decoded_instr_valid_i   (decoded_instr_valid_i),
      .decoded_instr_ack_o     (decoded_instr_ack_o),
      .issue_instr_o           (issue_instr_sb_iro),
      .orig_instr_o            (orig_instr_sb_iro),
      .issue_instr_valid_o     (issue_instr_valid_sb_iro),
      .issue_ack_i             (issue_ack_iro_sb),
      .fwd_o                   (fwd),
      .resolved_branch_i       (resolved_branch_i),
      .resolved_trans_id_i,
      .result_bus_i,
      .x_we_i,
      .x_rd_i,
      .prev_producer_valid_i   (rename_alloc_prev_producer_valid),
      .prev_producer_tag_i     (rename_alloc_prev_producer_tag),
      .prev_producer_wb_port_i (rename_alloc_prev_producer_wb_port),
      .cancel_valid_o          (rename_cancel_valid),
      .cancel_tag_o            (rename_cancel_tag),
      .cancel_rd_o             (rename_cancel_rd),
      .cancel_rd_is_fpr_o      (rename_cancel_rd_is_fpr),
      .cancel_restore_valid_o  (rename_cancel_prev_producer_valid),
      .cancel_restore_tag_o    (rename_cancel_prev_producer_tag),
      .cancel_restore_wb_port_o(rename_cancel_prev_producer_wb_port),
      .cancelled_entries_o,
      .rvfi_issue_pointer_o,
      .rvfi_commit_pointer_o
  );

  // ---------------------------------------------------------
  // 2b. Rename table: in-flight producer of each register
  // ---------------------------------------------------------
  for (genvar i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin : gen_rename_issue
    assign rename_alloc_valid[i] = decoded_instr_valid_i[i] && decoded_instr_ack_o[i] &&
        !flush_unissued_instr_i;
    assign rename_alloc_tag[i] = issue_instr_sb_iro[i].trans_id;
    assign rename_alloc_rd[i] = decoded_instr_i[i].rd;
    assign rename_alloc_rd_is_fpr[i] = CVA6Cfg.FpPresent && ariane_pkg::is_rd_fpr(
        decoded_instr_i[i].op
    );
    ariane_pkg::ready_time_t decoded_ready_time;
    assign decoded_ready_time = ariane_pkg::producer_ready_time(
        decoded_instr_i[i].fu, decoded_instr_i[i].op
    );
    // An instruction with an exception never forwards its result; a late op writes back when its
    // load returns
    assign rename_alloc_ready_time[i] = '{
            unknown: decoded_ready_time.unknown || decoded_instr_i[i].ex.valid || use_late_iro[i],
            count: decoded_ready_time.count
        };
    assign rename_alloc_wb_port[i] = WbPortBits'(ariane_pkg::producer_wb_port(
        decoded_instr_i[i].fu, use_alu2_iro[i], use_late_iro[i]
    ));
    assign rename_rs[i][0] = issue_instr_sb_iro[i].rs1;
    assign rename_rs[i][1] = issue_instr_sb_iro[i].rs2;
    assign rename_rs[i][2] = issue_instr_sb_iro[i].result[ariane_pkg::REG_ADDR_SIZE-1:0];
    assign rename_rs_is_fpr[i][0] = CVA6Cfg.FpPresent && ariane_pkg::is_rs1_fpr(
        issue_instr_sb_iro[i].op
    );
    assign rename_rs_is_fpr[i][1] = CVA6Cfg.FpPresent && ariane_pkg::is_rs2_fpr(
        issue_instr_sb_iro[i].op
    );
    assign rename_rs_is_fpr[i][2] = CVA6Cfg.FpPresent && ariane_pkg::is_imm_fpr(
        issue_instr_sb_iro[i].op
    );
  end

  for (genvar i = 0; i < CVA6Cfg.NrCommitPorts; i++) begin : gen_rename_commit
    assign rename_commit_valid[i] = commit_ack_i[i] && !commit_drop_o[i];
    assign rename_commit_tag[i] = commit_instr_o[i].trans_id;
    assign rename_commit_rd[i] = commit_instr_o[i].rd;
    assign rename_commit_rd_is_fpr[i] = CVA6Cfg.FpPresent && ariane_pkg::is_rd_fpr(
        commit_instr_o[i].op
    );
  end

  rename_table #(
      .CVA6Cfg(CVA6Cfg)
  ) i_rename_table (
      .clk_i,
      .rst_ni,
      .flush_i,
      .alloc_valid_i                 (rename_alloc_valid),
      .alloc_tag_i                   (rename_alloc_tag),
      .alloc_rd_i                    (rename_alloc_rd),
      .alloc_rd_is_fpr_i             (rename_alloc_rd_is_fpr),
      .alloc_ready_time_i            (rename_alloc_ready_time),
      .alloc_prev_producer_valid_o   (rename_alloc_prev_producer_valid),
      .alloc_prev_producer_tag_o     (rename_alloc_prev_producer_tag),
      .alloc_prev_producer_wb_port_o (rename_alloc_prev_producer_wb_port),
      .rs_i                          (rename_rs),
      .rs_is_fpr_i                   (rename_rs_is_fpr),
      .rs_producer_valid_o           (rename_rs_producer_valid),
      .rs_producer_tag_o             (rename_rs_producer_tag),
      .rs_producer_ready_o           (rename_rs_producer_ready),
      .rs_producer_unknown_o         (rename_rs_producer_unknown),
      .alloc_wb_port_i               (rename_alloc_wb_port),
      .rs_producer_wb_port_o         (rename_rs_producer_wb_port),
      .rs_producer_in_rob_o          (rename_rs_producer_in_rob),
      .cancel_valid_i                (rename_cancel_valid),
      .cancel_tag_i                  (rename_cancel_tag),
      .cancel_rd_i                   (rename_cancel_rd),
      .cancel_rd_is_fpr_i            (rename_cancel_rd_is_fpr),
      .cancel_prev_producer_valid_i  (rename_cancel_prev_producer_valid),
      .cancel_prev_producer_tag_i    (rename_cancel_prev_producer_tag),
      .cancel_prev_producer_wb_port_i(rename_cancel_prev_producer_wb_port),
      .still_issued_i                (fwd.still_issued),
      .commit_valid_i                (rename_commit_valid),
      .commit_tag_i                  (rename_commit_tag),
      .commit_rd_i                   (rename_commit_rd),
      .commit_rd_is_fpr_i            (rename_commit_rd_is_fpr)
  );

  // ---------------------------------------------------------
  // 3. Issue instruction and read operand, also commit
  // ---------------------------------------------------------
  issue_read_operands #(
      .CVA6Cfg            (CVA6Cfg),
      .branchpredict_sbe_t(branchpredict_sbe_t),
      .fu_data_t          (fu_data_t),
      .scoreboard_entry_t (scoreboard_entry_t),
      .rs3_len_t          (rs3_len_t),
      .result_bus_t       (result_bus_t),
      .forwarding_t       (forwarding_t),
      .x_issue_req_t      (x_issue_req_t),
      .x_issue_resp_t     (x_issue_resp_t),
      .x_register_t       (x_register_t),
      .x_commit_t         (x_commit_t),
      .regfile_inputs_t   (regfile_inputs_t)
  ) i_issue_read_operands (
      .clk_i,
      .rst_ni,
      .flush_i                 (flush_unissued_instr_i),
      .issue_instr_i           (issue_instr_sb_iro),
      .issue_instr_i_prev      (decoded_instr_i_prev),
      .orig_instr_i            (orig_instr_sb_iro),
      .issue_instr_valid_i     (issue_instr_valid_sb_iro),
      .issue_ack_o             (issue_ack_iro_sb),
      .fwd_i                   (fwd),
      .rs_producer_valid_i     (rename_rs_producer_valid),
      .rs_producer_tag_i       (rename_rs_producer_tag),
      .rs_producer_ready_i     (rename_rs_producer_ready),
      .rs_producer_unknown_i   (rename_rs_producer_unknown),
      .rs_producer_wb_port_i   (rename_rs_producer_wb_port),
      .rs_producer_in_rob_i    (rename_rs_producer_in_rob),
      .use_alu2_o              (use_alu2_iro),
      .late_ready_i,
      .late_branch_ready_i,
      .late_valid_o,
      .late_load_operand_o,
      .late_load_tag_o,
      .use_late_o              (use_late_iro),
      .fu_data_o               (fu_data_o),
      .alu_bypass_o            (alu_bypass_o),
      .rs1_forwarding_o        (rs1_forwarding_o),
      .rs2_forwarding_o        (rs2_forwarding_o),
      .pc_o,
      .is_zcmt_o,
      .instr_fragsize_m1_o,
      .flu_ready_i             (flu_ready_i),
      .alu_valid_o             (alu_valid_o),
      .aes_valid_o             (aes_valid_o),
      .branch_valid_o          (branch_valid_o),
      .tinst_o                 (tinst_o),
      .branch_predict_o,
      .lsu_ready_i,
      .lsu_valid_o,
      .mult_valid_o,
      .fpu_ready_i,
      .fpu_early_valid_i,
      .fpu_valid_o,
      .fpu_fmt_o,
      .fpu_rm_o,
      .alu2_valid_o,
      .csr_valid_o,
      .cvxif_valid_o           (xfu_valid_o),
      .cvxif_ready_i           (xfu_ready_i),
      .cvxif_off_instr_o       (x_off_instr_o),
      .hart_id_i               (hart_id_i),
      .x_issue_ready_i         (x_issue_ready_i),
      .x_issue_resp_i          (x_issue_resp_i),
      .x_issue_valid_o         (x_issue_valid_o),
      .x_issue_req_o           (x_issue_req_o),
      .x_register_ready_i      (x_register_ready_i),
      .x_register_valid_o      (x_register_valid_o),
      .x_register_o            (x_register_o),
      .x_commit_valid_o        (x_commit_valid_o),
      .x_commit_o              (x_commit_o),
      .x_transaction_accepted_o(x_transaction_accepted_iro_sb),
      .x_transaction_rejected_o(x_transaction_rejected_o),
      .x_issue_writeback_o     (x_issue_writeback_iro_sb),
      .x_id_o                  (x_id_iro_sb),
      .waddr_i,
      .wdata_i,
      .we_gpr_i,
      .we_fpr_i,
      .stall_issue_o,
      .rvfi_rs1_o              (rvfi_rs1_o),
      .rvfi_rs2_o              (rvfi_rs2_o),
      .orig_instr_aes_bits     (orig_instr_aes_bits),
      .dcls_common_regfile_data_i,
      .dcls_common_regfile_ctrl_o
  );

  `ASSERT_KNOWN(UseLateKnown_A, use_late_iro)
  // One op enters the late unit per cycle
  `ASSERT(OneLateOp_A, $onehot0(late_valid_o))

`ifdef INC_ASSERT
  // Result of each ROB entry can be forwarded: completed without exception, or on the result bus
  logic [CVA6Cfg.NR_SB_ENTRIES-1:0] reference_result_available;
  logic [CVA6Cfg.NR_SB_ENTRIES-1:0][CVA6Cfg.XLEN-1:0] reference_result;

  always_comb begin : reference_result_available_comb
    reference_result_available = fwd.result_valid;
    reference_result = fwd.result;
    for (int unsigned k = 0; k < CVA6Cfg.NrWbPorts; k++) begin
      if (fwd.result_bus[k].valid && !fwd.result_bus[k].ex.valid) begin
        reference_result_available[fwd.result_bus[k].tag] = 1'b1;
        reference_result[fwd.result_bus[k].tag] = fwd.result_bus[k].value;
      end
    end
  end

  // The rename table agrees with a raw_checker search of the ROB, and binds in-flight entries
  // only
  logic [CVA6Cfg.NR_SB_ENTRIES-1:0][ariane_pkg::REG_ADDR_SIZE-1:0] reference_rd_list;
  logic [CVA6Cfg.NR_SB_ENTRIES-1:0]                                reference_rd_is_fpr;

  for (genvar k = 0; k < CVA6Cfg.NR_SB_ENTRIES; k++) begin : gen_reference_rd
    assign reference_rd_list[k]   = i_rob.entry_q[k].instr.rd;
    assign reference_rd_is_fpr[k] = i_rob.entry_q[k].rename.rd_is_fpr;
  end

  for (genvar i = 0; i < CVA6Cfg.NrIssuePorts; i++) begin : gen_rename_lockstep
    for (genvar j = 0; j < 3; j++) begin : gen_operand
      logic                             table_valid;
      logic [CVA6Cfg.TRANS_ID_BITS-1:0] table_tag;
      logic                             reference_valid;
      logic [CVA6Cfg.TRANS_ID_BITS-1:0] reference_tag;

      assign table_valid = rename_rs_producer_valid[i][j];
      assign table_tag   = rename_rs_producer_tag[i][j];

      raw_checker #(
          .CVA6Cfg(CVA6Cfg)
      ) i_reference_raw_checker (
          .clk_i          (clk_i),
          .rst_ni         (rst_ni),
          .rs_i           (rename_rs[i][j]),
          .rs_fpr_i       (rename_rs_is_fpr[i][j]),
          .rd_i           (reference_rd_list),
          .rd_fpr_i       (reference_rd_is_fpr),
          .still_issued_i (fwd.still_issued),
          .issue_pointer_i(i_rob.issue_pointer_q),
          .idx_o          (reference_tag),
          .valid_o        (reference_valid)
      );

      `ASSERT(RenameLockstep_A,
              issue_instr_valid_sb_iro[i] |-> (table_valid == reference_valid) &&
                  (!reference_valid || (table_tag == reference_tag)),
              clk_i, !rst_ni, $sformatf(
              "[rename_table] slot %0d rs%0d: table {%0b,%0d} raw_checker {%0b,%0d}",
              i,
              j + 1,
              table_valid,
              table_tag,
              reference_valid,
              reference_tag
              ))

      // The walk of a mispredict may leave bindings to cancelled entries, but nothing issues then
      `ASSERT(RenameInFlight_A,
              issue_instr_valid_sb_iro[i] && table_valid |-> fwd.still_issued[table_tag],
              clk_i, !rst_ni, $sformatf(
              "[rename_table] slot %0d rs%0d: binding to entry %0d, not in flight",
              i,
              j + 1,
              table_tag
              ))

      // A ready time at zero means the result can be forwarded, and a known one reaches zero
      // in the cycle the result becomes available
      `ASSERT(ReadyTimeData_A,
              issue_instr_valid_sb_iro[i] && table_valid && rename_rs_producer_ready[i][j] |->
                  reference_result_available[table_tag],
              clk_i, !rst_ni, $sformatf(
              "[rename_table] slot %0d rs%0d: entry %0d ready, result not available",
              i,
              j + 1,
              table_tag
              ))

      `ASSERT(ReadyTimeTiming_A,
              issue_instr_valid_sb_iro[i] && table_valid && !rename_rs_producer_unknown[i][j] &&
                  reference_result_available[table_tag] |-> rename_rs_producer_ready[i][j],
              clk_i, !rst_ni, $sformatf(
              "[rename_table] slot %0d rs%0d: entry %0d result available, ready time not zero",
              i,
              j + 1,
              table_tag
              ))

      // The operand selected from the producer's port or the ROB equals the one the tag search
      // over the result bus and the ROB results gives; case equality, as load data may be X
      `ASSERT(ForwardValue_A,
              issue_instr_valid_sb_iro[i] && table_valid && reference_result_available[table_tag] |->
                  (i_issue_read_operands.rs_value[i][j] === reference_result[table_tag]),
              clk_i, !rst_ni, $sformatf(
              "[issue_read_operands] slot %0d rs%0d: entry %0d selected %0h, expected %0h",
              i,
              j + 1,
              table_tag,
              i_issue_read_operands.rs_value[i][j],
              reference_result[table_tag]
              ))
    end
  end
`endif

endmodule
