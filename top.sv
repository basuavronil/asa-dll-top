// ASA Data Link Layer top level (Chapter 5).
//   PLP_TX / PLP_RX : byte streams towards the physical layer
//   DLP_TX / DLP_RX : shared client buses (ASE data clients attach here; DLP id 0 = OAM, built in)
//   host_*          : register bus, root command / response port, Light Sleep controls
module dll_top
  import dll_pkg::*;
#(
  parameter logic [15:0] CFG1_RESET   = 16'h0000,   // bit0 root, bit1 security, bit2 downstream
  parameter logic [15:0] CFG2_RESET   = 16'h0000,
  parameter logic [15:0] VENDOR_RESET = 16'h0000,
  parameter logic [15:0] DEVICE_RESET = 16'h0000,
  parameter bit          SEC_BYPASS   = 1'b1,
  parameter int          ARM_DELAY    = 8
) (
  input  logic        clk,
  input  logic        rst_n,
  // PLP_TX
  input  logic        plp_tx_next_block,
  output logic        plp_tx_valid,
  output logic [7:0]  plp_tx_data,
  output logic        plp_tx_last,
  input  logic        plp_tx_ready,
  input  logic        key_switch,          // KeySwitch bit for outgoing headers (security)
  // PLP_RX
  input  logic        plp_rx_valid,
  input  logic [7:0]  plp_rx_data,
  input  logic        plp_rx_last,
  input  logic        plp_rx_err,
  // DLP_TX shared bus (ASE side)
  output logic        dlp_slot_req,
  output logic [5:0]  dlp_slot_id,
  output size_e       dlp_slot_size,
  output logic [9:0]  dlp_slot_bytes,
  input  logic        ase_resp_valid,
  input  logic        ase_resp_yield,
  input  logic        ase_pl_valid,
  input  logic [7:0]  ase_pl_data,
  input  logic        ase_pl_last,
  // DLP_RX shared bus (ASE side)
  output logic        dlp_rx_start,
  output logic [5:0]  dlp_rx_id,
  output rx_kind_e    dlp_rx_kind,
  output logic [47:0] dlp_rx_hdr,
  output logic [2:0]  dlp_rx_hlen,
  output logic [9:0]  dlp_rx_len,
  output dll_stat_e   dlp_rx_dstat,
  output logic        dlp_rx_pstat,
  output logic        dlp_rx_valid,
  output logic [7:0]  dlp_rx_data,
  output logic        dlp_rx_last,
  // host register bus (single request pulse, `h_reg_ready` must be high)
  input  logic        h_reg_rd,
  input  logic        h_reg_wr,
  input  logic [2:0]  h_reg_domain,
  input  logic [5:0]  h_reg_dlp,
  input  logic [14:0] h_reg_addr,
  input  logic [15:0] h_reg_wdata,
  output logic        h_reg_ready,
  output logic        h_reg_ack,
  output logic [15:0] h_reg_rdata,
  output logic [1:0]  h_reg_status,
  // root command / response port
  input  logic        host_cmd_valid,
  input  cmd_t        host_cmd,
  output logic        host_cmd_ready,
  input  logic        host_nd_start,
  input  logic [4:0]  host_nd_free_id,
  input  logic [4:0]  host_nd_tgt1,
  output logic        host_rsp_valid,
  output logic [47:0] host_rsp_cad,
  output logic [4:0]  host_rsp_node,
  // Light Sleep host controls
  input  logic        ls_allow,
  input  logic        host_ls_arm,
  input  logic [31:0] host_ls_mask,
  input  logic        host_ls_go,
  input  logic [31:0] host_ls_dur,
  output logic        ls_all_conf,
  output logic        ls_denied,
  // security engine (used when SEC_BYPASS = 0)
  output logic        ext_sec_tx_req,
  input  logic        ext_sec_tx_rsp_valid,
  input  logic        ext_sec_tx_rsp_ok,
  output logic        ext_sec_rx_req,
  input  logic        ext_sec_rx_rsp_valid,
  input  logic        ext_sec_rx_rsp_ok,
  // status
  output logic [4:0]  node_id,
  output logic        mode_run,
  output logic        in_sleep,
  output logic        err_len,
  output logic [3:0]  ev_oam_o,
  output logic [6:0]  ev_rx_o,             // {conflict, overrun, d2miss, d1miss, miss, dup, undec}
  output logic        ev_fofa_drop_o
);
  // ---------------- registers ----------------
  logic        is_root, sec_enabled, downstream;
  logic [15:0] dllcfg1, dllcfg2, vendor_id, device_id;
  logic [4:0]  oam_def_target;
  logic [CNT_W-1:0] map_counter, cnt_min, cnt_max, map_mask [N_LINES], map_cmp [N_LINES];
  logic [15:0] line_min, line_max;
  logic [5:0]  map_id [N_LINES];
  logic [4:0]  tx_tgt [N_DLP][4];
  logic [N_DLP-1:0] tx_is_mc, dmx1_valid;
  logic [1:0]  tx_stype [N_DLP], rx_stype [N_DLP];
  logic [10:0] dmx1_key [N_DLP];
  logic [5:0]  dmx2_id [32];
  logic [31:0] dmx2_valid;
  logic [5:0]  tx_pid_rd_id, tx_pid_inc_id, rx_pid_rd_id, rx_pid_wr_id;
  logic [7:0]  tx_pid_rd_val, rx_pid_rd_val, rx_pid_wr_val;
  logic        tx_pid_inc, rx_pid_wr;
  logic        nid_wr, ctl_line_wr;
  logic [4:0]  nid_val;
  logic [15:0] ctl_line_min, ctl_line_max;
  logic        ev_undec, ev_dup, ev_miss, ev_d1miss, ev_d2miss, ev_overrun, ev_conflict;
  logic [3:0]  ev_oam;

  // register-bus arbitration (OAM first, host second; ack comes one cycle after the request)
  logic        o_rd, o_wr, o_busy, o_ack_sel, h_ack_sel;
  logic [2:0]  o_dom;
  logic [5:0]  o_dlp;
  logic [14:0] o_addr;
  logic [15:0] o_wdata;
  logic        r_rd, r_wr, r_ack;
  logic [2:0]  r_dom;
  logic [5:0]  r_dlp;
  logic [14:0] r_addr;
  logic [15:0] r_wdata, r_rdata;
  logic [1:0]  r_status;
  logic        o_req, h_grant;
  assign o_req       = o_rd | o_wr;
  assign h_reg_ready = !o_req;
  assign h_grant     = (h_reg_rd | h_reg_wr) & !o_req;
  assign r_rd        = o_rd | (h_grant & h_reg_rd);
  assign r_wr        = o_wr | (h_grant & h_reg_wr);
  assign r_dom       = o_req ? o_dom   : h_reg_domain;
  assign r_dlp       = o_req ? o_dlp   : h_reg_dlp;
  assign r_addr      = o_req ? o_addr  : h_reg_addr;
  assign r_wdata     = o_req ? o_wdata : h_reg_wdata;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin o_ack_sel <= 1'b0; h_ack_sel <= 1'b0; end
    else begin o_ack_sel <= o_req; h_ack_sel <= h_grant; end
  end
  assign h_reg_ack    = r_ack & h_ack_sel;
  assign h_reg_rdata  = r_rdata;
  assign h_reg_status = r_status;
  logic o_ack;
  assign o_ack = r_ack & o_ack_sel;

  dll_regs #(.CFG1_RESET(CFG1_RESET), .CFG2_RESET(CFG2_RESET), .VENDOR_RESET(VENDOR_RESET),
             .DEVICE_RESET(DEVICE_RESET)) u_regs (
    .clk, .rst_n,
    .reg_rd(r_rd), .reg_wr(r_wr), .reg_domain(r_dom), .reg_dlp(r_dlp), .reg_addr(r_addr),
    .reg_wdata(r_wdata), .reg_ack(r_ack), .reg_rdata(r_rdata), .reg_status(r_status),
    .nid_wr, .nid_val, .ctl_line_wr, .ctl_line_min, .ctl_line_max,
    .node_id, .is_root, .sec_enabled, .downstream, .dllcfg1, .dllcfg2, .vendor_id, .device_id,
    .oam_def_target,
    .map_counter, .cnt_min, .cnt_max, .line_min, .line_max, .map_mask, .map_cmp, .map_id,
    .tx_tgt, .tx_is_mc, .tx_stype, .rx_stype,
    .dmx1_key, .dmx1_valid, .dmx2_id, .dmx2_valid,
    .tx_pid_rd_id, .tx_pid_rd_val, .tx_pid_inc, .tx_pid_inc_id,
    .rx_pid_rd_id, .rx_pid_rd_val, .rx_pid_wr, .rx_pid_wr_id, .rx_pid_wr_val,
    .ev_undec, .ev_dup, .ev_miss, .ev_d1miss, .ev_d2miss, .ev_oam);

  // ---------------- controller ----------------
  logic        tdd_start, map_init, ls_evt_valid, ctl_resp_valid, ctl_resp_ready;
  logic [6:0]  ls_evt_cmd;
  logic [39:0] ls_evt_data;
  logic [4:0]  ls_evt_node;
  logic [47:0] ptb_time, ctl_resp_cad;
  dll_ctrl #(.ARM_DELAY(ARM_DELAY)) u_ctrl (
    .clk, .rst_n, .is_root, .tdd_start, .ls_evt_valid, .ls_evt_cmd, .ls_evt_data, .ls_evt_node,
    .ls_allow, .host_ls_arm, .host_ls_mask, .host_ls_go, .host_ls_dur, .ls_all_conf, .ls_denied,
    .mode_run, .map_init, .in_sleep, .ptb_time, .ctl_resp_valid, .ctl_resp_cad, .ctl_resp_ready);

  // ---------------- security shim ----------------
  logic sec_tx_req, sec_tx_v, sec_tx_ok, sec_rx_req, sec_rx_v, sec_rx_ok;
  dll_sec_shim #(.BYPASS(SEC_BYPASS)) u_sec (
    .clk, .rst_n,
    .tx_req(sec_tx_req), .tx_rsp_valid(sec_tx_v), .tx_rsp_ok(sec_tx_ok),
    .rx_req(sec_rx_req), .rx_rsp_valid(sec_rx_v), .rx_rsp_ok(sec_rx_ok),
    .ext_tx_req(ext_sec_tx_req), .ext_tx_rsp_valid(ext_sec_tx_rsp_valid), .ext_tx_rsp_ok(ext_sec_tx_rsp_ok),
    .ext_rx_req(ext_sec_rx_req), .ext_rx_rsp_valid(ext_sec_rx_rsp_valid), .ext_rx_rsp_ok(ext_sec_rx_rsp_ok));

  // ---------------- TX ----------------
  logic        d_resp_valid;
  tx_kind_e    d_resp_kind;
  logic [4:0]  d_oam_tgt, d_oam_pkt, d_oam_tgts [3];
  logic        d_oam_nd;
  logic [47:0] d_fwd_hdr;
  logic        d_fwd_ext, d_pl_valid, d_pl_last;
  logic [7:0]  d_pl_data;

  dll_tx u_tx (
    .clk, .rst_n, .mode_run, .map_init,
    .plp_tx_next_block, .plp_tx_valid, .plp_tx_data, .plp_tx_last, .plp_tx_ready,
    .dlp_slot_req, .dlp_slot_id, .dlp_slot_size, .dlp_slot_bytes,
    .dlp_resp_valid(d_resp_valid), .dlp_resp_kind(d_resp_kind),
    .dlp_oam_tgt(d_oam_tgt), .dlp_oam_pkt(d_oam_pkt), .dlp_oam_nd(d_oam_nd), .dlp_oam_tgts(d_oam_tgts),
    .dlp_fwd_hdr(d_fwd_hdr), .dlp_fwd_ext(d_fwd_ext),
    .dlp_pl_valid(d_pl_valid), .dlp_pl_data(d_pl_data), .dlp_pl_last(d_pl_last),
    .node_id, .downstream, .sec_enabled, .key_switch,
    .cnt_min, .cnt_max, .line_min, .line_max, .map_mask, .map_cmp, .map_id,
    .tx_tgt, .tx_is_mc, .map_counter,
    .tx_pid_rd_id, .tx_pid_rd_val, .tx_pid_inc, .tx_pid_inc_id,
    .sec_req(sec_tx_req), .sec_rsp_valid(sec_tx_v), .sec_rsp_ok(sec_tx_ok), .err_len);

  // ---------------- RX ----------------
  logic        loc_valid, loc_last, loc_err, loc_ready;
  logic [7:0]  loc_data;
  dll_rx u_rx (
    .clk, .rst_n,
    .plp_rx_valid, .plp_rx_data, .plp_rx_last, .plp_rx_err,
    .loc_valid, .loc_data, .loc_last, .loc_err, .loc_ready,
    .node_id, .is_root, .sec_enabled, .dmx1_key, .dmx1_valid, .dmx2_id, .dmx2_valid, .rx_stype,
    .rx_pid_rd_id, .rx_pid_rd_val, .rx_pid_wr, .rx_pid_wr_id, .rx_pid_wr_val,
    .sec_req(sec_rx_req), .sec_rsp_valid(sec_rx_v), .sec_rsp_ok(sec_rx_ok),
    .dlp_rx_start, .dlp_rx_id, .dlp_rx_kind, .dlp_rx_hdr, .dlp_rx_hlen, .dlp_rx_len,
    .dlp_rx_dstat, .dlp_rx_pstat, .dlp_rx_valid, .dlp_rx_data, .dlp_rx_last,
    .ev_undec, .ev_dup, .ev_miss, .ev_d1miss, .ev_d2miss, .ev_overrun, .ev_conflict);

  // ---------------- OAM (DLP id 0) ----------------
  logic        o_resp_valid, o_pl_valid, o_pl_last, o_oam_nd;
  tx_kind_e    o_resp_kind;
  logic [4:0]  o_oam_tgt, o_oam_pkt, o_oam_tgts [3];
  logic [7:0]  o_pl_data;
  dll_oam u_oam (
    .clk, .rst_n, .is_root, .dllcfg1, .dllcfg2, .vendor_id, .device_id, .tx_stype,
    .def_tgt(oam_def_target), .ptb_time,
    .rx_start(dlp_rx_start), .rx_id(dlp_rx_id), .rx_kind(dlp_rx_kind), .rx_hdr(dlp_rx_hdr),
    .rx_pstat(dlp_rx_pstat), .rx_valid(dlp_rx_valid), .rx_data(dlp_rx_data), .rx_last(dlp_rx_last),
    .slot_req(dlp_slot_req), .slot_id(dlp_slot_id),
    .tx_resp_valid(o_resp_valid), .tx_resp_kind(o_resp_kind), .tx_oam_tgt(o_oam_tgt),
    .tx_oam_pkt(o_oam_pkt), .tx_oam_nd(o_oam_nd), .tx_oam_tgts(o_oam_tgts),
    .tx_pl_valid(o_pl_valid), .tx_pl_data(o_pl_data), .tx_pl_last(o_pl_last),
    .reg_rd(o_rd), .reg_wr(o_wr), .reg_domain(o_dom), .reg_dlp(o_dlp), .reg_addr(o_addr),
    .reg_wdata(o_wdata), .reg_ack(o_ack), .reg_rdata(r_rdata), .reg_status(r_status), .reg_busy(o_busy),
    .host_cmd_valid, .host_cmd, .host_cmd_ready, .host_nd_start, .host_nd_free_id, .host_nd_tgt1,
    .host_rsp_valid, .host_rsp_cad, .host_rsp_node,
    .ctl_resp_valid, .ctl_resp_cad, .ctl_resp_ready,
    .nid_wr, .nid_val, .tdd_start, .ctl_line_wr, .ctl_line_min, .ctl_line_max,
    .ls_evt_valid, .ls_evt_cmd, .ls_evt_data, .ls_evt_node, .ev_oam);

  // ---------------- Forwarding Fabric ----------------
  logic        f_resp_valid, f_pl_valid, f_pl_last, f_ev_drop;
  tx_kind_e    f_resp_kind;
  logic [7:0]  f_pl_data;
  dll_fofa u_fofa (
    .clk, .rst_n, .node_id,
    .rx_start(dlp_rx_start), .rx_kind(dlp_rx_kind), .rx_hdr(dlp_rx_hdr), .rx_hlen(dlp_rx_hlen),
    .rx_len(dlp_rx_len), .rx_valid(dlp_rx_valid), .rx_data(dlp_rx_data), .rx_last(dlp_rx_last),
    .slot_req(dlp_slot_req), .slot_id(dlp_slot_id), .tx_stype,
    .resp_valid(f_resp_valid), .resp_kind(f_resp_kind), .fwd_hdr(d_fwd_hdr), .fwd_ext(d_fwd_ext),
    .pl_valid(f_pl_valid), .pl_data(f_pl_data), .pl_last(f_pl_last),
    .loc_valid, .loc_data, .loc_last, .loc_err, .loc_ready, .ev_drop(f_ev_drop));

  // ---------------- DLP_TX client multiplexing ----------------
  logic [1:0] st_now;
  logic       ase_sel, dflt_q, slot_q;
  assign st_now  = tx_stype[dlp_slot_id];
  assign ase_sel = (dlp_slot_id != 6'd0) && (st_now == 2'd1);
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin slot_q <= 1'b0; dflt_q <= 1'b0; end
    else begin
      slot_q <= dlp_slot_req;
      dflt_q <= dlp_slot_req && (dlp_slot_id != 6'd0) && (st_now == 2'd0);   // unconfigured id: yield
    end
  end
  assign d_resp_valid = o_resp_valid | f_resp_valid | dflt_q | (ase_sel & slot_q & ase_resp_valid);
  always_comb begin
    if (o_resp_valid)      d_resp_kind = o_resp_kind;
    else if (f_resp_valid) d_resp_kind = f_resp_kind;
    else if (dflt_q)       d_resp_kind = K_YIELD;
    else                   d_resp_kind = ase_resp_yield ? K_YIELD : K_DATA;
    d_oam_tgt = o_oam_tgt; d_oam_pkt = o_oam_pkt; d_oam_nd = o_oam_nd;
    for (int i = 0; i < 3; i++) d_oam_tgts[i] = o_oam_tgts[i];
    if (o_pl_valid)      begin d_pl_valid = 1'b1; d_pl_data = o_pl_data; d_pl_last = o_pl_last; end
    else if (f_pl_valid) begin d_pl_valid = 1'b1; d_pl_data = f_pl_data; d_pl_last = f_pl_last; end
    else begin d_pl_valid = ase_sel & ase_pl_valid; d_pl_data = ase_pl_data; d_pl_last = ase_pl_last; end
  end

  assign ev_oam_o       = ev_oam;
  assign ev_rx_o        = {ev_conflict, ev_overrun, ev_d2miss, ev_d1miss, ev_miss, ev_dup, ev_undec};
  assign ev_fofa_drop_o = f_ev_drop;
  logic unused_ok;
  assign unused_ok = &{1'b0, o_busy, nid_val[0]};
endmodule
