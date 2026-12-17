// Three-node testbench for dll_top: root (0) <-> node A (1) -> node B (2). Node A's TX also feeds node B.
// Every port of dll_top is driven or observed. Parameter SECURE=1 turns on DLLconfig1 security with an
// external security-engine model (SEC_BYPASS=0); SECURE=0 uses the built-in bypass.
module tb_dll_top #(parameter bit SECURE = 1'b0);
  import dll_pkg::*;
  localparam int N = 3;
  logic clk = 0, rst_n = 0;
  always #2 clk = ~clk;

  // ---- ring wiring ----
  logic        txv [N], txl [N], rxv [N], rxl [N], rxe [N], txr [N];
  logic [7:0]  txd [N], rxd [N];
  // root TX -> node A RX; node A TX -> root RX and node B RX (broadcast wire, node B is a listener/forwarding
  // target); node B TX is observed only.
  assign rxv[1] = txv[0]; assign rxd[1] = txd[0]; assign rxl[1] = txl[0];
  assign rxv[0] = txv[1]; assign rxd[0] = txd[1]; assign rxl[0] = txl[1];
  assign rxv[2] = txv[1]; assign rxd[2] = txd[1]; assign rxl[2] = txl[1];

  logic        nbk [N];
  logic        s_req [N]; logic [5:0] s_id [N]; size_e s_size [N]; logic [9:0] s_bytes [N];
  logic        a_rv [N], a_ry [N], a_pv [N], a_pl [N]; logic [7:0] a_pd [N];
  logic        rx_start [N]; logic [5:0] rx_id [N]; rx_kind_e rx_kind [N];
  logic [47:0] rx_hdr [N]; logic [2:0] rx_hlen [N]; logic [9:0] rx_len [N];
  dll_stat_e   rx_dstat [N]; logic rx_pstat [N], rx_valid [N], rx_last [N]; logic [7:0] rx_data [N];
  logic        h_rd [N], h_wr [N], h_ready [N], h_ack [N];
  logic [2:0]  h_dom [N]; logic [5:0] h_dlp [N]; logic [14:0] h_addr [N];
  logic [15:0] h_wd [N], h_rdv [N]; logic [1:0] h_st [N];
  logic        hc_valid [N], hc_ready [N], nd_start [N], hrsp_v [N];
  cmd_t        hc [N];
  logic [4:0]  nd_free [N], nd_t1 [N], hrsp_n [N];
  logic [47:0] hrsp_c [N];
  logic        ls_allow [N], ls_arm [N], ls_go [N], ls_conf [N], ls_den [N], in_sleep [N];
  logic [31:0] ls_mask [N], ls_dur [N];
  logic        ksw [N];
  logic        sec_tq [N], sec_tv [N], sec_rq [N], sec_rv [N];
  logic [4:0]  nid [N]; logic mrun [N], err_len [N]; logic [3:0] evo [N]; logic [6:0] evrx [N]; logic evdrop [N];

  for (genvar i = 0; i < N; i++) begin : g_n
    dll_top #(.CFG1_RESET(16'(i == 0 ? 16'h0005 : 16'h0000) | (SECURE ? 16'h0002 : 16'h0000)),
              .VENDOR_RESET(16'h1000 + 16'(i)), .DEVICE_RESET(16'h2000 + 16'(i)),
              .SEC_BYPASS(!SECURE), .ARM_DELAY(4)) u (
      .clk, .rst_n,
      .plp_tx_next_block(nbk[i]), .plp_tx_valid(txv[i]), .plp_tx_data(txd[i]), .plp_tx_last(txl[i]),
      .plp_tx_ready(txr[i]), .key_switch(ksw[i]),
      .plp_rx_valid(rxv[i]), .plp_rx_data(rxd[i]), .plp_rx_last(rxl[i]), .plp_rx_err(rxe[i]),
      .dlp_slot_req(s_req[i]), .dlp_slot_id(s_id[i]), .dlp_slot_size(s_size[i]), .dlp_slot_bytes(s_bytes[i]),
      .ase_resp_valid(a_rv[i]), .ase_resp_yield(a_ry[i]),
      .ase_pl_valid(a_pv[i]), .ase_pl_data(a_pd[i]), .ase_pl_last(a_pl[i]),
      .dlp_rx_start(rx_start[i]), .dlp_rx_id(rx_id[i]), .dlp_rx_kind(rx_kind[i]), .dlp_rx_hdr(rx_hdr[i]),
      .dlp_rx_hlen(rx_hlen[i]), .dlp_rx_len(rx_len[i]), .dlp_rx_dstat(rx_dstat[i]),
      .dlp_rx_pstat(rx_pstat[i]), .dlp_rx_valid(rx_valid[i]), .dlp_rx_data(rx_data[i]),
      .dlp_rx_last(rx_last[i]),
      .h_reg_rd(h_rd[i]), .h_reg_wr(h_wr[i]), .h_reg_domain(h_dom[i]), .h_reg_dlp(h_dlp[i]),
      .h_reg_addr(h_addr[i]), .h_reg_wdata(h_wd[i]), .h_reg_ready(h_ready[i]), .h_reg_ack(h_ack[i]),
      .h_reg_rdata(h_rdv[i]), .h_reg_status(h_st[i]),
      .host_cmd_valid(hc_valid[i]), .host_cmd(hc[i]), .host_cmd_ready(hc_ready[i]),
      .host_nd_start(nd_start[i]), .host_nd_free_id(nd_free[i]), .host_nd_tgt1(nd_t1[i]),
      .host_rsp_valid(hrsp_v[i]), .host_rsp_cad(hrsp_c[i]), .host_rsp_node(hrsp_n[i]),
      .ls_allow(ls_allow[i]), .host_ls_arm(ls_arm[i]), .host_ls_mask(ls_mask[i]),
      .host_ls_go(ls_go[i]), .host_ls_dur(ls_dur[i]), .ls_all_conf(ls_conf[i]), .ls_denied(ls_den[i]),
      .ext_sec_tx_req(sec_tq[i]), .ext_sec_tx_rsp_valid(sec_tv[i]), .ext_sec_tx_rsp_ok(1'b1),
      .ext_sec_rx_req(sec_rq[i]), .ext_sec_rx_rsp_valid(sec_rv[i]), .ext_sec_rx_rsp_ok(1'b1),
      .node_id(nid[i]), .mode_run(mrun[i]), .in_sleep(in_sleep[i]), .err_len(err_len[i]),
      .ev_oam_o(evo[i]), .ev_rx_o(evrx[i]), .ev_fofa_drop_o(evdrop[i]));
    // external security engine model: answers one cycle after every request, always OK
    always_ff @(posedge clk) begin sec_tv[i] <= sec_tq[i]; sec_rv[i] <= sec_rq[i]; end
  end

  // ---- stimulus defaults ----
  initial begin
    for (int i = 0; i < N; i++) begin
      h_rd[i]=0; h_wr[i]=0; h_dom[i]=0; h_dlp[i]=0; h_addr[i]=0; h_wd[i]=0;
      hc_valid[i]=0; hc[i]='0; nd_start[i]=0; nd_free[i]=5'd2; nd_t1[i]=0;
      ls_allow[i]=(i==1); ls_arm[i]=0; ls_go[i]=0; ls_mask[i]=0; ls_dur[i]=0; ksw[i]=0; rxe[i]=0; txr[i]=1;
    end
  end

  // ---- block generators ----
  int cyc = 0;
  always_ff @(posedge clk) begin
    cyc <= cyc + 1;
    for (int i = 0; i < N; i++) nbk[i] <= ((cyc + 500*i) % 1500) == 100;
  end

  // ---- ASE data client on the root, DLP 1 ----
  logic [9:0] ase_len, ase_cnt; logic ase_en, ase_busy, ase_start; int ase_seq = 0;
  always_ff @(posedge clk) begin
    a_rv[0] <= 1'b0; a_ry[0] <= 1'b0; ase_start <= 1'b0;
    if (s_req[0] && s_id[0] == 6'd1) begin
      a_rv[0] <= 1'b1; a_ry[0] <= !ase_en; ase_start <= ase_en; ase_len <= s_bytes[0];
    end
    if (ase_start) begin ase_busy <= 1'b1; ase_cnt <= '0; end
    if (ase_busy) begin
      ase_cnt <= ase_cnt + 10'd1;
      if (ase_cnt + 10'd1 == ase_len) begin ase_busy <= 1'b0; ase_seq <= ase_seq + 1; end
    end
  end
  assign a_pv[0] = ase_busy; assign a_pd[0] = 8'(int'(ase_cnt) + ase_seq);
  assign a_pl[0] = ase_busy && (ase_cnt + 10'd1 == ase_len);
  for (genvar i = 1; i < N; i++) begin : g_idle
    assign a_rv[i] = 1'b0; assign a_ry[i] = 1'b0; assign a_pv[i] = 1'b0; assign a_pl[i] = 1'b0; assign a_pd[i] = 8'd0;
  end
  initial begin ase_busy = 0; ase_en = 0; end

  // ---- data capture on DLP_RX 3 of every node ----
  int   dcnt [N]; int dbad [N]; int dlen [N]; logic [7:0] dbuf [N][700]; logic [47:0] dhdr [N]; logic [9:0] dexp [N];
  initial for (int i = 0; i < N; i++) begin dcnt[i]=0; dbad[i]=0; dlen[i]=0; end
  for (genvar i = 0; i < N; i++) begin : g_cap
    always_ff @(posedge clk) begin
      if (rx_start[i] && rx_id[i] == 6'd3) begin dlen[i] <= 0; dhdr[i] <= rx_hdr[i]; dexp[i] <= rx_len[i]; end
      if (rx_valid[i] && rx_id[i] == 6'd3) begin dbuf[i][dlen[i]] <= rx_data[i]; dlen[i] <= dlen[i] + 1; end
      if (rx_valid[i] && rx_id[i] == 6'd3 && rx_last[i]) begin
        dcnt[i] <= dcnt[i] + 1;
        if (dlen[i] + 1 != int'(dexp[i])) dbad[i] <= dbad[i] + 1;
      end
    end
  end

  // ---- root response log ----
  logic [47:0] rsp_log [256]; int rsp_n = 0;
  always_ff @(posedge clk) if (hrsp_v[0]) begin rsp_log[rsp_n] <= hrsp_c[0]; rsp_n <= rsp_n + 1; end

  // ---- X / protocol monitors on every node ----
  int mon_err = 0;
  always_ff @(posedge clk) if (rst_n) for (int i = 0; i < N; i++) begin
    if ($isunknown({txv[i], txl[i], rx_start[i], rx_valid[i], s_req[i], h_ready[i], mrun[i]})) mon_err <= mon_err + 1;
    if (txv[i] && $isunknown(txd[i])) mon_err <= mon_err + 1;
    if (rx_valid[i] && $isunknown(rx_data[i])) mon_err <= mon_err + 1;
  end

  int sec_cnt = 0;
  always_ff @(posedge clk) if (sec_tq[0] || sec_rq[1]) sec_cnt <= sec_cnt + 1;

  // ---- helpers ----
  int errors = 0;
  task automatic check(input bit ok, input string msg);
    if (!ok) begin errors++; $display("FAIL: %s", msg); end else $display("pass: %s", msg);
  endtask
  task automatic wait_cyc(input int n); repeat (n) @(posedge clk); endtask
  task automatic hreg(input int who, input bit wr, input logic [2:0] dom, input logic [5:0] dlp,
                      input logic [14:0] addr, input logic [15:0] d, output logic [15:0] q, output logic [1:0] st);
    int t;
    @(posedge clk); while (!h_ready[who]) @(posedge clk);
    h_rd[who] <= !wr; h_wr[who] <= wr; h_dom[who] <= dom; h_dlp[who] <= dlp; h_addr[who] <= addr; h_wd[who] <= d;
    @(posedge clk); h_rd[who] <= 1'b0; h_wr[who] <= 1'b0;
    t = 0; while (!h_ack[who] && t < 100) begin @(posedge clk); t++; end
    q = h_rdv[who]; st = h_st[who];
  endtask
  task automatic hw(input int who, input logic [2:0] dom, input logic [5:0] dlp, input logic [14:0] a, input logic [15:0] d);
    logic [15:0] q; logic [1:0] s; hreg(who, 1'b1, dom, dlp, a, d, q, s);
  endtask
  task automatic push_cmd(input logic [4:0] tgt, input logic [47:0] c0, input logic [47:0] c1, input int n);
    cmd_t c; c = '0; c.target = tgt; c.len = 4'(n * 6); c.cad = {c1, c0};
    @(posedge clk); while (!hc_ready[0]) @(posedge clk);
    hc_valid[0] <= 1'b1; hc[0] <= c; @(posedge clk); hc_valid[0] <= 1'b0;
  endtask
  function automatic logic [47:0] c_rd(input logic [14:0] a); return mk_cad(CMD_READ, DOM_DLL, 6'd0, a, 16'd0); endfunction
  function automatic logic [47:0] c_wr(input logic [14:0] a, input logic [15:0] d); return mk_cad(CMD_WRITE, DOM_DLL, 6'd0, a, d); endfunction
  function automatic logic [47:0] c_raw(input logic [6:0] cmd, input logic [31:0] v); return {8'd0, v, 1'b0, cmd}; endfunction
  function automatic bit pat_ok(input int who);
    bit ok; ok = (dlen[who] == int'(dexp[who])) && dlen[who] > 8;
    for (int i = 1; i < dlen[who]; i++) if (dbuf[who][i] != 8'(int'(dbuf[who][0]) + i)) ok = 0;
    return ok;
  endfunction

  logic [15:0] q; logic [1:0] st; int n0, tmo, c1, c2;
  initial begin
    wait_cyc(5); rst_n = 1; wait_cyc(5);

    // ---- register bus on all nodes: reset values, node B gets its ID by direct write ----
    hreg(0, 1'b0, DOM_DLL, 0, A_NODE_ID, 0, q, st);  check(q[4:0] == ROOT_NODE_ID, "root nodeID reads 1");
    hreg(1, 1'b0, DOM_DLL, 0, A_NODE_ID, 0, q, st);  check(q[4:0] == 0, "node A nodeID 0 before enumeration");
    hreg(1, 1'b0, DOM_DLL, 0, A_VENDOR, 0, q, st);   check(q == 16'h1001, "node A VendorID reset value");
    hreg(2, 1'b0, DOM_DLL, 0, A_DEVICE, 0, q, st);   check(q == 16'h2002, "node B DeviceID reset value");
    hw(2, DOM_DLL, 0, A_NODE_ID, 16'd3);
    hreg(2, 1'b0, DOM_DLL, 0, A_NODE_ID, 0, q, st);  check(q[4:0] == 5'd3 && nid[2] == 5'd3, "node B nodeID written to 3");
    hreg(0, 1'b0, DOM_DLL, 0, 15'h7ABC, 0, q, st);   check(st != 2'd0, "unmapped register address returns an error status");

    // ---- root mapper: every 4th block is DLP 1 (data), the rest OAM ----
    hw(0, DOM_DLL, 0, A_CNT_MAX, 16'd3);
    hw(0, DOM_DLL, 0, 15'h0100 + 15'd0, 16'd3);
    hw(0, DOM_DLL, 0, 15'h0100 + 15'd1, 16'd0);
    hw(0, DOM_DLL, 0, 15'h0100 + 15'd2, 16'd1);
    hw(0, DOM_TXP, 6'd1, P_STYPE, 16'd1);
    hw(0, DOM_TXP, 6'd1, P_TGT0, 16'd2);

    // ---- Node-Discover / StartEnum / Self-Announce (root <-> node A) ----
    wait_cyc(200);
    nd_start[0] = 1; wait_cyc(1); nd_start[0] = 0;
    tmo = 0; while (nid[1] != 5'd2 && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(nid[1] == 5'd2, "node A received StartEnum, nodeID = 2");
    tmo = 0; while (!mrun[1] && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(mrun[1], "node A mode_run asserted after StartTDD");
    tmo = 0; while (rsp_n < 5 && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(rsp_n >= 4, "root received Self-Announce Return CADs");
    begin
      bit f1, fv, fd; logic [14:0] a; logic [15:0] v; f1 = 0; fv = 0; fd = 0;
      for (int i = 0; i < rsp_n; i++) if (rsp_log[i][6:0] == CMD_RETURN) begin
        a = {rsp_log[i][22:16], rsp_log[i][31:24]}; v = {rsp_log[i][39:32], rsp_log[i][47:40]};
        if (a == A_DLLCFG1) f1 = 1; if (a == A_VENDOR && v == 16'h1001) fv = 1; if (a == A_DEVICE && v == 16'h2001) fd = 1;
      end
      check(f1 && fv && fd, "Self-Announce carries DLLconfig1, VendorID 0x1001, DeviceID 0x2001");
    end

    // ---- OAM write / read / read-only / unmapped / LongAtom on node A ----
    n0 = rsp_n;
    push_cmd(5'd2, c_wr(A_DLLCFG2, 16'hBEEF), c_rd(A_DLLCFG2), 2);
    tmo = 0; while (rsp_n < n0 + 2 && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(rsp_n >= n0 + 2 && rsp_log[n0][6:0] == CMD_WRITEACK && rsp_log[n0][47:40] == WA_OK, "OAM write acknowledged (WA_OK)");
    check(rsp_log[n0+1][6:0] == CMD_RETURN && {rsp_log[n0+1][39:32], rsp_log[n0+1][47:40]} == 16'hBEEF, "OAM read returns 0xBEEF");
    n0 = rsp_n;
    push_cmd(5'd2, c_wr(A_VENDOR, 16'h1234), c_rd(15'h7ABC), 2);
    tmo = 0; while (rsp_n < n0 + 2 && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(rsp_log[n0][6:0] == CMD_WRITEACK && rsp_log[n0][47:40] == WA_RO, "write to VendorID refused (WA_RO)");
    check(rsp_log[n0+1][6:0] == CMD_READERR, "read of an unmapped address returns ReadError");
    n0 = rsp_n;
    push_cmd(5'd2, c_raw(CMD_LONGATOM, 32'd0), c_wr(A_DLLCFG2, 16'h1111), 2);
    push_cmd(5'd2, c_wr(A_DLLCFG2, 16'h2222), c_raw(CMD_LONGATOMCLOSE, 32'd0), 2);
    tmo = 0; while (rsp_n < n0 + 2 && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(rsp_n >= n0 + 2 && rsp_log[n0][6:0] == CMD_WRITEACK && rsp_log[n0+1][6:0] == CMD_WRITEACK, "LongAtom answered with two WriteAcks");
    hreg(1, 1'b0, DOM_DLL, 0, A_DLLCFG2, 0, q, st);  check(q == 16'h2222, "LongAtom writes applied in order");

    // ---- data root -> node A (DemuxTable1 -> DLP_RX 3), KeySwitch bit visible ----
    hw(1, DOM_DLL, 0, 15'h0200 + 15'd3, {4'd0, 1'b1, 5'd1, 6'd1});
    hw(1, DOM_RXP, 6'd3, P_STYPE, 16'd1);
    ksw[0] = 1; ase_en = 1;
    tmo = 0; while (dcnt[1] < 2 && tmo < 60000) begin wait_cyc(1); tmo++; end
    check(dcnt[1] >= 2, "node A received data containers on DLP_RX 3");
    check(pat_ok(1) && dbad[1] == 0, "node A data container: length and incrementing pattern intact");
    check(dhdr[1][1] == 1'b1, "KeySwitch bit set in the received header");
    ksw[0] = 0;
    hreg(0, 1'b0, DOM_TXP, 6'd1, P_PID, 0, q, st);
    check(q[7:0] != 8'd0, "root TX packet-ID counter advanced");
    hreg(1, 1'b0, DOM_RXP, 6'd3, P_PID, 0, q, st);
    check(q[7:0] != 8'd0, "node A RX packet-ID counter advanced");

    // ---- forwarding: root -> node A (forward) -> node B (DLP_RX 3), target nodeID 3 ----
    ase_en = 0; wait_cyc(3000);
    c1 = dcnt[1]; c2 = dcnt[2];
    hw(0, DOM_TXP, 6'd1, P_TGT0, 16'd3);                                  // root now addresses node 3
    hw(1, DOM_DLL, 0, 15'h0300 + 15'd3, {9'd0, 1'b1, 6'd4});              // DemuxTable2[target 3] = DLP_RX 4, valid
    hw(1, DOM_RXP, 6'd4, P_STYPE, 16'd2);                                 // DLP_RX 4 = forward
    hw(1, DOM_TXP, 6'd4, P_STYPE, 16'd2);                                 // DLP_TX 4 = forward client
    hw(1, DOM_DLL, 0, A_CNT_MAX, 16'd3);
    hw(1, DOM_DLL, 0, 15'h0100 + 15'd0, 16'd3);
    hw(1, DOM_DLL, 0, 15'h0100 + 15'd1, 16'd0);
    hw(1, DOM_DLL, 0, 15'h0100 + 15'd2, 16'd4);                           // node A mapper: every 4th block -> DLP 4
    hw(2, DOM_DLL, 0, 15'h0200 + 15'd3, {4'd0, 1'b1, 5'd1, 6'd1});        // node B DemuxTable1[3] = {root, stream 1}
    hw(2, DOM_RXP, 6'd3, P_STYPE, 16'd1);
    ase_en = 1;
    tmo = 0; while (dcnt[2] < 2 && tmo < 120000) begin wait_cyc(1); tmo++; end
    check(dcnt[2] >= 2, "node B received containers forwarded by node A");
    check(pat_ok(2) && dbad[2] == 0, "forwarded container intact (length and pattern)");
    check(dcnt[1] == c1 || dcnt[1] == c1 + 1, "node A did not deliver the forwarded stream to its own DLP_RX 3");
    ase_en = 0; wait_cyc(3000);

    // ---- receive error on node B must not stall the chain ----
    c2 = dcnt[2]; ase_en = 1;
    tmo = 0; while (!rxv[2] && tmo < 20000) begin wait_cyc(1); tmo++; end
    wait_cyc(20); rxe[2] = 1; wait_cyc(1); rxe[2] = 0;
    tmo = 0; while (dcnt[2] < c2 + 2 && tmo < 120000) begin wait_cyc(1); tmo++; end
    check(dcnt[2] >= c2 + 2, "traffic continues after an injected PLP_RX error");
    check(evrx[2] !== 7'bx, "event outputs are known");

    // ---- TX back-pressure: ready held low between containers must not lose or corrupt data ----
    ase_en = 0; wait_cyc(3000);
    hw(0, DOM_TXP, 6'd1, P_TGT0, 16'd2);
    c1 = dcnt[1]; txr[0] = 1'b0; ase_en = 1;
    wait_cyc(40); txr[0] = 1'b1;
    tmo = 0; while (dcnt[1] < c1 + 2 && tmo < 120000) begin wait_cyc(1); tmo++; end
    check(dcnt[1] >= c1 + 2 && pat_ok(1), "data intact after plp_tx_ready was held low before a container");
    ase_en = 0;

    // ---- Light Sleep announce / confirm, plus host-driven controls ----
    ls_mask[0] = 32'h4; ls_arm[0] = 1; wait_cyc(1); ls_arm[0] = 0;
    push_cmd(5'd2, c_raw(CMD_LSANNOUNCE, 32'd30000), 48'd0, 1);
    tmo = 0; while (!ls_conf[0] && tmo < 30000) begin wait_cyc(1); tmo++; end
    check(ls_conf[0], "Light Sleep: node A confirmed the announce");

    // ---- global sanity ----
    check(SECURE ? (sec_cnt > 0) : (sec_cnt == 0), SECURE ? "external security engine was exercised" : "security engine idle in bypass mode");
    check(mon_err == 0, "no X on interface signals during the run");
    check(!err_len[0] && !err_len[1], "no TX length errors on root and node A");
    $display("TB DONE: %0d error(s)", errors);
    if (errors == 0) $display("ALL TESTS PASSED");
    $finish;
  end

  initial begin #40000000; $display("TIMEOUT"); $finish; end
endmodule
