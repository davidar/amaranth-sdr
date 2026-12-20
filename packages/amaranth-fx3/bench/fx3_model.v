// fx3_model: pin-level model of the Cypress FX3 in synchronous slave-FIFO mode (the GPIF II side), for benches.
// Written from docs/PROTOCOL.md. SPDX-License-Identifier: MIT
//
// Four DMA threads: OUT threads (FX3 -> FPGA, "TX") at OUT0/OUT1, IN threads (FPGA -> FX3, "RX") at IN0/IN1.
//   OUT: the host side calls put_word(o, w) / end_transfer(o). Words go into FX3 buffers of BUF_WORDS; a buffer
//        commits when it is full or at the end of a transfer whose buffer length is not a multiple of USB_WORDS
//        (a transfer ending on a 1 KiB multiple below a full buffer leaves the buffer open: the next transfer's words
//        follow in the same buffer, as on the real chip). READY = a committed buffer is current; WATERMARK = more
//        than WM_RD words remain in it. After the last word of a buffer READY is low for SWITCH clocks.
//   IN:  writes go into the current buffer; PKTEND commits it (short packet), a full buffer commits by itself.
//        NBUF buffers per thread; a committed buffer is "collected" by the host after a random delay of up to
//        HOST_DELAY clocks, freeing it. READY = a free buffer (and not switching); WATERMARK = more than WM_WR words
//        of space. Every committed buffer is logged: in_len/in_start/in_pkend (words in in_mem).
// Flags: the addressed thread's {WATERMARK, READY} on ctl[1:0], changing 2 clocks after the edge at which the strobe
// that caused the change was sampled (docs/PROTOCOL.md, "Flag latency": AN65974's current-thread flag timing,
// consistent with a working implementation on hardware), and 2 clocks after the edge that samples a new fifoadr. Read data: slrd low sampled at edge k -> the word is on d between edges k+1 and k+2.
//
// Protocol assertions (each failure counts in `errors` and prints, the first 30 of them):
//   slcs high with a strobe low; slrd and slwr low together; slrd low with sloe high (sloe and slrd may go low on
//   the same edge); slwr low with sloe low; pktend low without slwr; a read of an IN thread or a write of an OUT thread;
//   read with no committed data (underflow) or during a buffer switch; write with no free buffer (overflow); a write burst continuing more than 2 edges
//   after WATERMARK was low at the pin, a read burst more than 3 (docs/PROTOCOL.md "Read over-run allowance"); a strobe fewer than
//   FLAG_SETTLE edges after an address change (flags not yet valid at the FPGA); an address change while sloe is
//   low or a strobe is low; sloe rising fewer than 3 edges after a read (pipeline not drained); X/Z on d during a
//   write.
// Counted, not failed (docs/PROTOCOL.md: behaviour the FX3 tolerates):
//   in_held[i]   PKTEND committing a buffer of a 1 KiB multiple below full (the real FX3 would hold it: a
//                host-visible merge; the model commits it so the bench can still check the data);
//   in_pe_full[i] PKTEND with the word that fills the buffer (it commits either way);
//   min_adr_rd / min_adr_wr / min_adr_pe / min_settle: the smallest distance observed from the last read strobe,
//                write strobe, PKTEND to an address change, and from an address change to the next strobe (edges
//                between the two sampling edges); printed by the task report. The bench decides what to require.
`timescale 1ns/1ps
module fx3_model #(
    parameter BUF_WORDS = 4096,     // 16 KiB DMA buffers
    parameter USB_WORDS = 256,      // 1 KiB SuperSpeed max packet
    parameter NBUF = 2,
    parameter WM_RD = 5,            // read watermark, words remaining: the firmware's CyU3PGpifSocketConfigure value
    parameter WM_WR = 6,            //   for the OUT threads (5) and IN threads (6) (docs/PROTOCOL.md "Watermarks")
    parameter FLAG_LAT = 2,         // clocks from the sampled strobe / address to the flag pins: 2 (AN65974, current-
                                    //   thread flags) or 3 (the datasheet's tFAD for writes, ADDR->FLAGS)
    parameter SWITCH = 16,          // clocks READY stays low while the DMA moves to the next buffer
    parameter HOST_DELAY = 400,     // max clocks before the host collects a committed IN buffer
    parameter USB_LAT = 0,          // >0: USB drain model instead of HOST_DELAY (docs/PROTOCOL.md "DMA buffer count"): committed
    parameter USB_CPW256 = 256,     //   IN buffers go to USB one at a time, in order, each taking USB_LAT + words *
                                    //   USB_CPW256 / 256 clocks (256 = one word per clock = 400 MB/s at 100 MHz)
    parameter FLAG_SETTLE = 5,      // edges after an address change before a strobe is legal (2 here + 2 in the FPGA + 1)
    parameter QWORDS = 1 << 17,     // queue / log size per thread, words
    parameter QBUFS = 1 << 10,      // buffers per thread in the logs
    parameter OUT0 = 0, parameter OUT1 = 2, parameter IN0 = 1, parameter IN1 = 3,
    parameter SEED = 1
) (
    input clk,
    input [1:0] fifoadr,
    input sloe, input slrd, input slwr, input slcs, input pktend,
    inout [31:0] d,
    output [3:0] ctl
);
    integer errors = 0;
    integer seed = SEED;

    task fail(input [8*72-1:0] msg);
        begin
            errors = errors + 1;
            if (errors <= 30) $display("%t fx3_model ASSERT: %0s (adr %0d)", $time, msg, fifoadr);
        end
    endtask

    // ---------------- OUT threads (index o = 0, 1)
    reg [31:0] q_mem [0:2*QWORDS-1];        // queued words, thread o at o*QWORDS
    integer q_wp [0:1];                     // words written by the host
    integer q_rp [0:1];                     // words read by the FPGA
    integer b_end [0:2*QBUFS-1];            // committed buffer end positions (absolute word index)
    integer b_head [0:1], b_tail [0:1];
    integer open_len [0:1];                 // words in the buffer being filled by the host
    integer held_transfers [0:1];           // transfers that ended on a 1 KiB multiple (buffer left open)
    integer o_switch [0:1];
    integer out_reads [0:1];

    task put_word(input integer o, input [31:0] w);
        begin
            q_mem[o*QWORDS + (q_wp[o] % QWORDS)] = w;
            q_wp[o] = q_wp[o] + 1;
            open_len[o] = open_len[o] + 1;
            if (open_len[o] == BUF_WORDS) commit_out(o);
        end
    endtask

    task commit_out(input integer o);
        begin
            b_end[o*QBUFS + (b_tail[o] % QBUFS)] = q_wp[o];
            b_tail[o] = b_tail[o] + 1;
            open_len[o] = 0;
        end
    endtask

    task end_transfer(input integer o);
        begin
            if (open_len[o] != 0) begin
                if (open_len[o] % USB_WORDS != 0) commit_out(o);
                else held_transfers[o] = held_transfers[o] + 1;
            end
        end
    endtask

    function integer out_remaining(input integer o);
        begin
            if (b_head[o] == b_tail[o]) out_remaining = 0;
            else out_remaining = b_end[o*QBUFS + (b_head[o] % QBUFS)] - q_rp[o];
        end
    endfunction

    // ---------------- IN threads (index i = 0, 1)
    reg [31:0] in_mem [0:2*QWORDS-1];       // every word written, thread i at i*QWORDS
    integer in_wp [0:1];
    integer in_len [0:2*QBUFS-1], in_start [0:2*QBUFS-1];
    reg in_pkend [0:2*QBUFS-1];
    integer in_nbuf [0:1];                  // committed buffers logged
    integer fill [0:1];                     // words in the current buffer
    integer pending [0:1];                  // committed, not yet collected by the host
    integer collect_at [0:1];
    integer plen [0:31];                    // USB drain model: lengths of the pending buffers, thread i at i*16
    integer p_head [0:1], p_tail [0:1];
    integer usb_busy_clks [0:1];            // clocks the USB side spent draining (utilisation)
    integer i_switch [0:1];
    integer pktend_commits [0:1], full_commits [0:1];
    integer in_held [0:1], in_pe_full [0:1];
    integer min_adr_rd = 1000, min_adr_wr = 1000, min_adr_pe = 1000, min_settle = 1000;
    task report;
        $display("fx3_model: min edges read->adr %0d, write->adr %0d, pktend->adr %0d, adr->strobe %0d; PKTEND on 1 KiB multiple (held) %0d/%0d, PKTEND on filling word %0d/%0d",
                 min_adr_rd, min_adr_wr, min_adr_pe, min_settle, in_held[0], in_held[1], in_pe_full[0], in_pe_full[1]);
    endtask

    task commit_in(input integer i, input pe);
        begin
            in_len[i*QBUFS + in_nbuf[i]] = fill[i];
            in_start[i*QBUFS + in_nbuf[i]] = in_wp[i] - fill[i];
            in_pkend[i*QBUFS + in_nbuf[i]] = pe;
            in_nbuf[i] = in_nbuf[i] + 1;
            if (pe) pktend_commits[i] = pktend_commits[i] + 1; else full_commits[i] = full_commits[i] + 1;
            plen[i*16 + (p_tail[i] % 16)] = fill[i];
            p_tail[i] = p_tail[i] + 1;
            fill[i] = 0;
            pending[i] = pending[i] + 1;
            i_switch[i] = SWITCH;
        end
    endtask

    // ---------------- address map helpers
    function integer kind(input [1:0] a);   // 0 = OUT0, 1 = OUT1, 2 = IN0, 3 = IN1
        begin
            if (a == OUT0) kind = 0; else if (a == OUT1) kind = 1; else if (a == IN0) kind = 2; else kind = 3;
        end
    endfunction

    function [1:0] flags_of(input [1:0] a);   // {WATERMARK, READY}
        integer k, r;
        begin
            k = kind(a);
            if (k < 2) begin
                r = out_remaining(k);
                flags_of[0] = (r > 0) && (o_switch[k] == 0);
                flags_of[1] = flags_of[0] && (r > WM_RD);
            end else begin
                flags_of[0] = (pending[k-2] < NBUF) && (i_switch[k-2] == 0);
                flags_of[1] = flags_of[0] && (BUF_WORDS - fill[k-2] > WM_WR);
            end
        end
    endfunction

    // ---------------- flag pipeline and read data pipeline
    reg [1:0] adr_q = 0;
    reg [1:0] st1 = 0, st2 = 0, st3 = 0;
    reg [31:0] p1 = 0, p2 = 0;
    wire [1:0] stn = (FLAG_LAT == 3) ? st3 : st2;
    assign ctl = {2'b00, stn};
    assign d = sloe ? 32'bz : p2;

    // ---------------- protocol history
    reg [1:0] adr_prev = 0;
    reg sloe_prev = 1;
    reg rd_prev = 0, wr_prev = 0;
    reg [4:0] wm_hist = 5'b11111;           // WATERMARK output: [k] = as seen at the edge k+1 before this one
    integer since_adr = 100, since_rd = 100, since_wr = 100, since_pe = 100;

    integer i, k, r, pseed;
    initial begin
        if ($value$plusargs("seed=%d", pseed)) seed = SEED + 31 * pseed;
        for (i = 0; i < 2; i = i + 1) begin
            q_wp[i] = 0; q_rp[i] = 0; b_head[i] = 0; b_tail[i] = 0; open_len[i] = 0; held_transfers[i] = 0;
            o_switch[i] = 0; out_reads[i] = 0;
            in_wp[i] = 0; in_nbuf[i] = 0; fill[i] = 0; pending[i] = 0; collect_at[i] = 0; i_switch[i] = 0;
            pktend_commits[i] = 0; full_commits[i] = 0; in_held[i] = 0; in_pe_full[i] = 0;
            p_head[i] = 0; p_tail[i] = 0; usb_busy_clks[i] = 0;
        end
    end

    always @(posedge clk) begin
        // flags of the addressed thread, as the state stands before this edge's updates: a strobe sampled at edge k
        // changes the state at k, st1 takes it at k+1 and ctl (st2) shows it after edge k+2: 2 clocks of latency.
        // A new fifoadr sampled at edge a: st1 = flags of the new thread at a+1, ctl after a+2.
        adr_q <= fifoadr;
        st1 <= flags_of(adr_q);
        st2 <= st1;
        st3 <= st2;
        p2 <= p1;

        // ---- protocol checks on the sampled strobes
        if (slcs && (!slrd || !slwr || !pktend)) fail("strobe low with slcs high");
        if (!slrd && !slwr) fail("slrd and slwr low together");
        if (!slrd && sloe) fail("slrd low with sloe high (FX3 not driving the bus)");
        if (!slwr && !sloe) fail("slwr low while sloe low (FX3 driving the bus)");
        if (!pktend && slwr) fail("pktend low without slwr");
        if ((!slrd || !slwr) && since_adr < FLAG_SETTLE) fail("strobe before the flags of a new address settled");
        if ((!slrd || !slwr) && since_adr < min_settle) min_settle = since_adr;
        if (fifoadr != adr_prev) begin
            if (!sloe) fail("address change while sloe low");
            if (!slrd || !slwr) fail("address change with a strobe low");
            if (since_rd < min_adr_rd) min_adr_rd = since_rd;
            if (since_wr < min_adr_wr) min_adr_wr = since_wr;
            if (since_pe < min_adr_pe) min_adr_pe = since_pe;
        end
        if (sloe && !sloe_prev && since_rd < 3) fail("sloe raised before the read pipeline drained");
        // bursts must end once WATERMARK is low at the pin. wm_hist[j] = the pin as sampled j+1 edges before this one.
        // With the pin first sampled low at edge e, a read strobe may still be low at e+1, e+2 and e+3 (two resample
        // registers plus the register that drives slrd: docs/PROTOCOL.md "Read over-run allowance") and fails at e+4;
        // a write strobe may be low at e+1 and e+2 (one clock more than the decision needs: the pad word after a
        // 1 KiB-multiple packet end) and fails at e+3.
        if (!slwr && wr_prev && !wm_hist[1] && !wm_hist[2])
            fail("write burst continued after WATERMARK went low");
        if (!slrd && rd_prev && !wm_hist[1] && !wm_hist[2] && !wm_hist[3])
            fail("read burst continued more than 3 edges after WATERMARK went low");

        // ---- read
        if (!slrd) begin
            k = kind(fifoadr);
            if (k >= 2) fail("read of an IN thread");
            else begin
                r = out_remaining(k);
                if (r <= 0) fail("read underflow: no committed data");
                else if (o_switch[k] != 0) fail("read during a buffer switch");
                else begin
                    p1 <= q_mem[k*QWORDS + (q_rp[k] % QWORDS)];
                    q_rp[k] = q_rp[k] + 1;
                    out_reads[k] = out_reads[k] + 1;
                    if (r == 1) begin
                        b_head[k] = b_head[k] + 1;
                        o_switch[k] = SWITCH;
                    end
                end
            end
        end else p1 <= 32'hDEAD0000 | ($random(seed) & 16'hFFFF);   // garbage when no read: the FPGA must ignore it

        // ---- write
        if (!slwr) begin
            k = kind(fifoadr);
            if (k < 2) fail("write of an OUT thread");
            else begin
                k = k - 2;
                if (^d === 1'bx) fail("X or Z on the bus during a write");
                if (pending[k] >= NBUF) fail("write overflow: no free buffer");
                else if (i_switch[k] != 0) fail("write during a buffer switch");
                else begin
                    in_mem[k*QWORDS + (in_wp[k] % QWORDS)] = d;
                    in_wp[k] = in_wp[k] + 1;
                    fill[k] = fill[k] + 1;
                    if (!pktend) begin
                        if (fill[k] == BUF_WORDS) in_pe_full[k] = in_pe_full[k] + 1;
                        else if (fill[k] % USB_WORDS == 0) in_held[k] = in_held[k] + 1;
                        commit_in(k, 1);
                    end else if (fill[k] == BUF_WORDS) commit_in(k, 0);
                end
            end
        end

        // ---- buffer switches and host collection
        for (i = 0; i < 2; i = i + 1) begin
            if (o_switch[i] > 0) o_switch[i] = o_switch[i] - 1;
            if (i_switch[i] > 0) i_switch[i] = i_switch[i] - 1;
            if (pending[i] > 0) begin
                usb_busy_clks[i] = usb_busy_clks[i] + ((USB_LAT > 0) ? 1 : 0);
                if (collect_at[i] == 0) collect_at[i] = (USB_LAT > 0)
                    ? 1 + USB_LAT + (plen[i*16 + (p_head[i] % 16)] * USB_CPW256 + 255) / 256
                    : 1 + ({$random(seed)} % HOST_DELAY);
                else if (collect_at[i] == 1) begin
                    pending[i] = pending[i] - 1;
                    p_head[i] = p_head[i] + 1;
                    collect_at[i] = 0;
                end else collect_at[i] = collect_at[i] - 1;
            end
        end

        // ---- history
        since_adr = (fifoadr != adr_prev) ? 0 : since_adr + 1;
        since_rd = !slrd ? 0 : since_rd + 1;
        since_wr = !slwr ? 0 : since_wr + 1;
        since_pe = !pktend ? 0 : since_pe + 1;
        adr_prev <= fifoadr;
        sloe_prev <= sloe;
        rd_prev <= !slrd;
        wr_prev <= !slwr;
        wm_hist <= {wm_hist[3:0], stn[1]};
    end
endmodule
