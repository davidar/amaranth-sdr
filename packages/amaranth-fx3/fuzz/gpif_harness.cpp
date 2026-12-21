// Coverage-guided fuzzing harness for FlatSlaveFifo32 (amaranth_fx3.slavefifo) against a pin-level C++ model
// of the FX3 synchronous slave FIFO (after bench/fx3_model.v, with its timing figures turned
// into per-trace knobs). README.md. SPDX-License-Identifier: MIT
//
//   gpif_fuzz serve | run <trace> [-v] [--cov f] [--log f]
//
// Knobs inside the contract (docs/PROTOCOL.md): flag latency 2, watermarks 5 (read) / 6 (write), buffer switch
// time 2..68 clocks (tSSD), 1..4 IN buffers, host collection delay. Outside it (trace flag b0): flag latency 3,
// smaller watermarks, one-clock READY glitches. Findings from a trace with an out-of-contract knob are prefixed
// "ooc_", so the report can tell a bug from a margin measurement.
#include "Vgpif_wrap.h"
#include "Vgpif_wrap___024root.h"
#include "Vgpif_wrap__Syms.h"
#include "verilated.h"
#include "verilated_cov.h"
#include <algorithm>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <vector>

static std::string fmt(const char* f, ...) {
    char b[512]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); return b;
}
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 7) {}
    uint32_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t)(s >> 11); }
    bool chance(uint32_t p256) { return (next() & 255) < p256; }
    uint32_t range(uint32_t lo, uint32_t hi) { return hi <= lo ? lo : lo + next() % (hi - lo + 1); }
};

static const int BUF_WORDS = 4096, USB_WORDS = 256, MAX_WORDS = 4096;

// ------------------------------------------------------------------------------------------------ trace
enum { OP_OUTX = 1, OP_INPKT = 2, OP_IDLE = 3, OP_TREADY = 4, OP_ENB = 5, OP_FPER = 6, OP_RST = 7, OP_DRAIN = 8 };
struct TOp { uint8_t code; uint32_t a = 0, b = 0, c = 0; std::vector<uint32_t> w; };
struct Trace {
    uint32_t fhalf = 5000, seed = 1, flags = 0;
    uint8_t flag_lat = 2, wm_rd = 5, wm_wr = 6, nbuf = 2, sw_min = 16, sw_max = 16, glitch_p = 0, adr_lat = 2;
    uint16_t host_delay = 400;
    std::vector<TOp> ops;
};
static bool load_trace(const char* path, Trace& t, std::string& err) {
    FILE* f = fopen(path, "rb"); if (!f) { err = "cannot open"; return false; }
    std::vector<uint8_t> d; uint8_t buf[65536]; size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) d.insert(d.end(), buf, buf + n);
    fclose(f);
    if (d.size() < 28 || memcmp(d.data(), "GPF1", 4)) { err = "bad magic"; return false; }
    size_t p = 4;
    auto u8 = [&](uint32_t& v) { if (p + 1 > d.size()) return false; v = d[p]; p += 1; return true; };
    auto u16 = [&](uint32_t& v) { if (p + 2 > d.size()) return false; v = d[p] | (d[p+1] << 8); p += 2; return true; };
    auto u32 = [&](uint32_t& v) { if (p + 4 > d.size()) return false; memcpy(&v, &d[p], 4); p += 4; return true; };
    uint32_t x;
    u32(t.fhalf); u32(t.seed); u32(t.flags);
    u8(x); t.flag_lat = x; u8(x); t.wm_rd = x; u8(x); t.wm_wr = x; u8(x); t.nbuf = x;
    u8(x); t.sw_min = x; u8(x); t.sw_max = x; u16(x); t.host_delay = x; u8(x); t.glitch_p = x; u8(x); t.adr_lat = x;
    u16(x);
    if (t.fhalf < 1500) t.fhalf = 1500;
    if (t.nbuf < 1) t.nbuf = 1;
    if (t.nbuf > 4) t.nbuf = 4;
    if (t.flag_lat < 2) t.flag_lat = 2;
    if (t.flag_lat > 3) t.flag_lat = 3;
    if (t.adr_lat < 2) t.adr_lat = 2;
    if (t.adr_lat > 3) t.adr_lat = 3;
    if (t.sw_min < 2) t.sw_min = 2;
    if (t.sw_max < t.sw_min) t.sw_max = t.sw_min;
    while (p < d.size()) {
        TOp o; o.code = d[p++]; bool ok = true;
        switch (o.code) {
        case OP_OUTX: case OP_INPKT: {       // u8 thread/path, u8 flag (OUTX: end transfer / INPKT: gap), u16 n, words
            ok = u8(o.a) && u8(o.b) && u16(o.c) && p + 4 * o.c <= d.size();
            for (uint32_t i = 0; ok && i < o.c; ++i) { uint32_t w; u32(w); o.w.push_back(w); }
            break; }
        case OP_IDLE: case OP_ENB: case OP_FPER: ok = u32(o.a); break;
        case OP_TREADY: ok = u8(o.a) && u8(o.b); break;
        case OP_RST: ok = u8(o.a) && u16(o.b); break;
        case OP_DRAIN: break;
        default: err = fmt("unknown op %d", o.code); return false;
        }
        if (!ok) { err = "truncated"; return false; }
        t.ops.push_back(std::move(o));
    }
    return true;
}

struct Finding {
    std::vector<std::string> v; bool ooc = false;
    void add(const std::string& k, const std::string& d) { if (v.size() < 40) v.push_back((ooc ? "ooc_" : "") + k + ": " + d); }
};

// ------------------------------------------------------------------------------------------------ FX3 model
struct Fx3 {
    const Trace& tr; Rng& rng; Finding& find; FILE* log;
    // OUT threads o = 0 (adr 0, data) and 1 (adr 2, control)
    std::vector<uint32_t> q[2];       // all words the host wrote
    size_t rp[2] = {0, 0};
    std::deque<size_t> b_end[2];      // committed buffer end positions
    size_t open_len[2] = {0, 0};
    int o_switch[2] = {0, 0};
    std::vector<size_t> buf_ends[2];  // every committed end, for the reference framer
    // IN threads i = 0 (adr 1, data) and 1 (adr 3, response)
    std::vector<uint32_t> in_w[2]; std::vector<uint8_t> in_pe[2];   // every word written + PKTEND flag
    std::vector<size_t> in_fill_before[2];
    int fill[2] = {0, 0}, pending[2] = {0, 0}, collect_at[2] = {0, 0}, i_switch[2] = {0, 0};
    // pins
    int adr_q = 0; int st[4] = {0, 0, 0, 0}; uint32_t p1 = 0, p2 = 0; int adr_hist[4] = {0, 0, 0, 0};
    // history for the protocol checks
    int adr_prev = 0; bool sloe_prev = true, rd_prev = false, wr_prev = false;
    uint32_t wm_hist = 0x1F;
    int since_adr = 100, since_rd = 100, since_wr = 100, since_pe = 100;
    int min_adr_rd = 1000, min_adr_wr = 1000, min_adr_pe = 1000, min_settle = 1000;
    uint64_t cyc = 0; int glitch = 0; int reset_edges = 0; bool in_reset = false;
    long reads = 0, writes = 0;

    Fx3(const Trace& t, Rng& r, Finding& f, FILE* l) : tr(t), rng(r), find(f), log(l) {}

    static int kind(int a) { return a == 0 ? 0 : a == 2 ? 1 : a == 1 ? 2 : 3; }
    void put_word(int o, uint32_t w) {
        q[o].push_back(w); open_len[o]++;
        if (open_len[o] == (size_t)BUF_WORDS) commit_out(o);
    }
    void commit_out(int o) { b_end[o].push_back(q[o].size()); buf_ends[o].push_back(q[o].size()); open_len[o] = 0; }
    void end_transfer(int o) {
        if (open_len[o] && open_len[o] % USB_WORDS != 0) commit_out(o);   // a 1 KiB multiple stays open (held)
    }
    long out_remaining(int o) { return b_end[o].empty() ? 0 : (long)(b_end[o].front() - rp[o]); }
    int switch_time() { return (int)rng.range(tr.sw_min, tr.sw_max); }
    int flags_of(int a) {
        int k = kind(a), f = 0;
        if (k < 2) {
            long r = out_remaining(k);
            bool rdy = r > 0 && o_switch[k] == 0;
            f = rdy | ((rdy && r > tr.wm_rd) << 1);
        } else {
            int i = k - 2;
            bool rdy = pending[i] < tr.nbuf && i_switch[i] == 0;
            f = rdy | ((rdy && BUF_WORDS - fill[i] > tr.wm_wr) << 1);
        }
        if (glitch) f &= ~1, f &= ~2;
        return f;
    }
    int ctl() { return st[tr.flag_lat - 1]; }

    // one rising edge of gpif_clk: the pins as sampled at this edge
    void edge(int fifoadr, bool sloe, bool slrd, bool slwr, bool slcs, bool pktend, uint32_t d, bool dut_oe) {
        cyc++;
        int pin_now = ctl();               // the flags the FPGA samples at this edge
        // flag pipeline: st[0] = flags of the sampled address one edge ago
        int f = flags_of(adr_q);
        st[3] = st[2]; st[2] = st[1]; st[1] = st[0]; st[0] = f;
        adr_q = fifoadr;
        p2 = p1;
        if (tr.glitch_p && glitch == 0 && rng.chance(tr.glitch_p)) glitch = 1; else glitch = 0;
        // protocol checks (paused while the FPGA is in reset and for a few edges after)
        if (in_reset) reset_edges = 12;
        Finding* fsave = &find; Finding mute; mute.ooc = find.ooc;
        Finding& find = reset_edges > 0 ? mute : *fsave;
        if (reset_edges > 0) reset_edges--;
        if (slcs && (!slrd || !slwr || !pktend)) find.add("fx3_proto", "strobe low with slcs high");
        if (!slrd && !slwr) find.add("fx3_proto", "slrd and slwr low together");
        if (!slrd && sloe) find.add("fx3_proto", "slrd low with sloe high");
        if (!slwr && !sloe) find.add("fx3_proto", "slwr low while sloe low");
        if (!pktend && slwr) find.add("fx3_proto", "pktend low without slwr");
        if ((!slrd || !slwr) && since_adr < 5) find.add("fx3_proto", fmt("strobe %d edges after an address change", since_adr));
        if ((!slrd || !slwr) && since_adr < min_settle) min_settle = since_adr;
        if (fifoadr != adr_prev) {
            if (!sloe) find.add("fx3_proto", "address change while sloe low");
            if (!slrd || !slwr) find.add("fx3_proto", "address change with a strobe low");
            min_adr_rd = std::min(min_adr_rd, since_rd); min_adr_wr = std::min(min_adr_wr, since_wr);
            min_adr_pe = std::min(min_adr_pe, since_pe);
            if (since_rd < 5) find.add("fx3_minima", fmt("address change %d edges after a read (block minimum 5)", since_rd));
            if (since_wr < 3) find.add("fx3_minima", fmt("address change %d edges after a write (block minimum 3)", since_wr));
            if (since_pe < 3) find.add("fx3_minima", fmt("address change %d edges after PKTEND (block minimum 3)", since_pe));
        }
        if (sloe && !sloe_prev && since_rd < 3) find.add("fx3_proto", "sloe raised before the read pipeline drained");
        if (!slwr && wr_prev && !(wm_hist & 2) && !(wm_hist & 4)) find.add("fx3_proto", "write burst continued after WATERMARK went low");
        if (!slrd && rd_prev && !(wm_hist & 2) && !(wm_hist & 4) && !(wm_hist & 8))
            find.add("fx3_proto", "read burst continued more than 3 edges after WATERMARK went low");
        if (!slwr && !dut_oe) find.add("fx3_bus", "write strobe while the FPGA does not drive the bus");
        // read
        if (!slrd) {
            int k = kind(fifoadr);
            if (k >= 2) find.add("fx3_proto", "read of an IN thread");
            else {
                long r = out_remaining(k);
                if (r <= 0) find.add("fx3_proto", "read underflow: no committed data");
                else if (o_switch[k]) find.add("fx3_proto", "read during a buffer switch");
                else {
                    p1 = q[k][rp[k]++]; reads++;
                    if (r == 1) { b_end[k].pop_front(); o_switch[k] = switch_time(); }
                }
            }
        } else p1 = 0xDEAD0000u | (rng.next() & 0xFFFF);
        // write
        if (!slwr) {
            int k = kind(fifoadr);
            if (k < 2) find.add("fx3_proto", "write of an OUT thread");
            else {
                int i = k - 2;
                if (pending[i] >= tr.nbuf) find.add("fx3_proto", "write overflow: no free buffer");
                else if (i_switch[i]) find.add("fx3_proto", "write during a buffer switch");
                else {
                    in_fill_before[i].push_back(fill[i]);
                    in_w[i].push_back(d); in_pe[i].push_back(!pktend); fill[i]++; writes++;
                    if (!pktend || fill[i] == BUF_WORDS) {
                        fill[i] = 0; pending[i]++; i_switch[i] = switch_time();
                    }
                }
            }
        }
        for (int i = 0; i < 2; ++i) {
            if (o_switch[i] > 0) o_switch[i]--;
            if (i_switch[i] > 0) i_switch[i]--;
            if (pending[i] > 0) {
                if (collect_at[i] == 0) collect_at[i] = 1 + (int)(rng.next() % (tr.host_delay + 1));
                else if (collect_at[i] == 1) { pending[i]--; collect_at[i] = 0; }
                else collect_at[i]--;
            }
        }
        since_adr = fifoadr != adr_prev ? 0 : since_adr + 1;
        since_rd = !slrd ? 0 : since_rd + 1;
        since_wr = !slwr ? 0 : since_wr + 1;
        since_pe = !pktend ? 0 : since_pe + 1;
        adr_prev = fifoadr; sloe_prev = sloe; rd_prev = !slrd; wr_prev = !slwr;
        wm_hist = ((wm_hist << 1) | ((pin_now >> 1) & 1)) & 0x1F;
    }
};

// ------------------------------------------------------------------------------------------------ bench
struct Bench {
    std::unique_ptr<VerilatedContext> ctx;
    std::unique_ptr<Vgpif_wrap> top;
    Finding find; FILE* log = nullptr;
    Trace tr; Rng rng{1};
    std::unique_ptr<Fx3> fx;
    uint64_t next_g = 5000, next_f = 1777; bool g_hi = false, f_hi = false; uint32_t fhalf = 5000;
    uint64_t gcyc = 0, fcyc = 0;
    bool enb = true; uint64_t enb_low_until = 0;
    bool grst = true, frst = true; uint64_t grst_until = 0, frst_until = 0;
    bool resets_happened = false;
    // IN sources (fifo clock): rx (0), resp (1)
    struct InPkt { std::vector<uint64_t> beats; uint8_t gap; };
    std::deque<InPkt> inq[2]; size_t in_beat[2] = {0, 0}; bool in_valid[2] = {false, false};
    std::vector<std::vector<uint32_t>> in_expect[2];   // expected written words per packet
    // OUT sinks: tx (0), ctrl (1)
    uint8_t tready_p[2] = {255, 255};
    std::vector<uint32_t> out_got[2]; std::vector<size_t> out_pkt_ends[2]; uint64_t berr[2] = {0, 0};
    std::vector<uint64_t> cur_pkt[2];
    // axi hold checks on the OUT ports
    bool hold[2] = {false, false}; uint64_t hold_d[2] = {0, 0}; bool hold_l[2] = {false, false};

    Bench(const Trace& t, FILE* l) : tr(t), log(l) {
        ctx.reset(new VerilatedContext); top.reset(new Vgpif_wrap(ctx.get()));
        rng = Rng(t.seed);
        find.ooc = (t.flags & 1) && (t.flag_lat == 3 || t.wm_rd < 5 || t.wm_wr < 6 || t.glitch_p || t.adr_lat == 3);
        fx.reset(new Fx3(tr, rng, find, log));
        fhalf = t.fhalf;
    }
    uint32_t* cov() { return top->rootp->vlSymsp->__Vcoverage; }
    size_t ncov() { return sizeof(top->rootp->vlSymsp->__Vcoverage) / 4; }

    void enqueue_in(int path, const std::vector<uint32_t>& w, uint8_t gap) {
        if (w.empty()) return;
        InPkt p; p.gap = gap;
        std::vector<uint32_t> x = w; bool odd = x.size() & 1;
        if (odd) x.push_back(0xBAD00000u | (uint32_t)(x.size() & 0xFFFF));
        for (size_t i = 0; i < x.size(); i += 2) p.beats.push_back(((uint64_t)x[i] << 32) | x[i + 1]);
        inq[path].push_back(p);
        // what the unpacker emits (docs/PROTOCOL.md, slavefifo.py Unpacker): words up to the CHDR count, but at least to the
        // high half of the last beat, at most to its low half
        size_t n = ((w[0] & 0xFFFF) + 3) / 4, beats = p.beats.size(), emit;
        if (n <= 2 * beats - 1) emit = 2 * beats - 1; else emit = 2 * beats;
        // a packet of n <= 2*beats-1 words: the low half of the last beat is dropped; nothing earlier is
        in_expect[path].push_back(std::vector<uint32_t>(x.begin(), x.begin() + emit));
    }
    void drive_fifo_inputs() {
        Vgpif_wrap* t = top.get();
        for (int j = 0; j < 2; ++j) {
            // (the upstream also leaves reset with the FIFO side: it offers nothing for 4 FIFO clocks after the
            // release unless trace flags b1 or b2 is set; a beat offered in the release window loses its first word:
            // finding G2)
            bool quiet = frst || (!(tr.flags & 6) && fcyc < frst_until + 4);   // flags b2: offer at once, resets still aligned
            if (!in_valid[j] && !quiet && !inq[j].empty() && !rng.chance(inq[j].front().gap)) in_valid[j] = true;
            uint64_t d = in_valid[j] ? inq[j].front().beats[in_beat[j]] : 0;
            bool l = in_valid[j] && in_beat[j] + 1 == inq[j].front().beats.size();
            if (j == 0) { t->rx_tdata = d; t->rx_tlast = l; t->rx_tvalid = in_valid[j]; }
            else { t->resp_tdata = d; t->resp_tlast = l; t->resp_tvalid = in_valid[j]; }
        }
        t->tx_tready = tready_p[0] == 255 || rng.chance(tready_p[0]);
        t->ctrl_tready = tready_p[1] == 255 || rng.chance(tready_p[1]);
        t->fifo_rst = frst;
    }
    void pre_fifo_edge() {
        Vgpif_wrap* t = top.get();
        if (frst) return;
        bool rf[2] = {t->rx_tvalid && t->rx_tready, t->resp_tvalid && t->resp_tready};
        for (int j = 0; j < 2; ++j) if (rf[j]) {
            if (++in_beat[j] == inq[j].front().beats.size()) { inq[j].pop_front(); in_beat[j] = 0; }
            in_valid[j] = false;
        }
        uint64_t od[2] = {t->tx_tdata, t->ctrl_tdata}; bool ol[2] = {(bool)t->tx_tlast, (bool)t->ctrl_tlast};
        bool ov[2] = {(bool)t->tx_tvalid, (bool)t->ctrl_tvalid}, orr[2] = {(bool)t->tx_tready, (bool)t->ctrl_tready};
        for (int j = 0; j < 2; ++j) {
            if (hold[j] && (!ov[j] || od[j] != hold_d[j] || ol[j] != hold_l[j]))
                find.add("axi_out", fmt("%s changed while stalled (fifo clock %llu)", j ? "ctrl" : "tx", (unsigned long long)fcyc));
            if (ov[j] && orr[j]) {
                cur_pkt[j].push_back(od[j]);
                if (ol[j]) { out_packet(j); cur_pkt[j].clear(); }
                hold[j] = false;
            } else if (ov[j]) { hold[j] = true; hold_d[j] = od[j]; hold_l[j] = ol[j]; } else hold[j] = false;
        }
        if (t->bus_error & 1) berr[0]++;
        if (t->bus_error & 2) berr[1]++;
    }
    void out_packet(int j) {
        // a packet of the CHDR count in its first word; the packer pads an odd count with a zero low half
        std::vector<uint32_t> w;
        for (auto b : cur_pkt[j]) { w.push_back(b >> 32); w.push_back((uint32_t)b); }
        size_t n = ((w[0] & 0xFFFF) + 3) / 4;
        if (n == 0 || n > (size_t)MAX_WORDS) { find.add("out_frame", fmt("%s packet with header %08x passed the checker", j ? "ctrl" : "tx", w[0])); return; }
        if (w.size() != ((n + 1) & ~(size_t)1)) find.add("out_frame", fmt("%s packet of %zu words for a count of %zu", j ? "ctrl" : "tx", w.size(), n));
        if ((n & 1) && w.size() == n + 1 && w[n] != 0) find.add("out_frame", "odd packet's low half not zero");
        for (size_t i = 0; i < std::min(n, w.size()); ++i) out_got[j].push_back(w[i]);
        out_pkt_ends[j].push_back(out_got[j].size());
    }
    void pre_gpif_edge() {
        Vgpif_wrap* t = top.get();
        if (t->dut_oe && t->fx3_drive) find.add("bus_contention", fmt("FPGA and FX3 both drive gpif_d (gpif clock %llu)", (unsigned long long)gcyc));
        fx->in_reset = grst;
        fx->edge(t->fifoadr, t->sloe, t->slrd, t->slwr, t->slcs, t->pktend, t->bus_d, t->dut_oe);
    }
    void drive_gpif_inputs() {
        Vgpif_wrap* t = top.get();
        t->gpif_ctl = fx->ctl();
        t->fx3_d = fx->p2;
        t->gpif_enb = enb;
        t->gpif_rst = grst;
    }
    void step() {
        uint64_t tn = std::min(next_g, next_f);
        bool eg = tn == next_g, ef = tn == next_f;
        bool gp = eg && !g_hi, fp = ef && !f_hi;
        if (gp) pre_gpif_edge();
        if (fp) pre_fifo_edge();
        if (eg) { g_hi = !g_hi; top->gpif_clk = g_hi; next_g += 5000; }
        if (ef) { f_hi = !f_hi; top->fifo_clk = f_hi; next_f += fhalf; }
        top->eval();
        if (gp) {
            gcyc++;
            if (grst && gcyc >= grst_until) grst = false;
            if (!enb && gcyc >= enb_low_until) enb = true;
            drive_gpif_inputs();
        }
        if (fp) { fcyc++; if (frst && fcyc >= frst_until) frst = false; drive_fifo_inputs(); }
        // the FX3 drives the bus while sloe is low (registered in the FPGA: follows after the edge)
        top->fx3_drive = !top->sloe;
        top->eval();
    }
    void run_g(uint64_t n) { uint64_t e = gcyc + n; while (gcyc < e) step(); }

    // ---------------------------------------------------------------------------------- reference checks
    void check_out(bool final_) {
        // reference framer over the committed word stream (docs/PROTOCOL.md as slavefifo.py's FrameChecker implements it)
        for (int o = 0; o < 2; ++o) {
            std::vector<uint32_t> exp; uint64_t bad = 0;
            const std::vector<uint32_t>& q = fx->q[o];
            size_t committed = fx->buf_ends[o].empty() ? 0 : fx->buf_ends[o].back();
            std::vector<size_t> ends = fx->buf_ends[o];
            size_t i = 0, e = 0;
            while (i < committed) {
                uint32_t h = q[i]; size_t n = ((h & 0xFFFF) + 3) / 4;
                if (n == 0 || n > (size_t)MAX_WORDS) {
                    bad++;
                    while (e < ends.size() && ends[e] <= i) e++;
                    i = e < ends.size() ? ends[e] : committed;    // drop to the end of this buffer, inclusive
                    continue;
                }
                if (i + n > committed) break;                        // the rest has not been committed yet
                exp.insert(exp.end(), q.begin() + i, q.begin() + i + n);
                i += n;
            }
            const std::vector<uint32_t>& got = out_got[o];
            size_t m = std::min(got.size(), exp.size());
            for (size_t k = 0; k < m; ++k)
                if (got[k] != exp[k]) { find.add("out_data", fmt("%s word %zu: got %08x expected %08x", o ? "ctrl" : "tx", k, got[k], exp[k])); break; }
            if (got.size() > exp.size()) find.add("out_data", fmt("%s delivered %zu words, only %zu expected", o ? "ctrl" : "tx", got.size(), exp.size()));
            if (final_) {
                if (got.size() < exp.size()) find.add("stall_out", fmt("%s delivered %zu of %zu words", o ? "ctrl" : "tx", got.size(), exp.size()));
                if (berr[o] != bad) find.add("out_berr", fmt("%s bus_error pulses %llu, bad headers %llu", o ? "ctrl" : "tx", (unsigned long long)berr[o], (unsigned long long)bad));
            }
        }
    }
    void check_in(bool final_) {
        for (int i = 0; i < 2; ++i) {
            const auto& W = fx->in_w[i]; const auto& PE = fx->in_pe[i]; const auto& FB = fx->in_fill_before[i];
            size_t wk = 0;
            const char* nm = i ? "resp" : "rx";
            size_t pk = 0;
            for (; pk < in_expect[i].size() && wk < W.size(); ++pk) {
                const auto& e = in_expect[i][pk];
                for (size_t k = 0; k < e.size(); ++k, ++wk) {
                    if (wk >= W.size()) { if (final_) find.add("stall_in", fmt("%s packet %zu: %zu of %zu words written", nm, pk, k, e.size())); return; }
                    if (W[wk] != e[k]) { find.add("in_data", fmt("%s packet %zu word %zu: got %08x expected %08x", nm, pk, k, W[wk], e[k])); return; }
                    bool last = k + 1 == e.size();
                    size_t fill_after = FB[wk] + 1;
                    if (PE[wk] && !last) { find.add("in_pktend", fmt("%s packet %zu: PKTEND on word %zu of %zu", nm, pk, k, e.size())); return; }
                    if (last && e.size() <= (size_t)MAX_WORDS) {
                        bool needs_pad = fill_after % USB_WORDS == 0 && fill_after != (size_t)BUF_WORDS;
                        if (PE[wk]) {
                            if (needs_pad) find.add("in_pad", fmt("%s packet %zu: PKTEND on a 1 KiB multiple (%zu words), no pad", nm, pk, fill_after));
                        } else if (fill_after == (size_t)BUF_WORDS) {
                            // the buffer filled with the last word and committed by itself
                        } else if (needs_pad) {
                            if (wk + 1 >= W.size()) { if (final_) find.add("stall_in", fmt("%s packet %zu: pad word missing", nm, pk)); return; }
                            if (!PE[wk + 1]) { find.add("in_pad", fmt("%s packet %zu: word after a 1 KiB-multiple end has no PKTEND", nm, pk)); return; }
                            wk++;                     // the pad (content is don't-care)
                        } else {
                            find.add("in_pktend", fmt("%s packet %zu: last word without PKTEND (buffer at %zu words)", nm, pk, fill_after)); return;
                        }
                    }
                }
            }
            if (wk < W.size()) find.add("in_data", fmt("%s: %zu words written beyond the packets sent", nm, W.size() - wk));
            if (final_ && pk < in_expect[i].size()) find.add("stall_in", fmt("%s: %zu of %zu packets written", nm, pk, in_expect[i].size()));
        }
    }

    // Resets. By default both resets together, released at the same moment after >= 4 clocks of the slower domain
    // (the usual wiring drives gpif_rst and fifo_rst from one reset on one clock). Trace flags b1 allows either alone
    // and any width: the block then loses the words read while only fifo_rst is held (finding G1, a spec gap).
    void assert_resets(uint32_t which, uint32_t width) {
        uint32_t w = std::min<uint32_t>(std::max<uint32_t>(width, 2), 50);
        if (!(tr.flags & 2)) {
            which = 3;
            uint64_t ps = std::max<uint64_t>((uint64_t)w * 10000, 8ull * std::max<uint32_t>(fhalf, 5000));
            grst = frst = true;
            grst_until = gcyc + (ps + 9999) / 10000; frst_until = fcyc + (ps + 2 * fhalf - 1) / (2 * fhalf);
        } else {
            if (which & 1) { grst = true; grst_until = gcyc + w; }
            if (which & 2) { frst = true; frst_until = fcyc + w; }
        }
        fx->reset_edges = 12;              // the FX3 protocol checks pause over a reset and its recovery
        // the stream consumer and producer share the reset in the usual wiring: partial packets are forgotten
        if (which & 2) {
            for (int j = 0; j < 2; ++j) { cur_pkt[j].clear(); hold[j] = false; in_beat[j] = 0; in_valid[j] = false;
                                          if (!inq[j].empty()) inq[j].clear(); }
        }
    }
    void run() {
        Vgpif_wrap* t = top.get();
        t->gpif_clk = 0; t->fifo_clk = 0; t->gpif_rst = 1; t->fifo_rst = 1; t->gpif_enb = 1; t->fx3_drive = 0;
        t->tx_tready = 1; t->ctrl_tready = 1; t->rx_tvalid = 0; t->resp_tvalid = 0; t->eval();
        assert_resets(3, 10);
        run_g(30);
        for (const TOp& o : tr.ops) {
            switch (o.code) {
            case OP_OUTX: {
                int th = o.a & 1;
                for (auto w : o.w) fx->put_word(th, w);
                if (o.b & 1) fx->end_transfer(th);
                break; }
            case OP_INPKT: enqueue_in(o.a & 1, o.w, (uint8_t)o.b); break;
            case OP_IDLE: run_g(std::min<uint32_t>(o.a, 400000)); break;
            case OP_TREADY: tready_p[o.a & 1] = o.b; break;
            case OP_ENB: enb = false; enb_low_until = gcyc + std::min<uint32_t>(o.a, 2000); break;
            case OP_FPER: fhalf = std::max<uint32_t>(1500, std::min<uint32_t>(o.a, 50000)); break;
            case OP_RST:
                resets_happened = true;
                assert_resets(o.a, o.b);
                break;
            case OP_DRAIN: drain(200000); break;
            }
        }
        // end: every committed OUT word and every IN packet must get through
        tready_p[0] = tready_p[1] = 255;
        drain(600000);
        run_g(2000);
        if (!resets_happened) { check_out(true); check_in(true); }
        // (after a reset the FX3 keeps its buffers and the FPGA restarts mid-stream: no data oracle, only the
        // protocol checks and the end-of-run flags)
        uint32_t dbg = t->debug;
        if (dbg & (1u << 9)) find.add("dut_flag", "collision flag set (capture and flush in one clock)");
        if (dbg & (3u << 10)) find.add("dut_flag", "local read buffer overflow flag set");
    }
    bool all_done() {
        for (int j = 0; j < 2; ++j) if (!inq[j].empty()) return false;
        if (resets_happened) {             // only the OUT side's FX3 buffers have to be emptied
            for (int o = 0; o < 2; ++o) { size_t c = fx->buf_ends[o].empty() ? 0 : fx->buf_ends[o].back(); if (fx->rp[o] < c) return false; }
            return true;
        }
        for (int o = 0; o < 2; ++o) {
            size_t committed = fx->buf_ends[o].empty() ? 0 : fx->buf_ends[o].back();
            if (fx->rp[o] < committed) return false;
        }
        size_t nexp[2] = {0, 0};
        for (int i = 0; i < 2; ++i) for (auto& e : in_expect[i]) nexp[i] += e.size();
        for (int i = 0; i < 2; ++i) if (fx->in_w[i].size() < nexp[i]) return false;
        return true;
    }
    size_t progress() { return out_got[0].size() + out_got[1].size() + cur_pkt[0].size() + cur_pkt[1].size() + fx->reads + fx->writes; }
    void drain(uint64_t lim) {
        // until the FX3 side is done and nothing has moved for 3000 clocks plus a full store's worth of FIFO clocks (a 16 KiB packet is stored whole on the
        // FIFO side before it is forwarded, which at a slow FIFO clock takes a while after the bus reads ended)
        uint64_t e = gcyc + lim, quiet_since = gcyc; size_t last = progress();
        while (gcyc < e) {
            run_g(128);
            size_t p = progress();
            if (p != last) { last = p; quiet_since = gcyc; }
            // a whole-packet store forwards nothing until the last of up to 4096 words has crossed, one per FIFO clock,
            // and a bad header before it can discard up to a 4096-word buffer first: two packets of silence
            else if (all_done() && gcyc - quiet_since >= 3000 + 8600ull * 2 * fhalf / 10000) break;
        }
    }
};

struct CovMap {
    std::vector<uint8_t> virgin;
    static uint8_t bucket(uint32_t c) {
        if (!c) return 0; if (c == 1) return 1; if (c == 2) return 2; if (c == 3) return 4; if (c < 8) return 8;
        if (c < 16) return 16; if (c < 32) return 32; if (c < 128) return 64; return 128;
    }
    std::pair<int, int> merge(const uint32_t* c, size_t n) {
        if (virgin.size() != n) virgin.assign(n, 0);
        int np = 0, nb = 0;
        for (size_t i = 0; i < n; ++i) { uint8_t b = bucket(c[i]); if (b & ~virgin[i]) { if (!virgin[i]) np++; else nb++; virgin[i] |= b; } }
        return {np, nb};
    }
    size_t points() const { size_t k = 0; for (auto v : virgin) k += v != 0; return k; }
};

static int run_one(const char* path, CovMap* cm, const char* covout, const char* logp, std::string& line) {
    Trace tr; std::string err;
    if (!load_trace(path, tr, err)) { line = "RES ERR 0 0 0 0 | load: " + err; return 2; }
    FILE* lg = logp ? fopen(logp, "w") : nullptr;
    Bench b(tr, lg);
    b.run();
    std::pair<int, int> nc{0, 0};
    if (cm) nc = cm->merge(b.cov(), b.ncov());
    if (covout) b.ctx->coveragep()->write(covout);
    if (lg) {
        auto* r = b.top->rootp;
        fprintf(lg, "tx path at end: local level %u, cdc w_level %u, checker state %u, store inner %u r_rdy %u packets %u; bus state %u; out %zu/%zu cur %zu\n",
                (unsigned)r->gpif_wrap__DOT__dut__DOT__tx_path__DOT__local__DOT__w_level,
                (unsigned)r->gpif_wrap__DOT__dut__DOT__tx_path__DOT__cdc__DOT__w_level,
                (unsigned)r->gpif_wrap__DOT__dut__DOT__tx_path__DOT__chk__DOT__fsm_state,
                (unsigned)r->gpif_wrap__DOT__dut__DOT__tx_path__DOT__store__DOT__fifo__DOT__inner_level,
                (unsigned)r->gpif_wrap__DOT__dut__DOT__tx_path__DOT__store__DOT__fifo__DOT__r_rdy,
                (unsigned)r->gpif_wrap__DOT__dut__DOT__tx_path__DOT__store__DOT__packets,
                (unsigned)r->gpif_wrap__DOT__dut__DOT__bus__DOT__fsm_state, b.out_got[0].size(), b.out_got[1].size(), b.cur_pkt[0].size());
        fprintf(lg, "minima: read->adr %d write->adr %d pktend->adr %d adr->strobe %d; reads %ld writes %ld\n",
                b.fx->min_adr_rd, b.fx->min_adr_wr, b.fx->min_adr_pe, b.fx->min_settle, b.fx->reads, b.fx->writes);
        fclose(lg);
    }
    line = fmt("RES %s %d %d %llu %zu", b.find.v.empty() ? "OK" : "FAIL", nc.first, nc.second,
               (unsigned long long)b.gcyc, cm ? cm->points() : 0);
    for (auto& s : b.find.v) line += " | " + s;
    return b.find.v.empty() ? 0 : 1;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc >= 2 && !strcmp(argv[1], "serve")) {
        CovMap cm; char buf[4096];
        while (fgets(buf, sizeof buf, stdin)) {
            char path[2048] = {0}, cov[2048] = {0};
            int n = sscanf(buf, "RUN %2047s %2047s", path, cov);
            if (n < 1) continue;
            std::string line; run_one(path, &cm, n >= 2 ? cov : nullptr, nullptr, line);
            printf("%s\n", line.c_str()); fflush(stdout);
        }
        return 0;
    }
    if (argc >= 3 && !strcmp(argv[1], "run")) {
        const char* cov = nullptr; const char* lg = nullptr;
        for (int k = 3; k < argc; ++k) {
            if (!strcmp(argv[k], "--cov") && k + 1 < argc) cov = argv[++k];
            else if (!strcmp(argv[k], "--log") && k + 1 < argc) lg = argv[++k];
        }
        std::string line; int rc = run_one(argv[2], nullptr, cov, lg, line);
        printf("%s\n", line.c_str()); return rc;
    }
    fprintf(stderr, "usage: %s serve | run <trace> [--cov f] [--log f]\n", argv[0]);
    return 2;
}
