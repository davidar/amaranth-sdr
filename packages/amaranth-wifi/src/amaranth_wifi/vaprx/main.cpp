// Streaming driver for the Verilated WifiApRx (aprx.py): 60 MS/s samples in from a file, source-52
// words out, no Python in the loop. Two clocks per sample, strobe high on the first (as a 120 MHz host design with a 60 MS/s strobe drives it);
// `now` counts samples from 0.
//
//   vwifiaprx IN OFFSET COUNT OUT_WORDS [--cmds FILE] [--tail N] [--dbg FILE] [--progress N]
//
// IN: int16 I,Q interleaved from byte OFFSET (an .npy file's data, or raw), COUNT samples. --cmds: u32 command
// words, one per clock after reset. --tail: N zero samples after the input. OUT_WORDS: u32 words.
// --dbg: (int64 clock, int64 code, int64 value) for every clock with dbg_stb (debug builds only).
// --ev: rx_end events, int64 (clock, flags, end_ts, ra_lo32): flags bit 0 fcs_ok, 1 to_us, 2 ack_req, 3 group,
//       [7:4] rate nibble.
// --cca: int64 (clock, cca, cca_ed) at every change of either.
// --csi FILE (builds with WIFI_CSI, WifiApRx(csi=True)): the channel-state report words, u32; --csi-hold N holds
//       csi_ready low for the first N clocks after the commands.
#include "Vwifiaprx.h"
#include "verilated.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 5) { fprintf(stderr, "usage: %s IN OFFSET COUNT OUT [--cmds F] [--tail N] [--dbg F] [--progress N]\n", argv[0]); return 2; }
    const char* in_path = argv[1]; long offset = atol(argv[2]); long count = atol(argv[3]); const char* out_path = argv[4];
    const char* cmd_path = nullptr; const char* dbg_path = nullptr; const char* ev_path = nullptr; const char* cca_path = nullptr; long tail = 0, progress = 0;
    const char* csi_path = nullptr; long csi_hold = 0;
    for (int k = 5; k + 1 < argc; k += 2) {
        if (!strcmp(argv[k], "--cmds")) cmd_path = argv[k + 1];
        else if (!strcmp(argv[k], "--tail")) tail = atol(argv[k + 1]);
        else if (!strcmp(argv[k], "--dbg")) dbg_path = argv[k + 1];
        else if (!strcmp(argv[k], "--ev")) ev_path = argv[k + 1];
        else if (!strcmp(argv[k], "--cca")) cca_path = argv[k + 1];
        else if (!strcmp(argv[k], "--progress")) progress = atol(argv[k + 1]);
        else if (!strcmp(argv[k], "--csi")) csi_path = argv[k + 1];
        else if (!strcmp(argv[k], "--csi-hold")) csi_hold = atol(argv[k + 1]);
    }
    FILE* fin = fopen(in_path, "rb"); if (!fin) { perror(in_path); return 1; }
    fseek(fin, offset, SEEK_SET);
    FILE* fout = fopen(out_path, "wb"); if (!fout) { perror(out_path); return 1; }
    FILE* fdbg = dbg_path ? fopen(dbg_path, "wb") : nullptr;
    FILE* fev = ev_path ? fopen(ev_path, "wb") : nullptr;
    FILE* fcca = cca_path ? fopen(cca_path, "wb") : nullptr;
    int last_cca = -1;
    FILE* fcsi = csi_path ? fopen(csi_path, "wb") : nullptr;
    std::vector<uint32_t> cbuf;
    long csi_from = 0;
    std::vector<uint32_t> cmds;
    if (cmd_path) {
        FILE* f = fopen(cmd_path, "rb"); if (!f) { perror(cmd_path); return 1; }
        uint32_t w; while (fread(&w, 4, 1, f) == 1) cmds.push_back(w);
        fclose(f);
    }
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(1, argv);
    auto top = std::make_unique<Vwifiaprx>(ctx.get());
    long clocks = 0, nwords = 0;
    std::vector<uint32_t> obuf; obuf.reserve(1 << 16);
    auto tick = [&]() {
        top->clk = 0; top->eval();
        // sample outputs before the edge (valid/ready handshake completes on it)
        if (top->valid) { obuf.push_back(top->word); if (obuf.size() >= (1 << 16)) { fwrite(obuf.data(), 4, obuf.size(), fout); nwords += obuf.size(); obuf.clear(); } }
#ifdef WIFI_DEBUG
        if (fdbg && top->dbg_stb) { int64_t r[3] = {clocks, (int64_t)top->dbg_code, (int64_t)top->dbg_val}; fwrite(r, 8, 3, fdbg); }
#endif
        if (fev && top->rx_end) {
            int64_t r[4] = {clocks, (int64_t)(top->rx_fcs_ok | (top->rx_to_us << 1) | (top->rx_ack_req << 2) | (top->rx_group << 3) | (top->rx_rate << 4)),
                            (int64_t)top->rx_end_ts, (int64_t)(top->rx_ra & 0xFFFFFFFFull)};
            fwrite(r, 8, 4, fev);
        }
#ifdef WIFI_CSI
        top->csi_ready = clocks >= csi_from;
        top->eval();
        if (fcsi && top->csi_valid && top->csi_ready) cbuf.push_back(top->csi_word);
#endif
        if (fcca) {
            int c = top->cca | (top->cca_ed << 1);
            if (c != last_cca) { int64_t r[3] = {clocks, (int64_t)(c & 1), (int64_t)(c >> 1)}; fwrite(r, 8, 3, fcca); last_cca = c; }
        }
        top->clk = 1; top->eval();
        ++clocks;
    };
    top->rst = 1; top->stb_in = 0; top->cmd_stb = 0; top->i_in = 0; top->q_in = 0; top->ready = 1; top->now = 0; top->gain = 0;
    for (int k = 0; k < 4; ++k) tick();
    top->rst = 0; tick();
    for (uint32_t c : cmds) { top->cmd = c; top->cmd_stb = 1; tick(); top->cmd_stb = 0; }
    csi_from = clocks + csi_hold;
    const long chunk = 1 << 16;
    std::vector<int16_t> buf(2 * chunk);
    auto t0 = std::chrono::steady_clock::now();
    long total = count + tail;
    for (long base = 0; base < total; base += chunk) {
        long n = std::min(chunk, total - base);
        long have = 0;
        if (base < count) {
            long want = std::min(n, count - base);
            have = (long)fread(buf.data(), 4, want, fin);
            if (have < want) { fprintf(stderr, "short read at sample %ld\n", base + have); total = base + have; n = have; }
        }
        for (long k = have; k < n; ++k) buf[2 * k] = buf[2 * k + 1] = 0;
        for (long k = 0; k < n; ++k) {
            top->now = (uint32_t)(base + k) & 0xFFFFFF;
            top->i_in = (uint16_t)buf[2 * k] & 0xFFF; top->q_in = (uint16_t)buf[2 * k + 1] & 0xFFF; top->stb_in = 1;
            tick();
            top->stb_in = 0;
            tick();
        }
        if (progress && (base / chunk) % progress == progress - 1) {
            double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            fprintf(stderr, "[vwifiaprx] %ld samples, %.1f s, %.0f clocks/s, %ld words\n", base + n, s, 2.0 * (base + n) / s, nwords + (long)obuf.size());
        }
    }
    fwrite(obuf.data(), 4, obuf.size(), fout); nwords += obuf.size();
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    fprintf(stderr, "[vwifiaprx] done: %ld samples, %ld clocks, %.2f s, %.0f clocks/s, %ld words\n", total, clocks, s, 2.0 * total / s, nwords);
    top->final();
    if (fcsi) { fwrite(cbuf.data(), 4, cbuf.size(), fcsi); fclose(fcsi); }
    fclose(fout); if (fdbg) fclose(fdbg); if (fev) fclose(fev); if (fcca) fclose(fcca); fclose(fin);
    return 0;
}
