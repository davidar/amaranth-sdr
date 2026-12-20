// Streaming driver for the Verilated WifiCsi (wifirx.py): 60 MS/s samples in from a file, source-53
// words out, no Python in the loop. Two clocks per sample, strobe high on the first (as a 120 MHz host design with a 60 MS/s strobe drives it);
// `now` counts samples from 0.
//
//   vwificsi IN OFFSET COUNT OUT_WORDS [--cmds FILE] [--tail N] [--dbg FILE] [--progress N]
//
// IN: int16 I,Q interleaved from byte OFFSET (an .npy file's data, or raw), COUNT samples. --cmds: u32 command
// words, one per clock after reset. --tail: N zero samples after the input. OUT_WORDS: u32 words.
// --dbg: (int64 clock, int64 code, int64 value) for every clock with dbg_stb (debug builds only).
#include "Vwificsi.h"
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
    const char* cmd_path = nullptr; const char* dbg_path = nullptr; long tail = 0, progress = 0;
    for (int k = 5; k + 1 < argc; k += 2) {
        if (!strcmp(argv[k], "--cmds")) cmd_path = argv[k + 1];
        else if (!strcmp(argv[k], "--tail")) tail = atol(argv[k + 1]);
        else if (!strcmp(argv[k], "--dbg")) dbg_path = argv[k + 1];
        else if (!strcmp(argv[k], "--progress")) progress = atol(argv[k + 1]);
    }
    FILE* fin = fopen(in_path, "rb"); if (!fin) { perror(in_path); return 1; }
    fseek(fin, offset, SEEK_SET);
    FILE* fout = fopen(out_path, "wb"); if (!fout) { perror(out_path); return 1; }
    FILE* fdbg = dbg_path ? fopen(dbg_path, "wb") : nullptr;
    std::vector<uint32_t> cmds;
    if (cmd_path) {
        FILE* f = fopen(cmd_path, "rb"); if (!f) { perror(cmd_path); return 1; }
        uint32_t w; while (fread(&w, 4, 1, f) == 1) cmds.push_back(w);
        fclose(f);
    }
    auto ctx = std::make_unique<VerilatedContext>();
    ctx->commandArgs(1, argv);
    auto top = std::make_unique<Vwificsi>(ctx.get());
    long clocks = 0, nwords = 0;
    std::vector<uint32_t> obuf; obuf.reserve(1 << 16);
    auto tick = [&]() {
        top->clk = 0; top->eval();
        // sample outputs before the edge (valid/ready handshake completes on it)
        if (top->valid) { obuf.push_back(top->word); if (obuf.size() >= (1 << 16)) { fwrite(obuf.data(), 4, obuf.size(), fout); nwords += obuf.size(); obuf.clear(); } }
#ifdef WIFI_DEBUG
        if (fdbg && top->dbg_stb) { int64_t r[3] = {clocks, (int64_t)top->dbg_code, (int64_t)top->dbg_val}; fwrite(r, 8, 3, fdbg); }
#endif
        top->clk = 1; top->eval();
        ++clocks;
    };
    top->rst = 1; top->stb_in = 0; top->cmd_stb = 0; top->i_in = 0; top->q_in = 0; top->ready = 1; top->now = 0;
    for (int k = 0; k < 4; ++k) tick();
    top->rst = 0; tick();
    for (uint32_t c : cmds) { top->cmd = c; top->cmd_stb = 1; tick(); top->cmd_stb = 0; }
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
            fprintf(stderr, "[vwificsi] %ld samples, %.1f s, %.0f clocks/s, %ld words\n", base + n, s, 2.0 * (base + n) / s, nwords + (long)obuf.size());
        }
    }
    fwrite(obuf.data(), 4, obuf.size(), fout); nwords += obuf.size();
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    fprintf(stderr, "[vwificsi] done: %ld samples, %ld clocks, %.2f s, %.0f clocks/s, %ld words\n", total, clocks, s, 2.0 * total / s, nwords);
    top->final();
    fclose(fout); if (fdbg) fclose(fdbg); fclose(fin);
    return 0;
}
