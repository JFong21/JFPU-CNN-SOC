// SingleStepTests bench for gb_cpu: flat 64 KiB RAM, one clock = one M-cycle (mce tied high).
// Each test: load the registers (st_ld), set RAM, run the listed M-cycles comparing the bus
// (address + read/write for every cycle, written data), then one more M-cycle that must be the
// overlapped fetch at the final PC, then compare registers (PC - 1) and RAM.
// usage: Vgb_cpu tests.txt  -> prints "pass N fail M" and the first failures.
#include "Vgb_cpu.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

static uint8_t ram[65536];
static Vgb_cpu* top;

static void tick() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}

struct St { int r[11]; std::vector<std::pair<int,int>> ram; };

static bool rd_state(FILE* f, char tag, St& s) {
    char t; if (fscanf(f, " %c", &t) != 1 || t != tag) return false;
    for (int i = 0; i < 11; i++) if (fscanf(f, "%d", &s.r[i]) != 1) return false;
    int n; if (fscanf(f, "%d", &n) != 1) return false;
    s.ram.resize(n);
    for (int i = 0; i < n; i++) if (fscanf(f, "%d %d", &s.ram[i].first, &s.ram[i].second) != 2) return false;
    return true;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vgb_cpu;
    FILE* f = fopen(argv[1], "r");
    if (!f) { perror(argv[1]); return 2; }
    top->rst_n = 0; top->clk = 0; top->mce = 1; top->ints = 0; top->stop_wake = 0; top->st_ld = 0;
    top->eval(); top->rst_n = 1; top->eval();
    int pass = 0, fail = 0, shown = 0;
    St in, fin;
    while (rd_state(f, 'I', in)) {
        char t; int n; fscanf(f, " %c %d", &t, &n);
        std::vector<int> ca(n), cd(n), ck(n);
        for (int i = 0; i < n; i++) fscanf(f, "%d %d %d", &ca[i], &cd[i], &ck[i]);
        rd_state(f, 'F', fin);
        // load: st_in = {3'b0, ime, pc, sp, a, f[7:4], b, c, d, e, h, l}
        const int* r = in.r;   // pc sp a f b c d e h l ime
        top->st_in[0] = (uint32_t)(r[9] | r[8] << 8 | r[7] << 16 | r[6] << 24);
        top->st_in[1] = (uint32_t)(r[5] | r[4] << 8 | (r[3] >> 4) << 16 | r[2] << 20 | (r[1] & 0xfff) << 28);
        top->st_in[2] = (uint32_t)((r[1] >> 4) >> 8 | r[0] << 12 | r[10] << 28);
        // sp bits: st_in[75:60] -> word1 bits 28..31 = sp[3:0], word2 bits 0..11 = sp[15:4]
        top->st_in[1] = (uint32_t)(r[5] | r[4] << 8 | (r[3] >> 4) << 16 | r[2] << 20 | (r[1] & 0xf) << 28);
        top->st_in[2] = (uint32_t)((r[1] >> 4) | r[0] << 12 | r[10] << 28);
        memset(ram, 0, sizeof ram);
        for (auto& p : in.ram) ram[p.first] = p.second;
        top->st_ld = 1; tick(); top->st_ld = 0;
        std::string err;
        for (int i = 0; i <= n; i++) {
            top->eval();
            int a = top->addr, rdv = top->rd, wrv = top->wr, kind = rdv ? 1 : wrv ? 2 : 0;
            char buf[160];
            if (i < n) {
                if (kind != ck[i] || (kind && a != ca[i]) || (kind == 2 && cd[i] >= 0 && top->dout != cd[i])) {
                    snprintf(buf, sizeof buf, "cycle %d: got %04x %s %02x, want %04x %d %d; ", i, a,
                             kind == 1 ? "r" : kind == 2 ? "w" : "-", top->dout, ca[i], cd[i], ck[i]);
                    if (err.empty()) err = buf;
                }
            } else if (kind != 1 || a != fin.r[0]) {
                snprintf(buf, sizeof buf, "last cycle: not the fetch at %04x (got %04x kind %d); ", fin.r[0], a, kind);
                err += buf;
            }
            if (rdv) top->din = ram[a & 0xffff];
            top->eval();
            if (wrv) ram[a & 0xffff] = top->dout;
            tick();
        }
        // st_out = {halt, stop, lock, ime, pc, sp, a, f[7:4], b, c, d, e, h, l}
        uint64_t lo = (uint64_t)top->st_out[0] | (uint64_t)top->st_out[1] << 32;
        uint32_t hi = top->st_out[2];
        int got[11];
        got[9] = lo & 0xff; got[8] = lo >> 8 & 0xff; got[7] = lo >> 16 & 0xff; got[6] = lo >> 24 & 0xff;
        got[5] = lo >> 32 & 0xff; got[4] = lo >> 40 & 0xff; got[3] = (lo >> 48 & 0xf) << 4;
        got[2] = lo >> 52 & 0xff; got[1] = (int)((lo >> 60) | (uint64_t)(hi & 0xfff) << 4) & 0xffff;
        got[0] = ((hi >> 12) & 0xffff) - 1; got[0] &= 0xffff; got[10] = hi >> 28 & 1;
        const char* nm[11] = {"pc","sp","a","f","b","c","d","e","h","l","ime"};
        for (int i = 0; i < 11; i++) if (got[i] != fin.r[i]) {
            char buf[64]; snprintf(buf, sizeof buf, "%s=%x want %x; ", nm[i], got[i], fin.r[i]); err += buf;
        }
        for (auto& p : fin.ram) if (ram[p.first] != p.second) {
            char buf[64]; snprintf(buf, sizeof buf, "ram[%04x]=%02x want %02x; ", p.first, ram[p.first], p.second); err += buf;
        }
        if (err.empty()) pass++;
        else { fail++; if (shown++ < 10) printf("FAIL op@%04x=%02x %02x: %s\n", in.r[0], ram[in.r[0]], ram[(in.r[0]+1)&0xffff], err.c_str()); }
    }
    printf("pass %d fail %d\n", pass, fail);
    delete top;
    return fail ? 1 : 0;
}
