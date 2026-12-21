// Hand-checked CPU tests. Programs run from IWRAM; expected values come from the ARM ARM / GBATEK.
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "bus.hpp"
#include "cpu.hpp"

using namespace gba;

static int failures = 0, checks = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        checks++;                                                                \
        if (!(cond)) { failures++; std::printf("  FAIL line %d: %s\n", __LINE__, #cond); } \
    } while (0)

constexpr uint32_t BASE = 0x03000000;
constexpr uint32_t AL = 0xE0000000;

// ---- tiny encoders (condition AL) ----
static uint32_t imm_enc(uint32_t v) {
    for (int rot = 0; rot < 16; rot++) {
        uint32_t x = rot ? (v << (2 * rot)) | (v >> (32 - 2 * rot)) : v;
        if (x < 256) return (uint32_t(rot) << 8) | x;
    }
    std::printf("unencodable immediate %08X\n", v);
    std::exit(2);
}
static uint32_t DPI(int op, int s, int rn, int rd, uint32_t imm) { return AL | 1u << 25 | op << 21 | s << 20 | rn << 16 | rd << 12 | imm_enc(imm); }
static uint32_t DPR(int op, int s, int rn, int rd, int rm, int type, int amt) { return AL | op << 21 | s << 20 | rn << 16 | rd << 12 | amt << 7 | type << 5 | rm; }
static uint32_t MOVI(int rd, uint32_t v) { return DPI(13, 0, 0, rd, v); }
static uint32_t LDST(int L, int B, int P, int U, int W, int rn, int rd, int off) { return AL | 1u << 26 | P << 24 | U << 23 | B << 22 | W << 21 | L << 20 | rn << 16 | rd << 12 | off; }
static uint32_t HDT(int L, int P, int U, int W, int rn, int rd, int sh, int off) { return AL | P << 24 | U << 23 | 1u << 22 | W << 21 | L << 20 | rn << 16 | rd << 12 | (off >> 4) << 8 | 1u << 7 | sh << 5 | 1u << 4 | (off & 15); }
static uint32_t BLK(int L, int P, int U, int W, int rn, int list) { return AL | 4u << 25 | P << 24 | U << 23 | W << 21 | L << 20 | rn << 16 | list; }
static uint32_t BR(int link, uint32_t from, uint32_t to) { return AL | 5u << 25 | link << 24 | (((to - from - 8) >> 2) & 0xFFFFFF); }
static uint32_t MUL(int acc, int s, int rd, int rn, int rs, int rm) { return AL | acc << 21 | s << 20 | rd << 16 | rn << 12 | rs << 8 | 0x90 | rm; }
static uint32_t MULL(int sgn, int acc, int hi, int lo, int rs, int rm) { return AL | 1u << 23 | sgn << 22 | acc << 21 | hi << 16 | lo << 12 | rs << 8 | 0x90 | rm; }
static uint32_t withcond(uint32_t w, uint32_t c) { return (w & 0x0FFFFFFF) | c << 28; }
static const uint32_t NOP = 0xE1A00000;  // MOV r0,r0

struct Rig {
    Bus bus;
    ARM7TDMI cpu{bus};
    Rig() { cpu.reset(true); }
    void load(const std::vector<uint32_t>& prog, uint32_t at = BASE) {
        for (size_t k = 0; k < prog.size(); k++) bus.write32(at + 4 * k, prog[k]);
        cpu.set_pc(at);
    }
    void run(int n) { while (n--) bus.tick(cpu.step()); }
};

static void test_alu() {
    std::puts("alu / flags");
    { Rig t; t.load({MOVI(0, 5), DPI(4, 0, 0, 1, 3), DPI(2, 1, 0, 2, 5)}); t.run(3);
      CHECK(t.cpu.r[1] == 8); CHECK(t.cpu.r[2] == 0); CHECK(t.cpu.fZ); CHECK(t.cpu.fC); CHECK(!t.cpu.fN); }
    { Rig t; t.load({MOVI(0, 5), DPI(10, 1, 0, 0, 6)}); t.run(2);   // CMP r0,#6
      CHECK(t.cpu.fN); CHECK(!t.cpu.fZ); CHECK(!t.cpu.fC); CHECK(!t.cpu.fV); }
    { Rig t; t.load({DPI(15, 0, 0, 0, 0x80000000), DPI(4, 1, 0, 1, 1)}); t.run(2);  // MVN, ADDS
      CHECK(t.cpu.r[0] == 0x7FFFFFFF); CHECK(t.cpu.r[1] == 0x80000000);
      CHECK(t.cpu.fN); CHECK(t.cpu.fV); CHECK(!t.cpu.fC); CHECK(!t.cpu.fZ); }
    { Rig t; t.load({DPI(15, 0, 0, 0, 0), DPI(4, 1, 0, 1, 1)}); t.run(2);   // 0xFFFFFFFF + 1
      CHECK(t.cpu.r[1] == 0); CHECK(t.cpu.fZ); CHECK(t.cpu.fC); CHECK(!t.cpu.fV); }
    { Rig t; t.load({DPI(13, 1, 0, 2, 0x80000000), MOVI(0, 1), DPI(5, 0, 0, 1, 1)}); t.run(3);  // ADC with C=1
      CHECK(t.cpu.r[1] == 3); }
    { Rig t; t.load({DPI(13, 1, 0, 2, 0x80000000), MOVI(0, 10), DPI(6, 0, 0, 1, 3)}); t.run(3);  // SBC, C=1: 10-3-0
      CHECK(t.cpu.r[1] == 7); }
}

static void test_shifter() {
    std::puts("barrel shifter");
    { Rig t; t.load({MOVI(0, 0x0F), DPR(13, 0, 0, 1, 0, 0, 4)}); t.run(2); CHECK(t.cpu.r[1] == 0xF0); }
    { Rig t; t.load({MOVI(0, 3), DPR(13, 1, 0, 1, 0, 1, 1)}); t.run(2); CHECK(t.cpu.r[1] == 1); CHECK(t.cpu.fC); }
    { Rig t; t.load({MOVI(0, 0x80000000), DPR(13, 1, 0, 1, 0, 2, 0)}); t.run(2);  // ASR #32
      CHECK(t.cpu.r[1] == 0xFFFFFFFF); CHECK(t.cpu.fC); }
    { Rig t; t.load({DPI(13, 1, 0, 2, 0x80000000), MOVI(0, 2), DPR(13, 0, 0, 1, 0, 3, 0)}); t.run(3);  // RRX
      CHECK(t.cpu.r[1] == 0x80000001); }
    { Rig t; t.load({MOVI(0, 1), MOVI(2, 33), DPR(13, 1, 0, 1, 0, 0, 0) | (2u << 8) | (1u << 4)}); t.run(3);  // LSL r0 by r2=33
      CHECK(t.cpu.r[1] == 0); CHECK(!t.cpu.fC); }
}

static void test_cond_branch() {
    std::puts("conditions / branches");
    { Rig t; t.load({MOVI(0, 1), DPI(10, 1, 0, 0, 1), withcond(MOVI(1, 10), 0), withcond(MOVI(2, 20), 1)}); t.run(4);
      CHECK(t.cpu.r[1] == 10); CHECK(t.cpu.r[2] == 0); }
    { Rig t; t.load({MOVI(0, 1), BR(0, BASE + 4, BASE + 12), MOVI(0, 99), MOVI(1, 7)}); t.run(3);
      CHECK(t.cpu.r[0] == 1); CHECK(t.cpu.r[1] == 7); }
    { Rig t; t.load({BR(1, BASE, BASE + 0x20)}); t.run(1);
      CHECK(t.cpu.r[14] == BASE + 4); CHECK(t.cpu.pc_next() == BASE + 0x20); }
}

static void test_memory() {
    std::puts("load / store");
    Rig t;
    t.bus.write32(0x03000100, 0x11223344);
    t.bus.write32(0x03000104, 0x000080FF);
    t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x100),
            LDST(1, 0, 1, 1, 0, 0, 1, 0),    // LDR r1,[r0]
            LDST(1, 0, 1, 1, 0, 0, 2, 1),    // LDR r2,[r0,#1]  (unaligned)
            LDST(1, 1, 1, 1, 0, 0, 3, 1),    // LDRB r3,[r0,#1]
            HDT(1, 1, 1, 0, 0, 4, 1, 2),     // LDRH r4,[r0,#2]
            HDT(1, 1, 1, 0, 0, 5, 1, 1),     // LDRH r5,[r0,#1] (unaligned)
            HDT(1, 1, 1, 0, 0, 6, 2, 4),     // LDRSB r6,[r0,#4]
            HDT(1, 1, 1, 0, 0, 7, 3, 4),     // LDRSH r7,[r0,#4]
            LDST(0, 0, 1, 1, 1, 0, 1, 8),    // STR r1,[r0,#8]!
            LDST(1, 0, 0, 1, 0, 0, 8, 4)});  // LDR r8,[r0],#4 (post-index)
    t.run(11);
    CHECK(t.cpu.r[1] == 0x11223344);
    CHECK(t.cpu.r[2] == 0x44112233);
    CHECK(t.cpu.r[3] == 0x33);
    CHECK(t.cpu.r[4] == 0x1122);
    CHECK(t.cpu.r[5] == 0x44000033);
    CHECK(t.cpu.r[6] == 0xFFFFFFFF);
    CHECK(t.cpu.r[7] == 0xFFFF80FF);
    CHECK(t.bus.read32(0x03000108) == 0x11223344);
    CHECK(t.cpu.r[8] == 0x11223344);
    CHECK(t.cpu.r[0] == 0x0300010C);
}

static void test_block() {
    std::puts("ldm / stm");
    Rig t;
    t.load({MOVI(0, 1), MOVI(1, 2), MOVI(2, 3), MOVI(5, 0x03000000), DPI(4, 0, 5, 5, 0x200),
            BLK(0, 0, 1, 1, 5, 0x0007),   // STMIA r5!,{r0-r2}
            BLK(1, 1, 0, 1, 5, 0x01C0)}); // LDMDB r5!,{r6-r8}
    t.run(7);
    CHECK(t.bus.read32(0x03000200) == 1); CHECK(t.bus.read32(0x03000204) == 2); CHECK(t.bus.read32(0x03000208) == 3);
    CHECK(t.cpu.r[6] == 1); CHECK(t.cpu.r[7] == 2); CHECK(t.cpu.r[8] == 3);
    CHECK(t.cpu.r[5] == 0x03000200);
    // STM with base in list stores the OLD base when it is the first register
    Rig u;
    u.load({MOVI(1, 0x03000000), DPI(4, 0, 1, 1, 0x300), BLK(0, 0, 1, 1, 1, 0x0006)}); u.run(3);
    CHECK(u.bus.read32(0x03000300) == 0x03000300);
    // ...and the NEW base when it is not the first register in the list
    Rig v;
    v.load({MOVI(1, 0x03000000), DPI(4, 0, 1, 1, 0x300), BLK(0, 0, 1, 1, 1, 0x0003)}); v.run(3);
    CHECK(v.bus.read32(0x03000304) == 0x03000308);
}

static void test_mul_swp() {
    std::puts("multiply / swap");
    Rig t;
    t.load({DPI(15, 0, 0, 0, 0), MOVI(1, 2),
            MULL(0, 0, 3, 2, 1, 0),  // UMULL r2,r3,r0,r1
            MULL(1, 0, 5, 4, 1, 0),  // SMULL r4,r5,r0,r1
            MUL(0, 1, 6, 0, 1, 0)}); // MULS r6,r0,r1
    t.run(5);
    CHECK(t.cpu.r[2] == 0xFFFFFFFE); CHECK(t.cpu.r[3] == 1);
    CHECK(t.cpu.r[4] == 0xFFFFFFFE); CHECK(t.cpu.r[5] == 0xFFFFFFFF);
    CHECK(t.cpu.r[6] == 0xFFFFFFFE); CHECK(t.cpu.fN);
    Rig s;
    s.bus.write32(0x03000400, 0xAABBCCDD);
    s.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x400), MOVI(1, 0x55), AL | 0x01000090 | 0u << 16 | 2u << 12 | 1u});
    // SWP r2,r1,[r0]: Rn=r0 (bits19:16 =0), Rd=r2, Rm=r1
    s.run(4);
    CHECK(s.cpu.r[2] == 0xAABBCCDD); CHECK(s.bus.read32(0x03000400) == 0x55);
}

static void test_exceptions() {
    std::puts("swi / irq / banking");
    {
        Rig t;
        { uint32_t w = 0xE1B0F00E; for (int k = 0; k < 4; k++) t.bus.bios[8 + k] = uint8_t(w >> (8 * k)); }  // BIOS stub: MOVS pc,lr
        t.bus.real_bios = true;  // exercise the real SWI exception path (no HLE)
        t.load({MOVI(0, 1), 0xEF000000, MOVI(1, 2)});
        t.cpu.r[13] = 0x03007000;
        t.run(2);
        CHECK(t.cpu.mode == MODE_SVC); CHECK(t.cpu.r[14] == BASE + 8); CHECK(t.cpu.fI);
        CHECK(t.cpu.r[13] == 0x03007FE0); CHECK(t.cpu.pc_next() == 0x08);
        t.run(2);
        CHECK(t.cpu.mode == MODE_SYS); CHECK(t.cpu.r[1] == 2); CHECK(t.cpu.r[13] == 0x03007000);
        CHECK(!t.cpu.fI);
    }
    {
        Rig t;
        t.load({NOP, NOP, NOP});
        t.bus.write16(0x04000200, 1); t.bus.write16(0x04000208, 1); t.bus.raise_irq(1);
        t.run(1);
        CHECK(t.cpu.mode == MODE_IRQ); CHECK(t.cpu.r[14] == BASE + 4); CHECK(t.cpu.pc_next() == 0x18);
        CHECK(t.cpu.fI); CHECK(t.cpu.r[13] == 0x03007FA0);
    }
    {
        Rig t;  // undefined instruction vector
        t.load({0xE7F000F0});
        t.run(1);
        CHECK(t.cpu.mode == MODE_UND); CHECK(t.cpu.pc_next() == 0x04); CHECK(t.cpu.r[14] == BASE + 4);
    }
    {
        Rig t;  // MSR/MRS round trip and FIQ banking of r8
        t.load({MOVI(8, 0x88), MOVI(0, 0x11), AL | 0x0129F000 | 0u,  // MSR CPSR_fc, r0 -> FIQ mode
                MOVI(8, 0xAA), MOVI(0, 0x1F), AL | 0x0129F000 | 0u});
        t.run(3);
        CHECK(t.cpu.mode == MODE_FIQ); CHECK(t.cpu.r[8] == 0);
        t.run(3);
        CHECK(t.cpu.mode == MODE_SYS); CHECK(t.cpu.r[8] == 0x88);
    }
}

static void put16(Rig& t, uint32_t a, std::vector<uint16_t> v) { for (size_t k = 0; k < v.size(); k++) t.bus.write16(a + 2 * k, v[k]); }

static void test_thumb() {
    std::puts("thumb");
    {
        Rig t;
        put16(t, BASE + 0x80, {0x200A, 0x3005, 0x0081, 0xB403, 0xBC0C, 0x3810, 0x280F});
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x80), DPI(4, 0, 0, 0, 1), 0xE12FFF10});  // BX r0
        t.run(4);
        CHECK(t.cpu.thumb); CHECK(t.cpu.pc_next() == BASE + 0x80);
        t.run(5);  // MOV, ADD, LSL, PUSH, POP
        CHECK(t.cpu.r[0] == 15); CHECK(t.cpu.r[1] == 60); CHECK(t.cpu.r[2] == 15); CHECK(t.cpu.r[3] == 60);
        CHECK(t.cpu.r[13] == 0x03007F00);
        t.run(1);  // SUB r0,#16 -> -1
        CHECK(t.cpu.r[0] == 0xFFFFFFFF); CHECK(t.cpu.fN); CHECK(!t.cpu.fC);
    }
    {
        Rig t;  // conditional branch: CMP r0,#15 ; BEQ +0 (skips next) ; MOV r4,#1 ; MOV r5,#2
        put16(t, BASE + 0x80, {0x200F, 0x280F, 0xD000, 0x2401, 0x2502});
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x80), DPI(4, 0, 0, 0, 1), 0xE12FFF10});
        t.run(4); t.run(4);
        CHECK(t.cpu.r[4] == 0); CHECK(t.cpu.r[5] == 2);
    }
    {
        Rig t;  // BL pair, offset +0x10
        put16(t, BASE + 0x80, {0xF000, 0xF808});
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x80), DPI(4, 0, 0, 0, 1), 0xE12FFF10});
        t.run(4); t.run(2);
        CHECK(t.cpu.pc_next() == BASE + 0x80 + 4 + 0x10); CHECK(t.cpu.r[14] == (BASE + 0x80 + 4) + 1);
    }
    {
        Rig t;  // ALU: MVN, NEG, MUL, LSL by register
        // MOV r0,#3 ; MOV r1,#4 ; MUL r0,r1 ; NEG r2,r0 ; MOV r3,#1 ; LSL r3,r1 (r3 <<= 4)
        put16(t, BASE + 0x80, {0x2003, 0x2104, 0x4348, 0x4242, 0x2301, 0x408B});
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x80), DPI(4, 0, 0, 0, 1), 0xE12FFF10});
        t.run(4); t.run(6);
        CHECK(t.cpu.r[0] == 12); CHECK(t.cpu.r[2] == uint32_t(-12)); CHECK(t.cpu.r[3] == 16);
    }
}


static const uint32_t BIOS_IF_ADDR = 0x03007FF8;

static void test_video_timing() {
    std::puts("video timing / vblank irq");
    Rig t;
    CHECK(t.bus.read16(0x04000006) == 0);
    t.bus.tick(1007); CHECK((t.bus.read16(0x04000004) & 2) == 0);   // still drawing
    t.bus.tick(1);    CHECK((t.bus.read16(0x04000004) & 2) != 0);   // HBlank starts at cycle 1008
    t.bus.tick(224);  CHECK(t.bus.read16(0x04000006) == 1);         // next line
    CHECK((t.bus.read16(0x04000004) & 2) == 0);
    for (int i = 0; i < 159; i++) t.bus.tick(1232);                 // now at line 160
    CHECK(t.bus.read16(0x04000006) == 160); CHECK(t.bus.read16(0x04000004) & 1);
    for (int i = 0; i < 67; i++) t.bus.tick(1232);                  // line 227: VBlank flag cleared
    CHECK(t.bus.read16(0x04000006) == 227); CHECK((t.bus.read16(0x04000004) & 1) == 0);
    t.bus.tick(1232); CHECK(t.bus.read16(0x04000006) == 0);         // wraps after 228 lines
    // VBlank IRQ only raised when enabled in DISPSTAT
    Rig u;
    for (int i = 0; i < 161; i++) u.bus.tick(1232);
    CHECK((u.bus.read16(0x04000202) & 1) == 0);
    Rig v;
    v.bus.write16(0x04000004, 0x08);
    for (int i = 0; i < 160; i++) v.bus.tick(1232);
    CHECK(v.bus.read16(0x04000202) & 1);
    // VCOUNT match IRQ (LYC = 5)
    Rig w;
    w.bus.write16(0x04000004, 0x0520);
    for (int i = 0; i < 5; i++) w.bus.tick(1232);
    CHECK(w.bus.read16(0x04000202) & 4); CHECK(w.bus.read16(0x04000004) & 4);
    CHECK(w.bus.read16(0x04000006) == 5);
    w.bus.write16(0x04000006, 99);                                  // VCOUNT is read-only
    CHECK(w.bus.read16(0x04000006) == 5);
}

static void test_hle_bios() {
    std::puts("hle bios");
    // VBlankIntrWait with a game-style IRQ handler that sets BIOS_IF
    {
        Rig t;
        uint32_t h = 0x03000100;
        std::vector<uint32_t> handler = {
            MOVI(0, 0x04000000), DPI(4, 0, 0, 0, 0x200),   // r0 = IE base 0x04000200
            MOVI(1, 1), HDT(0, 1, 1, 0, 0, 1, 1, 2),        // STRH r1,[r0,#2]  (IF: ack VBlank)
            MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x7F00), DPI(4, 0, 0, 0, 0xF8),  // r0 = 0x03007FF8
            HDT(1, 1, 1, 0, 0, 1, 1, 0),                    // LDRH r1,[r0]
            DPI(12, 0, 1, 1, 1),                            // ORR r1,r1,#1
            HDT(0, 1, 1, 0, 0, 1, 1, 0),                    // STRH r1,[r0]
            0xE12FFF1E};                                    // BX LR
        for (size_t k = 0; k < handler.size(); k++) t.bus.write32(h + 4 * k, handler[k]);
        t.bus.write32(0x03007FFC, h);                        // user IRQ vector
        t.bus.write16(0x04000200, 1);                        // IE: VBlank
        t.bus.write16(0x04000004, 0x08);                     // DISPSTAT: VBlank IRQ enable
        t.load({MOVI(0, 1), MOVI(1, 1), 0xEF050000, MOVI(5, 0x55)});
        int cycles = 0;
        while (t.cpu.r[5] != 0x55 && cycles < 700000) { int c = t.cpu.step(); t.bus.tick(c); cycles += c; }
        CHECK(t.cpu.r[5] == 0x55);
        CHECK(cycles > 160 * 1232 && cycles < 170 * 1232);   // woke at the first VBlank, not before
        CHECK(t.cpu.mode == MODE_SYS);
        CHECK(t.bus.read16(0x04000208) == 1);                // IntrWait enabled IME
    }
    // CpuSet: copy two halfwords
    {
        Rig t;
        t.bus.write32(0x03000200, 0x11111111); t.bus.write32(0x03000204, 0x22222222);
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x200),      // r0 = src
                DPI(4, 0, 0, 1, 0x100),                            // r1 = src + 0x100 = dst
                MOVI(2, 2), 0xEF0B0000});                          // CpuSet, count = 2 halfwords
        t.run(5);
        CHECK(t.bus.read16(0x03000300) == 0x1111); CHECK(t.bus.read16(0x03000302) == 0x1111);
        CHECK(t.bus.read16(0x03000304) == 0);
    }
    {
        Rig t;  // Div: -7 / 2 = -3 rem -1, abs 3
        t.load({DPI(15, 0, 0, 0, 6), MOVI(1, 2), 0xEF060000});   // r0 = ~6 = -7
        t.run(3);
        CHECK(int32_t(t.cpu.r[0]) == -3); CHECK(int32_t(t.cpu.r[1]) == -1); CHECK(t.cpu.r[3] == 3);
    }
    {
        Rig t;  // Sqrt(1000000) = 1000
        t.load({0xEF080000}); t.cpu.r[0] = 1000000; t.run(1);
        CHECK(t.cpu.r[0] == 1000);
        Rig u;  // Sqrt(0xFFFFFFFF) = 65535
        u.load({0xEF080000}); u.cpu.r[0] = 0xFFFFFFFF; u.run(1);
        CHECK(u.cpu.r[0] == 65535);
    }
    {
        Rig t;  // LZ77: size 8, literals 'ABCD' then copy (len 4, disp 4)
        // flags 0x08: blocks 0-3 are literals, block 4 is a back-reference
        std::vector<uint8_t> src = {0x10, 0x08, 0x00, 0x00, 0x08, 'A', 'B', 'C', 'D', 0x10, 0x03};
        for (size_t i = 0; i < src.size(); i++) t.bus.write8(0x03000400 + i, src[i]);
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x400), MOVI(1, 0x02000000), 0xEF110000});
        t.run(4);
        // 4 literals ABCD, then len=(1)+3=4, disp=(0<<8|3)+1=4 -> ABCD again
        CHECK(t.bus.read8(0x02000000) == 'A'); CHECK(t.bus.read8(0x02000003) == 'D');
        CHECK(t.bus.read8(0x02000004) == 'A'); CHECK(t.bus.read8(0x02000007) == 'D');
    }
    {
        Rig t;  // RLUnComp: compressed run of 6 'Z' (flag 0x83 = 3 + 3)
        std::vector<uint8_t> src = {0x30, 0x06, 0x00, 0x00, 0x83, 'Z'};
        for (size_t i = 0; i < src.size(); i++) t.bus.write8(0x03000400 + i, src[i]);
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x400), MOVI(1, 0x02000000), 0xEF140000});
        t.run(4);
        CHECK(t.bus.read8(0x02000000) == 'Z'); CHECK(t.bus.read8(0x02000005) == 'Z'); CHECK(t.bus.read8(0x02000006) == 0);
    }
    {
        Rig t;  // Thumb SWI (number in the low byte): Div 9 / 3
        put16(t, BASE + 0x80, {0xDF06});
        t.load({MOVI(0, 0x03000000), DPI(4, 0, 0, 0, 0x80), DPI(4, 0, 0, 0, 1), 0xE12FFF10});
        t.run(4);
        t.cpu.r[0] = 9; t.cpu.r[1] = 3; t.run(1);
        CHECK(t.cpu.r[0] == 3); CHECK(t.cpu.r[1] == 0);
    }
    {
        Rig t;  // SoftReset must honour the flag at 0x03007FFA (regression: flag used to be cleared before reading)
        t.bus.iwram[0x7FFA] = 1;
        t.load({0xEF000000});
        t.run(1);
        CHECK(t.cpu.pc_next() == 0x02000000); CHECK(t.bus.iwram[0x7FFA] == 0);
        Rig u;
        u.load({0xEF000000});
        u.run(1);
        CHECK(u.cpu.pc_next() == 0x08000000);
    }
    {
        Rig t;  // CMP with Rd=R15 and S=1 copies SPSR into CPSR (gba-tests ARM #234); r8 is banked in FIQ
        t.load({MOVI(8, 32), MOVI(0, 0x11), AL | 0x0129F000, MOVI(8, 64),
                MOVI(0, 0x1F), AL | 0x0169F000 /* MSR SPSR_fc, r0 */, 0xE15FF000});
        t.run(7);
        CHECK(t.cpu.mode == MODE_SYS); CHECK(t.cpu.r[8] == 32);
    }
    {
        Rig t;  // 32 KiB SRAM is mirrored twice in the 64 KiB window (no Flash)
        t.bus.write8(0x0E000000, 0x5A);
        CHECK(t.bus.read8(0x0E008000) == 0x5A);
    }
    {
        Rig t;  // BIOS read after a SWI returns the value the real BIOS leaves behind
        t.load({MOVI(0, 4), 0xEF080000, 0xE3A01000 /*MOV r1,#0*/, 0xE5911000 /*LDR r1,[r1]*/});
        t.run(4);
        CHECK(t.cpu.r[1] == 0xE3A02004);
    }
    {
        Rig t;  // unimplemented BIOS call is recorded for the status line, execution continues
        t.load({0xEF3F0000, MOVI(2, 9)});
        t.run(2);
        CHECK(t.cpu.last_unimpl_swi == 0x3F); CHECK(t.cpu.r[2] == 9);
    }
    {
        Rig t;  // undefined instruction is recorded with its address and opcode
        t.load({0xE7F000F0});
        t.run(1);
        CHECK(t.cpu.undef_count == 1); CHECK(t.cpu.undef_pc == BASE); CHECK(t.cpu.undef_op == 0xE7F000F0);
    }
}

static void test_bus() {
    std::puts("bus");
    Rig t;
    t.bus.write32(0x02000000, 0xCAFEBABE);
    CHECK(t.bus.read32(0x02040000) == 0xCAFEBABE);  // EWRAM mirror
    t.bus.write32(0x03000010, 0x12345678);
    CHECK(t.bus.read32(0x03008010) == 0x12345678);  // IWRAM mirror
    t.bus.write8(0x05000000, 0x7F);                  // palette byte write duplicates
    CHECK(t.bus.read16(0x05000000) == 0x7F7F);
    t.bus.write8(0x07000000, 0x12);                  // OAM byte write ignored
    CHECK(t.bus.read16(0x07000000) == 0);
    t.bus.write16(0x06010000, 0xABCD);
    CHECK(t.bus.read16(0x06018000) == 0xABCD);       // VRAM mirror
    t.bus.write16(0x04000202, 0);                    // IF is write-1-to-clear
    t.bus.raise_irq(0x5);
    t.bus.write16(0x04000202, 0x1);
    CHECK(t.bus.read16(0x04000202) == 0x4);
    t.bus.write8(0x0E000005, 0x99);
    CHECK(t.bus.read16(0x0E000005) == 0x9999);       // SRAM 8-bit bus
    CHECK(t.bus.read16(0x08000000) == 0x0000);       // ROM absent: address echo (0 >> 1)
    CHECK(t.bus.read16(0x08000010) == 0x0008);
    CHECK(t.bus.cycles(0x02000000, 4, false) == 6);
    CHECK(t.bus.cycles(0x08000000, 2, false) == 5);  // default WAITCNT: 4 wait states
    CHECK(t.bus.cycles(0x08000000, 2, true) == 3);
}

int main() {
    test_bus(); test_alu(); test_shifter(); test_cond_branch(); test_memory();
    test_block(); test_mul_swp(); test_exceptions(); test_thumb(); test_video_timing(); test_hle_bios();
    std::printf("\n%d checks, %d failed\n", checks, failures);
    return failures ? 1 : 0;
}
