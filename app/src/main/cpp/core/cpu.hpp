#pragma once
#include <cstdint>

#include "bus.hpp"

namespace gba {

enum Mode : uint32_t {
    MODE_USR = 0x10, MODE_FIQ = 0x11, MODE_IRQ = 0x12, MODE_SVC = 0x13,
    MODE_ABT = 0x17, MODE_UND = 0x1B, MODE_SYS = 0x1F
};

// ARM7TDMI: ARMv4T, ARM + Thumb. State is public to make debugging and tests easy.
class ARM7TDMI {
public:
    explicit ARM7TDMI(Bus& b);

    void reset(bool skip_bios);
    int step();  // execute one instruction (or take an IRQ); returns cycles used

    void set_pc(uint32_t addr);  // load PC without timing (tests / loaders)
    uint32_t pc_next() const { return pc; }  // address of the next instruction to execute
    uint32_t cpsr() const;
    void set_cpsr(uint32_t v);

    uint32_t r[16]{};  // r[15] is unused; use pc / get(15)
    bool fN = false, fZ = false, fC = false, fV = false, fI = false, fF = false, thumb = false;
    uint32_t mode = MODE_SYS;
    uint32_t spsr[6]{};
    uint64_t total_cycles = 0;

    // Debug info: why did the game go wrong?
    uint32_t undef_count = 0, undef_pc = 0, undef_op = 0;  // last undefined-instruction exception
    int last_unimpl_swi = -1;                               // last BIOS call we do not emulate yet
    // Ring buffer of the last executed instructions; frozen at the first undefined instruction.
    uint32_t trace_pc[16]{}, trace_op[16]{}, trace_n = 0;
    uint32_t undef_regs[15]{}, undef_cpsr = 0;               // registers at the first undefined instruction

private:
    Bus& bus;
    uint32_t pc = 0;       // next instruction to fetch
    uint32_t exec_pc = 0;  // address of the instruction being executed
    uint32_t pc_off = 8;   // what reading R15 adds to exec_pc (8 ARM, 4 Thumb, 12 ARM reg-shift)
    int cyc = 0;
    uint32_t cur_op = 0;
    bool intrwait_active = false;
    uint32_t intrwait_mask = 0;

    uint32_t bank_sp[6]{}, bank_lr[6]{}, fiq_hi[5]{}, usr_hi[5]{};

    static int bank_of(uint32_t m);
    void switch_mode(uint32_t nm);
    uint32_t get(int n) const { return n == 15 ? exec_pc + pc_off : r[n]; }
    uint32_t get_user(int n) const;
    void set_user(int n, uint32_t v);
    void branch(uint32_t addr);
    void restore_spsr();
    void msr(bool use_spsr, uint32_t fields, uint32_t val);
    void exception(uint32_t newmode, uint32_t vector, uint32_t lr, bool set_f);

    bool check_cond(uint32_t c) const;
    uint32_t shifter(int type, uint32_t v, uint32_t amt, bool imm, bool& c) const;
    uint32_t add_(uint32_t a, uint32_t b, uint32_t cin, bool setf);
    void set_nz(uint32_t v) { fN = v >> 31; fZ = v == 0; }

    uint32_t rd32(uint32_t a, bool seq);
    uint32_t rd16(uint32_t a, bool seq);
    uint32_t rd16s(uint32_t a, bool seq);
    uint32_t rd8(uint32_t a, bool seq);
    uint32_t rd8s(uint32_t a, bool seq);
    void wr32(uint32_t a, uint32_t v, bool seq);
    void wr16(uint32_t a, uint32_t v, bool seq);
    void wr8(uint32_t a, uint32_t v, bool seq);
    void block_transfer(bool load, bool P, bool U, bool S, bool W, int rn, uint32_t list);
    static int mul_cycles(uint32_t rs, bool is_signed);

    void exec_arm(uint32_t i);
    void arm_dataproc(uint32_t i);
    void arm_sdt(uint32_t i);
    void arm_hdt(uint32_t i);
    void arm_mul(uint32_t i);
    void arm_mull(uint32_t i);
    void arm_swp(uint32_t i);
    void arm_psr(uint32_t i);
    void exec_thumb(uint16_t i);
    void undefined();
    void do_swi(uint32_t comment);  // HLE BIOS call, or a real SWI exception when a real BIOS is loaded
    bool hle_swi(uint32_t n);       // bios_hle.cpp
};

}  // namespace gba
