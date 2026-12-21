#include "cpu.hpp"

namespace gba {

static inline uint32_t ror(uint32_t v, unsigned n) {
    n &= 31;
    return n ? (v >> n) | (v << (32 - n)) : v;
}

ARM7TDMI::ARM7TDMI(Bus& b) : bus(b) { reset(true); }

// ------------------------------------------------------------ state / modes

int ARM7TDMI::bank_of(uint32_t m) {
    switch (m) {
        case MODE_FIQ: return 1;
        case MODE_IRQ: return 2;
        case MODE_SVC: return 3;
        case MODE_ABT: return 4;
        case MODE_UND: return 5;
        default: return 0;  // USR and SYS share registers
    }
}

void ARM7TDMI::reset(bool skip_bios) {
    for (auto& x : r) x = 0;
    for (auto& x : bank_sp) x = 0;
    for (auto& x : bank_lr) x = 0;
    for (auto& x : spsr) x = 0;
    mode = MODE_SYS;
    fN = fZ = fC = fV = fF = thumb = false;
    total_cycles = 0;
    undef_count = undef_pc = undef_op = 0;
    trace_n = 0;
    last_unimpl_swi = -1;
    intrwait_active = false;
    if (skip_bios) {
        fI = false;
        bank_sp[3] = 0x03007FE0;  // SVC
        bank_sp[2] = 0x03007FA0;  // IRQ
        r[13] = 0x03007F00;       // USR/SYS
        pc = 0x08000000;
        bus.cpu_pc = pc;
    } else {
        mode = MODE_SVC;
        fI = fF = true;
        pc = 0;
        bus.cpu_pc = 0;
    }
}

void ARM7TDMI::set_pc(uint32_t addr) {
    pc = addr & (thumb ? ~1u : ~3u);
    bus.cpu_pc = pc;
}

uint32_t ARM7TDMI::cpsr() const {
    return (uint32_t(fN) << 31) | (uint32_t(fZ) << 30) | (uint32_t(fC) << 29) | (uint32_t(fV) << 28) |
           (uint32_t(fI) << 7) | (uint32_t(fF) << 6) | (uint32_t(thumb) << 5) | mode;
}

void ARM7TDMI::switch_mode(uint32_t nm) {
    uint32_t om = mode;
    if (om == nm) return;
    int ob = bank_of(om), nb = bank_of(nm);
    if (ob != nb) {
        bank_sp[ob] = r[13];
        bank_lr[ob] = r[14];
        if (ob == 1) for (int i = 0; i < 5; i++) { fiq_hi[i] = r[8 + i]; r[8 + i] = usr_hi[i]; }
        if (nb == 1) for (int i = 0; i < 5; i++) { usr_hi[i] = r[8 + i]; r[8 + i] = fiq_hi[i]; }
        r[13] = bank_sp[nb];
        r[14] = bank_lr[nb];
    }
    mode = nm;
}

void ARM7TDMI::set_cpsr(uint32_t v) {
    fN = v >> 31; fZ = (v >> 30) & 1; fC = (v >> 29) & 1; fV = (v >> 28) & 1;
    fI = (v >> 7) & 1; fF = (v >> 6) & 1; thumb = (v >> 5) & 1;
    uint32_t nm = v & 0x1F;
    switch (nm) {
        case MODE_USR: case MODE_FIQ: case MODE_IRQ: case MODE_SVC:
        case MODE_ABT: case MODE_UND: case MODE_SYS: switch_mode(nm); break;
        default: break;  // invalid mode bits: keep current mode
    }
}

uint32_t ARM7TDMI::get_user(int n) const {
    if (n >= 8 && n <= 12) return mode == MODE_FIQ ? usr_hi[n - 8] : r[n];
    if (n == 13) return bank_of(mode) == 0 ? r[13] : bank_sp[0];
    if (n == 14) return bank_of(mode) == 0 ? r[14] : bank_lr[0];
    return r[n];
}

void ARM7TDMI::set_user(int n, uint32_t v) {
    if (n >= 8 && n <= 12) { if (mode == MODE_FIQ) usr_hi[n - 8] = v; else r[n] = v; }
    else if (n == 13) { if (bank_of(mode) == 0) r[13] = v; else bank_sp[0] = v; }
    else if (n == 14) { if (bank_of(mode) == 0) r[14] = v; else bank_lr[0] = v; }
    else r[n] = v;
}

void ARM7TDMI::restore_spsr() {
    int b = bank_of(mode);
    if (b != 0) set_cpsr(spsr[b]);  // USR/SYS have no SPSR: nothing happens
}

void ARM7TDMI::msr(bool use_spsr, uint32_t fields, uint32_t val) {
    uint32_t m = 0;
    if (fields & 8) m |= 0xFF000000;
    if (fields & 4) m |= 0x00FF0000;
    if (fields & 2) m |= 0x0000FF00;
    if (fields & 1) m |= 0x000000FF;
    if (use_spsr) {
        int b = bank_of(mode);
        if (b == 0) return;
        spsr[b] = (spsr[b] & ~m) | (val & m);
    } else {
        if (mode == MODE_USR) m &= 0xFF000000;  // user mode can only change flags
        m &= ~0x20u;                            // T cannot be changed by MSR
        set_cpsr((cpsr() & ~m) | (val & m));
    }
}

void ARM7TDMI::branch(uint32_t addr) {
    pc = addr & (thumb ? ~1u : ~3u);
    int sz = thumb ? 2 : 4;
    cyc += bus.cycles(pc, sz, false) + bus.cycles(pc, sz, true);  // pipeline refill: 1N + 1S
}

void ARM7TDMI::exception(uint32_t newmode, uint32_t vector, uint32_t lr, bool set_f) {
    uint32_t old = cpsr();
    switch_mode(newmode);
    spsr[bank_of(newmode)] = old;
    r[14] = lr;
    thumb = false;
    fI = true;
    if (set_f) fF = true;
    branch(vector);
}

void ARM7TDMI::undefined() {
    undef_count++;
    undef_pc = exec_pc;
    undef_op = cur_op;
    if (undef_count == 1) {
        for (int k = 0; k < 15; k++) undef_regs[k] = r[k];
        undef_cpsr = cpsr();
    }
    exception(MODE_UND, 0x04, pc, false);  // pc already = next instruction
}

// ARM SWIs carry the function number in bits 23-16 of the comment field, Thumb SWIs in bits 7-0.
void ARM7TDMI::do_swi(uint32_t n) {
    if (!bus.real_bios && hle_swi(n)) {
        bus.bios_latch = 0xE3A02004;  // value the BIOS leaves behind after returning from a SWI (gba-tests bios #2)
        return;
    }
    exception(MODE_SVC, 0x08, pc, false);
}

// ------------------------------------------------------------ ALU helpers

bool ARM7TDMI::check_cond(uint32_t c) const {
    switch (c) {
        case 0x0: return fZ;
        case 0x1: return !fZ;
        case 0x2: return fC;
        case 0x3: return !fC;
        case 0x4: return fN;
        case 0x5: return !fN;
        case 0x6: return fV;
        case 0x7: return !fV;
        case 0x8: return fC && !fZ;
        case 0x9: return !fC || fZ;
        case 0xA: return fN == fV;
        case 0xB: return fN != fV;
        case 0xC: return !fZ && fN == fV;
        case 0xD: return fZ || fN != fV;
        case 0xE: return true;
        default: return false;  // 0xF: never on ARMv4
    }
}

// type: 0 LSL, 1 LSR, 2 ASR, 3 ROR. 'imm' selects the immediate-shift special cases.
uint32_t ARM7TDMI::shifter(int type, uint32_t v, uint32_t amt, bool imm, bool& c) const {
    if (imm) {
        if (amt == 0) {
            switch (type) {
                case 0: return v;  // LSL #0: value and carry unchanged
                case 1: amt = 32; break;
                case 2: amt = 32; break;
                default: {  // ROR #0 = RRX
                    bool nc = v & 1;
                    uint32_t res = (v >> 1) | (uint32_t(fC) << 31);
                    c = nc;
                    return res;
                }
            }
        }
    } else if (amt == 0) {
        return v;  // register shift by 0: nothing changes
    }
    switch (type) {
        case 0:
            if (amt < 32) { c = (v >> (32 - amt)) & 1; return v << amt; }
            if (amt == 32) { c = v & 1; return 0; }
            c = false; return 0;
        case 1:
            if (amt < 32) { c = (v >> (amt - 1)) & 1; return v >> amt; }
            if (amt == 32) { c = v >> 31; return 0; }
            c = false; return 0;
        case 2:
            if (amt < 32) { c = (v >> (amt - 1)) & 1; return uint32_t(int32_t(v) >> amt); }
            c = v >> 31; return uint32_t(int32_t(v) >> 31);
        default:
            amt &= 31;
            if (amt == 0) { c = v >> 31; return v; }
            c = (v >> (amt - 1)) & 1;
            return ror(v, amt);
    }
}

uint32_t ARM7TDMI::add_(uint32_t a, uint32_t b, uint32_t cin, bool setf) {
    uint64_t t = uint64_t(a) + b + cin;
    uint32_t res = uint32_t(t);
    if (setf) {
        fC = t >> 32;
        fV = ((a ^ res) & (b ^ res)) >> 31;
        set_nz(res);
    }
    return res;
}

// ------------------------------------------------------------ memory helpers

uint32_t ARM7TDMI::rd32(uint32_t a, bool seq) {
    cyc += bus.cycles(a, 4, seq);
    return ror(bus.read32(a), (a & 3) * 8);  // unaligned LDR rotates
}
uint32_t ARM7TDMI::rd16(uint32_t a, bool seq) {
    cyc += bus.cycles(a, 2, seq);
    return ror(bus.read16(a), (a & 1) * 8);
}
uint32_t ARM7TDMI::rd16s(uint32_t a, bool seq) {
    cyc += bus.cycles(a, 2, seq);
    if (a & 1) return uint32_t(int32_t(int8_t(bus.read8(a))));  // LDRSH at odd address acts as LDRSB
    return uint32_t(int32_t(int16_t(bus.read16(a))));
}
uint32_t ARM7TDMI::rd8(uint32_t a, bool seq) { cyc += bus.cycles(a, 1, seq); return bus.read8(a); }
uint32_t ARM7TDMI::rd8s(uint32_t a, bool seq) {
    cyc += bus.cycles(a, 1, seq);
    return uint32_t(int32_t(int8_t(bus.read8(a))));
}
void ARM7TDMI::wr32(uint32_t a, uint32_t v, bool seq) { cyc += bus.cycles(a, 4, seq); bus.write32(a, v); }
void ARM7TDMI::wr16(uint32_t a, uint32_t v, bool seq) { cyc += bus.cycles(a, 2, seq); bus.write16(a, uint16_t(v)); }
void ARM7TDMI::wr8(uint32_t a, uint32_t v, bool seq) { cyc += bus.cycles(a, 1, seq); bus.write8(a, uint8_t(v)); }

int ARM7TDMI::mul_cycles(uint32_t rs, bool is_signed) {
    uint32_t t = is_signed ? (rs ^ (uint32_t(int32_t(rs) >> 31))) : rs;  // fold sign: 0xFFxxxxxx ends early too
    if ((t & 0xFFFFFF00) == 0) return 1;
    if ((t & 0xFFFF0000) == 0) return 2;
    if ((t & 0xFF000000) == 0) return 3;
    return 4;
}

void ARM7TDMI::block_transfer(bool load, bool P, bool U, bool S, bool W, int rn, uint32_t list) {
    uint32_t base = get(rn);
    bool empty = list == 0;
    uint32_t cnt = empty ? 16 : uint32_t(__builtin_popcount(list));
    uint32_t wb = U ? base + 4 * cnt : base - 4 * cnt;
    uint32_t start = U ? (P ? base + 4 : base) : (P ? wb : wb + 4);
    start &= ~3u;
    bool user_bank = S && (!load || !(list & 0x8000));
    bool restore = S && load && (list & 0x8000);
    if (empty) list = 0x8000;  // ARMv4: empty list transfers R15 and moves base by 0x40
    if (load && W && rn != 15) r[rn] = wb;  // loaded value wins if the base is in the list

    bool first = true, seq = false;
    uint32_t a = start;
    for (int k = 0; k < 16; k++) {
        if (!(list >> k & 1)) continue;
        if (load) {
            cyc += bus.cycles(a, 4, seq);
            uint32_t v = bus.read32(a);
            if (k == 15) {
                if (restore) restore_spsr();
                branch(v);
            } else if (user_bank) {
                set_user(k, v);
            } else {
                r[k] = v;
            }
        } else {
            uint32_t v = k == 15 ? exec_pc + (thumb ? 6 : 12) : (user_bank ? get_user(k) : r[k]);
            cyc += bus.cycles(a, 4, seq);
            bus.write32(a, v);
            if (first && W && rn != 15) r[rn] = wb;  // STM writes back after the first store
        }
        a += 4;
        seq = true;
        first = false;
    }
    if (load) cyc += 1;
}

// ------------------------------------------------------------ main step

int ARM7TDMI::step() {
    cyc = 0;
    if (bus.halted) {
        if (bus.irq_wake()) bus.halted = false;
        else {
            int c = bus.cycles_to_next_event();  // idle until the next video event
            total_cycles += static_cast<uint64_t>(c);
            return c;
        }
    }
    if (bus.irq_line() && !fI) {
        // LR_irq = address of next instruction + 4 in both states (handlers return with SUBS PC,LR,#4)
        exception(MODE_IRQ, 0x18, pc + 4, false);
        total_cycles += cyc;
        return cyc;
    }
    exec_pc = pc;
    bus.cpu_pc = exec_pc;
    if (thumb) {
        uint16_t op = bus.read16(exec_pc);
        bus.last_fetch = uint32_t(op) | (uint32_t(op) << 16);  // approximation of thumb open bus
        if (exec_pc < 0x4000) bus.bios_latch = bus.read32(exec_pc & ~3u);
        cyc += bus.cycles(exec_pc, 2, true);
        pc += 2;
        pc_off = 4;
        cur_op = op;
        if (!undef_count) { trace_pc[trace_n & 15] = exec_pc; trace_op[trace_n & 15] = op; trace_n++; }
        exec_thumb(op);
    } else {
        uint32_t op = bus.read32(exec_pc);
        bus.last_fetch = op;
        if (exec_pc < 0x4000) bus.bios_latch = bus.read32((exec_pc + 8) & ~3u);  // BIOS reads see the prefetched opcode
        cyc += bus.cycles(exec_pc, 4, true);
        pc += 4;
        pc_off = 8;
        cur_op = op;
        if (!undef_count) { trace_pc[trace_n & 15] = exec_pc; trace_op[trace_n & 15] = op; trace_n++; }
        exec_arm(op);
    }
    total_cycles += cyc;
    return cyc;
}

// ------------------------------------------------------------ ARM decode

void ARM7TDMI::exec_arm(uint32_t i) {
    if (!check_cond(i >> 28)) return;
    switch ((i >> 25) & 7) {
        case 0:
            if ((i & 0x0FFFFFF0) == 0x012FFF10) {  // BX
                uint32_t v = get(i & 15);
                thumb = v & 1;
                branch(v);
                return;
            }
            if ((i & 0x90) == 0x90) {  // bit 7 and bit 4 set: multiply / swap / halfword transfers
                if ((i & 0x60) == 0) {
                    if ((i & 0x0FC000F0) == 0x00000090) arm_mul(i);
                    else if ((i & 0x0F8000F0) == 0x00800090) arm_mull(i);
                    else if ((i & 0x0FB00FF0) == 0x01000090) arm_swp(i);
                    else undefined();
                } else {
                    arm_hdt(i);
                }
                return;
            }
            [[fallthrough]];
        case 1:
            if ((i & 0x01900000) == 0x01000000) arm_psr(i);  // compare opcodes with S=0 encode PSR ops
            else arm_dataproc(i);
            return;
        case 2: arm_sdt(i); return;
        case 3:
            if (i & 0x10) undefined();
            else arm_sdt(i);
            return;
        case 4: block_transfer(i & (1 << 20), i & (1 << 24), i & (1 << 23), i & (1 << 22), i & (1 << 21),
                               (i >> 16) & 15, i & 0xFFFF); return;
        case 5: {
            int32_t off = int32_t(i << 8) >> 6;  // sign-extended 24 bits * 4
            if (i & (1 << 24)) r[14] = exec_pc + 4;
            branch(exec_pc + 8 + off);
            return;
        }
        case 6: undefined(); return;  // coprocessor transfers: no coprocessors on the GBA
        default:
            if (i & (1 << 24)) do_swi((i >> 16) & 0xFF);  // SWI; pc = next instruction
            else undefined();                                         // coprocessor ops
            return;
    }
}

void ARM7TDMI::arm_psr(uint32_t i) {
    if ((i & 0x0FBF0FFF) == 0x010F0000) {  // MRS
        int rd = (i >> 12) & 15;
        bool use_spsr = i & (1 << 22);
        int b = bank_of(mode);
        r[rd] = use_spsr ? (b ? spsr[b] : cpsr()) : cpsr();
    } else if ((i & 0x0FB0FFF0) == 0x0120F000) {  // MSR register
        msr(i & (1 << 22), (i >> 16) & 15, get(i & 15));
    } else if ((i & 0x0FB0F000) == 0x0320F000) {  // MSR immediate
        msr(i & (1 << 22), (i >> 16) & 15, ror(i & 0xFF, ((i >> 8) & 15) * 2));
    } else {
        undefined();
    }
}

void ARM7TDMI::arm_dataproc(uint32_t i) {
    uint32_t op = (i >> 21) & 15;
    bool S = i & (1 << 20);
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15;
    uint32_t op2, a;
    bool c = fC;
    if (i & (1 << 25)) {
        uint32_t rot = ((i >> 8) & 15) * 2;
        op2 = ror(i & 0xFF, rot);
        if (rot) c = op2 >> 31;
        a = get(rn);
    } else {
        int type = (i >> 5) & 3;
        if (i & (1 << 4)) {  // shift by register: extra internal cycle, PC reads as +12
            pc_off = 12;
            cyc += 1;
            uint32_t amt = get((i >> 8) & 15) & 0xFF;
            op2 = shifter(type, get(i & 15), amt, false, c);
        } else {
            op2 = shifter(type, get(i & 15), (i >> 7) & 31, true, c);
        }
        a = get(rn);
    }
    bool test = op >= 8 && op <= 11;
    bool setf = S && (rd != 15 || test);
    uint32_t res = 0;
    auto logic = [&](uint32_t v) { res = v; if (setf) { set_nz(v); fC = c; } };
    switch (op) {
        case 0: case 8: logic(a & op2); break;
        case 1: case 9: logic(a ^ op2); break;
        case 2: case 10: res = add_(a, ~op2, 1, setf); break;
        case 3: res = add_(op2, ~a, 1, setf); break;
        case 4: case 11: res = add_(a, op2, 0, setf); break;
        case 5: res = add_(a, op2, fC, setf); break;
        case 6: res = add_(a, ~op2, fC, setf); break;
        case 7: res = add_(op2, ~a, fC, setf); break;
        case 12: logic(a | op2); break;
        case 13: logic(op2); break;
        case 14: logic(a & ~op2); break;
        default: logic(~op2); break;
    }
    if (test) {
        // Quirk (verified by gba-tests ARM #234): TST/TEQ/CMP/CMN with Rd=R15 and S=1 copy SPSR into CPSR,
        // overwriting the flags just computed, and do not branch.
        if (rd == 15) restore_spsr();
        return;
    }
    if (rd == 15) {
        if (S) restore_spsr();
        branch(res);
    } else {
        r[rd] = res;
    }
}

void ARM7TDMI::arm_mul(uint32_t i) {
    int rd = (i >> 16) & 15, rn = (i >> 12) & 15, rs = (i >> 8) & 15, rm = i & 15;
    bool acc = i & (1 << 21), S = i & (1 << 20);
    uint32_t res = r[rm] * r[rs] + (acc ? r[rn] : 0);
    r[rd] = res;
    if (S) set_nz(res);  // C is meaningless on ARMv4: left unchanged
    cyc += mul_cycles(r[rs], true) + (acc ? 1 : 0);
}

void ARM7TDMI::arm_mull(uint32_t i) {
    int hi = (i >> 16) & 15, lo = (i >> 12) & 15, rs = (i >> 8) & 15, rm = i & 15;
    bool is_signed = i & (1 << 22), acc = i & (1 << 21), S = i & (1 << 20);
    uint64_t res;
    if (is_signed) res = uint64_t(int64_t(int32_t(r[rm])) * int64_t(int32_t(r[rs])));
    else res = uint64_t(r[rm]) * uint64_t(r[rs]);
    if (acc) res += (uint64_t(r[hi]) << 32) | r[lo];
    r[lo] = uint32_t(res);
    r[hi] = uint32_t(res >> 32);
    if (S) { fN = res >> 63; fZ = res == 0; }
    cyc += mul_cycles(r[rs], is_signed) + 1 + (acc ? 1 : 0);
}

void ARM7TDMI::arm_swp(uint32_t i) {
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15, rm = i & 15;
    uint32_t addr = get(rn);
    uint32_t tmp;
    if (i & (1 << 22)) {
        tmp = rd8(addr, false);
        wr8(addr, get(rm), false);
    } else {
        tmp = rd32(addr, false);
        wr32(addr, get(rm), false);
    }
    r[rd] = tmp;
    cyc += 1;
}

void ARM7TDMI::arm_sdt(uint32_t i) {
    bool I = i & (1 << 25), P = i & (1 << 24), U = i & (1 << 23), B = i & (1 << 22);
    bool W = i & (1 << 21), L = i & (1 << 20);
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15;
    uint32_t off;
    if (!I) off = i & 0xFFF;
    else { bool c = fC; off = shifter((i >> 5) & 3, get(i & 15), (i >> 7) & 31, true, c); }
    uint32_t base = get(rn);
    uint32_t moved = U ? base + off : base - off;
    uint32_t addr = P ? moved : base;
    bool wb = !P || W;
    if (L) {
        uint32_t v = B ? rd8(addr, false) : rd32(addr, false);
        cyc += 1;
        if (wb && rn != 15) r[rn] = moved;  // writeback first: a load into the base register wins
        if (rd == 15) branch(v);
        else r[rd] = v;
    } else {
        uint32_t v = rd == 15 ? exec_pc + 12 : r[rd];
        if (B) wr8(addr, v, false);
        else wr32(addr, v, false);
        if (wb && rn != 15) r[rn] = moved;
    }
}

void ARM7TDMI::arm_hdt(uint32_t i) {
    bool P = i & (1 << 24), U = i & (1 << 23), Imm = i & (1 << 22), W = i & (1 << 21), L = i & (1 << 20);
    int rn = (i >> 16) & 15, rd = (i >> 12) & 15, sh = (i >> 5) & 3;
    uint32_t off = Imm ? (((i >> 4) & 0xF0) | (i & 0xF)) : get(i & 15);
    uint32_t base = get(rn);
    uint32_t moved = U ? base + off : base - off;
    uint32_t addr = P ? moved : base;
    bool wb = !P || W;
    if (L) {
        uint32_t v;
        switch (sh) {
            case 1: v = rd16(addr, false); break;
            case 2: v = rd8s(addr, false); break;
            default: v = rd16s(addr, false); break;
        }
        cyc += 1;
        if (wb && rn != 15) r[rn] = moved;
        if (rd == 15) branch(v);
        else r[rd] = v;
    } else {
        if (sh != 1) { undefined(); return; }  // LDRD/STRD do not exist on ARMv4
        uint32_t v = rd == 15 ? exec_pc + 12 : r[rd];
        wr16(addr, v, false);
        if (wb && rn != 15) r[rn] = moved;
    }
}

// ------------------------------------------------------------ Thumb

void ARM7TDMI::exec_thumb(uint16_t i) {
    switch (i >> 13) {
        case 0: {  // shift by immediate / add-subtract
            int rd = i & 7, rs = (i >> 3) & 7;
            if (((i >> 11) & 3) == 3) {
                uint32_t n = (i >> 6) & 7;
                uint32_t b = (i & (1 << 10)) ? n : r[n];
                r[rd] = (i & (1 << 9)) ? add_(r[rs], ~b, 1, true) : add_(r[rs], b, 0, true);
            } else {
                bool c = fC;
                uint32_t res = shifter((i >> 11) & 3, r[rs], (i >> 6) & 31, true, c);
                fC = c;
                set_nz(res);
                r[rd] = res;
            }
            return;
        }
        case 1: {  // MOV/CMP/ADD/SUB with 8-bit immediate
            int rd = (i >> 8) & 7;
            uint32_t imm = i & 0xFF;
            switch ((i >> 11) & 3) {
                case 0: r[rd] = imm; set_nz(imm); break;
                case 1: add_(r[rd], ~imm, 1, true); break;
                case 2: r[rd] = add_(r[rd], imm, 0, true); break;
                default: r[rd] = add_(r[rd], ~imm, 1, true); break;
            }
            return;
        }
        case 2: {
            if ((i >> 12) == 5) {  // load/store with register offset
                int rd = i & 7, rb = (i >> 3) & 7, ro = (i >> 6) & 7;
                uint32_t addr = r[rb] + r[ro];
                if (i & (1 << 9)) {  // halfword / sign-extended
                    switch ((i >> 10) & 3) {
                        case 0: wr16(addr, r[rd], false); break;
                        case 1: r[rd] = rd8s(addr, false); cyc += 1; break;
                        case 2: r[rd] = rd16(addr, false); cyc += 1; break;
                        default: r[rd] = rd16s(addr, false); cyc += 1; break;
                    }
                } else {
                    bool L = i & (1 << 11), B = i & (1 << 10);
                    if (L) { r[rd] = B ? rd8(addr, false) : rd32(addr, false); cyc += 1; }
                    else if (B) wr8(addr, r[rd], false);
                    else wr32(addr, r[rd], false);
                }
            } else if ((i >> 11) == 9) {  // LDR Rd,[PC,#imm]
                int rd = (i >> 8) & 7;
                r[rd] = rd32(((exec_pc + 4) & ~3u) + ((i & 0xFF) << 2), false);
                cyc += 1;
            } else if ((i >> 10) == 0x11) {  // hi register operations / BX
                int rd = ((i >> 4) & 8) | (i & 7), rs = (i >> 3) & 15;
                uint32_t vs = get(rs), vd = get(rd);
                switch ((i >> 8) & 3) {
                    case 0: if (rd == 15) branch(vd + vs); else r[rd] = vd + vs; break;
                    case 1: add_(vd, ~vs, 1, true); break;
                    case 2: if (rd == 15) branch(vs); else r[rd] = vs; break;
                    default: thumb = vs & 1; branch(vs); break;
                }
            } else {  // ALU operations
                int rd = i & 7, rs = (i >> 3) & 7;
                uint32_t a = r[rd], b = r[rs], res = 0;
                bool c = fC;
                switch ((i >> 6) & 15) {
                    case 0: res = a & b; set_nz(res); r[rd] = res; break;
                    case 1: res = a ^ b; set_nz(res); r[rd] = res; break;
                    case 2: case 3: case 4: case 7: {
                        static const int type[8] = {0, 0, 0, 1, 2, 0, 0, 3};
                        res = shifter(type[(i >> 6) & 7], a, b & 0xFF, false, c);
                        fC = c; set_nz(res); r[rd] = res; cyc += 1;
                        break;
                    }
                    case 5: r[rd] = add_(a, b, fC, true); break;
                    case 6: r[rd] = add_(a, ~b, fC, true); break;
                    case 8: set_nz(a & b); break;
                    case 9: r[rd] = add_(0, ~b, 1, true); break;
                    case 10: add_(a, ~b, 1, true); break;
                    case 11: add_(a, b, 0, true); break;
                    case 12: res = a | b; set_nz(res); r[rd] = res; break;
                    case 13: res = a * b; set_nz(res); r[rd] = res; cyc += mul_cycles(a, true); break;
                    case 14: res = a & ~b; set_nz(res); r[rd] = res; break;
                    default: res = ~b; set_nz(res); r[rd] = res; break;
                }
            }
            return;
        }
        case 3: {  // load/store with 5-bit immediate offset
            int rd = i & 7, rb = (i >> 3) & 7;
            uint32_t off = (i >> 6) & 31;
            bool B = i & (1 << 12), L = i & (1 << 11);
            uint32_t addr = r[rb] + (B ? off : off << 2);
            if (L) { r[rd] = B ? rd8(addr, false) : rd32(addr, false); cyc += 1; }
            else if (B) wr8(addr, r[rd], false);
            else wr32(addr, r[rd], false);
            return;
        }
        case 4: {
            if (!(i & (1 << 12))) {  // halfword immediate offset
                int rd = i & 7, rb = (i >> 3) & 7;
                uint32_t addr = r[rb] + (((i >> 6) & 31) << 1);
                if (i & (1 << 11)) { r[rd] = rd16(addr, false); cyc += 1; }
                else wr16(addr, r[rd], false);
            } else {  // SP-relative load/store
                int rd = (i >> 8) & 7;
                uint32_t addr = r[13] + ((i & 0xFF) << 2);
                if (i & (1 << 11)) { r[rd] = rd32(addr, false); cyc += 1; }
                else wr32(addr, r[rd], false);
            }
            return;
        }
        case 5: {
            if (!(i & (1 << 12))) {  // ADD Rd, PC/SP, #imm
                int rd = (i >> 8) & 7;
                uint32_t imm = (i & 0xFF) << 2;
                r[rd] = ((i & (1 << 11)) ? r[13] : ((exec_pc + 4) & ~3u)) + imm;
            } else if ((i & 0xFF00) == 0xB000) {  // ADD SP, #imm7
                uint32_t imm = (i & 0x7F) << 2;
                r[13] = (i & 0x80) ? r[13] - imm : r[13] + imm;
            } else if ((i & 0xF600) == 0xB400) {  // PUSH / POP
                uint32_t list = i & 0xFF;
                bool L = i & (1 << 11), R = i & (1 << 8);
                if (L) block_transfer(true, false, true, false, true, 13, list | (R ? 0x8000u : 0));
                else block_transfer(false, true, false, false, true, 13, list | (R ? 0x4000u : 0));
            } else {
                undefined();
            }
            return;
        }
        case 6: {
            if (!(i & (1 << 12))) {  // LDMIA / STMIA
                block_transfer(i & (1 << 11), false, true, false, true, (i >> 8) & 7, i & 0xFF);
            } else {
                uint32_t cond = (i >> 8) & 15;
                if (cond == 15) { do_swi(i & 0xFF); return; }  // SWI
                if (cond == 14) { undefined(); return; }
                if (check_cond(cond)) branch(exec_pc + 4 + uint32_t(int32_t(int8_t(i & 0xFF)) * 2));
            }
            return;
        }
        default: {
            switch ((i >> 11) & 3) {
                case 0: branch(exec_pc + 4 + uint32_t((int32_t(i & 0x7FF) << 21) >> 20)); break;  // B
                case 2: r[14] = exec_pc + 4 + uint32_t((int32_t(i & 0x7FF) << 21) >> 9); break;   // BL part 1
                case 3: {                                                                         // BL part 2
                    uint32_t target = r[14] + ((i & 0x7FF) << 1);
                    r[14] = (exec_pc + 2) | 1;
                    branch(target);
                    break;
                }
                default: undefined(); break;
            }
            return;
        }
    }
}

}  // namespace gba
