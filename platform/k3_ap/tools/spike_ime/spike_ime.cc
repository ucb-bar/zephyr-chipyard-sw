// Functional Spike model of the SpacemiT K3 IME integer dot-product
// instruction (smt.vmadot family), as used by ModelBlaster's K3 kernels.
// Load with: spike --extlib=libspike_ime.so --extension=spacemit_ime ...
// SPDX-License-Identifier: Apache-2.0
//
// Encoding: R-type, opcode 0x2b (custom-1), funct7 0x71, funct3 selects
// operand signedness (board-probed, ModelBlaster scripts/k3_ime_semantics_probe.c):
//   f3=3 A s, B s (vmadot)   f3=0 A u, B u   f3=1 A u, B s   f3=2 A s, B u
//   rd = vd (accumulator pair vd, vd+1), rs1 = vs1 (A), rs2 = vs2 (B).
// Semantics (same probe's reference model): with M x K x N =
//   8 x 16 x 8 for VLEN 1024 (A100), 4 x 8 x 4 for VLEN 256 (X100),
//   A[i*K+k] int8 (M x K row-major in vs1), B[j*K+k] (N x K in vs2),
//   C[i*N+j] int32 row-major across the pair vd|vd+1:  C += sum_k a*b.
// Independent of vl and vtype (the probe found no vl dependence). The int4
// variant (funct7 0x61) is not modelled and traps as illegal.
#include <riscv/extension.h>
#include <riscv/processor.h>
#include <riscv/decode.h>
#include <riscv/disasm.h>
#include <riscv/trap.h>
#include <cstdint>
#include <string>
#include <vector>

namespace {

reg_t vmadot(processor_t *p, insn_t insn, reg_t pc) {
  const reg_t vlen = p->VU.VLEN;
  int M, K, N;
  if (vlen == 1024) { M = 8; K = 16; N = 8; }
  else if (vlen == 256) { M = 4; K = 8; N = 4; }
  else throw trap_illegal_instruction(insn.bits());
  if (!p->get_state()->sstatus->enabled(SSTATUS_VS)) throw trap_illegal_instruction(insn.bits());
  const reg_t vd = insn.rd(), vs1 = insn.rs1(), vs2 = insn.rs2();
  if (vd & 1) throw trap_illegal_instruction(insn.bits());
  const int f3 = (insn.bits() >> 12) & 7;
  const bool sa = (f3 == 3 || f3 == 2), sb = (f3 == 3 || f3 == 1);
  std::vector<int32_t> a(M * K), b(N * K);
  for (int i = 0; i < M * K; i++) {
    int8_t v = p->VU.elt<int8_t>(vs1, i);
    a[i] = sa ? (int32_t)v : (int32_t)(uint8_t)v;
  }
  for (int i = 0; i < N * K; i++) {
    int8_t v = p->VU.elt<int8_t>(vs2, i);
    b[i] = sb ? (int32_t)v : (int32_t)(uint8_t)v;
  }
  for (int i = 0; i < M; i++)
    for (int j = 0; j < N; j++) {
      int32_t s = 0;
      for (int k = 0; k < K; k++) s += a[i * K + k] * b[j * K + k];
      int32_t &c = p->VU.elt<int32_t>(vd, i * N + j, true);
      c = (int32_t)((uint32_t)c + (uint32_t)s);
    }
  p->get_state()->sstatus->dirty(SSTATUS_VS);
  return pc + 4;
}

constexpr uint32_t MASK = 0xFE00007F;              // funct7 + opcode; funct3 decoded inside
constexpr uint32_t MATCH = (0x71u << 25) | 0x2bu;

struct vreg_arg : public arg_t {
  int which;
  explicit vreg_arg(int w) : which(w) {}
  std::string to_string(insn_t insn) const override {
    int v = which == 0 ? insn.rd() : which == 1 ? insn.rs1() : insn.rs2();
    return std::string("v") + std::to_string(v);
  }
};

class spacemit_ime_t : public extension_t {
 public:
  const char *name() const override { return "spacemit_ime"; }
  std::vector<insn_desc_t> get_instructions(const processor_t &) override {
    return {{MATCH, MASK, vmadot, vmadot, vmadot, vmadot, vmadot, vmadot, vmadot, vmadot}};
  }
  std::vector<disasm_insn_t *> get_disasms(const processor_t *) override {
    static vreg_arg vd(0), vs1(1), vs2(2);
    return {new disasm_insn_t("smt.vmadot*", MATCH, MASK, {&vd, &vs1, &vs2})};
  }
};
}  // namespace

REGISTER_EXTENSION(spacemit_ime, []() { static spacemit_ime_t ext; return &ext; })
