// elv_pie.S interpreter: executes instructions per the operation definitions in ESP32-S3 TRM 1.8 and
// counts cycles with a simple pipeline model. Stops the program on errors such as unaligned stores,
// accumulator overflow and out-of-range immediates.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace pie {

// ---- Instruction definitions --------------------------------------------------------------------

struct Vector {
  int8_t b[16];
};

struct Instruction {
  int op;
  int reg[5];  // register numbers, in source text order
  long imm, imm2;
};

struct Function {
  std::vector<Instruction> code;
};

static std::map<std::string, Function> functions;
static uint64_t instructions = 0, cycles = 0, calls = 0;  // counters; reset by the caller

enum Op {
  // Memory
  LOAD_USAR, LOAD_IP, LOAD_XP, LOAD_L64_IP, LOAD_L64_XP, STORE_IP, STORE_XP, STORE_L64_XP,
  LOAD_BROADCAST8, LOAD_BROADCAST8_IP,
  // Shift and logic
  SRC_Q, SRCI_2Q, XOR, AND, NOT, ZERO, MOVE_Q,
  // Accumulator (QACC)
  MOVE_QACC, MULAS, MULAS_LOAD_IP, MULAS_LOAD_XP, SRCMB,
  // int8 arithmetic
  ADDS, SUBS, MIN, MAX, CMP_LT, CMP_GT, CMP_EQ,
  // int16 arithmetic; in these instructions QACC is 8 40-bit accumulators
  ADDS16, MIN16, MAX16, MOVE_QACC16, ZERO_QACC, MULAS16, MULAS16_LOAD, SRCMB16,
  // Lane split and merge
  ZIP8, UNZIP8, UNZIP16,
  // Scalar
  ADDI, ADD, SUB, OR, SRLI, SLLI, MINU, EXTUI, SET_SAR_BYTE, BNEZ_BACK, MOVI, MOVE, LOAD16U, STORE16, STORE8, MOVE_LANE32, BEQZ, LOOP, LABEL
};

// Operand format: q = vector register, a = address register, i = immediate, l = label
struct OpInfo {
  int op;
  std::string operands;
};
static const std::map<std::string, OpInfo> MNEMONICS = {
  {"ee.ld.128.usar.ip", {LOAD_USAR, "qai"}},
  {"ee.vld.128.ip", {LOAD_IP, "qai"}},
  {"ee.vld.128.xp", {LOAD_XP, "qaa"}},
  {"ee.vld.l.64.ip", {LOAD_L64_IP, "qai"}},
  {"ee.vld.l.64.xp", {LOAD_L64_XP, "qaa"}},
  {"ee.vst.128.ip", {STORE_IP, "qai"}},
  {"ee.vst.128.xp", {STORE_XP, "qaa"}},
  {"ee.vst.l.64.xp", {STORE_L64_XP, "qaa"}},
  {"ee.vldbc.8", {LOAD_BROADCAST8, "qa"}},  // does not advance the address
  {"ee.vldbc.8.ip", {LOAD_BROADCAST8_IP, "qai"}},
  {"ee.src.q", {SRC_Q, "qqq"}},
  {"ee.srci.2q", {SRCI_2Q, "qqi"}},
  {"ee.xorq", {XOR, "qqq"}},
  {"ee.andq", {AND, "qqq"}},
  {"ee.notq", {NOT, "qq"}},
  {"ee.zero.q", {ZERO, "q"}},
  {"mv.qr", {MOVE_Q, "qq"}},
  {"ee.mov.s8.qacc", {MOVE_QACC, "q"}},
  {"ee.vmulas.s8.qacc", {MULAS, "qq"}},
  {"ee.vmulas.s8.qacc.ld.ip", {MULAS_LOAD_IP, "qaiqq"}},
  {"ee.vmulas.s8.qacc.ld.xp", {MULAS_LOAD_XP, "qaaqq"}},
  {"ee.srcmb.s8.qacc", {SRCMB, "qai"}},
  {"ee.vadds.s8", {ADDS, "qqq"}},
  {"ee.vsubs.s8", {SUBS, "qqq"}},
  {"ee.vmin.s8", {MIN, "qqq"}},
  {"ee.vmax.s8", {MAX, "qqq"}},
  {"ee.vcmp.lt.s8", {CMP_LT, "qqq"}},
  {"ee.vcmp.gt.s8", {CMP_GT, "qqq"}},
  {"ee.vcmp.eq.s8", {CMP_EQ, "qqq"}},
  {"ee.vadds.s16", {ADDS16, "qqq"}},
  {"ee.vmin.s16", {MIN16, "qqq"}},
  {"ee.vmax.s16", {MAX16, "qqq"}},
  {"ee.mov.s16.qacc", {MOVE_QACC16, "q"}},
  {"ee.zero.qacc", {ZERO_QACC, ""}},
  {"ee.vsmulas.s16.qacc", {MULAS16, "qqi"}},
  {"ee.vsmulas.s16.qacc.ld.incp", {MULAS16_LOAD, "qaqqi"}},
  {"ee.srcmb.s16.qacc", {SRCMB16, "qai"}},
  {"ee.vzip.8", {ZIP8, "qq"}},
  {"ee.vunzip.8", {UNZIP8, "qq"}},
  {"ee.vunzip.16", {UNZIP16, "qq"}},
  {"addi", {ADDI, "aai"}},
  {"add", {ADD, "aaa"}},
  {"sub", {SUB, "aaa"}},
  {"or", {OR, "aaa"}},
  {"srli", {SRLI, "aai"}},
  {"slli", {SLLI, "aai"}},
  {"minu", {MINU, "aaa"}},
  {"extui", {EXTUI, "aaij"}},
  {"wur.sar_byte", {SET_SAR_BYTE, "a"}},
  {"bnez", {BNEZ_BACK, "al"}},  // back to label 3
  {"l16ui", {LOAD16U, "aai"}},
  {"s16i", {STORE16, "aai"}},
  {"s8i", {STORE8, "aai"}},
  {"ee.movi.32.a", {MOVE_LANE32, "qai"}},
  {"beqz", {BEQZ, "al"}},
  {"movi", {MOVI, "ai"}},
  {"movi.n", {MOVI, "ai"}},
  {"mov.n", {MOVE, "aa"}},
  {"loopgtz", {LOOP, "al"}},
};

[[noreturn]] static void fail(const char* message, const char* detail) {
  printf("%s %s\n", message, detail);
  exit(1);
}

// ---- Reading the .S file ------------------------------------------------------------------------

static void check_immediate(const Instruction& ins, const char* line) {
  const long v = ins.imm;
  bool bad = false;
  switch (ins.op) {
    case LOAD_USAR:
    case LOAD_IP:
    case STORE_IP:      bad = v < -2048 || v > 2032 || v % 16; break;
    case MULAS_LOAD_IP: bad = v < -128 || v > 112 || v % 16; break;
    case LOAD_L64_IP:   bad = v < -1024 || v > 1016 || v % 8; break;
    case LOAD_BROADCAST8_IP: bad = v < 0 || v > 127; break;
    case ADDI:          bad = v < -128 || v > 127; break;
    case LOAD16U:
    case STORE16:       bad = v < 0 || v > 510 || v % 2; break;
    case STORE8:        bad = v < 0 || v > 255; break;
  }
  if (bad) fail("immediate out of range:", line);
}

static Instruction parse_instruction(const std::string& mnemonic, std::istringstream& operands,
                                     const char* line) {
  auto info = MNEMONICS.find(mnemonic);
  if (info == MNEMONICS.end()) fail("unknown instruction", mnemonic.c_str());
  Instruction ins{};
  ins.op = info->second.op;
  int reg_count = 0;
  std::string text;
  for (char kind : info->second.operands) {
    if (!(operands >> text)) fail("missing operand:", line);
    if (kind == 'i') {
      ins.imm = atol(text.c_str());
    } else if (kind == 'j') {
      ins.imm2 = atol(text.c_str());
    } else if (kind != 'l') {
      if (text[0] != kind) fail("operand type error:", line);
      ins.reg[reg_count++] = atoi(text.c_str() + 1);
    }
  }
  if (operands >> text) fail("extra operand:", line);
  check_immediate(ins, line);
  return ins;
}

static void load(const char* path) {
  FILE* f = fopen(path, "r");
  if (!f) {
    puts("elv_pie.S not found");
    exit(1);
  }
  char line[256];
  Function* current = 0;
  while (fgets(line, 256, f)) {
    std::string text = line;
    auto comment = text.find("//");
    if (comment != text.npos) text.resize(comment);
    for (char& ch : text)
      if (ch == ',') ch = ' ';
    std::istringstream words(text);
    std::string first;
    if (!(words >> first) || first[0] == '.' || first == "entry" || first == "retw.n") continue;

    if (first.back() == ':') {
      if (isdigit(first[0])) {  // 1 = loop end, 2 = forward branch target, 3 = backward
        Instruction label{};
        label.op = LABEL;
        label.imm = first[0] - '0';
        current->code.push_back(label);
      } else {
        current = &functions[first.substr(0, first.size() - 1)];
      }
      continue;
    }
    current->code.push_back(parse_instruction(first, words, line));
  }
  fclose(f);
}

// ---- Execution ----------------------------------------------------------------------------------

// Access at other widths to the byte-array registers and decoder memory. Without may_alias the compiler
// (GCC -O2) may reorder these accesses.
typedef int16_t __attribute__((may_alias)) Lane16;
typedef uint16_t __attribute__((may_alias)) Word16;
typedef uint32_t __attribute__((may_alias)) Word32;

static int saturate8(int v) { return v < -128 ? -128 : v > 127 ? 127 : v; }

static int saturate16(int64_t v) { return v < -32768 ? -32768 : v > 32767 ? 32767 : v; }

// The hardware ignores the low address bits on loads.
static int8_t* aligned(uint64_t address, int size) { return (int8_t*)(address & ~(uint64_t)(size - 1)); }

// Vector registers and accumulator persist across calls.
static Vector q[8];
static int32_t qacc[16];
static int64_t qacc16[8];

static void call(const char* name, std::initializer_list<uint64_t> args) {
  static std::map<const char*, Function*> cache;
  Function*& function = cache[name];
  if (!function) {
    if (!functions.count(name)) fail("missing", name);
    function = &functions[name];
  }
  const auto& code = function->code;

  uint64_t a[16];
  memset(a, 0xAB, sizeof a);  // make use of uninitialized registers visible
  int arg_reg = 2;
  for (uint64_t value : args) a[arg_reg++] = value;
  if (arg_reg > 8) {
    puts("too many arguments");
    exit(1);
  }
  int sar_byte = 0;  // misalignment stored by LOAD_USAR

  // Pipeline: 1 cycle per instruction; an instruction reading a register that is not ready waits.
  uint64_t time = 0, q_ready[8] = {0}, qacc_ready = 0;
  auto wait_q = [&](int reg) {
    if (q_ready[reg] > time) time = q_ready[reg];
  };
  auto set_ready = [&](int reg, int latency) { q_ready[reg] = time + latency; };

  auto check_store = [&](uint64_t address, int size) {
    if (address & (size - 1)) fail("unaligned store", name);
  };
  auto multiply_accumulate = [&](int x, int y) {
    wait_q(x);
    wait_q(y);
    for (int k = 0; k < 16; k++) {
      qacc[k] += q[x].b[k] * q[y].b[k];
      if (qacc[k] > 524287 || qacc[k] < -524288) {
        puts("QACC overflow");
        exit(1);
      }
    }
    qacc_ready = time + 2;
  };

  // multiply the 8 lanes of x by lane `lane` of y and accumulate
  auto multiply_accumulate16 = [&](int x, int y, int lane) {
    wait_q(x);
    wait_q(y);
    const int16_t factor = ((Lane16*)q[y].b)[lane];
    for (int k = 0; k < 8; k++) {
      qacc16[k] += (int64_t)((Lane16*)q[x].b)[k] * factor;
      if (llabs(qacc16[k]) >= 1ll << 39) fail("QACC overflow:", name);
    }
    qacc_ready = time + 2;
  };

  int loop_begin = -1, loop_end = -1;
  long loop_count = 0;
  for (size_t pc = 0;;) {
    if ((int)pc == loop_end && loop_count > 1) {
      loop_count--;
      pc = loop_begin;
    }
    if (pc >= code.size()) break;
    const Instruction& ins = code[pc++];
    if (ins.op == LABEL) continue;
    const int* r = ins.reg;
    instructions++;
    time++;

    // r[0] = r[1] <op> r[2], byte by byte
    auto elementwise = [&](auto operation) {
      wait_q(r[1]);
      wait_q(r[2]);
      const Vector x = q[r[1]], y = q[r[2]];
      for (int k = 0; k < 16; k++) q[r[0]].b[k] = operation(x.b[k], y.b[k]);
      set_ready(r[0], 1);
    };
    auto elementwise16 = [&](auto operation) {
      wait_q(r[1]);
      wait_q(r[2]);
      const Vector x = q[r[1]], y = q[r[2]];
      for (int k = 0; k < 8; k++)
        ((Lane16*)q[r[0]].b)[k] = operation(((Lane16*)x.b)[k], ((Lane16*)y.b)[k]);
      set_ready(r[0], 1);
    };
    // interleave the `size`-byte elements of the pair r[0]:r[1], or split them into even/odd
    auto shuffle = [&](int size, bool zip) {
      wait_q(r[0]);
      wait_q(r[1]);
      int8_t in[32], out[32];
      memcpy(in, &q[r[0]], 16);
      memcpy(in + 16, &q[r[1]], 16);
      const int half = 16 / size;
      for (int k = 0; k < half; k++) {
        for (int part = 0; part < 2; part++) {
          const int apart = part * half + k, together = 2 * k + part;
          memcpy(out + (zip ? together : apart) * size, in + (zip ? apart : together) * size, size);
        }
      }
      memcpy(&q[r[0]], out, 16);
      memcpy(&q[r[1]], out + 16, 16);
      set_ready(r[0], 1);
      set_ready(r[1], 1);
    };
    // Load/store with the address in r[1]; then the address advances by `step`
    auto load_vector = [&](int size, uint64_t step) {
      memcpy(&q[r[0]], aligned(a[r[1]], size), size);
      a[r[1]] += step;
      set_ready(r[0], 2);
    };
    auto store_vector = [&](int size, uint64_t step) {
      wait_q(r[0]);
      check_store(a[r[1]], size);
      memcpy(aligned(a[r[1]], size), &q[r[0]], size);
      a[r[1]] += step;
    };

    switch (ins.op) {
      // ---- Memory
      case LOAD_USAR:
        sar_byte = a[r[1]] & 15;
        load_vector(16, ins.imm);
        break;
      case LOAD_IP:      load_vector(16, ins.imm); break;
      case LOAD_XP:      load_vector(16, a[r[2]]); break;
      case LOAD_L64_IP:  load_vector(8, ins.imm); break;
      case LOAD_L64_XP:  load_vector(8, a[r[2]]); break;
      case STORE_IP:     store_vector(16, ins.imm); break;
      case STORE_XP:     store_vector(16, a[r[2]]); break;
      case STORE_L64_XP: store_vector(8, a[r[2]]); break;
      case LOAD_BROADCAST8:
      case LOAD_BROADCAST8_IP: {
        int8_t value = *(int8_t*)a[r[1]];
        if (ins.op == LOAD_BROADCAST8_IP) a[r[1]] += ins.imm;
        memset(&q[r[0]], value, 16);
        set_ready(r[0], 2);
        break;
      }

      // ---- Shift and logic
      case SRC_Q: {  // {r2:r1} >> sar_byte bytes
        wait_q(r[1]);
        wait_q(r[2]);
        int8_t joined[32];
        memcpy(joined, &q[r[1]], 16);
        memcpy(joined + 16, &q[r[2]], 16);
        memcpy(&q[r[0]], joined + sar_byte, 16);
        set_ready(r[0], 1);
        break;
      }
      case SRCI_2Q: {  // shift the pair {r0:r1} right by imm+1 bytes, zero the top
        wait_q(r[0]);
        wait_q(r[1]);
        int8_t joined[48] = {0};
        memcpy(joined, &q[r[1]], 16);
        memcpy(joined + 16, &q[r[0]], 16);
        memcpy(&q[r[1]], joined + ins.imm + 1, 16);
        memcpy(&q[r[0]], joined + 17 + ins.imm, 16);
        set_ready(r[0], 1);
        set_ready(r[1], 1);
        break;
      }
      case XOR: elementwise([](int x, int y) { return x ^ y; }); break;
      case AND: elementwise([](int x, int y) { return x & y; }); break;
      case NOT:
        wait_q(r[1]);
        for (int k = 0; k < 16; k++) q[r[0]].b[k] = ~q[r[1]].b[k];
        set_ready(r[0], 1);
        break;
      case ZERO:
        memset(&q[r[0]], 0, 16);
        set_ready(r[0], 1);
        break;
      case MOVE_Q:
        wait_q(r[1]);
        q[r[0]] = q[r[1]];
        set_ready(r[0], 1);
        break;

      // ---- Accumulator
      case MOVE_QACC:
        wait_q(r[0]);
        for (int k = 0; k < 16; k++) qacc[k] = q[r[0]].b[k];
        qacc_ready = time + 1;
        break;
      case MULAS: multiply_accumulate(r[0], r[1]); break;
      case MULAS_LOAD_IP:  // multiply-accumulate, then load
        multiply_accumulate(r[2], r[3]);
        load_vector(16, ins.imm);
        break;
      case MULAS_LOAD_XP:
        multiply_accumulate(r[3], r[4]);
        load_vector(16, a[r[2]]);
        break;
      case SRCMB:  // shift the accumulator right, saturate to int8
        if (qacc_ready > time) time = qacc_ready;
        for (int k = 0; k < 16; k++) {
          qacc[k] >>= (a[r[1]] & 31);
          q[r[0]].b[k] = saturate8(qacc[k]);
        }
        set_ready(r[0], 1);
        break;

      // ---- int8 arithmetic
      case ADDS:   elementwise([](int x, int y) { return saturate8(x + y); }); break;
      case SUBS:   elementwise([](int x, int y) { return saturate8(x - y); }); break;
      case MIN:    elementwise([](int x, int y) { return x < y ? x : y; }); break;
      case MAX:    elementwise([](int x, int y) { return x > y ? x : y; }); break;
      case CMP_LT: elementwise([](int x, int y) { return x < y ? -1 : 0; }); break;
      case CMP_GT: elementwise([](int x, int y) { return x > y ? -1 : 0; }); break;
      case CMP_EQ: elementwise([](int x, int y) { return x == y ? -1 : 0; }); break;

      // ---- int16 arithmetic
      case ADDS16: elementwise16([](int x, int y) { return saturate16(x + y); }); break;
      case MIN16:  elementwise16([](int x, int y) { return x < y ? x : y; }); break;
      case MAX16:  elementwise16([](int x, int y) { return x > y ? x : y; }); break;
      case MOVE_QACC16:
        wait_q(r[0]);
        for (int k = 0; k < 8; k++) qacc16[k] = ((Lane16*)q[r[0]].b)[k];
        qacc_ready = time + 1;
        break;
      case ZERO_QACC:
        memset(qacc16, 0, sizeof qacc16);
        qacc_ready = time + 1;
        break;
      case MULAS16: multiply_accumulate16(r[0], r[1], ins.imm); break;
      case MULAS16_LOAD:  // multiply-accumulate, then load
        multiply_accumulate16(r[2], r[3], ins.imm);
        load_vector(16, 16);
        break;
      case SRCMB16:
        if (qacc_ready > time) time = qacc_ready;
        for (int k = 0; k < 8; k++) {
          qacc16[k] >>= (a[r[1]] & 63);
          ((Lane16*)q[r[0]].b)[k] = saturate16(qacc16[k]);
        }
        set_ready(r[0], 1);
        break;
      case ZIP8:    shuffle(1, true); break;
      case UNZIP8:  shuffle(1, false); break;
      case UNZIP16: shuffle(2, false); break;

      // ---- Scalar
      case ADDI: a[r[0]] = a[r[1]] + ins.imm; break;
      case ADD:  a[r[0]] = a[r[1]] + a[r[2]]; break;
      case SUB:  a[r[0]] = a[r[1]] - a[r[2]]; break;
      case OR:   a[r[0]] = a[r[1]] | a[r[2]]; break;
      case SRLI: a[r[0]] = (uint32_t)a[r[1]] >> ins.imm; break;
      case SLLI: a[r[0]] = (uint32_t)(a[r[1]] << ins.imm); break;
      case MINU: a[r[0]] = std::min((uint32_t)a[r[1]], (uint32_t)a[r[2]]); break;
      case EXTUI: a[r[0]] = (uint32_t)a[r[1]] >> ins.imm & ((1u << ins.imm2) - 1); break;
      case SET_SAR_BYTE: sar_byte = a[r[0]] & 15; break;
      case BNEZ_BACK:
        if (!(uint32_t)a[r[0]]) break;
        do pc--; while (code[pc].op != LABEL || code[pc].imm != 3);
        time += 2;
        break;
      case MOVI: a[r[0]] = ins.imm; break;
      case LOAD16U:
        if (a[r[1]] & 1) fail("unaligned load", name);
        a[r[0]] = *(Word16*)(a[r[1]] + ins.imm);
        break;
      case STORE16:
        if (a[r[1]] & 1) fail("unaligned store", name);
        *(Word16*)(a[r[1]] + ins.imm) = a[r[0]];
        break;
      case STORE8: *(uint8_t*)(a[r[1]] + ins.imm) = a[r[0]]; break;
      case MOVE_LANE32:
        wait_q(r[0]);
        a[r[1]] = ((Word32*)q[r[0]].b)[ins.imm];
        break;
      case BEQZ:
        if (a[r[0]]) break;
        while (code[pc].op != LABEL || code[pc].imm != 2) pc++;
        time += 2;
        break;
      case MOVE: a[r[0]] = a[r[1]]; break;
      case LOOP: {  // hardware loop; if count <= 0 the body is skipped
        size_t end = pc;
        while (code[end].op != LABEL) end++;
        loop_begin = pc;
        loop_end = end;
        loop_count = (int)a[r[0]];
        if (loop_count <= 0) {
          pc = end + 1;
          loop_count = 0;
        }
        break;
      }
    }
  }

  // Allowance for call, entry, retw and argument setup
  instructions += 16;
  cycles += time + 22;
  calls++;
}

}  // namespace pie
