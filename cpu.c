#include "cpu_common.h"

/*
 * 辅助校验：检查首字节拆出的 (icode, ifun) 组合是否为合法的 Y86-64 指令。
 * 其中 I_RRMOVQ / I_JMP 允许 ifun ∈ [0, 6]，I_ALU 允许 ifun ∈ [0, 3]，其余均要求 ifun == 0。
 */
static int is_valid_instr(int icode, int ifun) {
  switch (icode) {
  case I_HALT:
  case I_NOP:
  case I_IRMOVQ:
  case I_RMMOVQ:
  case I_MRMOVQ:
  case I_CALL:
  case I_RET:
  case I_PUSHQ:
  case I_POPQ:
    return ifun == 0;
  case I_RRMOVQ:
  case I_JMP:
    return ifun >= 0 && ifun <= 6;
  case I_ALU:
    return ifun >= 0 && ifun <= 3;
  default:
    return 0;
  }
}

/*
 * 辅助校验：检查带寄存器字节指令中的 rA、rB 编号是否符合编码规范。
 * irmovq 要求 rA == RNONE，pushq/popq 要求 rB == RNONE，其余双寄存器指令要求两者均 < RNONE。
 */
static int is_valid_regids(int icode, int rA, int rB) {
  switch (icode) {
  case I_RRMOVQ:
  case I_RMMOVQ:
  case I_MRMOVQ:
  case I_ALU:
    return rA >= 0 && rA < RNONE && rB >= 0 && rB < RNONE;
  case I_IRMOVQ:
    return rA == RNONE && rB >= 0 && rB < RNONE;
  case I_PUSHQ:
  case I_POPQ:
    return rA >= 0 && rA < RNONE && rB == RNONE;
  default:
    return 1;
  }
}

/*
 * 阶段 1 - 取指 (Fetch)：
 * 从 cpu->pc 读取首字节并拆分 icode/ifun，依次校验指令合法性与 I_HALT；
 * 按需读取寄存器字节 (rA, rB) 与 8 字节常数字 (valC)，计算顺序下一条指令地址 valP。
 * 发生非法编码置 stat = INS，遇到 halt 置 stat = HLT，访存越界由 read_mem 置 stat = ADR。
 */
void fetch(CPU *cpu) {
  uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
  if (cpu->stat != AOK)
    return;

  cpu->icode = (int)(byte0 >> 4);
  cpu->ifun = (int)(byte0 & 15);
  cpu->rA = RNONE;
  cpu->rB = RNONE;
  cpu->valC = 0;

  if (!is_valid_instr(cpu->icode, cpu->ifun)) {
    cpu->stat = INS;
    return;
  }
  if (cpu->icode == I_HALT) {
    cpu->stat = HLT;
    return;
  }

  int need_regids =
      (cpu->icode == I_RRMOVQ || cpu->icode == I_IRMOVQ ||
       cpu->icode == I_RMMOVQ || cpu->icode == I_MRMOVQ ||
       cpu->icode == I_ALU || cpu->icode == I_PUSHQ || cpu->icode == I_POPQ);
  int need_valC =
      (cpu->icode == I_IRMOVQ || cpu->icode == I_RMMOVQ ||
       cpu->icode == I_MRMOVQ || cpu->icode == I_JMP || cpu->icode == I_CALL);

  uint64_t next_pc = cpu->pc + 1;
  if (need_regids) {
    uint64_t reg_byte = read_mem(cpu, next_pc, 1);
    if (cpu->stat != AOK)
      return;
    cpu->rA = (int)(reg_byte >> 4);
    cpu->rB = (int)(reg_byte & 15);
    if (!is_valid_regids(cpu->icode, cpu->rA, cpu->rB)) {
      cpu->stat = INS;
      return;
    }
    next_pc += 1;
  }

  if (need_valC) {
    cpu->valC = read_mem(cpu, next_pc, 8);
    if (cpu->stat != AOK)
      return;
    next_pc += 8;
  }

  cpu->valP = next_pc;
}

/*
 * 阶段 2 - 译码 (Decode)：
 * 根据 icode 选择源寄存器 srcA、srcB（栈与调用指令隐式读取 RSP），
 * 从寄存器堆读出操作数存入 cpu->valA 与 cpu->valB（源为 RNONE 时置 0）。
 */
void decode(CPU *cpu) {
  int srcA = RNONE;
  int srcB = RNONE;

  switch (cpu->icode) {
  case I_RRMOVQ:
  case I_RMMOVQ:
  case I_ALU:
  case I_PUSHQ:
    srcA = cpu->rA;
    break;
  case I_POPQ:
  case I_RET:
    srcA = RSP;
    break;
  default:
    break;
  }

  switch (cpu->icode) {
  case I_RMMOVQ:
  case I_MRMOVQ:
  case I_ALU:
    srcB = cpu->rB;
    break;
  case I_PUSHQ:
  case I_POPQ:
  case I_CALL:
  case I_RET:
    srcB = RSP;
    break;
  default:
    break;
  }

  cpu->valA = (srcA == RNONE) ? 0 : cpu->reg[srcA];
  cpu->valB = (srcB == RNONE) ? 0 : cpu->reg[srcB];
}

/*
 * 阶段 3 - 执行 (Execute)：
 * 选择 ALU 输入 aluA、aluB 与运算码 alufun（仅 I_ALU 使用 ifun，其余复用加法），
 * 计算结果存入 cpu->valE；仅 I_ALU 更新条件码 ZF/SF/OF；
 * I_RRMOVQ 与 I_JMP 调用 check_cond 计算条件标志 cpu->cnd。
 */
void execute(CPU *cpu) {
  uint64_t aluA = 0;
  uint64_t aluB = 0;

  switch (cpu->icode) {
  case I_RRMOVQ:
  case I_ALU:
    aluA = cpu->valA;
    break;
  case I_IRMOVQ:
  case I_RMMOVQ:
  case I_MRMOVQ:
    aluA = cpu->valC;
    break;
  case I_CALL:
  case I_PUSHQ:
    aluA = -8;
    break;
  case I_RET:
  case I_POPQ:
    aluA = 8;
    break;
  default:
    break;
  }

  switch (cpu->icode) {
  case I_RMMOVQ:
  case I_MRMOVQ:
  case I_ALU:
  case I_CALL:
  case I_PUSHQ:
  case I_RET:
  case I_POPQ:
    aluB = cpu->valB;
    break;
  default:
    break;
  }

  int alufun = (cpu->icode == I_ALU) ? cpu->ifun : 0;
  uint64_t result = 0;
  switch (alufun) {
  case 0:
    result = aluB + aluA;
    break;
  case 1:
    result = aluB - aluA;
    break;
  case 2:
    result = aluB & aluA;
    break;
  case 3:
    result = aluB ^ aluA;
    break;
  default:
    break;
  }

  cpu->valE = result;

  if (cpu->icode == I_ALU) {
    uint64_t signA = aluA >> 63;
    uint64_t signB = aluB >> 63;
    uint64_t signE = result >> 63;

    cpu->zf = (result == 0);
    cpu->sf = (signE != 0);
    if (alufun == 0) {
      cpu->of = (signA == signB) && (signE != signB);
    } else if (alufun == 1) {
      cpu->of = (signB != signA) && (signE != signB);
    } else {
      cpu->of = 0;
    }
  }

  cpu->cnd = (cpu->icode == I_RRMOVQ || cpu->icode == I_JMP)
                 ? check_cond(cpu, cpu->ifun)
                 : 0;
}

/*
 * 阶段 4 - 访存 (Memory)：
 * 按指令类型执行 8 字节内存读写（越界时由 read_mem/write_mem 置 stat = ADR）：
 * - 写内存：rmmovq/pushq 将 valA 写入 [valE]，call 将返回地址 valP 写入 [valE]；
 * - 读内存：mrmovq 从 [valE] 读入 valM，popq/ret 从旧栈顶 [valA] 读入 valM。
 */
void memory_stage(CPU *cpu) {
  cpu->valM = 0;

  switch (cpu->icode) {
  case I_RMMOVQ:
  case I_PUSHQ:
    write_mem(cpu, cpu->valE, 8, cpu->valA);
    break;
  case I_CALL:
    write_mem(cpu, cpu->valE, 8, cpu->valP);
    break;
  case I_MRMOVQ:
    cpu->valM = read_mem(cpu, cpu->valE, 8);
    break;
  case I_POPQ:
  case I_RET:
    cpu->valM = read_mem(cpu, cpu->valA, 8);
    break;
  default:
    break;
  }
}

/*
 * 阶段 5 - 写回 (Write Back)：
 * 确定双写端口目标寄存器 dstE（写入 valE）与 dstM（写入 valM），
 * 其中 cmovXX 条件不成立时将 dstE 置为 RNONE 以阻止写入；
 * 先写 dstE 再写 dstM，保证 popq %rsp 时 valM 覆盖 valE。
 */
void write_back(CPU *cpu) {
  int dstE = RNONE;
  int dstM = RNONE;

  switch (cpu->icode) {
  case I_RRMOVQ:
    dstE = cpu->cnd ? cpu->rB : RNONE;
    break;
  case I_IRMOVQ:
  case I_ALU:
    dstE = cpu->rB;
    break;
  case I_PUSHQ:
  case I_POPQ:
  case I_CALL:
  case I_RET:
    dstE = RSP;
    break;
  default:
    break;
  }

  if (cpu->icode == I_MRMOVQ || cpu->icode == I_POPQ) {
    dstM = cpu->rA;
  }

  /* 先写回 dstE 再写回 dstM，保证 popq %rsp 时 valM 覆盖 valE。 */
  if (dstE != RNONE)
    cpu->reg[dstE] = cpu->valE;
  if (dstM != RNONE)
    cpu->reg[dstM] = cpu->valM;
}

/*
 * 阶段 6 - 更新 PC (PC Update)：
 * 根据指令类型确定下一周期程序计数器 cpu->pc：
 * call 取 valC，jXX 按 cnd 取 valC 或 valP，ret 取 valM，其余顺序指令取 valP。
 */
void update_pc(CPU *cpu) {
  switch (cpu->icode) {
  case I_CALL:
    cpu->pc = cpu->valC;
    break;
  case I_JMP:
    cpu->pc = cpu->cnd ? cpu->valC : cpu->valP;
    break;
  case I_RET:
    cpu->pc = cpu->valM;
    break;
  default:
    cpu->pc = cpu->valP;
    break;
  }
}
