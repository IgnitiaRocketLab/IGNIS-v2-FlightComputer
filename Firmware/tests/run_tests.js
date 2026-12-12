// Builds test_flight_logic.cpp with the Espressif RISC-V compiler (part of the
// ESP32 tools) and runs it in the small RV32IM interpreter below, so no PC C++
// compiler is needed.
//
//   node run_tests.js
//
// Set RISCV_GXX to the full path of riscv32-esp-elf-g++ if it is not found.
'use strict';
const fs = require('fs');
const os = require('os');
const path = require('path');
const { execFileSync } = require('child_process');

function findCompiler() {
  if (process.env.RISCV_GXX) return process.env.RISCV_GXX;
  const exe = process.platform === 'win32' ? 'riscv32-esp-elf-g++.exe' : 'riscv32-esp-elf-g++';
  const roots = [
    path.join(os.homedir(), 'AppData/Local/Arduino15/packages/esp32/tools'),
    path.join(os.homedir(), '.arduino15/packages/esp32/tools'),
    'C:/Espressif/tools',
  ];
  for (const root of roots) {
    if (!fs.existsSync(root)) continue;
    const stack = [{ dir: root, depth: 0 }];
    while (stack.length) {
      const { dir, depth } = stack.pop();
      const candidate = path.join(dir, 'bin', exe);
      if (fs.existsSync(candidate)) return candidate;
      if (depth >= 3) continue;
      for (const e of fs.readdirSync(dir, { withFileTypes: true }))
        if (e.isDirectory()) stack.push({ dir: path.join(dir, e.name), depth: depth + 1 });
    }
  }
  throw new Error('riscv32-esp-elf-g++ not found; set RISCV_GXX');
}

const out = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'ignis-test-')), 'test.elf');
execFileSync(findCompiler(), [
  '-march=rv32im_zicsr_zifencei', '-mabi=ilp32', '-O2', '-std=gnu++17', '-Wall', '-Wextra',
  '-Wno-unused-parameter', '-Wno-unused-function', '-fno-exceptions', '-fno-rtti', '-nostartfiles', '-static',
  '-Wl,-e,_start', path.join(__dirname, 'test_flight_logic.cpp'), '-o', out, '-lm',
], { stdio: 'inherit' });

// ---------------- load the ELF ----------------
const SIZE = 16 * 1024 * 1024;
const mem = new ArrayBuffer(SIZE);
const u8 = new Uint8Array(mem);
const view = new DataView(mem);
const elf = fs.readFileSync(out);
for (let i = 0; i < elf.readUInt16LE(44); i++) {
  const ph = elf.readUInt32LE(28) + i * elf.readUInt16LE(42);
  if (elf.readUInt32LE(ph) !== 1) continue;            // PT_LOAD
  const offset = elf.readUInt32LE(ph + 4), addr = elf.readUInt32LE(ph + 8);
  u8.set(elf.subarray(offset, offset + elf.readUInt32LE(ph + 16)), addr);
}

// ---------------- RV32IM ----------------
const x = new Int32Array(32);
let pc = elf.readUInt32LE(24);
let line = '';
// High 32 bits of an unsigned 32 x 32 multiply (BigInt is far too slow here).
function mulhu(a, b) {
  const al = a & 0xffff, ah = a >>> 16, bl = b & 0xffff, bh = b >>> 16;
  const mid = ah * bl + ((al * bl) / 65536 | 0);
  const low = al * bh + (mid % 65536);
  return (ah * bh + Math.floor(mid / 65536) + Math.floor(low / 65536)) | 0;
}
function check(a, n) { if (a < 0x1000 || a + n > SIZE) throw new Error(`bad address 0x${a.toString(16)} at pc 0x${pc.toString(16)}`); return a; }

for (let steps = 0; ; steps++) {
  if (steps > 5e10) throw new Error('test did not finish');
  const i = view.getUint32(pc, true) | 0;
  const op = i & 0x7f, rd = (i >>> 7) & 31, f3 = (i >>> 12) & 7;
  const a = x[(i >>> 15) & 31], b = x[(i >>> 20) & 31];
  const immI = i >> 20;
  let next = pc + 4, r = null;
  switch (op) {
    case 0x37: r = i & 0xfffff000; break;                                    // lui
    case 0x17: r = (pc + (i & 0xfffff000)) | 0; break;                       // auipc
    case 0x6f:                                                              // jal
      r = next;
      next = pc + (((i >> 31) << 20) | (i & 0xff000) | (((i >>> 20) & 1) << 11) | (((i >>> 21) & 0x3ff) << 1));
      break;
    case 0x67: r = next; next = (a + immI) & ~1; break;                       // jalr
    case 0x63: {                                                            // branches
      const t = f3 === 0 ? a === b : f3 === 1 ? a !== b : f3 === 4 ? a < b : f3 === 5 ? a >= b
        : f3 === 6 ? (a >>> 0) < (b >>> 0) : (a >>> 0) >= (b >>> 0);
      if (t) next = pc + (((i >> 31) << 12) | (((i >>> 7) & 1) << 11) | (((i >>> 25) & 0x3f) << 5) | (((i >>> 8) & 15) << 1));
      break;
    }
    case 0x03: {                                                            // loads
      const p = check((a + immI) >>> 0, 1);
      r = f3 === 0 ? view.getInt8(p) : f3 === 1 ? view.getInt16(p, true) : f3 === 2 ? view.getInt32(p, true)
        : f3 === 4 ? view.getUint8(p) : view.getUint16(p, true);
      break;
    }
    case 0x23: {                                                            // stores
      const p = check((a + ((i >> 25) << 5 | rd)) >>> 0, 1);
      if (f3 === 0) view.setInt8(p, b); else if (f3 === 1) view.setInt16(p, b, true); else view.setInt32(p, b, true);
      break;
    }
    case 0x13: {                                                            // op-imm
      const s = immI & 31;
      r = f3 === 0 ? (a + immI) | 0 : f3 === 1 ? a << s : f3 === 2 ? +(a < immI)
        : f3 === 3 ? +((a >>> 0) < (immI >>> 0)) : f3 === 4 ? a ^ immI
        : f3 === 5 ? ((i >>> 30) & 1 ? a >> s : (a >>> s) | 0) : f3 === 6 ? a | immI : a & immI;
      break;
    }
    case 0x33: {
      const f7 = i >>> 25;
      if (f7 === 1) {                                                       // M extension
        if (f3 === 0) r = Math.imul(a, b);
        else if (f3 === 1) r = (mulhu(a, b) - (a < 0 ? b : 0) - (b < 0 ? a : 0)) | 0;
        else if (f3 === 2) r = (mulhu(a, b) - (a < 0 ? b : 0)) | 0;
        else if (f3 === 3) r = mulhu(a, b);
        else if (f3 === 4) r = b === 0 ? -1 : (a / b) | 0;
        else if (f3 === 5) r = b === 0 ? -1 : ((a >>> 0) / (b >>> 0)) | 0;
        else if (f3 === 6) r = b === 0 ? a : (a % b) | 0;
        else r = b === 0 ? a : ((a >>> 0) % (b >>> 0)) | 0;
      } else {
        const alt = f7 === 0x20;
        r = f3 === 0 ? (alt ? a - b : a + b) | 0 : f3 === 1 ? a << b : f3 === 2 ? +(a < b)
          : f3 === 3 ? +((a >>> 0) < (b >>> 0)) : f3 === 4 ? a ^ b
          : f3 === 5 ? (alt ? a >> b : (a >>> b) | 0) : f3 === 6 ? a | b : a & b;
      }
      break;
    }
    case 0x0f: break;                                                       // fence
    case 0x73:                                                              // ecall
      if (i !== 0x73) throw new Error(`unsupported system instruction at 0x${pc.toString(16)}`);
      if (x[17] === 93) { process.stdout.write(line); process.exit(x[10]); }
      line += String.fromCharCode(x[10]);
      if (x[10] === 10) { process.stdout.write(line); line = ''; }
      break;
    default: throw new Error(`unknown opcode 0x${op.toString(16)} at 0x${pc.toString(16)}`);
  }
  if (r !== null && rd !== 0) x[rd] = r;
  pc = next;
}
