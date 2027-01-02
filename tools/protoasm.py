#!/usr/bin/env python3
"""ProtoHub 16-bit Micro-Sequencer Assembler"""

import sys

IMEM_DEPTH = 64

WAIT_MODES = {
    "LOW": 0, "L": 0,
    "HIGH": 1, "H": 1,
    "RISE": 2, "R": 2,
    "FALL": 3, "F": 3,
    "ANY": 4,
}

JMP_CONDS = {
    "ALWAYS": 0,
    "PIN0_H": 1, "PIN0_L": 2,
    "PIN1_H": 3, "PIN1_L": 4,
    "TX_EMPTY": 5, "TX_NEMPTY": 6,
    "RL_HIT": 7, "ARB_LOST": 8,
    "TIMEOUT": 9, "LFSR_ZERO": 10,
}


def _parse_int(tok, lo, hi, ctx):
    val = int(tok, 0)
    if not (lo <= val <= hi):
        raise ValueError(f"{ctx}: value {val} out of range [{lo}, {hi}]")
    return val


def _parse_kv(tokens):
    kv = {}
    flags = set()
    for t in tokens:
        if "=" in t:
            k, v = t.split("=", 1)
            kv[k.lower()] = v
        else:
            flags.add(t.lower())
    return kv, flags


def assemble(source: str) -> list[int]:
    """Assemble ProtoHub assembly text into a list of 16-bit instruction words."""
    labels = {}
    stmts = []

    # Pass 1: strip comments, collect labels and clean instruction lines
    for lineno, raw in enumerate(source.splitlines(), start=1):
        line = raw.split(";", 1)[0].split("#", 1)[0].strip()
        if not line:
            continue
        while ":" in line:
            lbl, rest = line.split(":", 1)
            lbl = lbl.strip()
            if not lbl or lbl in labels:
                raise ValueError(f"Line {lineno}: invalid or duplicate label '{lbl}'")
            labels[lbl] = len(stmts)
            line = rest.strip()
        if line:
            stmts.append((lineno, line))

    if len(stmts) > IMEM_DEPTH:
        raise ValueError(f"Program has {len(stmts)} instructions (max {IMEM_DEPTH})")

    def resolve_pc(tok, lineno):
        if tok in labels:
            return labels[tok]
        return _parse_int(tok, 0, IMEM_DEPTH - 1, f"Line {lineno} target_pc")

    # Pass 2: encode each instruction to 16 bits
    words = []
    for lineno, line in stmts:
        parts = line.replace(",", " ").split()
        mnem = parts[0].upper()
        args = parts[1:]

        if mnem == "NOP":
            cyc = _parse_int(args[0], 0, 255, f"Line {lineno} NOP") if args else 0
            word = (0x0 << 12) | cyc

        elif mnem == "SET_PIN":
            kv, _ = _parse_kv(args)
            oe_mask = oe_val = out_mask = out_val = 0
            if "oe0" in kv:
                oe_mask |= 1
                oe_val |= _parse_int(kv["oe0"], 0, 1, f"Line {lineno} oe0")
            if "oe1" in kv:
                oe_mask |= 2
                oe_val |= _parse_int(kv["oe1"], 0, 1, f"Line {lineno} oe1") << 1
            if "out0" in kv:
                out_mask |= 1
                out_val |= _parse_int(kv["out0"], 0, 1, f"Line {lineno} out0")
            if "out1" in kv:
                out_mask |= 2
                out_val |= _parse_int(kv["out1"], 0, 1, f"Line {lineno} out1") << 1
            wait = _parse_int(kv.get("wait", "0"), 0, 15, f"Line {lineno} wait")
            word = (0x1 << 12) | (oe_mask << 10) | (oe_val << 8) | (out_mask << 6) | (out_val << 4) | wait

        elif mnem == "WAIT_TICK":
            kv, flags = _parse_kv(args[1:])
            ticks = _parse_int(args[0], 0, 2047, f"Line {lineno} ticks")
            half = 1 if ("half" in flags or kv.get("half") == "1") else 0
            word = (0x2 << 12) | (half << 11) | ticks

        elif mnem == "WAIT_PIN":
            kv, _ = _parse_kv(args)
            pin = _parse_int(kv.get("pin", "0"), 0, 1, f"Line {lineno} pin")
            mode_str = kv.get("mode", "HIGH").upper()
            if mode_str not in WAIT_MODES:
                raise ValueError(f"Line {lineno}: unknown WAIT_PIN mode '{mode_str}'")
            timeout = _parse_int(kv.get("timeout", "0"), 0, 255, f"Line {lineno} timeout")
            word = (0x3 << 12) | (pin << 11) | (WAIT_MODES[mode_str] << 8) | timeout

        elif mnem == "SHIFT_OUT":
            kv, flags = _parse_kv(args)
            pin = _parse_int(kv.get("pin", "0"), 0, 1, f"Line {lineno} pin")
            codec = 1 if ("codec" in flags or kv.get("codec") == "1") else 0
            msb = 1 if ("msb" in flags or kv.get("msb") == "1") else 0
            lfsr = 1 if ("lfsr" in flags or kv.get("lfsr") == "1") else 0
            rl = 1 if ("rl" in flags or kv.get("rl") == "1") else 0
            arb = 1 if ("arb" in flags or kv.get("arb") == "1") else 0
            phase = _parse_int(kv.get("phase", "0"), 0, 1, f"Line {lineno} phase")
            adv = _parse_int(kv.get("adv", "1"), 0, 1, f"Line {lineno} adv")
            wait = _parse_int(kv.get("wait", "0"), 0, 15, f"Line {lineno} wait")
            word = ((0x4 << 12) | (pin << 11) | (codec << 10) | (msb << 9) |
                    (lfsr << 8) | (rl << 7) | (arb << 6) | (phase << 5) | (adv << 4) | wait)

        elif mnem == "SHIFT_IN":
            kv, flags = _parse_kv(args)
            pin = _parse_int(kv.get("pin", "0"), 0, 1, f"Line {lineno} pin")
            codec = 1 if ("codec" in flags or kv.get("codec") == "1") else 0
            msb = 1 if ("msb" in flags or kv.get("msb") == "1") else 0
            lfsr = 1 if ("lfsr" in flags or kv.get("lfsr") == "1") else 0
            rl = 1 if ("rl" in flags or kv.get("rl") == "1") else 0
            wait = _parse_int(kv.get("wait", "0"), 0, 15, f"Line {lineno} wait")
            word = ((0x5 << 12) | (pin << 11) | (codec << 10) | (msb << 9) |
                    (lfsr << 8) | (rl << 7) | wait)

        elif mnem == "FIFO_POP":
            _, flags = _parse_kv(args)
            blocking = 0 if "noblock" in flags else 1
            from_lo = 1 if "lfsr_lo" in flags else 0
            from_hi = 1 if "lfsr_hi" in flags else 0
            word = (0x6 << 12) | (blocking << 11) | (from_lo << 10) | (from_hi << 9)

        elif mnem == "FIFO_PUSH":
            _, flags = _parse_kv(args)
            blocking = 1 if "block" in flags else 0
            set_irq = 1 if "irq" in flags else 0
            word = (0x7 << 12) | (blocking << 11) | (set_irq << 10)

        elif mnem == "LOAD_CNT":
            reg = args[0].upper()
            if reg not in ("X", "Y"):
                raise ValueError(f"Line {lineno}: LOAD_CNT register must be X or Y, got '{args[0]}'")
            sel = 1 if reg == "Y" else 0
            imm = _parse_int(args[1], 0, 255, f"Line {lineno} imm8")
            word = (0x8 << 12) | (sel << 11) | imm

        elif mnem == "DJNZ":
            reg = args[0].upper()
            if reg not in ("X", "Y"):
                raise ValueError(f"Line {lineno}: DJNZ register must be X or Y, got '{args[0]}'")
            sel = 1 if reg == "Y" else 0
            tgt = resolve_pc(args[1], lineno)
            word = (0x9 << 12) | (sel << 11) | tgt

        elif mnem == "JMP":
            tgt = resolve_pc(args[0], lineno)
            word = (0xA << 12) | tgt

        elif mnem == "JMP_COND":
            cond_str = args[0].upper()
            if cond_str not in JMP_CONDS:
                raise ValueError(f"Line {lineno}: unknown JMP_COND '{cond_str}'")
            tgt = resolve_pc(args[1], lineno)
            word = (0xA << 12) | (JMP_CONDS[cond_str] << 8) | tgt

        elif mnem == "CTRL_OP":
            _, flags = _parse_kv(args)
            word = (0xB << 12)
            if "irq" in flags:       word |= (1 << 4)
            if "clr_flags" in flags: word |= (1 << 3)
            if "rst_rl" in flags:    word |= (1 << 2)
            if "lfsr_ones" in flags: word |= (1 << 1)
            if "rst_lfsr" in flags:  word |= (1 << 0)

        else:
            raise ValueError(f"Line {lineno}: unknown mnemonic '{mnem}'")

        words.append(word)

    return words


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python3 tools/protoasm.py <program.asm>")
        sys.exit(1)
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        encoded = assemble(f.read())
    for addr, w in enumerate(encoded):
        print(f"{addr:02d}: 0x{w:04X}")

