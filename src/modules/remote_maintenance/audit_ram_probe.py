#!/usr/bin/env python3
"""Build-time checks for the read-only ARM probe, not an installer certification."""
import re
import subprocess
import sys


def output(*cmd):
    return subprocess.check_output(cmd, text=True)


def audit(obj, objdump, nm):
    if output(nm, "-u", obj).strip():
        raise ValueError("probe has undefined runtime dependencies")
    if re.search(r"R_ARM_", output(objdump, "-r", obj)):
        raise ValueError("probe has relocations; it must be copy-position-independent")
    symbols = {}
    for line in output(nm, obj).splitlines():
        fields = line.split()
        if len(fields) == 3:
            symbols[fields[2]] = int(fields[0], 16)
    start = symbols["remote_ram_probe_start"]
    code_end = symbols["remote_ram_probe_code_end"]
    end = symbols["remote_ram_probe_end"]
    if start != 0 or not 0 < code_end <= end <= 512:
        raise ValueError("invalid probe section bounds")
    disassembly = output(objdump, "-D", "-j", ".rodata.remote_ram_probe",
                         "--start-address=0", f"--stop-address={code_end}", obj)
    allowed = {"push", "pop", "mov", "movs", "mvn", "mvns", "ldr", "ldrh", "ldrb",
               "str", "eor", "eors", "lsr", "lsrs", "sub", "subs", "bcc", "bne"}
    count = 0
    for line in disassembly.splitlines():
        match = re.match(r"\s*([0-9a-f]+):\s+(?:(?:[0-9a-f]{4}|[0-9a-f]{8})\s+)+([a-z.]+)\s+(.*)", line)
        if not match:
            continue
        address, operation, operands = match.groups()
        operation = operation.split(".")[0]
        if operation not in allowed:
            raise ValueError(f"unsupported instruction {operation} at {address}")
        if operation == "str" and not re.fullmatch(r"r[0-6],\s*\[r7(?:,\s*#(?:0|4|8|12|16|20|24|28))?\]", operands):
            raise ValueError("probe store is not confined to caller result buffer")
        if operands.startswith(("pc,", "sp,")):
            raise ValueError("probe changes PC/SP outside its fixed prologue/epilogue")
        if operands.startswith("r7,") and not (count == 1 and operation == "mov" and operands.replace(" ", "").replace("\t", "") == "r7,r0"):
            raise ValueError("probe changes its result base")
        if operation in {"bcc", "bne"}:
            target = int(operands.split()[0], 16)
            if not start <= target < code_end:
                raise ValueError("branch leaves probe")
        count += 1
    if count < 20:
        raise ValueError("incomplete disassembly")
    print(f"RAM read-only probe audited: {end} bytes, {count} instructions, no relocations or external calls")


if __name__ == "__main__":
    audit(*sys.argv[1:])
