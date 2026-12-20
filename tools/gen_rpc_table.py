#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Regenerates src/rpc_table.inc from the public ps2sdk sources.

The table names an SDK function by the SIF RPC command it sends. Only commands that exactly one ps2sdk function sends
are kept: a command shared by two functions (mcOpen and mcMkDir both send MC_RPCCMD_OPEN) names neither.

  tools/gen_rpc_table.py [--ref master] [--out src/rpc_table.inc]

Sources (ee/rpc of https://github.com/ps2dev/ps2sdk): cdvd/src/{ncmd,scmd}.c, memorycard/src/libmc.c, pad/src/libpad.c.
Network access is only needed to regenerate; the generated file is committed.
"""
import argparse
import re
import urllib.request

RAW = "https://raw.githubusercontent.com/ps2dev/ps2sdk/{ref}/ee/rpc/{path}"


def fetch(ref, path):
    with urllib.request.urlopen(RAW.format(ref=ref, path=path)) as r:
        return r.read().decode("utf-8", "replace")


def enum_values(src, name):
    """{enumerator: value} of `enum name { A = 0x01, B, C ... }`."""
    body = re.search(r"enum\s+" + name + r"\s*\{(.*?)\}", src, re.S).group(1)
    body = re.sub(r"/\*.*?\*/|//[^\n]*", "", body, flags=re.S)
    out, nxt = {}, 0
    for item in body.split(","):
        item = item.strip()
        if not item:
            continue
        m = re.match(r"(\w+)\s*(?:=\s*(\w+))?$", item)
        if m.group(2) is not None:
            nxt = int(m.group(2), 0)
        out[m.group(1)] = nxt
        nxt += 1
    return out


def functions(src, header):
    """{name: body} of the C functions whose definition line matches `header` (a regex with one group: the name).
    A body runs to the closing brace at column 0."""
    out = {}
    for m in re.finditer(header, src, re.M):
        end = src.find("\n}", m.start())
        out[m.group(1)] = src[m.start() : end + 2 if end >= 0 else len(src)]
    return out


def unique_commands(func_cmds):
    """[(command, function)] for commands sent by exactly one function that sends exactly one command."""
    by_cmd = {}
    for fn, cmds in func_cmds.items():
        if len(cmds) == 1:
            by_cmd.setdefault(next(iter(cmds)), []).append(fn)
    # A command also sent by a function that sends several is shared too.
    for fn, cmds in func_cmds.items():
        if len(cmds) > 1:
            for c in cmds:
                by_cmd.setdefault(c, []).append(fn)
    return [(c, fns[0]) for c, fns in by_cmd.items() if len(fns) == 1]


def cdvd(ref):
    rows = []
    for path, enum, server, client, prefix in (
        ("cdvd/src/ncmd.c", "CD_NCMD_CMDS", 0x80000595, "clientNCmd", "CD_NCMD_"),
        ("cdvd/src/scmd.c", "CD_SCMD_CMDS", 0x80000593, "clientSCmd", "CD_SCMD_"),
    ):
        src = fetch(ref, path)
        values = enum_values(src, enum)
        fns = functions(src, r"^(?:int|u32|s32|void)\s+\**(sceCd\w+)\(.*\)\s*$")
        sent = {}
        for fn, body in fns.items():
            cmds = set(re.findall(r"sceSifCallRpc\(&" + client + r",\s*(" + prefix + r"\w+)", body))
            if cmds:
                sent[fn] = cmds
        for cmd, fn in unique_commands(sent):
            rows.append((server, values[cmd], fn))
    return rows


def mc(ref):
    src = fetch(ref, "memorycard/src/libmc.c")
    values = enum_values(src, "MC_RPCCMD_NUMBERS")
    order = list(values)
    tables = re.search(r"mcRpcCmd\[2\]\[\d+\]\s*=\s*\{(.*?)\n\};", src, re.S).group(1)
    arrays = re.findall(r"\{(.*?)\}", tables, re.S)
    # The second array is the one the XMC (MCSERV 0x80000400, current) protocol uses.
    xmc = [int(x, 0) for x in re.findall(r"(0x[0-9A-Fa-f]+|\b\d+\b)\s*,?\s*//", arrays[1])]
    number = {name: xmc[order.index(name)] for name in order[: len(xmc)]}
    helpers = functions(src, r"^static int (libmc_rpc_\w+)\(")
    helper_cmds = {h: set(re.findall(r"MC_RPCCMD_\w+", b)) for h, b in helpers.items()}
    public = functions(src, r"^int (mc[A-Z]\w*)\(")
    sent = {}
    for fn, body in public.items():
        called = re.findall(r"return (libmc_rpc_\w+)\(", body)
        cmds = set()
        for h in called:
            cmds |= {c for c in helper_cmds.get(h, set()) if c in number}
        if cmds:
            sent[fn] = cmds
    return [(0x80000400, number[c], "sce" + fn[0].upper() + fn[1:]) for c, fn in unique_commands(sent)]


def pad(ref):
    src = fetch(ref, "pad/src/libpad.c")
    defs = dict(re.findall(r"#define\s+(PAD_RPCCMD_\w+)\s+(0x[0-9A-Fa-f]+)", src))
    fns = functions(src, r"^(?:(?:static\s+)?(?:int|void|u32|s32)\s+)?(pad[A-Z]\w*)\s*\(.*$")
    sent = {}
    for name, body in fns.items():
        cmds = set()
        for c in re.findall(r"command\s*=\s*(PAD_RPCCMD_\w+)", body):
            if c.endswith("_OLD") or c not in defs or int(defs[c], 0) > 0xFF:
                continue
            cmds.add(int(defs[c], 0))
        if cmds:
            sent[name] = cmds
    # The command 1 (open) is also the value of ubiquitous constants; the open function is named by its own check instead.
    return [(c, "sce" + fn[0].upper() + fn[1:]) for c, fn in unique_commands(sent) if c != 1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", default="master")
    ap.add_argument("--out", default="src/rpc_table.inc")
    a = ap.parse_args()
    lines = [
        "// Generated by tools/gen_rpc_table.py from ps2dev/ps2sdk ee/rpc (ref %s); names and numbers only (AFL-2.0)." % a.ref,
        "// {server id, rpc number, function}: the function sends that command to that SIF RPC server, and no other function does.",
        "static const RpcCommand kRpcCommands[] = {",
    ]
    rows = cdvd(a.ref) + mc(a.ref)
    count = {}
    for server, number, _ in rows:
        count[(server, number)] = count.get((server, number), 0) + 1
    # Two functions mapped to one number (ps2sdk aliases erase-block and get-entry-space) name neither.
    for server, number, fn in sorted(r for r in rows if count[(r[0], r[1])] == 1):
        lines.append('    {0x%08x, %d, "%s"},' % (server, number, fn))
    lines.append("};")
    lines.append("// {command constant stored by the function, function}: libpad sends its command in the first word of the buffer.")
    lines.append("static const PadCommand kPadCommands[] = {")
    for number, fn in sorted(pad(a.ref)):
        lines.append('    {%d, "%s"},' % (number, fn))
    lines.append("};")
    with open(a.out, "w") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
