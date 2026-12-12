"""Recover the two body integrators in GCC's b3ExecuteBlock jump table in the measured ELF."""
import os
import re
import struct
import subprocess
from collections import defaultdict


def command(*args):
    return subprocess.check_output(args,env={**os.environ,"LC_ALL":"C"},text=True)


def dispatcher(exe):
    name = "b3ExecuteBlock.isra.0"
    rows = [r.split() for r in command("nm","-nS","--defined-only",str(exe)).splitlines() if r.endswith(" "+name)]
    if len(rows)!=1 or len(rows[0])!=4:
        raise ValueError("expected one bounded native solver dispatch symbol")
    lo,n = (int(x,16) for x in rows[0][:2])
    asm = command("objdump","-d","-M","intel","--no-show-raw-insn",f"--start-address={lo}",f"--stop-address={lo+n}",str(exe))
    ins = {int(m[1],16):m[2] for line in asm.splitlines() if (m:=re.match(r"^\s*([0-9a-f]+):\s+(.+?)\s*$",line))}
    return ins,(lo,lo+n)


def jump_tables(image,ins):
    head = struct.unpack_from("<16sHHIQQQIHHHHHH",image)
    if head[0][:6]!=b"\x7fELF\x02\x01" or head[2]!=62:
        raise ValueError("requires little-endian ELF64 for x86-64")
    targets=[]
    for match in re.finditer(r"lea\s+\w+,\[rip[^#\n]+#\s*([0-9a-f]+)","\n".join(ins.values())):
        table = int(match[1],16)
        for i in range(head[10]):
            segment=struct.unpack_from("<IIQQQQQQ",image,head[5]+i*head[9])
            _,_,offset,vaddr,_,file_size,_,_ = segment
            if segment[0]!=1 or not vaddr<=table<table+44<=vaddr+file_size: continue
            roots = [table+rel for rel in struct.unpack_from("<11i",image,offset+table-vaddr)]
            if all(addr in ins for addr in roots) and len(set(roots))>=3: targets.append((table,roots))
    if len(targets)!=1:
        raise ValueError("solver dispatch jump table could not be identified uniquely")
    return targets[0]


def reachable(ins,roots):
    ordered = sorted(ins)
    following=dict(zip(ordered,ordered[1:]))
    stages = defaultdict(set)
    for stage,root in enumerate(roots):
        pending=[root]
        while pending:
            addr=pending.pop()
            if addr not in ins or stage in stages[addr]: continue
            stages[addr].add(stage)
            op,*arg=ins[addr].split(None,1)
            if op.startswith("ret") or op in ("ud2","notrack"): continue
            if op.startswith("j"):
                dest = re.match(r"([a-f0-9]+)\b",arg[0]) if arg else None
                if dest: pending.append(int(dest[1],16))
                if op=="jmp": continue
            if addr in following: pending.append(following[addr])
    return {addr:next(iter(v)) for addr,v in stages.items() if len(v)==1}


def mark(exe,stack):
    # solver.h:68 and solver.c:987. Same switch reachability test as the committee's tall12 audit.
    stages = ("prep_joints","prep_wide","prep","velocity","warm","push","position","relax","bounce","store_wide","store")
    ins,bounds=dispatcher(exe)
    table,roots=jump_tables(exe.read_bytes(),ins)
    owner = reachable(ins,roots)
    assigned=defaultdict(int)
    for pc,chain in stack.items():
        if pc not in owner or not any(name=="b3ExecuteBlock.isra.0" for _,_,name in chain): continue
        label=stages[owner[pc]]
        chain.insert(0,("solver.c",0,"native_stage."+label))
        assigned[label]+=1
    return dict(function=[hex(x) for x in bounds],jump_table=hex(table),targets={k:hex(x) for k,x in zip(stages,roots)},
                unique_sampled_addresses=dict(assigned))
