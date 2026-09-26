#!/usr/bin/env python3
"""Authorized follow-up: three20uL then three50uL runs, all at5s mixing."""
import sys
from pathlib import Path
from mix10 import main

def sequence():
    if sys.argv[1:] != ['--start']: raise SystemExit('Explicit --start required')
    base=Path(__file__).resolve().parent
    for name in ('dose20_01','dose50_01'):
        if (base/name).exists(): raise SystemExit('Output already exists; do not repeat physical runs: '+name)
    for dose,previous in ((20,'reference5_01'),(50,'dose20_01')):
        sys.argv=['mix10.py','--start','--mix-ms','5000','--drop-ul',str(dose),
                  '--after',str(base/previous/'summary.json'),'--output',str(base/('dose%d_01'%dose))]
        result=main()
        if result != 0: return result
    return 0
if __name__=='__main__': raise SystemExit(sequence())
