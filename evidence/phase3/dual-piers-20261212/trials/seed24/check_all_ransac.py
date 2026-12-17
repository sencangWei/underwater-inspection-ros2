"""Inspect the randomSeed argument at all linked frontend 2D–2D callsites."""
import json
from pathlib import Path
import re
import subprocess
import sys

from build_seed import sha
from pair_seed import callsite


def inspect(binary, fixed):
    symbols = subprocess.check_output(['nm',binary],text=True).splitlines()
    checks = {}
    for part in ('runRansac2d2dE','FrameRotationOnlySacProblemC1','FrameRelativePoseSacProblemC1'):
        symbol, = [s.split()[-1] for s in symbols if part in s and s.split()[-2] in ('W','T')]
        lines = subprocess.check_output(['objdump','-d','--disassemble='+symbol,binary],text=True).splitlines()
        call, = [i for i,s in enumerate(lines) if re.search(r'call.*SampleConsensusProblem.*C[12]Eb>',s)]
        arg = next(s for s in reversed(lines[:call]) if s.endswith(',%esi'))
        if not re.search(r'xor\s+%esi,%esi' if fixed else r'mov\s+\$0x1,%esi', arg):
            raise ValueError('unexpected seed choice at '+part)
        checks[part] = [arg,lines[call]]
    checks['gp3p'] = callsite(binary,True)
    return checks


def check(folder):
    result = json.loads((folder/'build_provenance.json').read_text())
    for key in ('parent','candidate'):
        binary = Path(result[key])
        if sha(binary) != result[key+'_sha256']:
            raise ValueError(key+' drift')
        result[key+'_checks'] = inspect(binary,key=='candidate')
    return result


if __name__ == '__main__':
    print(json.dumps(check(Path(sys.argv[1])),indent=2))
