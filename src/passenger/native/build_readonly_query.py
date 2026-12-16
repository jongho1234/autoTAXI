#!/usr/bin/env python3
"""Explicit offline build only. No downloads/session startup hooks."""
import argparse,hashlib,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',required=True);p.add_argument('--output',required=True);a=p.parse_args()
here=Path(__file__).resolve().parent;lock=json.loads((here/'DEPENDENCIES.json').read_text());source=Path(a.source).resolve();output=Path(a.output).resolve()
commit=subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True).strip()
if commit!=lock['commit']:raise RuntimeError('DETOUR_SOURCE_VERSION_MISMATCH')
for name,expected in lock['files'].items():
 if hashlib.sha256((source/name).read_bytes()).hexdigest()!=expected:raise RuntimeError('DETOUR_SOURCE_CHANGED '+name)
output.parent.mkdir(parents=True,exist_ok=True)
args=['g++','-std=c++17','-O2','-I'+str(source/'Detour/Include'),str(here/'detour_query.cpp'),*[str(p)for p in sorted((source/'Detour/Source').glob('*.cpp'))],'-o',str(output)]
subprocess.run(args,check=True)
manifest=dict(binary=str(output),binary_sha256=hashlib.sha256(output.read_bytes()).hexdigest(),query_source_sha256=hashlib.sha256((here/'detour_query.cpp').read_bytes()).hexdigest(),detour_commit=commit,detour_repository=lock['repository'],build_command=args)
output.with_suffix('.build.json').write_text(json.dumps(manifest,indent=2));print(json.dumps(manifest))
