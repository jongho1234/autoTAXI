"""Recorded isolated-planner results, stored compressed but hash-checked as original files."""
import gzip
from pathlib import Path
import shutil

SOURCE = Path(__file__).resolve().parents[1] / 'fixtures/pull_over_evidence'


def unpack(destination):
    """Copy the evidence tree and restore every .gz file byte for byte."""
    target = Path(destination) / 'evidence'
    shutil.copytree(SOURCE, target)
    for packed in target.rglob('*.gz'):
        packed.with_suffix('').write_bytes(gzip.decompress(packed.read_bytes()))
        packed.unlink()
    return target
