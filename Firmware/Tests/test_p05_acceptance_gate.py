#!/usr/bin/env python3
"""Acceptance checks: reject incomplete evidence and unrelated source revisions."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile
from run_p05_acceptance import source_revision
helper=Path(__file__).with_name('check_p05_integrated_evidence.py')
with tempfile.TemporaryDirectory(prefix='p05-acceptance-gate-') as td:
    d=Path(td)
    for mode in ('nominal_host_only','supervisor_only','qspi_only','fake_flags'):
        summary={'runner_status':'PASS','physical_hardware_tested':False,
                 'full_p05_acceptance': mode=='fake_flags',
                 'qspi_end_to_end':'PASS' if mode in ('qspi_only','fake_flags') else 'NOT RUN',
                 'p04_production_supervisor_in_chain': 'PASS' if mode in ('supervisor_only','fake_flags') else 'NOT RUN',
                 'integration':{'result':'PASS','qspi_proven': mode in ('qspi_only','fake_flags'),
                                'supervisor_production_invoked':mode in ('supervisor_only','fake_flags')}}
        (d/'summary.json').write_text(json.dumps(summary))
        proc=subprocess.run([sys.executable,str(helper),str(d)],capture_output=True,text=True)
        if proc.returncode==0 or 'P05_FINAL_FAIL' not in (proc.stderr+proc.stdout):
            raise SystemExit('Acceptance false positive: '+mode)
print('PASS: incomplete host/production/QSPI permutations all rejected')

# Exercise the real Git ancestry gate without building firmware or changing
# the caller's checkout. Commit identities are confined to the temporary repo.
with tempfile.TemporaryDirectory(prefix='p05-revision-gate-') as td:
    root = Path(td)

    def git(*args):
        return subprocess.check_output(['git', '-c', 'user.name=P05 test',
                                        '-c', 'user.email=p05-test@example.invalid',
                                        *args], cwd=root, text=True,
                                       stderr=subprocess.STDOUT).strip()

    git('init', '-q', '-b', 'original')
    git('commit', '-q', '--allow-empty', '-m', 'baseline')
    baseline = git('rev-parse', 'HEAD')
    git('checkout', '-q', '-b', 'future/hardware-integration')
    git('commit', '-q', '--allow-empty', '-m', 'descendant')
    descendant = git('rev-parse', 'HEAD')
    if source_revision(root, baseline) != ('future/hardware-integration', descendant):
        raise SystemExit('P05 revision gate rejected a valid new branch')
    git('checkout', '-q', '--detach', descendant)
    if source_revision(root, baseline) != ('(detached HEAD)', descendant):
        raise SystemExit('P05 revision gate rejected a valid detached checkout')
    unrelated = git('commit-tree', git('rev-parse', 'HEAD^{tree}'), '-m', 'unrelated')
    git('checkout', '-q', '--detach', unrelated)
    try:
        source_revision(root, baseline)
    except SystemExit as error:
        if 'NO TEST RUN' not in str(error):
            raise
    else:
        raise SystemExit('P05 revision gate accepted unrelated history')
print('PASS: descendants admitted independent of branch name; unrelated history rejected')
