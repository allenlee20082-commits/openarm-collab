"""Offline checks only. Do not execute any of the documented field commands."""
import re,ast,subprocess
from pathlib import Path
import os
os.chdir(Path(__file__).resolve().parent)
for p in [*Path('.').glob('*.sh'),Path('field_env.bash')]:
    subprocess.run(['bash','-n',p],check=True)
for p in Path('.').glob('*.py'):
    ast.parse(p.read_text())
r=Path('OPENARM_REAL_DIAGNOSTICS.md').read_text()
assert '§' not in r
links=re.findall(r'\]\(([^)]+)\)',r)
for x in links:
    if x.startswith('https://'):continue
    if x.startswith('#'):
        assert f'id="{x[1:]}"' in r,x
    else:
        f=Path(x.split('#')[0])
        assert f.is_file(),x
        if '#L' in x:assert int(x.split('#L')[1])<=len(f.read_text().splitlines())
blocks=re.findall(r'```bash\n(.*?)\n```',r,flags=re.S)
assert len(blocks)*2==r.count('```')
for b in blocks:subprocess.run(['bash','-n'],input=b,text=True,check=True)
n=0
for line in r.splitlines():
    if line.startswith('|'):
        if n:assert line.count('|')==n,line
        n=line.count('|')
    else:n=0
print('Local paths/anchors verified in',len(links),'links. Validated shell syntax for',len(blocks),'blocks without running them.')
print('Python AST, shell scripts and table structure OK')
subprocess.run(['sha256sum','-c','--quiet','evidence/inputs.sha256'],check=True)
print('Historical input hashes passed')
