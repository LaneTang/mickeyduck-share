import re, sys
src=open(sys.argv[1]).read(); k=float(sys.argv[3])
grp={'leg':'0.96 0.72 0.0 1','trunk':'0.85 0.87 0.9 1','head':'0.93 0.33 0.27 1','neck':'0.2 0.62 0.66 1'}
def g(name):
    n=name.lower()
    if any(s in n for s in ['hip','leg','ankle','yaw2roll']): return 'leg'
    if n in ('trunk_base',): return 'trunk'
    if any(s in n for s in ['cable_guide','neck']): return 'neck'
    return 'head'
out=[];stack=[]
for ln in src.split('\n'):
    m=re.search(r'<body name="([^"]+)" pos="([^"]+)"',ln)
    if m:
        name,pos=m.groups(); stack.append(name)
        if name!='trunk_base':
            p=[float(x)*k for x in pos.split()]
            ln=ln.replace(f'pos="{pos}"','pos="%g %g %g"'%tuple(p))
    elif '</body>' in ln and stack: stack.pop() if False else None
    if 'class="visual" mesh="viz_' in ln:
        cur=[b for b in re.findall(r'',ln)]
        ln=ln.replace('/>',f' rgba="{grp[g(CUR[-1])]}"/>') if False else ln
    out.append(ln)
# second pass: assign colors by enclosing body using a simple stack
res=[];st=[]
for ln in out:
    m=re.search(r'<body name="([^"]+)"',ln)
    if m: st.append(m.group(1))
    if 'class="visual" mesh="viz_' in ln and st:
        ln=ln.replace('/>',f' rgba="{grp[g(st[-1])]}"/>')
    if '</body>' in ln and st: st.pop()
    res.append(ln)
open(sys.argv[2],'w').write('\n'.join(res))
