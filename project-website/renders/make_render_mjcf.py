import re, xml.etree.ElementTree as ET, sys, pathlib
root=pathlib.Path('/Users/tlane/Developer/Personal/Projects/MickeyDuck')
desc=root/'output/urdf-export/mickeyduck_description'
u=ET.parse(desc/'urdf/mickeyduck.urdf').getroot()
part2link={}
for l in u.findall('link'):
    for c in l.findall('collision'):
        part2link[pathlib.Path(c.find('geometry/mesh').get('filename')).stem]=l.get('name')
src=(root/'hw-backend/model/mickeyduck/robot_walk.xml').read_text()
lines=src.split('\n'); out=[]; done=set(); used=set()
for ln in lines:
    m=re.search(r'<geom class="visual" mesh="(part_\d+)"/>',ln)
    if m:
        link=part2link[m.group(1)]
        key=(link)
        if key in done: continue
        done.add(key); used.add(link)
        out.append(ln.replace(f'mesh="{m.group(1)}"',f'mesh="viz_{link}"'))
        continue
    if 'type="box" class="visual"' in ln: continue   # estimated payload boxes
    if '<mesh name="part_' in ln:
        out.append(ln)
        if ln.strip().startswith('<mesh name="part_000"'):
            for l in sorted(part2link.values()):
                pass
        continue
    out.append(ln)
txt='\n'.join(out)
extra='\n'.join(f'    <mesh name="viz_{l}" file="/private/tmp/claude-501/s/343521696626/scratchpad/viz/obj/{l}.obj"/>' for l in sorted(set(part2link.values())))
txt=txt.replace('<asset>','<asset>\n'+extra,1)
txt=txt.replace('meshdir="assets"',f'meshdir="{root}/hw-backend/model/mickeyduck/assets"')
pathlib.Path(sys.argv[1]).write_text(txt)
print('links used',len(used))
