import mujoco, sys
from PIL import Image
m=mujoco.MjModel.from_xml_path(sys.argv[1]); d=mujoco.MjData(m)
m.vis.global_.offwidth=1400; m.vis.global_.offheight=1000
mujoco.mj_forward(m,d)
print('mass',round(float(m.body_subtreemass[1]),3))
r=mujoco.Renderer(m,height=1000,width=1400)
cam=mujoco.MjvCamera(); cam.lookat[:]=d.subtree_com[1]; cam.distance=0.5; cam.elevation=-12
for az,name in [(135,'a'),(160,'b'),(90,'c')]:
    cam.azimuth=az; r.update_scene(d,cam); Image.fromarray(r.render()).save(f"{sys.argv[2]}_{name}.png")
