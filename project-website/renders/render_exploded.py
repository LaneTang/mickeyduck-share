import mujoco, sys
from PIL import Image
m=mujoco.MjModel.from_xml_path(sys.argv[1]); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
r=mujoco.Renderer(m,height=1200,width=1400)
cam=mujoco.MjvCamera(); cam.lookat[:]=d.subtree_com[1]; cam.lookat[2]+=0.02; cam.distance=0.72; cam.elevation=-10
for az,n in [(140,'a'),(115,'b')]:
    cam.azimuth=az; r.update_scene(d,cam); Image.fromarray(r.render()).save(f'{sys.argv[2]}_{n}.png')
