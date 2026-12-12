# Project website

ROB-GY 6003 final project website, live at https://lanetang.github.io/mickeyduck-share/ (GitHub Pages redeploys on every push to `project-website/` on main). Open `index.html` in a browser. No build step.

- `img/`: every picture and the video the page uses.
- `renders/`: CAD renders of our sim model and the exploded view, plus the scripts that made them.

## Sim model render

`model/mickeyduck/robot_walk.xml` uses collision hulls as visuals, so it looks blobby.
For the website we swap in the full CAD meshes from `output/urdf-export/mickeyduck_description/meshes/visual/` (Mac only):

1. `make_render_mjcf.py out.xml`: writes a render-only copy of the model. The real model is not changed.
2. `render.py scene.xml prefix`: draws three views (MuJoCo, needs a display on macOS).

Paths in both scripts are for the Mac checkout. Large STLs need converting to OBJ first (MuJoCo's STL limit is 200k faces).
