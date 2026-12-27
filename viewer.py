from pathlib import Path
import mujoco, mujoco.viewer
from numpy import*

m = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("revo3_ball_scene.xml")))
d = mujoco.MjData(m)

mujoco.set_mjcb_control(
    lambda m, d: setattr(d, "ctrl", .5+[3,sin(t:=8*d.time),cos(t)]@([*b"8go.7,;GG[LI)|W^U{+ip"]**c_[15:18])*3e-20)
)
mujoco.viewer.launch(m, d)
