"""Generates a self-contained UR5 URDF (standard UR5 kinematic parameters,
primitive visual/collision geometry) plus a suction-tool link.
No external mesh downloads required."""
import os

def _link(name, r, l, xyz="0 0 0", rpy="0 0 0", mass=2.0, color="0.25 0.32 0.9 1"):
    return f"""
  <link name="{name}">
    <inertial><origin xyz="{xyz}"/><mass value="{mass}"/>
      <inertia ixx="0.02" iyy="0.02" izz="0.02" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="{xyz}" rpy="{rpy}"/>
      <geometry><cylinder radius="{r}" length="{l}"/></geometry>
      <material name="m_{name}"><color rgba="{color}"/></material></visual>
    <collision><origin xyz="{xyz}" rpy="{rpy}"/>
      <geometry><cylinder radius="{r*0.9}" length="{l*0.95}"/></geometry></collision>
  </link>"""

def _joint(name, parent, child, xyz, rpy="0 0 0", axis="0 0 1",
           lo=-6.28, hi=6.28, vmax=3.15, effort=150.0, jtype="revolute"):
    lim = f'<limit lower="{lo}" upper="{hi}" velocity="{vmax}" effort="{effort}"/>' \
          if jtype == "revolute" else ""
    ax = f'<axis xyz="{axis}"/>' if jtype == "revolute" else ""
    return f"""
  <joint name="{name}" type="{jtype}">
    <parent link="{parent}"/><child link="{child}"/>
    <origin xyz="{xyz}" rpy="{rpy}"/>{ax}{lim}
  </joint>"""

def write_ur5_urdf(path):
    white = "0.85 0.85 0.88 1"
    u = ['<?xml version="1.0"?>\n<robot name="ur5">']
    u.append(_link("base_link", 0.075, 0.05, xyz="0 0 0.025", mass=4.0, color=white))
    u.append(_link("shoulder_link", 0.06, 0.14, xyz="0 0 0", mass=3.7))
    u.append(_joint("shoulder_pan_joint", "base_link", "shoulder_link",
                    "0 0 0.089159", axis="0 0 1"))
    # upper arm: child joint (elbow) at (0,-0.1197,0.425) in this frame
    u.append(_link("upper_arm_link", 0.055, 0.42, xyz="0 -0.06 0.2125", mass=8.4, color=white))
    u.append(_joint("shoulder_lift_joint", "shoulder_link", "upper_arm_link",
                    "0 0.13585 0", rpy="0 1.570796 0", axis="0 1 0"))
    u.append(_link("forearm_link", 0.045, 0.39, xyz="0 0 0.196", mass=2.3))
    u.append(_joint("elbow_joint", "upper_arm_link", "forearm_link",
                    "0 -0.1197 0.425", axis="0 1 0", lo=-3.1, hi=3.1))
    u.append(_link("wrist_1_link", 0.04, 0.09, xyz="0 0.045 0", rpy="1.570796 0 0",
                   mass=1.2, color=white))
    u.append(_joint("wrist_1_joint", "forearm_link", "wrist_1_link",
                    "0 0 0.39225", rpy="0 1.570796 0", axis="0 1 0"))
    u.append(_link("wrist_2_link", 0.04, 0.09, xyz="0 0 0.045", mass=1.2))
    u.append(_joint("wrist_2_joint", "wrist_1_link", "wrist_2_link",
                    "0 0.093 0", axis="0 0 1"))
    u.append(_link("wrist_3_link", 0.038, 0.08, xyz="0 0.03 0", rpy="1.570796 0 0",
                   mass=0.6, color=white))
    u.append(_joint("wrist_3_joint", "wrist_2_link", "wrist_3_link",
                    "0 0 0.09465", axis="0 1 0"))
    # tool flange frame: z out of flange
    u.append("""
  <link name="tool0">
    <inertial><mass value="0.1"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4"
      ixy="0" ixz="0" iyz="0"/></inertial>
  </link>""")
    u.append(_joint("tool0_fixed", "wrist_3_link", "tool0",
                    "0 0.0823 0", rpy="-1.570796 0 0", jtype="fixed"))
    # suction stick along tool z
    u.append(_link("suction_link", 0.012, 0.06, xyz="0 0 0.03",
                   mass=0.1, color="0.15 0.15 0.15 1"))
    u.append(_joint("suction_fixed", "tool0", "suction_link", "0 0 0", jtype="fixed"))
    u.append("</robot>")
    with open(path, "w") as f:
        f.write("".join(u))
    return path

if __name__ == "__main__":
    p = write_ur5_urdf(os.path.join(os.path.dirname(__file__), "ur5_generated.urdf"))
    print("wrote", p)
