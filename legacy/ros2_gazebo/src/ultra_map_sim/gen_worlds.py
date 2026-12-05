import os

base_dir = "/media/v/Data/ros2_ws/src/ultra_map_sim/worlds/"

def make_sdf(name, models):
    header = f'''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="{name}_world">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <scene>
      <shadows>false</shadows>
      <grid>false</grid>
      <origin_visual>false</origin_visual>
    </scene>
    <gui fullscreen="false">
      <camera name="top_view">
        <pose>0 0 10 0 1.57 0</pose>
      </camera>
    </gui>
'''
    footer = '''
  </world>
</sdf>
'''
    model_strs = []
    for i, m in enumerate(models):
        m_name = m.get('name', f'box_{i}')
        pose = m['pose']
        size = m['size']
        model_strs.append(f'''    <model name="{m_name}"><static>true</static><pose>{pose[0]} {pose[1]} {pose[2]} {pose[3]} {pose[4]} {pose[5]}</pose>
      <link name="l"><collision name="c"><geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry></collision>
      <visual name="v"><geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry></visual></link></model>''')
    
    with open(os.path.join(base_dir, f"{name}.world"), "w") as f:
        f.write(header + "\n".join(model_strs) + footer)

# Outer walls 4x4
def get_outer_4x4():
    return [
        {'name':'wall_top', 'pose': [0, 2.1, 0.5, 0, 0, 0], 'size': [4.4, 0.2, 1]},
        {'name':'wall_bot', 'pose': [0, -2.1, 0.5, 0, 0, 0], 'size': [4.4, 0.2, 1]},
        {'name':'wall_left', 'pose': [-2.1, 0, 0.5, 0, 0, 0], 'size': [0.2, 4.4, 1]},
        {'name':'wall_right', 'pose': [2.1, 0, 0.5, 0, 0, 0], 'size': [0.2, 4.4, 1]},
    ]
    
# SQUARE
make_sdf("square", get_outer_4x4())

# U_SHAPE
u = get_outer_4x4()
u.append({'name':'inner_block', 'pose': [0, 0.5, 0.5, 0, 0, 0], 'size': [2.0, 3.0, 1]})
make_sdf("u_shape", u)

# MAZE (5x5)
maze = [
    {'name':'wall_top', 'pose': [0, 2.6, 0.5, 0, 0, 0], 'size': [5.4, 0.2, 1]},
    {'name':'wall_bot', 'pose': [0, -2.6, 0.5, 0, 0, 0], 'size': [5.4, 0.2, 1]},
    {'name':'wall_left', 'pose': [-2.6, 0, 0.5, 0, 0, 0], 'size': [0.2, 5.4, 1]},
    {'name':'wall_right', 'pose': [2.6, 0, 0.5, 0, 0, 0], 'size': [0.2, 5.4, 1]},
    {'name':'obs_1', 'pose': [-0.75, 1, 0.5, 0, 0, 0], 'size': [0.2, 3, 1]},
    {'name':'obs_2', 'pose': [1, -0.5, 0.5, 0, 0, 0], 'size': [3.4, 0.2, 1]},
]
make_sdf("maze", maze)

# S_SHAPE
s = get_outer_4x4()
s.append({'name':'obs_1', 'pose': [0.6, 0.7, 0.5, 0, 0, 0], 'size': [3.0, 0.2, 1]})
s.append({'name':'obs_2', 'pose': [-0.6, -0.7, 0.5, 0, 0, 0], 'size': [3.0, 0.2, 1]})
make_sdf("s_shape", s)

# V_SHAPE
v = get_outer_4x4()
v.append({'name':'obs_1', 'pose': [-1.0, 0.5, 0.5, 0, 0, -0.5], 'size': [1.0, 3.0, 1]})
v.append({'name':'obs_2', 'pose': [1.0, 0.5, 0.5, 0, 0, 0.5], 'size': [1.0, 3.0, 1]})
make_sdf("v_shape", v)

# H_SHAPE
h = get_outer_4x4()
h.append({'name':'obs_1', 'pose': [0, 1.25, 0.5, 0, 0, 0], 'size': [1.6, 1.5, 1]})
h.append({'name':'obs_2', 'pose': [0, -1.25, 0.5, 0, 0, 0], 'size': [1.6, 1.5, 1]})
make_sdf("h_shape", h)

# T_SHAPE
t = get_outer_4x4()
t.append({'name':'obs_1', 'pose': [-1.3, -1.0, 0.5, 0, 0, 0], 'size': [1.6, 2.2, 1]})
t.append({'name':'obs_2', 'pose': [1.3, -1.0, 0.5, 0, 0, 0], 'size': [1.6, 2.2, 1]})
make_sdf("t_shape", t)

# O_SHAPE
o = get_outer_4x4()
o.append({'name':'obs_1', 'pose': [0, 0, 0.5, 0, 0, 0], 'size': [2.0, 2.0, 1]})
make_sdf("o_shape", o)

# X_SHAPE
x = get_outer_4x4()
x.append({'name':'obs_1', 'pose': [-1.3, 1.3, 0.5, 0, 0, 0], 'size': [1.6, 1.6, 1]})
x.append({'name':'obs_2', 'pose': [1.3, 1.3, 0.5, 0, 0, 0], 'size': [1.6, 1.6, 1]})
x.append({'name':'obs_3', 'pose': [-1.3, -1.3, 0.5, 0, 0, 0], 'size': [1.6, 1.6, 1]})
x.append({'name':'obs_4', 'pose': [1.3, -1.3, 0.5, 0, 0, 0], 'size': [1.6, 1.6, 1]})
make_sdf("x_shape", x)

# TRIANGLE (No bounding box, just 3 angled walls)
triangle = [
    {'name':'wall_bot', 'pose': [0, -2, 0.5, 0, 0, 0], 'size': [4.4, 0.2, 1]},
    {'name':'wall_left', 'pose': [-1, 0, 0.5, 0, 0, -0.4636], 'size': [0.2, 4.47, 1]},
    {'name':'wall_right', 'pose': [1, 0, 0.5, 0, 0, 0.4636], 'size': [0.2, 4.47, 1]},
]
make_sdf("triangle", triangle)

print("Created all SDFs.")

