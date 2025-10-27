# import mujoco

# # 诊断关节坐标系
# test_xml = """
# <mujoco>
# <worldbody>
#     <body>
#         <joint name="j1" type="hinge" axis="0 1 0"/>
#         <geom type="box" size="0.1 0.1 0.1"/>
#     </body>
#     <body pos="0.3 0 0">  <!-- 增加间距避免碰撞 -->
#         <joint name="j2" type="hinge" axis="0 1 0"/>  
#         <geom type="box" size="0.1 0.1 0.1"/>
#     </body>
# </worldbody>

# <equality>
#     <joint joint1="j2" joint2="j1" polycoef="0 2.0 0 0"/>
# </equality>
# <actuator>
#     <position name="act_j1" joint="j1" kp="50" kv="5"/>
# </actuator>
# </mujoco>
# """

# model = mujoco.MjModel.from_xml_string(test_xml)
# data = mujoco.MjData(model)

# print("=== 关节坐标系诊断 ===")
# print("j1轴方向:", model.jnt_axis[0])  # 应该是[0, 1, 0]
# print("j2轴方向:", model.jnt_axis[1])  # 应该是[0, 1, 0]

# data.ctrl[0] = 0.5  # 控制j1

# for i in range(100):
#     mujoco.mj_step(model, data)
#     if i % 20 == 0:
#         j1_pos = data.joint('j1').qpos[0]
#         j2_pos = data.joint('j2').qpos[0]
#         ratio = j2_pos/j1_pos if abs(j1_pos) > 0.001 else 0
#         print(f"步数 {i}: j1={j1_pos:.3f}, j2={j2_pos:.3f}, 比例={ratio:.3f}")


import mujoco

# 加载你的手模型
model = mujoco.MjModel.from_xml_path('./left/linkerhand_O6_left_urdf_fixed.xml')
data = mujoco.MjData(model)

print("=== 手模型约束诊断 ===")
print(f"约束数量: {model.neq}")

# 检查每个约束
for i in range(model.neq):
    j1_id = model.eq_obj1id[i]
    j2_id = model.eq_obj2id[i]
    j1_name = model.joint(j1_id).name
    j2_name = model.joint(j2_id).name
    polycoef = model.eq_data[i*5 : i*5+4]  # 多项式系数
    print(f"约束 {i}: {j1_name} -> {j2_name}, 系数: {polycoef}")

# 测试拇指约束
print("\n=== 测试无名指约束 ===")
# 控制thumb_cmc_pitch
thumb_cmc_act_id = model.actuator("act_pinky_mcp_pitch").id
data.ctrl[thumb_cmc_act_id] = 0.3  # 较小的控制信号

for i in range(100):
    mujoco.mj_step(model, data)
    if i % 20 == 0:
        thumb_cmc = data.joint("pinky_mcp_pitch").qpos[0]
        thumb_ip = data.joint("pinky_dip").qpos[0]
        ratio = thumb_ip/thumb_cmc if abs(thumb_cmc) > 0.001 else 0
        print(f"步数 {i}: CMC={thumb_cmc:.3f}, IP={thumb_ip:.3f}, 比例={ratio:.3f}")