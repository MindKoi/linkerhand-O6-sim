import mujoco
import mujoco.viewer
import time
import numpy as np

def main():
    # --- 加载模型 ---
    # XML_PATH = './left/linkerhand_O6_left_urdf_fixed.xml'
    
    # model = mujoco.MjModel.from_xml_path(XML_PATH)
    # model.dof_damping[:] = 0.8  # 所有关节都设置为 0.8 阻尼
    # data = mujoco.MjData(model)

    # print("=" * 20)
    # print(mujoco.mj_versionString())  # 查看MuJoCo版本
    # print("=" * 20)
    
    # data.qpos[:] = 0
    # data.qvel[:] = 0
    # # model.opt.disableflags = 1  # 禁用某些标志（例如重力）
    # mujoco.mj_forward(model, data)

    # # 获取关节信息
    # joint_count = model.nu
    # joint_names = []
    # for i in range(model.njnt):
    #     joint_name = model.joint(i).name  # 获取第i个关节的名称
    #     joint_names.append(joint_name)
    #     print(f"Joint {i}: {joint_name}")
    
    # ctrl_values = np.zeros(joint_count)
    # ctrl_values_max = np.max(model.actuator_ctrlrange, axis=1)

    # # 获取 actuator 控制范围（注意：actuator 不是 joint 本体）
    # ctrl_ranges = model.actuator_ctrlrange.copy()
    # print(f"\n执行器控制范围:")
    # for i in range(model.nu):
    #     act_name = model.actuator(i).name
    #     print(f"  {act_name}: [{ctrl_ranges[i, 0]:.2f}, {ctrl_ranges[i, 1]:.2f}]")
    
    # # --- MuJoCo 模拟循环 ---
    # with mujoco.viewer.launch_passive(model, data) as viewer:
    #     print("\nMuJoCo viewer running...")
    #     print("提示: 所有控制信号为0，手部应保持零位")
        
    #     step_count = 0
    #     while viewer.is_running():
    #         # data.ctrl[:] = ctrl_values
    #         data.ctrl[:] = ctrl_values_max
    #         mujoco.mj_step(model, data)
    #         viewer.sync()
    #         time.sleep(0.001)
            
    #         # 每1000步打印一次状态
    #         step_count += 1
    #         if step_count % 1000 == 0:
    #             print(f"步数 {step_count}: 食指MCP={data.joint('index_mcp_pitch').qpos[0]:.4f}, DIP={data.joint('index_dip').qpos[0]:.4f}")



    model = mujoco.MjModel.from_xml_path('./left/linkerhand_O6_left_urdf_fixed.xml')
    data = mujoco.MjData(model)
    # data.ctrl[:6] = [1.5, 0.52, 1.57, 1.57, 1.57, 1.57]
    # data.ctrl[:6] = [0, 0, 0, 0, 0, 0]
    # ok动作
    data.ctrl[:6] = [1.02, 0.33, 0.84, 0, 0, 0]
 
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.001) # 让动画速度变慢，不然更新太快看不清机械臂的运动过程
 
if __name__ == "__main__":
    main()

if __name__ == "__main__":
    main()

