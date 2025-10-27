import mujoco
import mujoco.viewer
import time
import numpy as np

def main():
    """简单的手部控制测试"""
    
    # 加载模型
    XML_PATH = './left/linkerhand_O6_left_urdf_fixed.xml'
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)
    
    # 初始化
    data.qpos[:] = 0
    data.qvel[:] = 0
    data.ctrl[:] = 0
    mujoco.mj_forward(model, data)
    
    print("=" * 50)
    print(f"MuJoCo 版本: {mujoco.mj_versionString()}")
    print(f"关节数量: {model.njnt}")
    print(f"执行器数量: {model.nu}")
    print("=" * 50)
    
    # 打印执行器信息
    print("\n执行器列表:")
    for i in range(model.nu):
        act_name = model.actuator(i).name
        ctrl_range = model.actuator_ctrlrange[i]
        print(f"  [{i}] {act_name}: 范围=[{ctrl_range[0]:.2f}, {ctrl_range[1]:.2f}]")
    
    # 设置控制值（可以修改这里来测试不同的控制）
    ctrl_values = np.zeros(model.nu)
    
    # 示例：让所有手指张开到中间位置
    # ctrl_values[:] = 0.5
    
    # 示例：控制特定手指
    # ctrl_values[2] = 0.8  # 食指
    
    print(f"\n控制信号: {ctrl_values}")
    print("\n启动viewer，按 Ctrl+C 退出...")
    
    # 运行仿真
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            data.ctrl[:] = ctrl_values
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.001)

if __name__ == "__main__":
    main()


