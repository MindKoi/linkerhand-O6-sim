import mujoco
import mujoco.viewer
import time
import numpy as np

def interpolate_positions(start_pos, end_pos, steps):
    """
    生成从起始位置到结束位置的平滑插值序列
    
    参数:
        start_pos: 起始位置数组 (6个控制值)
        end_pos: 结束位置数组 (6个控制值)
        steps: 插值步数
    
    返回:
        interpolated: 插值后的位置序列 (steps x 6)
    """
    interpolated = []
    for i in range(steps):
        t = i / (steps - 1)  # 归一化时间 [0, 1]
        # 使用余弦插值使动作更平滑
        smooth_t = (1 - np.cos(t * np.pi)) / 2
        pos = start_pos + (end_pos - start_pos) * smooth_t
        interpolated.append(pos)
    return interpolated

def create_action_sequence():
    """
    创建完整的动作序列
    
    返回:
        actions: 动作序列列表，每个元素包含 (动作名称, 位置数组, 持续步数)
    """
    # 定义各个执行器的最大值
    # ctrl[0]=拇指yaw, ctrl[1]=拇指pitch, ctrl[2]=食指, ctrl[3]=中指, ctrl[4]=无名指, ctrl[5]=小指
    max_values = np.array([1.5, 0.52, 1.57, 1.57, 1.57, 1.57])
    zero_pos = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    
    # 单个手指弯曲的位置（其他手指保持零位）
    thumb_bent = np.array([0, 0.52, 0.0, 0.0, 0.0, 0.0])
    index_bent = np.array([0.0, 0.0, 1.57, 0.0, 0.0, 0.0])
    middle_bent = np.array([0.0, 0.0, 0.0, 1.57, 0.0, 0.0])
    ring_bent = np.array([0.0, 0.0, 0.0, 0.0, 1.57, 0.0])
    pinky_bent = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.57])
    
    # OK动作 (拇指和食指弯曲)
    ok_pos = np.array([1.02, 0.33, 0.84, 0.0, 0.0, 0.0])
    
    action_sequence = []
    interpolation_steps = 100  # 每个动作的插值步数
    hold_steps = 50  # 每个动作保持的步数
    
    # 1. 拇指动作序列
    print("准备拇指动作...")
    # 零位 -> 弯曲
    action_sequence.append(("拇指弯曲", interpolate_positions(zero_pos, thumb_bent, interpolation_steps), "interpolate"))
    # 保持弯曲状态
    action_sequence.append(("拇指保持", thumb_bent, hold_steps))
    # 弯曲 -> 零位
    action_sequence.append(("拇指归零", interpolate_positions(thumb_bent, zero_pos, interpolation_steps), "interpolate"))
    # 保持零位
    action_sequence.append(("拇指零位保持", zero_pos, hold_steps))
    
    # 2. 食指动作序列
    print("准备食指动作...")
    action_sequence.append(("食指弯曲", interpolate_positions(zero_pos, index_bent, interpolation_steps), "interpolate"))
    action_sequence.append(("食指保持", index_bent, hold_steps))
    action_sequence.append(("食指归零", interpolate_positions(index_bent, zero_pos, interpolation_steps), "interpolate"))
    action_sequence.append(("食指零位保持", zero_pos, hold_steps))
    
    # 3. 中指动作序列
    print("准备中指动作...")
    action_sequence.append(("中指弯曲", interpolate_positions(zero_pos, middle_bent, interpolation_steps), "interpolate"))
    action_sequence.append(("中指保持", middle_bent, hold_steps))
    action_sequence.append(("中指归零", interpolate_positions(middle_bent, zero_pos, interpolation_steps), "interpolate"))
    action_sequence.append(("中指零位保持", zero_pos, hold_steps))
    
    # 4. 无名指动作序列
    print("准备无名指动作...")
    action_sequence.append(("无名指弯曲", interpolate_positions(zero_pos, ring_bent, interpolation_steps), "interpolate"))
    action_sequence.append(("无名指保持", ring_bent, hold_steps))
    action_sequence.append(("无名指归零", interpolate_positions(ring_bent, zero_pos, interpolation_steps), "interpolate"))
    action_sequence.append(("无名指零位保持", zero_pos, hold_steps))
    
    # 5. 小指动作序列
    print("准备小指动作...")
    action_sequence.append(("小指弯曲", interpolate_positions(zero_pos, pinky_bent, interpolation_steps), "interpolate"))
    action_sequence.append(("小指保持", pinky_bent, hold_steps))
    action_sequence.append(("小指归零", interpolate_positions(pinky_bent, zero_pos, interpolation_steps), "interpolate"))
    action_sequence.append(("小指零位保持", zero_pos, hold_steps))
    
    # 6. OK动作
    print("准备OK动作...")
    action_sequence.append(("OK动作", interpolate_positions(zero_pos, ok_pos, interpolation_steps), "interpolate"))
    action_sequence.append(("OK保持", ok_pos, hold_steps * 2))  # OK动作保持更久
    action_sequence.append(("OK归零", interpolate_positions(ok_pos, zero_pos, interpolation_steps), "interpolate"))
    
    # 7. 最终回到零位
    action_sequence.append(("最终零位", zero_pos, hold_steps * 2))
    
    return action_sequence

def main():
    """主程序"""
    print("=" * 50)
    print("LinkerHand O6 连续动作仿真")
    print("=" * 50)
    
    # 加载模型
    XML_PATH = './left/linkerhand_O6_left_urdf_fixed.xml'
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)
    
    print(f"\nMuJoCo版本: {mujoco.mj_versionString()}")
    print(f"执行器数量: {model.nu}")
    
    # 打印执行器信息
    print("\n执行器控制范围:")
    for i in range(model.nu):
        act_name = model.actuator(i).name
        ctrl_range = model.actuator_ctrlrange[i]
        print(f"  [{i}] {act_name}: [{ctrl_range[0]:.2f}, {ctrl_range[1]:.2f}]")
    
    # 初始化为零位
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)
    
    # 创建动作序列
    print("\n创建动作序列...")
    action_sequence = create_action_sequence()
    print(f"动作序列创建完成，共 {len(action_sequence)} 个动作片段")
    
    # 启动仿真查看器
    with mujoco.viewer.launch_passive(model, data) as viewer:
        print("\n开始仿真...")
        print("-" * 50)
        
        step_count = 0
        action_index = 0
        current_action = None
        action_step = 0
        
        while viewer.is_running() and action_index < len(action_sequence):
            # 获取当前动作
            if current_action is None:
                action_name, action_data, action_type = action_sequence[action_index]
                current_action = action_data
                action_step = 0
                print(f"\n[动作 {action_index + 1}/{len(action_sequence)}] {action_name}")
                
                # 判断是插值序列还是固定位置
                if action_type == "interpolate":
                    is_interpolate = True
                    total_steps = len(current_action)
                else:
                    is_interpolate = False
                    total_steps = action_type  # 此时action_type是步数
            
            # 设置控制信号
            if is_interpolate:
                # 插值序列
                data.ctrl[:] = current_action[action_step]
            else:
                # 固定位置
                data.ctrl[:] = current_action
            
            # 执行仿真步
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.01)  # 控制仿真速度
            
            step_count += 1
            action_step += 1
            
            # 检查当前动作是否完成
            if action_step >= total_steps:
                current_action = None
                action_index += 1
        
        # 动作序列完成后，保持零位
        if action_index >= len(action_sequence):
            print("\n" + "=" * 50)
            print("所有动作完成！保持零位...")
            print("=" * 50)
            data.ctrl[:] = 0.0
            
            # 继续运行查看器直到用户关闭
            while viewer.is_running():
                mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(0.01)

if __name__ == "__main__":
    main()

