"""
测试约束在零位的稳定性
比较修复前后的效果
"""
import mujoco
import numpy as np

def test_zero_position_stability(xml_path, description):
    """测试零位稳定性"""
    model = mujoco.MjModel.from_xml_path(xml_path)
    data = mujoco.MjData(model)
    
    print(f"\n{'='*80}")
    print(f"{description}")
    print(f"{'='*80}")
    
    # 测试1: 禁用约束
    print(f"\n【测试1】禁用equality约束 (disableflags=1)")
    model.opt.disableflags = 1
    data.qpos[:] = 0
    data.qvel[:] = 0
    data.ctrl[:] = 0
    
    for _ in range(1000):
        mujoco.mj_step(model, data)
    
    max_qpos_disabled = np.max(np.abs(data.qpos))
    print(f"  1000步后最大|qpos|: {max_qpos_disabled:.6f} rad")
    
    # 测试2: 启用约束
    print(f"\n【测试2】启用equality约束 (disableflags=0)")
    model.opt.disableflags = 0
    data.qpos[:] = 0
    data.qvel[:] = 0
    data.ctrl[:] = 0
    
    for _ in range(1000):
        mujoco.mj_step(model, data)
    
    max_qpos_enabled = np.max(np.abs(data.qpos))
    print(f"  1000步后最大|qpos|: {max_qpos_enabled:.6f} rad")
    
    # 详细输出
    print(f"\n  各关节最终位置:")
    problem_joints = []
    for i in range(model.njnt):
        joint_name = model.joint(i).name
        qpos_val = data.qpos[model.jnt_qposadr[i]]
        status = "✓" if abs(qpos_val) < 0.01 else "✗"
        print(f"    {status} {joint_name:20s}: {qpos_val:9.6f} rad")
        if abs(qpos_val) >= 0.01:
            problem_joints.append(joint_name)
    
    # 结果
    if max_qpos_enabled < 0.01:
        print(f"\n  ✓ 成功！约束启用时零位稳定（误差<0.01 rad）")
        return True
    else:
        print(f"\n  ✗ 失败！约束启用时零位不稳定")
        print(f"  问题关节: {', '.join(problem_joints)}")
        return False

def main():
    print("="*80)
    print("约束零位稳定性测试")
    print("="*80)
    
    xml_path = './left/linkerhand_O6_left_urdf_fixed.xml'
    
    result = test_zero_position_stability(xml_path, "测试当前配置（添加solref/solimp后）")
    
    if result:
        print(f"\n{'='*80}")
        print("✓✓✓ 约束问题已修复！")
        print("='*80")
    else:
        print(f"\n{'='*80}")
        print("✗✗✗ 约束问题仍然存在，需要进一步调试")
        print(f"{'='*80}")
        print("\n可能的进一步调试方向：")
        print("  1. 调整solref参数 (时间常数和阻尼比)")
        print("  2. 调整solimp参数 (刚度和阻尼)")
        print("  3. 降低actuator的kp值 (减少刚度)")
        print("  4. 增加joint的damping (增加阻尼)")
        print("  5. 检查约束公式是否正确")

if __name__ == "__main__":
    main()


