import mujoco
import mujoco.viewer
import time
import numpy as np
 
def main():
    # model = mujoco.MjModel.from_xml_path('./left/linkerhand_O6_left_urdf_fixed.xml')
    # data = mujoco.MjData(model)
    # # data.ctrl[:6] = [1.5, 0.52, 1.57, 1.57, 1.57, 1.57]
    # # data.ctrl[:6] = [0, 0, 0, 0, 0, 0]
    # data.ctrl[:6] = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]
 
    # with mujoco.viewer.launch_passive(model, data) as viewer:
    #     while viewer.is_running():
    #         mujoco.mj_step(model, data)
    #         viewer.sync()
    #         time.sleep(0.08) # 让动画速度变慢，不然更新太快看不清机械臂的运动过程
    #         print("实际扭矩:", data.qfrc_actuator[0])  # 查看实际输出扭矩
    #         print("阻尼力:", -data.qvel[0] * model.dof_damping[0])  # 阻尼力 = -速度 × 阻尼系数

    # 模型路径（相对路径）
    XML_PATH = './left/linkerhand_O6_left_urdf_fixed.xml'

    # --- 加载模型 ---
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    # model.dof_damping[:] = 0.8  # 所有关节都设置为 1.0 阻尼
    data = mujoco.MjData(model)

    print("=== 详细约束诊断 ===")
    
    # 检查所有约束的详细信息
    for i in range(model.neq):
        j1_id = model.eq_obj1id[i]
        j2_id = model.eq_obj2id[i]
        
        j1_name = model.joint(j1_id).name if j1_id < model.njnt else "无效"
        j2_name = model.joint(j2_id).name if j2_id < model.njnt else "无效"
        
        eq_type = model.eq_type[i]
        # 修正：eq_data 是一个二维数组 [neq, mjNEQDATA]，其中 mjNEQDATA 通常是 11
        polycoef = model.eq_data[i]
        
        print(f"约束 {i}:")
        print(f"  类型: {eq_type}, 关节1: {j1_name}, 关节2: {j2_name}")
        print(f"  多项式系数 (前5个): {polycoef[:5]}")
        print(f"  完整eq_data: {polycoef}")
        print(f"  solref: {model.eq_solref[i]}")
        print(f"  solimp: {model.eq_solimp[i]}")
        print("  " + "-"*50)
    
    # 测试约束是否工作
    print("\n=== 约束功能测试 ===")
    mujoco.mj_resetData(model, data)
    
    # 手动设置MCP位置，观察DIP是否跟随
    data.qpos[model.joint("index_mcp_pitch").id] = 0
    data.ctrl[:] = 0  # 确保所有执行器控制信号为0
    mujoco.mj_forward(model, data)
    
    mcp_pos = data.joint("index_mcp_pitch").qpos[0]
    dip_pos = data.joint("index_dip").qpos[0]
    print(f"初始状态 (MCP=0, ctrl=0): MCP={mcp_pos:.3f}, DIP={dip_pos:.3f}")
    
    # 检查初始状态的力
    print(f"\n初始力分析:")
    print(f"  执行器力 (qfrc_actuator): {data.qfrc_actuator[:6]}")
    print(f"  约束力 (efc_force): {data.efc_force[:10] if len(data.efc_force) > 0 else '无'}")
    print(f"  总广义力 (qfrc_applied): {data.qfrc_applied[:6]}")
    
    # 检查约束违反情况
    print(f"\n约束违反情况 (期望值 - 实际值):")
    for i in range(model.neq):
        j1_id = model.eq_obj1id[i]
        j2_id = model.eq_obj2id[i]
        j1_name = model.joint(j1_id).name
        j2_name = model.joint(j2_id).name
        
        # 获取关节位置
        q1 = data.joint(j1_name).qpos[0]
        q2 = data.joint(j2_name).qpos[0]
        
        # 计算约束期望值 (使用多项式系数)
        polycoef = model.eq_data[i]
        # 对于 joint 约束，约束方程是: q1 = polycoef[0] + polycoef[1]*q2 + polycoef[2]*q2^2 + ...
        expected_q1 = polycoef[0] + polycoef[1]*q2 + polycoef[2]*q2**2 + polycoef[3]*q2**3 + polycoef[4]*q2**4
        violation = expected_q1 - q1
        
        print(f"  约束{i} ({j1_name} = f({j2_name})): q1={q1:.4f}, q2={q2:.4f}, 期望={expected_q1:.4f}, 违反={violation:.4f}")
    
    # 检查关节限位情况
    print(f"\n关节限位检查:")
    for i in range(model.njnt):
        joint_name = model.joint(i).name
        qpos = data.qpos[i]
        jnt_range = model.jnt_range[i]
        limited = model.jnt_limited[i]
        
        if limited:
            at_limit = ""
            if qpos <= jnt_range[0] + 0.01:
                at_limit = " ⚠️ 接近下限！"
            elif qpos >= jnt_range[1] - 0.01:
                at_limit = " ⚠️ 接近上限！"
            print(f"  {joint_name}: pos={qpos:.4f}, range=[{jnt_range[0]:.2f}, {jnt_range[1]:.2f}]{at_limit}")
    
    # 检查接触
    print(f"\n接触检查:")
    print(f"  活跃接触数: {data.ncon}")
    if data.ncon > 0:
        for i in range(min(data.ncon, 5)):
            con = data.contact[i]
            geom1_name = model.geom(con.geom1).name if con.geom1 < model.ngeom else f"geom{con.geom1}"
            geom2_name = model.geom(con.geom2).name if con.geom2 < model.ngeom else f"geom{con.geom2}"
            # 获取对应的 body 名称
            body1_id = model.geom_bodyid[con.geom1]
            body2_id = model.geom_bodyid[con.geom2]
            body1_name = model.body(body1_id).name
            body2_name = model.body(body2_id).name
            print(f"  接触{i}: {geom1_name}(body:{body1_name}) <-> {geom2_name}(body:{body2_name}), 穿透深度={-con.dist*1000:.1f}mm")
    
    # 检查 efc (约束力框架) 的组成
    print(f"\n约束力框架 (EFC) 组成:")
    print(f"  nefc (约束数量): {data.nefc}")
    print(f"  nefc 分解: 约束={model.neq}, 摩擦维度={data.nefc - model.neq - data.ncon}")
    print(f"  efc_force 前10个: {data.efc_force[:10]}")
    
    # 逐步仿真并观察
    print("\n逐步仿真观察:")
    last_step = 0
    for i in [0, 1, 5, 10, 50, 100]:
        if i > 0:
            for _ in range(i - last_step):
                mujoco.mj_step(model, data)
        last_step = i
        
        mcp_pos = data.joint("index_mcp_pitch").qpos[0]
        dip_pos = data.joint("index_dip").qpos[0]
        mcp_vel = data.joint("index_mcp_pitch").qvel[0]
        
        # 获取食指MCP关节的ID
        mcp_dof_id = model.joint("index_mcp_pitch").dofadr[0]
        actuator_force = data.qfrc_actuator[mcp_dof_id]
        
        print(f"  步数{i:3d}: MCP={mcp_pos:.4f}, DIP={dip_pos:.4f}, vel={mcp_vel:.4f}, act_force={actuator_force:.4f}")
    
    last_step = 100
    expected = mcp_pos * 0.91  # 食指约束系数
    error = abs(dip_pos - expected)
    
    print(f"\n最终结果:")
    print(f"  期望值: {expected:.3f}, 实际误差: {error:.6f}")
    if error < 0.01:
        print(f"  ✅ 约束工作正常！")
    else:
        print(f"  ❌ 约束可能存在问题")
    
    # 诊断为什么关节会移动
    print(f"\n=== 关节自动移动原因分析 ===")
    print(f"食指MCP执行器信息:")
    act_id = model.actuator("act_index_mcp_pitch").id
    print(f"  执行器类型: position")
    print(f"  kp (位置增益): {model.actuator_gainprm[act_id, 0]}")
    print(f"  控制信号: {data.ctrl[act_id]}")
    print(f"  目标位置 - 当前位置 = {data.ctrl[act_id]} - {mcp_pos:.4f} = {data.ctrl[act_id] - mcp_pos:.4f}")
    print(f"  产生的力 ≈ kp × 误差 = {model.actuator_gainprm[act_id, 0]} × {data.ctrl[act_id] - mcp_pos:.4f}")
    
    if abs(data.ctrl[act_id] - mcp_pos) > 0.01:
        print(f"  ⚠️  执行器目标({data.ctrl[act_id]})与当前位置({mcp_pos:.4f})不一致，产生回复力！")




    # print("=== 关节零位诊断 ===")
    
    # # 检查关节参考位置（MJCF中定义的零位）
    # for i in range(model.njnt):
    #     joint_name = model.joint(i).name
    #     ref_pos = model.jnt_pos[i * 3: i * 3 + 3]  # 关节参考位置
    #     print(f"{joint_name}: 参考位置={ref_pos}")
    
    # # 尝试不同的初始化方法
    # print("\n=== 尝试不同的零位设置 ===")
    
    # # 方法1: 当前方法
    # data.qpos[:] = 0
    # mujoco.mj_forward(model, data)
    # print(f"方法1 - 食指MCP: {data.joint('index_mcp_pitch').qpos[0]:.3f}")
    
    # # 方法2: 重置后重新检查
    # mujoco.mj_resetData(model, data)
    # mujoco.mj_forward(model, data)
    # print(f"方法2 - 重置后食指MCP: {data.joint('index_mcp_pitch').qpos[0]:.3f}")
    
    # # 方法3: 检查约束力
    # print("\n=== 约束力分析 ===")
    # print("约束力:", data.efc_force)
    # print("约束力最大值:", np.max(np.abs(data.efc_force)))
    
    # # 方法4: 逐步仿真观察变化
    # print("\n=== 逐步仿真观察 ===")
    # for step in range(50):
    #     mujoco.mj_step(model, data)
    #     if step % 10 == 0:
    #         mcp_pos = data.joint('index_mcp_pitch').qpos[0]
    #         dip_pos = data.joint('index_dip').qpos[0]
    #         print(f"步数 {step}: MCP={mcp_pos:.3f}, DIP={dip_pos:.3f}, 比例={dip_pos/mcp_pos:.3f}")


    # print("=" * 20)
    # print(mujoco.mj_versionString())  # 查看MuJoCo版本
    # print("=" * 20)
    # data.qpos[:] = 0
    # data.qvel[:] = 0

    # data.ctrl[:] = 0  # 所有控制信号归零
    
    # # 重要：执行前向计算更新物理状态
    # mujoco.mj_forward(model, data)
    
    # # 可选：禁用重力帮助保持零位
    # model.opt.disableflags = mujoco.mjtDisableBit.mjDSBL_GRAVITY
    
    # with mujoco.viewer.launch_passive(model, data) as viewer:
    #     while viewer.is_running():
    #         # 持续保持零位控制
    #         data.ctrl[:] = 0
            
    #         mujoco.mj_step(model, data)
    #         viewer.sync()
    #         time.sleep(0.001)
            
    #         # 打印关键关节状态
    #         print("食指CMC:", data.joint("index_mcp_pitch").qpos[0])
    #         print("食指IP:", data.joint("index_dip").qpos[0])

            # print("拇指CMC:", data.joint("thumb_cmc_pitch").qpos[0])
            # print("拇指IP:", data.joint("thumb_ip").qpos[0])
            

            # print("无名指CMC:", data.joint("ring_cmc_pitch").qpos[0])
            # print("无名指IP:", data.joint("ring_dip").qpos[0])
    # # model.opt.disableflags = 1
    # # model.opt.disableflags = mujoco.mjtDisableBit.mjDSBL_GRAVITY  # 仅禁用重力
    # mujoco.mj_forward(model, data)

    # joint_count = model.nu
    # joint_names = []
    # for i in range(model.njnt):
    #     joint_name = model.joint(i).name  # 获取第i个关节的名称
    #     joint_names.append(joint_name)
    #     print(f"Joint {i}: {joint_name}")
    # ctrl_values = np.zeros(joint_count)

    # # 获取 actuator 控制范围（注意：actuator 不是 joint 本体）
    # ctrl_ranges = model.actuator_ctrlrange.copy()
    # ctrl_values_max = np.max(ctrl_ranges, axis=1)
    # print(ctrl_values_max)

    

    # with mujoco.viewer.launch_passive(model, data) as viewer:
    #     print("MuJoCo viewer running...")
    #     while viewer.is_running():
    #         print(data.efc_force)  # 约束力数组
    #         data.ctrl[:] = ctrl_values
    #         # data.ctrl[:] = ctrl_values_max
    #         mujoco.mj_step(model, data)
    #         viewer.sync()
    #         time.sleep(0.001)
 
if __name__ == "__main__":
    main()