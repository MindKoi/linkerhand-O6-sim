#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Linker Hand O6 控制台角度值到URDF关节角度映射工具

功能：
1. 输入：控制台端的关节角度值（0-255的十进制值，0表示握拳，255表示张开）
2. 输出：URDF建模中对应的关节角度值（lower-upper范围，lower表示张开，upper表示握拳）
3. 核心：反向映射（控制台和URDF方向相反）

作者：自动生成
日期：2025-10-15
"""

import math
import argparse
from typing import Dict, Union


class LinkerHandMapper:
    """Linker Hand O6 控制台值到URDF值的映射器"""
    
    # 定义6个主动关节的URDF角度限制（单位：弧度）
    # 这些关节没有mimic约束，可以独立控制
    JOINT_LIMITS = {
        'thumb_cmc_yaw': {'lower': 0.0, 'upper': 1.54},
        'thumb_cmc_pitch': {'lower': 0.0, 'upper': 0.52},
        'index_mcp_pitch': {'lower': 0.0, 'upper': 1.57},
        'middle_mcp_pitch': {'lower': 0.0, 'upper': 1.57},
        'ring_mcp_pitch': {'lower': 0.0, 'upper': 1.57},
        'pinky_mcp_pitch': {'lower': 0.0, 'upper': 1.57},
    }
    
    # 控制台值的范围
    CONSOLE_MIN = 0    # 完全握拳
    CONSOLE_MAX = 255  # 完全张开
    
    def __init__(self, hand_type: str = 'left'):
        """
        初始化映射器
        
        Args:
            hand_type: 'left' 或 'right'，左手或右手
        """
        self.hand_type = hand_type.lower()
        if self.hand_type not in ['left', 'right']:
            raise ValueError("hand_type must be 'left' or 'right'")
    
    def console_to_urdf(self, joint_name: str, console_value: int) -> float:
        """
        将控制台值转换为URDF角度值
        
        映射逻辑：
        - 控制台 255 (张开) → URDF lower (通常为0，张开位置)
        - 控制台 0 (握拳) → URDF upper (最大角度，握拳位置)
        
        公式：urdf_value = upper - (console_value / 255) * (upper - lower)
        
        Args:
            joint_name: 关节名称
            console_value: 控制台值 (0-255)
            
        Returns:
            URDF角度值（弧度）
            
        Raises:
            ValueError: 如果关节名称不存在或控制台值超出范围
        """
        # 验证关节名称
        if joint_name not in self.JOINT_LIMITS:
            raise ValueError(
                f"未知关节名称: {joint_name}\n"
                f"有效的关节名称: {list(self.JOINT_LIMITS.keys())}"
            )
        
        # 验证控制台值范围
        if not (self.CONSOLE_MIN <= console_value <= self.CONSOLE_MAX):
            raise ValueError(
                f"控制台值必须在 {self.CONSOLE_MIN}-{self.CONSOLE_MAX} 范围内，"
                f"当前值: {console_value}"
            )
        
        # 获取关节限制
        limits = self.JOINT_LIMITS[joint_name]
        lower = limits['lower']
        upper = limits['upper']
        
        # 反向映射公式：控制台值越大（张开），URDF值越小（接近lower）
        # urdf = upper - (console / 255) * (upper - lower)
        urdf_value = upper - (console_value / self.CONSOLE_MAX) * (upper - lower)
        
        return urdf_value
    

def main():
    """从命令行接收关节名称和控制台值，计算并输出URDF角度值"""
    # 创建命令行参数解析器
    parser = argparse.ArgumentParser(
        description='Linker Hand O6 控制台值到URDF值映射工具',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
示例用法:
  python console_to_urdf_mapper.py index_mcp_pitch 127
  python console_to_urdf_mapper.py thumb_cmc_yaw 200
  
有效的关节名称（括号中为对应的控制台关节名称）:
  - thumb_cmc_yaw(Thumb Rotate)
  - thumb_cmc_pitch(Thumb)
  - index_mcp_pitch(Index)
  - middle_mcp_pitch(Middle)
  - ring_mcp_pitch(Ring)
  - pinky_mcp_pitch(Pinky)
        '''
    )
    
    parser.add_argument('joint_name', type=str, help='关节名称')
    parser.add_argument('console_value', type=int, help='控制台值 (0-255)')
    parser.add_argument('--hand', type=str, default='left', choices=['left', 'right'],
                       help='手的类型: left 或 right (默认: left)')
    
    # 解析命令行参数
    args = parser.parse_args()
    
    try:
        # 创建映射器
        mapper = LinkerHandMapper(hand_type=args.hand)
        
        # 调用 console_to_urdf 函数进行转换
        urdf_value = mapper.console_to_urdf(args.joint_name, args.console_value)
        
        # 输出结果
        print(f"\n关节: {args.joint_name}")
        print(f"控制台值: {args.console_value}")
        print(f"URDF角度值: {urdf_value:.4f} rad ({math.degrees(urdf_value):.2f}°)\n")
        
    except ValueError as e:
        print(f"\n错误: {e}\n")
        parser.print_help()
        exit(1)


if __name__ == '__main__':
    main()

