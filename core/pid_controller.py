import math
import numpy as np
from .controller_base import LateralControllerBase

class CascadedPIDController(LateralControllerBase):
    def __init__(self):
        # 参数配置
        self.kp_base = 0.5
        self.kd_base = 0.2
        self.k_heading = 0.6
        self.slew_rate_limit = 1.5  # 转向指令最大变化速率
        
        self.reset()

    def reset(self):
        self.prev_e_y = 0.0
        self.last_output = 0.0
        self.filtered_de_y = 0.0

    def solve(self, state, path, dt):
        if dt <= 0: return self.last_output
        
        # 1. 提取状态
        curr_x, curr_z = state['pos']
        curr_h = state['heading']
        v = state['v_ms']
        
        # 2. 计算误差 (这里可以用你原有的逻辑或 Stanley 逻辑)
        e_y, e_psi = self._calculate_errors(curr_x, curr_z, curr_h, path)
        
        # 3. 增益调度 (速度补偿)
        v_factor = 1.0 / (1.0 + 0.1 * v)
        kp = self.kp_base * v_factor
        kd = self.kd_base * v_factor

        # 4. 外环：位置与航向控制
        de_y = (e_y - self.prev_e_y) / dt
        self.filtered_de_y = 0.2 * de_y + 0.8 * self.filtered_de_y # 简单低通
        
        target_steer = (kp * e_y) + (kd * self.filtered_de_y) + (self.k_heading * e_psi)

        # 5. 内环：变化率限制 (执行器平滑)
        max_change = self.slew_rate_limit * dt
        diff = np.clip(target_steer - self.last_output, -max_change, max_change)
        
        output = np.clip(self.last_output + diff, -1.0, 1.0)
        
        # 更新状态
        self.prev_e_y = e_y
        self.last_output = output
        return output

    def _calculate_errors(self, x, z, h, path):
        # 找到最近线段计算 e_y 和 e_psi 的逻辑 (同前)
        p1, p2 = path[0], path[1]
        dx, dz = p2[0] - p1[0], p2[2] - p1[2]
        line_len = math.sqrt(dx**2 + dz**2 + 1e-6)
        e_y = ((x - p1[0]) * dz - (z - p1[2]) * dx) / line_len
        path_h = math.atan2(dx, dz)
        e_psi = math.atan2(math.sin(path_h - h), math.cos(path_h - h))
        return e_y, e_psi