# logic.py
import math
import time as time_module

class BaseController:
    """控制器基类，方便以后扩展 DoubleLoopPID 或 MPC"""
    def reset(self):
        pass

    def calculate(self, state, path_data, dt):
        raise NotImplementedError

class SimplePIDController(BaseController):
    """
    当前的单环自适应 PID 控制器
    """
    def __init__(self, kp=0.4, ki=0.05, kd=0.2):
        self.kp_base = kp
        self.ki_base = ki
        self.kd_base = kd
        
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.filtered_derivative = 0.0
        
        # 用于返回给 UI 显示的实时参数
        self.current_gains = (kp, ki, kd)

    def reset(self):
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.filtered_derivative = 0.0

    def calculate(self, state, path_data, dt):
        """
        state: {'pos': [x,y,z], 'speed': float, 'heading': float, ...}
        path_data: {'error': float, 'curvature': float}
        """
        error = path_data['error']
        speed = state['speed']
        
        # 1. 自适应增益调整逻辑
        # 随速度增加降低 Kp 提高 Kd 以增加稳定性
        speed_factor = min(1.0, speed / 25.0) 
        kp = self.kp_base * (1.0 - 0.3 * speed_factor)
        ki = self.ki_base * (1.0 - 0.2 * speed_factor)
        kd = self.kd_base * (1.0 + 0.5 * speed_factor)
        self.current_gains = (kp, ki, kd)

        # 2. 积分抗饱和逻辑
        if abs(error) < 1.5:  # 只有在偏差较小时才累积积分
            self.integral_error += error * dt
            self.integral_error = max(-15, min(15, self.integral_error))
        else:
            self.integral_error *= 0.8  # 偏差过大时快速衰减积分

        # 3. 微分滤波 (减少信号噪声对转向的影响)
        derivative = (error - self.previous_error) / dt
        self.filtered_derivative = 0.2 * derivative + 0.8 * self.filtered_derivative
        self.previous_error = error

        # 4. 计算 PID 输出
        output = (kp * error) + (ki * self.integral_error) + (kd * self.filtered_derivative)

        # 5. 前馈逻辑 (根据道路曲率预判)
        # 简单的曲率补偿：转向角 = PID结果 + 曲率补偿
        feed_forward = path_data['curvature'] * 0.5
        
        return output + feed_forward
class DoubleLoopPIDController(BaseController):
    def __init__(self, kp_pos=0.8, ki_pos=0.01, kp_head=0.5, kd_head=0.3):
        self.kp_pos = kp_pos
        self.ki_pos = ki_pos
        self.kp_head = kp_head
        self.kd_head = kd_head
        
        self.integral_pos = 0.0
        self.prev_head_error = 0.0
        self.filtered_derivative = 0.0
        self.last_steering = 0.0 
        self.heading_bias = 0.0

    def sync_state(self, current_steering, state, path_data):
        """激活瞬间：强制所有误差为0，实现物理对齐"""
        self.last_steering = current_steering
        self.integral_pos = 0.0
        
        path_heading = path_data.get('path_heading', 0.0)
        curr_heading = state['heading']
        pos_error = path_data['error']
        
        # 1. 重新捕获坐标系偏差
        self.heading_bias = curr_heading - path_heading
        
        # 2. 【核心】强制让第一帧的目标航向等于当前航向
        # 这样 target_heading - curr_heading 绝对等于 0
        # 我们通过逆推 target_offset 来实现这一点
        # target_heading = (path_heading + heading_bias) + target_offset
        # 既然要 target_heading == curr_heading，那么：
        # target_offset_at_start = curr_heading - (path_heading + self.heading_bias)
        # 因为 bias = curr_heading - path_heading，所以此处 target_offset 物理上就是 0
        
        self.prev_head_error = 0.0 
        self.filtered_derivative = 0.0
        
        # 重置积分，防止旧数据干扰
        self.integral_pos = 0.0

    def calculate(self, state, path_data, dt):
        pos_error = path_data['error']
        path_heading = path_data.get('path_heading', 0.0)
        curr_heading = state['heading']
        speed = state['speed']
        speed_factor = min(1.0, speed / 25.0) 

        # --- 1. 外环 (位置环) ---
        if abs(pos_error) < 0.8:
            self.integral_pos += pos_error * dt
            self.integral_pos = max(-0.1, min(0.1, self.integral_pos))
        else:
            self.integral_pos = 0 
            
        target_offset = (self.kp_pos * pos_error) + (self.ki_pos * self.integral_pos)
        
        # 限制切入角 (15-20度足够了)
        dynamic_limit = 0.4 * (1.0 - 0.5 * speed_factor) 
        target_offset = max(-dynamic_limit, min(dynamic_limit, target_offset))

        # --- 2. 坐标系对齐与内环 ---
        corrected_path_heading = path_heading + self.heading_bias

        if not hasattr(self, 'smoothed_offset'): self.smoothed_offset = 0.0

        # 0.1 这个系数决定了回正的“温柔程度”，数值越小越柔和
        self.smoothed_offset = 0.1 * target_offset + 0.9 * self.smoothed_offset

        target_heading = corrected_path_heading + self.smoothed_offset
        
        head_error = target_heading - curr_heading
        while head_error > math.pi: head_error -= 2 * math.pi
        while head_error < -math.pi: head_error += 2 * math.pi
        
        # --- 恢复日志打印 ---
        print(f"MPC_LOG | P_Err:{pos_error:6.2f} | P_H_C:{math.degrees(corrected_path_heading):6.1f} | "
              f"V_H:{math.degrees(curr_heading):6.1f} | T_Off:{math.degrees(target_offset):6.1f} | "
              f"H_Err:{math.degrees(head_error):6.1f}")

        # --- 3. PID 计算 ---
        # 防止 dt 异常
        dt = max(dt, 0.001)
        
        raw_derivative = (head_error - self.prev_head_error) / dt
        # 极强滤波 (0.95)，确保打舵平滑
        self.filtered_derivative = 0.02 * raw_derivative + 0.98 * self.filtered_derivative
        self.prev_head_error = head_error
        
        # 动态内环增益
        kp_h = self.kp_head * (1.0 - 0.4 * speed_factor)
        kd_h = self.kd_head * (1.0 + 0.3 * speed_factor)
        
        target_steering = (kp_h * head_error) + (kd_h * self.filtered_derivative)

        # --- 4. 梯度平滑 (Rate Limiter) ---
        # 降低激活瞬间的“爆发力”，限制每秒转动量
        max_change_per_sec = 1.5 * (1.0 - 0.3 * speed_factor)
        max_change = max_change_per_sec * dt
        
        actual_diff = target_steering - self.last_steering
        actual_diff = max(-max_change, min(max_change, actual_diff))
        
        self.last_steering += actual_diff
        
        # 5. 前馈 (针对弯道)
        feed_forward = path_data.get('curvature', 0.0) * 0.8
        
        return self.last_steering + feed_forward
import numpy as np
from scipy.optimize import minimize

class MPCController:
    def __init__(self, wheelbase=3.6):
        self.L = wheelbase 
        self.N = 18         # 【增加视野】预测 2.7s 后的位置，让它提前看到“冲过头”的惨状
        self.dt = 0.15      
        
        # --- 权重策略：防冲刺版 ---
        self.q_ey = 10.0     # 位置权重
        self.q_ep = 80.0     # 【核心】极高航向权重。只要车头歪一点，代价就极高
        self.r_delta = 2.0   
        self.w_dot = 300.0   # 【强力阻尼】惩罚大幅摆动
        
        self.last_steering = 0.0
        self.heading_bias = 0.0
        self.u_prev = np.zeros(self.N)
        self.f_steer = 0.0

    def sync_state(self, current_steering, state, path_data):
        self.last_steering = current_steering
        self.u_prev = np.full(self.N, current_steering)
        self.f_steer = current_steering
        path_heading = path_data.get('path_heading', 0.0)
        self.heading_bias = state['heading'] - path_heading
        print("MPC_LOG | [ACTIVE RECOVERY] Predicted horizon extended for counter-steering.")

    def calculate(self, state, path_data, dt_real):
        v = max(state['speed'] / 3.6, 2.0)
        ey = path_data['error']
        curvature = path_data.get('curvature', 0.0)
        
        ep = (path_data.get('path_heading', 0.0) + self.heading_bias) - state['heading']
        while ep > np.pi: ep -= 2*np.pi
        while ep < -np.pi: ep += 2*np.pi
        
        # 增加延迟补偿，模拟卡车沉重的转向机构
        delay = dt_real * 2.5 
        ey_comp = ey + v * np.sin(ep) * delay
        ep_comp = ep + (-v * np.tan(self.last_steering) / self.L + curvature * v) * delay

        def objective(u):
            cost = 0.0
            t_ey, t_ep, t_d = ey_comp, ep_comp, self.last_steering
            for i in range(self.N):
                delta = u[i]
                # 动力学预测
                t_ey += v * np.sin(t_ep) * self.dt
                t_ep += (-v * np.tan(delta) / self.L + curvature * v) * self.dt
                
                # 【关键】终端代价权重：越往后的预测步数，权重越大
                # 这会强迫 MPC 为了让 2 秒后的 P 和 H 为 0，在 0.5 秒时就开始做反向准备
                w_i = (i + 1)**2 
                cost += self.q_ey * (t_ey**2) * w_i
                cost += self.q_ep * (t_ep**2) * w_i
                
                cost += self.r_delta * (delta**2) + self.w_dot * ((delta - t_d)**2)
                t_d = delta
            return cost

        res = minimize(objective, self.u_prev, bounds=[(-0.8, 0.8)]*self.N, 
                       method='SLSQP', options={'maxiter': 40, 'ftol': 1e-4})
        
        optimal_delta = res.x[0] if res.success else self.last_steering

        # --- 物理约束补丁 ---
        # 如果检测到误差已经很小（<0.2m），但舵角还很大，强行削减
        if abs(ey) < 0.2:
            optimal_delta *= 0.1 # 强行“收手”

        # 极致平滑限速
        max_chg = 0.012 
        diff = optimal_delta - self.last_steering
        if abs(diff) > max_chg:
            optimal_delta = self.last_steering + np.sign(diff) * max_chg

        self.f_steer = 0.2 * optimal_delta + 0.8 * self.f_steer
        self.last_steering = self.f_steer

        self.draw_debug_line(ey, ep, self.f_steer)
        return self.f_steer

    def draw_debug_line(self, ey, ep, steer):
        width = 40  
        center = width // 2
        pos = center + int(ey * 10) 
        pos = max(0, min(width - 1, pos))
        line = ["-"] * width
        line[center] = "|" 
        line[pos] = "T"    
        arrow = " <<<" if steer < -0.05 else (" >>>" if steer > 0.05 else "  | ")
        visual_str = "".join(line)
        print(f"MPC_VIS | {visual_str} | P:{ey:5.2f} | H:{np.degrees(ep):4.1f} | Out:{steer:6.3f}{arrow}")