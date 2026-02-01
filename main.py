from ETS2LA.Plugin import ETS2LAPlugin, PluginDescription, Author
from ETS2LA.Events import events
from ETS2LA.Utils.translator import _
from typing import cast
import logging
import math
import time
import numpy as np
import time as time_module
from Plugins.LateralController.controls import toggle_lateral_control


class Plugin(ETS2LAPlugin):
    controller_types = ["SimplePID", "DoubleLoopPID", "MPC"]
    choosed_controller = controller_types[2]  # 默认控制器类型
    description = PluginDescription(
        name=_("Lateral Controller"),
        version="1.0",
        description=_("Lateral Controller for lane keeping assistance with customizable control algorithm."),
        modules=["SDKController", "TruckSimAPI", "ShowImage", "Route"],
        tags=["Base", "Lateral Control"],
        fps_cap=30,
    )

    controls = [toggle_lateral_control]

    author = Author(
        name="Niya",
        url="https://github.com/Tumppi066/Euro-Truck-Simulator-2-Lane-Assist",
        icon="",
    )

    # 控制器状态变量
    enabled = False
    controller = None
    steering_module = None
    if choosed_controller == "SimplePID":
        from .logic import SimplePIDController
        algo = SimplePIDController(kp=0.4, ki=0.05, kd=0.2)        # 这里有魔法
    elif choosed_controller == "DoubleLoopPID":
        from .logic import DoubleLoopPIDController
        algo = DoubleLoopPIDController()
    elif choosed_controller == "MPC":
        from .logic import MPCController
        algo = MPCController()
    else:
        raise ValueError(f"Unknown controller type: {choosed_controller}")
    # 输入参数（从其他模块获取）
    current_steering_input = 0.0
    target_steering_angle = 0.0
    current_speed = 0.0
    current_position = None
    current_heading = 0.0

    path_history = None  # 存放历史帧快照
    outlier_count = 0
    # 输出参数（发送到游戏）
    calculated_steering = 0.0
    
    def imports(self):
        global Controller, np, time
        from Modules.SDKController.main import SCSController as Controller
        import numpy as np
        import time

    def init(self):
        import logging
        logging.info("Lateral Controller plugin initialized")
        print("Lateral Controller plugin initialized")

        # 初始化模块引用
        try:
            self.controller = self.modules.SDKController.SCSController()
            logging.info(f"Lateral Controller: Controller initialized: {self.controller is not None}")
        except Exception as e:
            logging.error(f"Lateral Controller: Error initializing controller: {e}")
            self.controller = None
        self.steering_module = self.modules.Steering

        # 初始化状态
        self.enabled = False
        self.current_steering_input = 0.0
        self.target_steering_angle = 0.0
        self.current_speed = 0.0
        self.current_position = None
        self.current_heading = 0.0
        self.calculated_steering = 0.0
        # self.algo = SimplePIDController(kp=0.4, ki=0.05, kd=0.2)
        from .logic import DoubleLoopPIDController
        self.algo = DoubleLoopPIDController(
            kp_pos=0.12, 
            ki_pos=0.005, 
            kp_head=0.15, 
            kd_head=0.2)
        self.last_game_time = 0
        # 设置标签用于其他插件访问
        self.tags.status = {"LateralController": self.enabled}

    def update_inputs(self):
        """
        更新来自其他模块的输入数据
        """
        # 从TruckSimAPI获取车辆状态
        try:
            api_data = self.modules.TruckSimAPI.run()
            if api_data and api_data != "not connected" and api_data != "error checking API status":
                self.current_speed = api_data["truckFloat"]["speed"]  # m/s
                self.current_position = [
                    api_data["truckPlacement"]["coordinateX"],
                    api_data["truckPlacement"]["coordinateY"],
                    api_data["truckPlacement"]["coordinateZ"]
                ]
                self.current_heading = api_data["truckPlacement"]["rotationX"] * 360  # Convert to degrees
        except Exception as e:
            logging.warning(f"Lateral Controller: Error getting API data: {e}")

        # 获取当前方向盘输入
        import logging
        try:
            if self.controller:
                # 尝试获取转向输入 - 检查可能的属性名
                if hasattr(self.controller, 'steering'):
                    raw_steering = self.controller.steering
                    attr_name = 'steering'
                elif hasattr(self.controller, 'steer'):
                    raw_steering = self.controller.steer
                    attr_name = 'steer'
                elif hasattr(self.controller, 'steering_input'):
                    raw_steering = self.controller.steering_input
                    attr_name = 'steering_input'
                else:
                    # 尝试列出控制器的所有属性以进行调试
                    attrs = [attr for attr in dir(self.controller) if not attr.startswith('_')]
                    logging.warning(f"Lateral Controller: No known steering attribute found. Available attributes: {attrs}")
                    raw_steering = None
                    attr_name = 'unknown'

                if raw_steering is not None:
                    self.current_steering_input = float(raw_steering) if raw_steering is not None else 0.0
                    logging.debug(f"Lateral Controller: Using attribute '{attr_name}', Raw steering value: {raw_steering}, Converted: {self.current_steering_input}")
                else:
                    logging.warning(f"Lateral Controller: Steering attribute '{attr_name}' returned None")
                    self.current_steering_input = 0.0
            else:
                logging.warning("Lateral Controller: Controller object is None")
                self.current_steering_input = 0.0
        except Exception as e:
            logging.warning(f"Lateral Controller: Error getting current steering: {e}")
            self.current_steering_input = 0.0

    def update_outputs(self):
        """
        将计算结果输出到游戏
        """
        # 应用计算出的转向角度
        if self.enabled and self.controller:
            try:
                self.controller.steering = float(self.calculated_steering)
            except Exception as e:
                logging.error(f"Lateral Controller: Error setting steering: {e}")
        elif self.controller:
            # 如果未启用，则重置转向
            try:
                self.controller.steering = 0.0
            except Exception as e:
                logging.error(f"Lateral Controller: Error resetting steering: {e}")

    def calculate_lateral_error(self, current_pos, steering_points):
        """
        计算车辆当前位置到路径的横向偏差（基于Map插件的实现方式）
        :param current_pos: 当前车辆位置 [x, y, z]
        :param steering_points: 路径点列表
        :return: 横向偏差值
        """
        if not steering_points or len(steering_points) < 2:
            return 0.0

        # 使用当前车辆位置的x,z坐标（忽略y轴高度）
        current_x, current_z = current_pos[0], current_pos[2]

        # 找到最近的路径点对
        min_distance = float('inf')
        closest_segment_start = None
        closest_segment_end = None

        # 遍历路径段，找到距离车辆最近的线段
        for i in range(len(steering_points) - 1):
            p1 = steering_points[i]
            p2 = steering_points[i + 1]

            # 提取路径点的x,z坐标
            x1, z1 = p1[0], p1[2]
            x2, z2 = p2[0], p2[2]

            # 计算点到线段的距离
            distance, _, _ = self.point_to_segment_distance_detailed(current_x, current_z, x1, z1, x2, z2)

            if distance < min_distance:
                min_distance = distance
                closest_segment_start = (x1, z1)
                closest_segment_end = (x2, z2)

        if closest_segment_start is None or closest_segment_end is None:
            return 0.0

        # 计算横向偏移
        # 使用向量叉积来计算横向偏移
        segment_vector = [closest_segment_end[0] - closest_segment_start[0],
                          closest_segment_end[1] - closest_segment_start[1]]
        vehicle_vector = [current_x - closest_segment_start[0],
                          current_z - closest_segment_start[1]]

        # 归一化路径向量
        segment_length = math.sqrt(segment_vector[0]**2 + segment_vector[1]**2)
        if segment_length == 0:
            return 0.0

        unit_segment_vector = [segment_vector[0]/segment_length, segment_vector[1]/segment_length]

        # 使用叉积计算横向偏移（带符号）
        lateral_offset = (vehicle_vector[0] * unit_segment_vector[1] -
                         vehicle_vector[1] * unit_segment_vector[0])

        return lateral_offset

    def point_to_segment_distance_detailed(self, px, pz, x1, z1, x2, z2):
        """
        计算点到线段的距离，并判断点在线段的哪一侧
        :param px, pz: 点的坐标
        :param x1, z1: 线段起点坐标
        :param x2, z2: 线段终点坐标
        :return: (距离, 是否在左侧, 投影参数t)
        """
        # 线段向量
        seg_x, seg_z = x2 - x1, z2 - z1
        seg_len_sq = seg_x * seg_x + seg_z * seg_z

        if seg_len_sq == 0:
            # 线段退化为点
            dist_sq = (px - x1) * (px - x1) + (pz - z1) * (pz - z1)
            return math.sqrt(dist_sq), False, 0

        # 将点投影到无限长的直线上
        t = max(0, min(1, ((px - x1) * seg_x + (pz - z1) * seg_z) / seg_len_sq))

        # 投影点在线段上的坐标
        proj_x = x1 + t * seg_x
        proj_z = z1 + t * seg_z

        # 计算距离
        dist = math.sqrt((px - proj_x) * (px - proj_x) + (pz - proj_z) * (pz - proj_z))

        # 判断点在线段的哪一侧（使用叉积）
        cross_product = (seg_x * (pz - z1)) - (seg_z * (px - x1))
        is_left = cross_product > 0

        return dist, is_left, t

    def point_to_segment_distance(self, px, pz, x1, z1, x2, z2):
        """
        计算点到线段的距离，并判断点在线段的哪一侧
        :param px, pz: 点的坐标
        :param x1, z1: 线段起点坐标
        :param x2, z2: 线段终点坐标
        :return: (距离, 是否在左侧)
        """
        dist, is_left, _ = self.point_to_segment_distance_detailed(px, pz, x1, z1, x2, z2)
        return dist, is_left

    def estimate_path_curvature(self, steering_points, current_pos):
        """
        估算路径在当前位置附近的曲率
        :param steering_points: 路径点列表
        :param current_pos: 当前车辆位置 [x, y, z]
        :return: 曲率值
        """
        if not steering_points or len(steering_points) < 3:
            return 0.0

        # 找到离车辆最近的路径段
        current_x, current_z = current_pos[0], current_pos[2]
        min_distance = float('inf')
        closest_idx = 0

        for i, point in enumerate(steering_points):
            x, z = point[0], point[2]
            dist = math.sqrt((current_x - x)**2 + (current_z - z)**2)
            if dist < min_distance:
                min_distance = dist
                closest_idx = i

        # 使用最近点及其前后点来估算曲率
        start_idx = max(0, closest_idx - 1)
        end_idx = min(len(steering_points) - 1, closest_idx + 1)

        if end_idx - start_idx < 2:
            return 0.0

        # 获取三个连续的点
        p0 = np.array([steering_points[start_idx][0], steering_points[start_idx][2]])
        p1 = np.array([steering_points[closest_idx][0], steering_points[closest_idx][2]])
        p2 = np.array([steering_points[end_idx][0], steering_points[end_idx][2]])

        # 计算曲率（通过三点圆的曲率）
        try:
            # 计算两条相邻边
            v1 = p1 - p0
            v2 = p2 - p1

            # 计算夹角
            angle = math.atan2(v2[1], v2[0]) - math.atan2(v1[1], v1[0])
            # 角度标准化到 [-π, π]
            while angle > math.pi:
                angle -= 2 * math.pi
            while angle < -math.pi:
                angle += 2 * math.pi

            # 计算弦长
            chord_length = np.linalg.norm(p2 - p0)

            # 如果弦长太小，无法准确计算曲率
            if chord_length < 0.1:
                return 0.0

            # 曲率近似为角度变化除以路径长度
            path_length = np.linalg.norm(v1) + np.linalg.norm(v2)
            if path_length > 0:
                curvature = abs(angle) / path_length
                # 根据角度正负决定曲率正负
                if angle < 0:
                    curvature = -curvature
                return curvature
            else:
                return 0.0
        except:
            return 0.0

    def control_algorithm(self):
        """
        横向控制算法主调度函数
        """
        # 1. 基础输入更新
        self.update_inputs()
        self.current_steering_input = self._get_raw_controller_steering()
        
        # 2. 环境感知 (Sense)
        state, path_info = self._sense_environment()
        
        # 3. 状态检查 (Check)
        if not self.enabled:
            self.path_history = None  # 不在功能内，清除历史
            self.outlier_count = 0
            self._handle_inactive_mode(state, path_info.get('points') if path_info else None)
            return

        # 4. 核心拦截器 (卫语句逻辑)
        path_info = self._get_valid_path(path_info)
        if not path_info:
            return # 连续异常，已在函数内处理退出

        if not path_info or not path_info['points']:
            self._handle_no_path()
            return
        self.no_path_available = False

        # 4. 决策与执行 (Plan & Act)
        try:
            if not state: raise ValueError("Incomplete vehicle state")

            # 计算控制量
            steering_output = self._compute_control(state, path_info)
            
            # 物理执行
            self._actuate(steering_output, state)

        except Exception as e:
            import logging
            logging.warning(f"Lateral Controller Error: {e}")
            self._fallback_to_manual()


    def _get_valid_path(self, current_path):
        """
        辅助函数：检查当前帧有效性，逻辑内聚
        """
        # 1. 基础有效性检查：如果插件完全没给数据
        if not current_path or not current_path.get('points'):
            if self.path_history:
                self.outlier_count += 1
                return self._handle_outlier()
            return None

        # 2. 初始帧：如果是功能开启后的第一帧
        if self.path_history is None:
            self.path_history = current_path
            self.outlier_count = 0
            return current_path

        # 3. 跳变检测：基于误差梯度的异常剔除
        # 逻辑：单帧跳变 > 1.2m 且 绝对值 > 1.5m 判定为无效跳变
        error_jump = abs(current_path['error'] - self.path_history['error'])
        if error_jump > 1.2 and abs(current_path['error']) > 1.5:
            self.outlier_count += 1
            return self._handle_outlier()
        
        # 4. 数据正常：更新历史快照
        self.path_history = current_path
        self.outlier_count = 0
        return current_path

    def _handle_outlier(self):
        """处理异常帧：抛出历史值或触发熔断"""
        if self.outlier_count >= 10:
            import logging
            logging.warning("MPC_LOG | [CRITICAL] 10+ Outliers. Disengaging for safety.")
            self._fallback_to_manual()
            return None
        
        # 只要在 10 帧以内，就返回上一帧的完美快照（含 points, curvature 等）
        return self.path_history

    def _handle_no_path(self):
        """处理路径丢失的情况"""
        self.calculated_steering = self.current_steering_input
        self.no_path_available = True

    def _fallback_to_manual(self):
        """发生异常时回退到手动控制"""
        self.calculated_steering = self.current_steering_input
        self.last_lateral_error = 0
    def _actuate(self, target_steering, state):
        """执行：安全检查、平滑处理并输出"""
        # 偏差过大熔断
        if not self._apply_safety_checks(self.last_lateral_error):
            return

        # 限幅与平滑
        final_output = self._smooth_output(target_steering, state['speed'], self.last_lateral_error)
        
        # 最终赋值
        self.calculated_steering = final_output
        self.target_steering_angle = final_output
    def _compute_control(self, state, path_info):
        """决策：调用逻辑类计算目标转向角"""
        dt = self._calculate_dt(state['game_time'])
        # 1. 直接获取绝对转向指令
        target_steering = self.algo.calculate(state, path_info, dt)
        if hasattr(self.algo, 'current_gains'):
            gains = self.algo.current_gains
            if len(gains) == 3:
                self.kp, self.ki, self.kd = gains
            elif len(gains) >= 4:
                # 对于双环，你可以决定把哪些值显示在 kp, ki, kd 的 UI 位置上
                # 例如：位置环Kp, 航向环Kp, 航向环Kd
                self.kp, _, self.ki, self.kd = gains
        # 2. 【核心】不再加 self.current_steering_input
        # 只返回算法计算的最终值
        return target_steering        

        # # 这里调用我们在 logic.py 搬出去的类
        # # 以后换 MPC 只需要改这里调用的方法名
        # steering_correction = self.algo.calculate(state, path_info, dt)
        
        # # 更新调试用的 PID 参数
        # if hasattr(self.algo, 'current_gains'):
        #     self.kp, self.ki, self.kd = self.algo.current_gains
            
        # return steering_correction
    # --- 私有辅助方法 ---
    def _sense_environment(self):
        """感知：获取车辆状态、路径点、计算误差和曲率"""
        state = self._get_vehicle_state()
        points = self._get_steering_points()
        
        if not state or not points:
            print("DEBUG: State or Points missing!") # 调试用
            return state, None

        # 计算横向误差
        lat_err = self.calculate_lateral_error(state['pos'], points)
        self.last_lateral_error = lat_err

        # 【新增】寻找离车最近的路径段，计算它的角度
        path_heading = self._get_path_heading(state['pos'], points)

        # 计算曲率
        curv = self.estimate_path_curvature(points, state['pos'])
        
        path_info = {
            'points': points,
            'error': lat_err,
            'curvature': curv,
            'path_heading': path_heading  # 注入路径航向
        }
        return state, path_info
    def _get_path_heading(self, pos, points):
        px, pz = pos[0], pos[2]
        min_dist = float('inf')
        best_dx, best_dz = 0.0, 0.0
        
        for i in range(len(points) - 1):
            p1, p2 = points[i], points[i+1]
            dist, _, _ = self.point_to_segment_distance_detailed(px, pz, p1[0], p1[2], p2[0], p2[2])
            if dist < min_dist:
                min_dist = dist
                # 记录最近路段的向量方向
                best_dx = p2[0] - p1[0]
                best_dz = p2[2] - p1[2]

        # --- 核心改进：根据 SCS 引擎的 RotationY 定义重新映射 ---
        # 在欧卡中，RotationY=0 通常对应 Z 轴的一个方向。
        # 我们使用 atan2(-dx, -dz) 往往能直接对齐 API 的 0 点。
        # 请尝试将参数改为 (-best_dx, -best_dz) 或者 (best_dz, best_dx)
        heading = math.atan2(-best_dx, -best_dz)
        
        # 归一化到 [-pi, pi]
        while heading > math.pi: heading -= 2 * math.pi
        while heading < -math.pi: heading += 2 * math.pi
        return heading
    def _get_raw_controller_steering(self):
        """尝试从控制器获取当前的物理转向输入"""
        if not self.controller:
            return 0.0
        for attr in ['steering', 'steer', 'steering_input']:
            val = getattr(self.controller, attr, None)
            if val is not None:
                return float(val)
        return 0.0

    def _get_vehicle_state(self):
        """从 API 获取并归一化车辆状态数据"""
        api_data = self.modules.TruckSimAPI.run()
        if not api_data or api_data in ["not connected", "error"]:
            return None
        
        try:
            placement = api_data.get("truckPlacement", {})
            raw_y = placement.get("rotationY", 0.0)
            heading = raw_y * 2 * math.pi
            if heading > math.pi: heading -= 2 * math.pi
            return {
                'pos': [placement['coordinateX'], placement['coordinateY'], placement['coordinateZ']],
                'speed': api_data.get("truckFloat", {}).get("speed", 0.0),
                'heading': heading,
                'game_time': api_data.get("gameTime", time_module.time())
            }
        except KeyError:
            return None

    def _get_steering_points(self):
        """获取并合并路径点"""
        pts = self.tags.steering_points
        if pts:
            pts = self.tags.merge(pts)
        return pts if pts and len(pts) >= 2 else None

    def _calculate_dt(self, current_time):
        """计算并平滑时间步长"""
        last_time = getattr(self, 'last_update_time', current_time)
        dt = max(0.01, min(current_time - last_time, 0.1))
        self.last_update_time = current_time
        return dt

    def _apply_safety_checks(self, error):
        """安全边界检查"""
        if abs(error) > 2.0:
            logging.warning(f"Lateral error {error:.2f}m too large. Disengaging.")
            try:
                from ETS2LA.Handlers.sounds import Play
                Play("warning")
            except: pass
            
            self.enabled = False
            self.tags.status = {"LateralController": False}
            self.calculated_steering = self.current_steering_input
            return False
        return True

    def _smooth_output(self, target, speed, error):
        """根据车速限制转向梯度的变化"""
        target = max(-1.0, min(1.0, target))
        prev = getattr(self, 'previous_steering_output', self.current_steering_input)
        
        speed_factor = min(1.0, speed / 20.0)
        err_factor = min(1.0, abs(error) / 2.0)
        max_change = 0.03 * (1 - 0.4 * speed_factor) * (1 + 0.5 * err_factor)
        
        actual_change = max(-max_change, min(max_change, target - prev))
        output = prev + actual_change
        
        self.previous_steering_output = output
        return output

    def _handle_inactive_mode(self, state, points):
        """当插件未启用时，仅更新 UI 所需的观测值"""
        self.calculated_steering = self.current_steering_input
        self.target_steering_angle = self.current_steering_input
        self.integral_error = 0.0
        if state and points:
            self.last_lateral_error = self.calculate_lateral_error(state['pos'], points)

    def _fallback_to_manual(self):
        """发生致命错误时的回退机制"""
        self.calculated_steering = self.current_steering_input
        self.last_lateral_error = 0
        self.kp, self.ki, self.kd = 0.8, 0.05, 0.1

    def run(self):
        """
        主运行循环
        """
        import logging
        logging.debug(f"Lateral Controller run method called. Enabled: {self.enabled}")

        # 更新输入数据
        self.update_inputs()

        # 执行控制算法
        self.control_algorithm()

        # 更新输出到游戏
        self.update_outputs()

        # 更新可视化状态
        self.update_visualization()

        # 添加调试信息
        logging.debug(f"Lateral Controller: Input={self.current_steering_input:.3f}, "
                     f"Output={self.calculated_steering:.3f}, "
                     f"Target={self.target_steering_angle:.3f}, "
                     f"Enabled={self.enabled}")

    def update_visualization(self):
        """
        更新可视化状态指示器
        """
        try:
            # 尝试获取ShowImage模块用于显示状态
            show_image = self.modules.ShowImage
            import numpy as np
            import cv2

            # 创建一个更大的基础图像以容纳所有图形
            base_img = np.zeros((550, 800, 3), dtype=np.uint8)  # 增加高度以容纳所有可视化元素

            # 根据激活状态设置颜色
            color = (0, 255, 0) if self.enabled else (100, 100, 100)  # 绿色表示激活，灰色表示未激活
            inactive_color = (100, 100, 100)

            # 绘制状态文本
            status_text = "LATERAL CONTROL: ACTIVE" if self.enabled else "LATERAL CONTROL: INACTIVE"
            font_scale = 0.7
            thickness = 2

            # 计算文本大小和位置
            text_size = cv2.getTextSize(status_text, cv2.FONT_HERSHEY_SIMPLEX, font_scale, thickness)[0]
            text_x = (base_img.shape[1] - text_size[0]) // 2
            text_y = 40

            # 绘制状态文本
            cv2.putText(base_img, status_text, (text_x, text_y),
                       cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, thickness, cv2.LINE_AA)

            # 绘制数值信息
            path_status = "NO PATH" if getattr(self, 'no_path_available', True) else "PATH OK"
            api_status = "API OK" if hasattr(self, 'last_lateral_error') and self.last_lateral_error is not None else "API N/A"
            # 检查API数据是否完整
            api_data_complete = (hasattr(self, 'current_speed') and
                                self.current_speed is not None and
                                hasattr(self, 'current_steering_input') and
                                self.current_steering_input is not None and
                                hasattr(self, 'calculated_steering') and
                                self.calculated_steering is not None)
            vehicle_pos_status = "POS OK" if api_data_complete else "POS N/A"
            # 获取横向偏差值
            lateral_error = getattr(self, 'last_lateral_error', 0)
            # 获取未来横向偏差信息
            future_errors = getattr(self, 'future_lateral_errors', [])
            avg_future_error = sum(future_errors) / len(future_errors) if future_errors else 0
            info_texts = [
                f"SPEED: {self.current_speed * 3.6:.1f} km/h" if self.current_speed else "SPEED: N/A",
                f"CURR ERR: {lateral_error:.2f}m",  # 显示当前横向偏差
                f"CTRL MODE: {self.choosed_controller} | {path_status} | {api_status} | {vehicle_pos_status}"  # 显示控制模式、路径状态、API状态和车辆位置状态
            ]

            for i, info_text in enumerate(info_texts):
                cv2.putText(base_img, info_text, (20, 80 + i*35),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, color if self.enabled else inactive_color, 1, cv2.LINE_AA)

            # 初始化历史数据存储（如果尚未初始化）
            if not hasattr(self, 'history_data'):
                self.history_data = {
                    'timestamps': [],
                    'lateral_errors': [],
                    'steering_outputs': [],
                    'steering_targets': []
                }

            # 添加当前数据到历史记录
            current_time = time.time()
            self.history_data['timestamps'].append(current_time)
            self.history_data['lateral_errors'].append(getattr(self, 'last_lateral_error', 0))
            self.history_data['steering_outputs'].append(self.calculated_steering)
            self.history_data['steering_targets'].append(self.target_steering_angle)

            # 清理超过10秒的历史数据
            cutoff_time = current_time - 10.0
            while self.history_data['timestamps'] and self.history_data['timestamps'][0] < cutoff_time:
                self.history_data['timestamps'].pop(0)
                self.history_data['lateral_errors'].pop(0)
                self.history_data['steering_outputs'].pop(0)
                self.history_data['steering_targets'].pop(0)

            # 绘制横向误差和控制量变化曲线图
            chart_x = 20
            chart_y = 180  # 向上移动，因为移除了转向输入/输出可视化条
            chart_width = 560
            chart_height = 100

            # 绘制图表背景
            cv2.rectangle(base_img, (chart_x, chart_y), (chart_x + chart_width, chart_y + chart_height), (40, 40, 40), -1)
            cv2.rectangle(base_img, (chart_x, chart_y), (chart_x + chart_width, chart_y + chart_height), (80, 80, 80), 1)

            # 添加图表标题
            cv2.putText(base_img, "LATERAL ERROR & STEERING HISTORY (10s)", (chart_x + 10, chart_y + 15),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1, cv2.LINE_AA)

            # 如果有足够的历史数据，绘制曲线
            if len(self.history_data['timestamps']) > 1:
                # 计算时间范围和值范围
                time_min = min(self.history_data['timestamps'])
                time_max = max(self.history_data['timestamps'])
                time_range = time_max - time_min if time_max != time_min else 1

                # 为横向误差和转向值分别计算范围
                error_values = self.history_data['lateral_errors']
                error_min = min(error_values)
                error_max = max(error_values)
                error_range = error_max - error_min if error_max != error_min else 1

                steering_values = self.history_data['steering_outputs'] + self.history_data['steering_targets']
                steering_min = min(steering_values)
                steering_max = max(steering_values)
                steering_range = steering_max - steering_min if steering_max != steering_min else 1

                # 绘制横向误差曲线（蓝色）
                for i in range(1, len(self.history_data['timestamps'])):
                    # 计算前一个点的坐标
                    prev_time = self.history_data['timestamps'][i-1]
                    prev_error = self.history_data['lateral_errors'][i-1]

                    x1 = int(chart_x + 5 + ((prev_time - time_min) / time_range) * (chart_width - 10))
                    y1 = int(chart_y + chart_height - 20 - ((prev_error - error_min) / error_range) * (chart_height - 30))

                    # 计算当前点的坐标
                    curr_time = self.history_data['timestamps'][i]
                    curr_error = self.history_data['lateral_errors'][i]

                    x2 = int(chart_x + 5 + ((curr_time - time_min) / time_range) * (chart_width - 10))
                    y2 = int(chart_y + chart_height - 20 - ((curr_error - error_min) / error_range) * (chart_height - 30))

                    cv2.line(base_img, (x1, y1), (x2, y2), (255, 100, 50), 1)  # 蓝色表示横向误差

                # 绘制转向输出曲线（绿色）
                for i in range(1, len(self.history_data['timestamps'])):
                    # 计算前一个点的坐标
                    prev_time = self.history_data['timestamps'][i-1]
                    prev_steering = self.history_data['steering_outputs'][i-1]

                    x1 = int(chart_x + 5 + ((prev_time - time_min) / time_range) * (chart_width - 10))
                    y1 = int(chart_y + chart_height - 20 - ((prev_steering - steering_min) / steering_range) * (chart_height - 30))

                    # 计算当前点的坐标
                    curr_time = self.history_data['timestamps'][i]
                    curr_steering = self.history_data['steering_outputs'][i]

                    x2 = int(chart_x + 5 + ((curr_time - time_min) / time_range) * (chart_width - 10))
                    y2 = int(chart_y + chart_height - 20 - ((curr_steering - steering_min) / steering_range) * (chart_height - 30))

                    cv2.line(base_img, (x1, y1), (x2, y2), (50, 200, 50), 1)  # 绿色表示转向输出

                # 绘制转向目标曲线（红色）
                for i in range(1, len(self.history_data['timestamps'])):
                    # 计算前一个点的坐标
                    prev_time = self.history_data['timestamps'][i-1]
                    prev_target = self.history_data['steering_targets'][i-1]

                    x1 = int(chart_x + 5 + ((prev_time - time_min) / time_range) * (chart_width - 10))
                    y1 = int(chart_y + chart_height - 20 - ((prev_target - steering_min) / steering_range) * (chart_height - 30))

                    # 计算当前点的坐标
                    curr_time = self.history_data['timestamps'][i]
                    curr_target = self.history_data['steering_targets'][i]

                    x2 = int(chart_x + 5 + ((curr_time - time_min) / time_range) * (chart_width - 10))
                    y2 = int(chart_y + chart_height - 20 - ((curr_target - steering_min) / steering_range) * (chart_height - 30))

                    cv2.line(base_img, (x1, y1), (x2, y2), (50, 50, 255), 1)  # 红色表示转向目标

                # 添加图例
                cv2.putText(base_img, "ERR", (chart_x + 10, chart_y + chart_height - 5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 100, 50), 1, cv2.LINE_AA)  # 蓝色文字
                cv2.putText(base_img, "OUT", (chart_x + 60, chart_y + chart_height - 5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (50, 200, 50), 1, cv2.LINE_AA)  # 绿色文字
                cv2.putText(base_img, "TGT", (chart_x + 110, chart_y + chart_height - 5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (50, 50, 255), 1, cv2.LINE_AA)  # 红色文字

            # 不再绘制路径可视化，只保留历史曲线图
            # 路径可视化已移除，以避免与历史曲线图重叠
            # 现在在历史曲线图下方添加车辆和路径的简化可视化
            path_viz_x = 20
            path_viz_y = 300  # 将Y坐标向下移动，但现在历史曲线图已上移，所以这里也相应调整
            path_viz_width = 760
            path_viz_height = 200  # 增加高度以更好地显示路径

            # 绘制车辆和路径可视化背景
            cv2.rectangle(base_img, (path_viz_x, path_viz_y),
                         (path_viz_x + path_viz_width, path_viz_y + path_viz_height), (30, 30, 30), -1)

            # 添加标题
            cv2.putText(base_img, "VEHICLE & PATH VISUALIZATION (Vehicle-Centered)", (path_viz_x + 10, path_viz_y + 20),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)

            # 尝试获取车辆位置和路径数据进行可视化
            try:
                api_data = self.modules.TruckSimAPI.run()
                if api_data and api_data != "not connected" and api_data != "error checking API status":
                    # 获取车辆位置和朝向
                    vehicle_pos = [
                        api_data["truckPlacement"]["coordinateX"],
                        api_data["truckPlacement"]["coordinateZ"]
                    ]

                    # 获取车辆朝向（弧度）
                    vehicle_heading = api_data["truckPlacement"]["rotationY"] * math.pi

                    # 获取路径点数据
                    steering_points = self.tags.steering_points
                    if steering_points:
                        steering_points = self.tags.merge(steering_points)
                        if steering_points and len(steering_points) >= 2:
                            # 创建一个简化的可视化，以车辆为中心并考虑车辆朝向
                            center_x = path_viz_x + path_viz_width // 2
                            center_z = path_viz_y + path_viz_height // 2 + 30  # 偏移标题区域

                            # 定义缩放因子，将实际坐标转换为屏幕坐标
                            scale_factor = 4  # 每米对应4个像素（可调整）

                            # 绘制路径（相对于车辆坐标系，考虑车辆朝向）
                            for i in range(len(steering_points) - 1):
                                pt1 = steering_points[i]
                                pt2 = steering_points[i + 1]

                                if len(pt1) >= 3 and len(pt2) >= 3:
                                    # 计算相对于车辆的原始坐标
                                    raw_rel_x1 = pt1[0] - vehicle_pos[0]
                                    raw_rel_z1 = pt1[2] - vehicle_pos[1]
                                    raw_rel_x2 = pt2[0] - vehicle_pos[0]
                                    raw_rel_z2 = pt2[2] - vehicle_pos[1]

                                    # 应用车辆朝向的逆变换，将路径点转换到车辆坐标系
                                    # 这样车辆前方为Y轴正方向，右侧为X轴正方向
                                    cos_h = math.cos(-vehicle_heading)  # 使用负角度进行逆变换
                                    sin_h = math.sin(-vehicle_heading)

                                    # 变换第一个点
                                    rel_x1 = (raw_rel_x1 * cos_h - raw_rel_z1 * sin_h) * scale_factor
                                    rel_z1 = (raw_rel_x1 * sin_h + raw_rel_z1 * cos_h) * scale_factor

                                    # 变换第二个点
                                    rel_x2 = (raw_rel_x2 * cos_h - raw_rel_z2 * sin_h) * scale_factor
                                    rel_z2 = (raw_rel_x2 * sin_h + raw_rel_z2 * cos_h) * scale_factor

                                    # 检查点是否在可视区域内（±100米，±50米）
                                    if abs(rel_x1) <= 100 * scale_factor and abs(rel_z1) <= 50 * scale_factor and \
                                       abs(rel_x2) <= 100 * scale_factor and abs(rel_z2) <= 50 * scale_factor:
                                        x1 = int(center_x + rel_x1)
                                        z1 = int(center_z + rel_z1)
                                        x2 = int(center_x + rel_x2)
                                        z2 = int(center_z + rel_z2)

                                        cv2.line(base_img, (x1, z1), (x2, z2), (0, 255, 255), 2)  # 黄色路径

                            # 绘制车辆位置（在中心）
                            veh_x = center_x
                            veh_z = center_z

                            # 绘制车辆（红色圆圈）
                            cv2.circle(base_img, (veh_x, veh_z), 8, (50, 50, 255), -1)  # 红色车辆
                            cv2.circle(base_img, (veh_x, veh_z), 10, (100, 100, 255), 2)  # 红色圆圈边框

                            # 添加标签
                            cv2.putText(base_img, "VEHICLE", (veh_x - 20, veh_z - 12),
                                       cv2.FONT_HERSHEY_SIMPLEX, 0.4, (50, 50, 255), 1, cv2.LINE_AA)

                            # 不再绘制车辆朝向箭头，仅显示车辆位置
                        else:
                            cv2.putText(base_img, "INSUFFICIENT PATH POINTS FOR VISUALIZATION", (path_viz_x + 10, path_viz_y + 60),
                                       cv2.FONT_HERSHEY_SIMPLEX, 0.4, (100, 100, 100), 1, cv2.LINE_AA)
                    else:
                        cv2.putText(base_img, "NO PATH DATA AVAILABLE FOR VISUALIZATION", (path_viz_x + 10, path_viz_y + 60),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.4, (100, 100, 100), 1, cv2.LINE_AA)
                else:
                    cv2.putText(base_img, "API DATA UNAVAILABLE FOR VISUALIZATION", (path_viz_x + 10, path_viz_y + 40),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (100, 100, 100), 1, cv2.LINE_AA)
            except Exception as e:
                cv2.putText(base_img, f"VISUALIZATION ERROR: {str(e)[:40]}", (path_viz_x + 10, path_viz_y + 40),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (100, 100, 100), 1, cv2.LINE_AA)

            # 直接使用基础图像显示，而不是叠加层
            show_image.run(base_img, "Lateral Controller Status")

        except Exception as e:
            # 如果ShowImage模块不可用，记录警告但不影响主要功能
            import logging
            logging.warning(f"Lateral Controller: ShowImage module not available for visualization: {e}")

        # 同时更新AR数据（如果AR插件可用）
        try:
            # 更新标签，这样AR插件可以显示状态
            self.tags.lateral_controller_status = {
                "enabled": self.enabled,
                "current_speed": self.current_speed * 3.6 if self.current_speed else 0,  # km/h
                "current_steering_input": self.current_steering_input,
                "calculated_steering": self.calculated_steering,
                "target_steering_angle": self.target_steering_angle,
                "lateral_error": getattr(self, 'last_lateral_error', 0),  # 最后一次横向误差
                "kp": getattr(self, 'kp', 0.8),  # 当前P参数
                "ki": getattr(self, 'ki', 0.05),  # 当前I参数
                "kd": getattr(self, 'kd', 0.1),  # 当前D参数
                "integral_error": getattr(self, 'integral_error', 0),  # 当前积分误差
                "derivative_error": getattr(self, 'filtered_derivative', 0),  # 当前微分误差
                "path_available": not getattr(self, 'no_path_available', True),  # 路径是否可用
                "api_available": hasattr(self, 'last_lateral_error') and self.last_lateral_error is not None,  # API是否可用
                "timestamp": __import__('time').time()
            }
        except Exception as e:
            import logging
            logging.warning(f"Lateral Controller: Error updating AR tags: {e}")

    @events.on("toggle_lateral_control")
    def on_toggle_lateral_control(self, event_object, state: bool):
        """
        切换横向控制的事件处理器
        """
        import logging
        logging.info(f"Lateral Controller toggle event received with state: {state}")
        print(f"[Lateral Controller] Toggle event received with state: {state}")

        # 只在按键按下时切换状态，忽略按键释放事件
        if state:
            self.enabled = not self.enabled
            self.tags.status = {"LateralController": self.enabled}

            if self.enabled:
                # 核心修复：激活瞬间同步所有状态，防止“第一帧跳变”
                # 我们需要先感知一下当前环境才能同步
                state_data, path_info = self._sense_environment()
                if state_data and path_info:
                    self.algo.sync_state(self.current_steering_input, state_data, path_info)
                
                try:
                    from ETS2LA.Handlers.sounds import Play
                    Play("engage")
                except: pass