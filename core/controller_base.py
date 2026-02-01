from abc import ABC, abstractmethod

class LateralControllerBase(ABC):
    @abstractmethod
    def solve(self, state: dict, path: list, dt: float) -> float:
        """
        计算转向指令
        :param state: 车辆状态 (x, z, heading, velocity, current_steering)
        :param path: 路径点列表
        :param dt: 时间步长
        :return: 转向输出 [-1.0, 1.0]
        """
        pass

    @abstractmethod
    def reset(self):
        """重置内部状态（如积分项、缓存等）"""
        pass