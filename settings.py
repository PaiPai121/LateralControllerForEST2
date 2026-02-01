from ETS2LA.Settings import ETS2LASettings
from ETS2LA.Utils.translator import _

class LateralControllerSettings(ETS2LASettings):
    # 基本设置
    enabled: bool = True
    activation_key: str = "p"

    # 控制参数（预留，供后续控制算法使用）
    max_steering_angle: float = 0.5
    steering_sensitivity: float = 1.0
    response_time: float = 0.1

    # 调试选项
    show_debug_info: bool = False
    debug_line_color: tuple = (0, 255, 0)

settings = LateralControllerSettings("LateralController")