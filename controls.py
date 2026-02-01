from ETS2LA.Controls import ControlEvent
from ETS2LA.Utils.translator import _

# Toggle lateral control on/off
toggle_lateral_control = ControlEvent(
    "toggle_lateral_control",
    _("Toggle Lateral Control"),
    "button",
    description=_("Activates or deactivates the lateral controller for lane keeping assistance."),
    default="p",  # 设置默认按键为P
)