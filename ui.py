from ETS2LA.UI import (
    ETS2LAPage,
    ETS2LAPageLocation,
    styles,
    TitleAndDescription,
    Container,
    CheckboxWithTitleDescription,
    SliderWithTitleDescription,
    InputWithTitleDescription,
    ComboboxWithTitleDescription,
    Text,
)
from Plugins.LateralController.settings import settings
from ETS2LA.Utils.translator import _


class LateralControllerSettingsPage(ETS2LAPage):
    url = "/settings/lateralcontroller"
    location = ETS2LAPageLocation.SETTINGS
    title = _("Lateral Controller")
    refresh_rate = -1

    def handle_enabled(self, *args):
        if args:
            value = args[0]
        else:
            value = not settings.enabled
        settings.enabled = value

    def handle_activation_key(self, value):
        settings.activation_key = value

    def handle_max_steering_angle(self, value):
        if isinstance(value, str):
            value = float(value)
        settings.max_steering_angle = value

    def handle_steering_sensitivity(self, value):
        if isinstance(value, str):
            value = float(value)
        settings.steering_sensitivity = value

    def handle_response_time(self, value):
        if isinstance(value, str):
            value = float(value)
        settings.response_time = value

    def handle_show_debug_info(self, *args):
        if args:
            value = args[0]
        else:
            value = not settings.show_debug_info
        settings.show_debug_info = value

    def render(self):
        TitleAndDescription(
            title=_("Lateral Controller"),
            description=_(
                "Lateral Controller for lane keeping assistance with customizable control algorithm."
            ),
        )

        with Container(styles.FlexVertical() + styles.Gap("24px")):
            CheckboxWithTitleDescription(
                title=_("Enable Lateral Controller"),
                description=_("Enable the lateral control system"),
                changed=self.handle_enabled,
                default=settings.enabled,
            )

            InputWithTitleDescription(
                title=_("Activation Key"),
                description=_("Key to toggle lateral control on/off"),
                default=settings.activation_key,
                changed=self.handle_activation_key,
            )

            SliderWithTitleDescription(
                title=_("Max Steering Angle"),
                description=_("Maximum steering angle in radians"),
                min=0.0,
                max=1.0,
                step=0.01,
                default=settings.max_steering_angle,
                changed=self.handle_max_steering_angle,
                suffix=" rad",
            )

            SliderWithTitleDescription(
                title=_("Steering Sensitivity"),
                description=_("Sensitivity multiplier for steering input"),
                min=0.1,
                max=3.0,
                step=0.01,
                default=settings.steering_sensitivity,
                changed=self.handle_steering_sensitivity,
            )

            SliderWithTitleDescription(
                title=_("Response Time"),
                description=_("Time constant for steering response in seconds"),
                min=0.01,
                max=1.0,
                step=0.01,
                default=settings.response_time,
                changed=self.handle_response_time,
                suffix=" s",
            )

            CheckboxWithTitleDescription(
                title=_("Show Debug Info"),
                description=_("Display debugging information on screen"),
                changed=self.handle_show_debug_info,
                default=settings.show_debug_info,
            )