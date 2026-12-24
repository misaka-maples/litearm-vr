"""Stable decoded fault identifiers and human-readable SDK explanations."""

from .errors import ValidationError

_DESCRIPTIONS = {
    "hand_layer_stall": "手层堵转",
    "actuator_layer_stall": "执行器层堵转",
    "over_current": "过流",
    "over_temperature": "过温",
    "actuator_abnormal": "执行器异常",
    "actuator_offline": "执行器离线",
    "actuator_reconnected": "执行器重新上线（通信不稳定）",
    "load_overload": "负载过载",
    "magnetic_encoder_abnormal": "磁编码器异常",
    "voltage_abnormal": "电压异常（协议可能不区分过压与欠压）",
    "mcu_over_temperature": "MCU 过温",
    "motor_over_temperature": "电机过温",
    "overload_2": "二级过载",
    "overload_1": "一级过载",
    "phase_a_over_current": "A 相过流",
    "phase_c_over_current": "C 相过流",
    "phase_b_over_current": "B 相过流",
    "motor_communication_abnormal": "电机通信异常",
    "soft_rotor_lock": "软件判断过流",
    "motor_self_test_abnormal": "电机自检异常",
    "motor_stall": "电机异常（失速）",
    "motor_rotor_lock": "电机堵转",
    "unknown_fault": "设备报告了协议未定义的故障位",
    "unknown_status": "该型号的故障状态尚无可靠协议解释",
}

FAULT_FLAGS = tuple(
    name for name in _DESCRIPTIONS if name not in {"unknown_fault", "unknown_status"}
)


def describe_fault(code: str) -> str:
    """Explain a decoded identifier without exposing or guessing raw bits."""
    try:
        return _DESCRIPTIONS[code]
    except (KeyError, TypeError) as error:
        raise ValidationError(f"unknown decoded fault identifier: {code!r}") from error


__all__ = ["describe_fault"]
