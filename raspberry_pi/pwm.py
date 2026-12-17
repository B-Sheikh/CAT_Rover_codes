"""Minimum running effort; explicit zero always remains a stop."""
MIN_PWM = 200


def running_pwm(value):
    return 0 if value == 0 else (1 if value > 0 else -1)*max(MIN_PWM, abs(value))
