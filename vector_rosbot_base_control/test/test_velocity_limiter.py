from vector_rosbot_base_control.velocity_limiter import clamp


def test_clamp_inside_range():
    assert clamp(0.2, -1.0, 1.0) == 0.2


def test_clamp_limits_and_invalid_input():
    assert clamp(2.0, -1.0, 1.0) == 1.0
    assert clamp(-2.0, -1.0, 1.0) == -1.0
    assert clamp(float("nan"), -1.0, 1.0) == 0.0
