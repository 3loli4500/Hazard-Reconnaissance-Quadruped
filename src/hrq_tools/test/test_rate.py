import math

from hrq_tools.rate import average_rate, rate_ok


def test_steady_20hz():
    stamps = [i * 0.05 for i in range(101)]
    assert math.isclose(average_rate(stamps), 20.0)


def test_too_few_messages():
    assert average_rate([]) == 0.0
    assert average_rate([1.0]) == 0.0


def test_no_time_passed():
    assert average_rate([2.0, 2.0, 2.0]) == 0.0


def test_irregular_arrivals_use_first_and_last():
    assert math.isclose(average_rate([0.0, 0.01, 0.5, 1.0]), 3.0)


def test_threshold_is_inclusive():
    assert rate_ok(15.0, 15.0)
    assert rate_ok(15.1, 15.0)
    assert not rate_ok(14.99, 15.0)
