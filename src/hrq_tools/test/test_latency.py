from hrq_tools.latency import passes, summarize


def test_summarize():
    s = summarize([10.0, 30.0, 20.0])
    assert s == {'count': 3, 'min': 10.0, 'median': 20.0, 'max': 30.0}


def test_summarize_empty():
    assert summarize([])['count'] == 0


def test_passes_uses_worst_case_inclusive():
    assert passes([50.0, 100.0], 2, 100.0)
    assert not passes([50.0, 100.1], 2, 100.0)


def test_missing_trial_fails():
    assert not passes([10.0], 2, 100.0)


def test_no_trials_fails():
    assert not passes([], 0, 100.0)
