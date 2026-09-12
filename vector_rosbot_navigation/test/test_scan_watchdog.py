import pytest

from vector_rosbot_navigation.scan_watchdog import scans_are_fresh


@pytest.mark.parametrize("stamps", [[], [None], [9.9, None], [9.0, 9.9], [10.1]])
def test_missing_stale_or_future_source_blocks_motion(stamps):
    assert not scans_are_fresh(10.0, stamps, 0.2)


def test_all_required_sources_must_recover_after_clock_reset():
    assert scans_are_fresh(10.0, [9.9, 9.95], 0.2)
    assert not scans_are_fresh(0.1, [9.9, 9.95], 0.2)
    assert not scans_are_fresh(0.1, [0.05, 9.95], 0.2)
    assert scans_are_fresh(0.1, [0.05, 0.08], 0.2)
