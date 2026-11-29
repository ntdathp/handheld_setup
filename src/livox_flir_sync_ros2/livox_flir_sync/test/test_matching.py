"""Regression checks for matching despite USB ordering and dropped frames."""
import pytest
from livox_flir_sync.matching import CameraMatcher, Trigger
from livox_flir_sync.protocol import EventClock


def triggers():
    clock = EventClock(7, 1794270000)
    clock.accept(['P', '7', '0', '0', '1000000'])
    result = []
    for index in range(5):
        row = clock.accept(['T', '7', str(index), '0', str(1000000 + index * 100000)])
        result.append(Trigger(row[2], row[3], row[4], row[5]))
    return result


def test_missing_image_keeps_correct_trigger_timestamp():
    events = triggers()
    matcher = CameraMatcher(4000000000)
    assert matcher.match(5000000000, events).index == 0
    # Frame for trigger 1 is lost: next image must retain trigger 2's epoch.
    event = matcher.match(5200000000, events)
    assert event.index == 2
    assert event.stamp_ns == 1794270000200000000


def test_image_before_usb_metadata_can_be_retried():
    matcher = CameraMatcher(4000000000)
    assert matcher.match(5000000000, []) is None
    assert matcher.match(5000000000, triggers()).index == 0


def test_bad_phase_or_clock_reset_is_rejected():
    matcher = CameraMatcher(4000000000)
    assert matcher.match(5050000000, triggers()) is None
    assert matcher.match(5000000000, triggers()).index == 0
    with pytest.raises(ValueError, match='non-monotonic'):
        matcher.match(5000000000, triggers())
