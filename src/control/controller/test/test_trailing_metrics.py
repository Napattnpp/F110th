from types import SimpleNamespace

import pytest

from controller.controller_manager import Controller


class CapturePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def make_manager(state, opponent):
    manager = object.__new__(Controller)
    manager.state = state
    manager.opponent = opponent
    manager.gap_data = CapturePublisher()
    manager.create_pid_msg = lambda *values: values
    return manager


def test_trailing_metrics_publish_only_with_valid_trailing_data():
    manager = make_manager("TRAILING", [7.5, 0.0, 2.0, False, True])
    controller = SimpleNamespace(
        gap_should=1.5,
        gap=2.0,
        gap_error=-0.5,
        v_diff=0.2,
        i_gap=0.0,
        trailing_command=2.8,
    )

    manager.publish_trailing_metrics(controller)

    assert manager.gap_data.messages == [(1.5, 2.0, -0.5, 0.2, 0.0, 2.8)]


@pytest.mark.parametrize(
    "state, opponent",
    [("GB_TRACK", [7.5, 0.0, 2.0, False, True]), ("TRAILING", None)],
)
def test_trailing_metrics_do_not_publish_outside_trailing(state, opponent):
    manager = make_manager(state, opponent)
    controller = SimpleNamespace(
        gap_should=1.5,
        gap=2.0,
        gap_error=-0.5,
        v_diff=0.2,
        i_gap=0.0,
        trailing_command=2.8,
    )

    manager.publish_trailing_metrics(controller)

    assert manager.gap_data.messages == []
