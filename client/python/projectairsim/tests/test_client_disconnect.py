"""
Copyright (C) 2026 IAMAI CONSULTING CORP
MIT License.
Tests how the client ends if the simulator has stopped answering
"""

import pynng
import pytest

from projectairsim import ProjectAirSimClient

pytestmark = pytest.mark.offline


class SilentSocket:
    def __init__(self):
        self.sent = 0
        self.is_open = True

    def send(self, _):
        self.sent += 1

    def recv_msg(self):
        assert self.sent < 5, "It asks again and again"
        raise pynng.exceptions.Timeout("No answer", 5)

    def close(self):
        self.is_open = False


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.socket_topics, client.socket_services = SilentSocket(), SilentSocket()
    client.request_id = client.request_id_generator()
    return client


def test_disconnect_ends_if_nobody_answers(client):
    client.disconnect()
    assert client.socket_services.sent == 1
    assert not client.socket_topics.is_open
    assert not client.socket_services.is_open


def test_a_request_without_an_answer_disconnects(client):
    with pytest.raises(RuntimeError, match="/Sim/GetBuildCommitHash"):
        client.get_build_commit_hash()
    assert client.socket_services.sent == 1  # each further one takes minutes
    assert not client.socket_services.is_open
