"""
Copyright (C) Microsoft Corporation. 
Copyright (C) 2025 IAMAI CONSULTING CORP
MIT License.
Pytest end-end test script for base ProjectAirSim client functionality
"""

import time

import pytest

from projectairsim import ProjectAirSimClient


@pytest.fixture(scope="class")
def robo():
    class ProjectAirSim:
        client = ProjectAirSimClient()

    robo_obj = ProjectAirSim()
    yield robo_obj

    print("\nTeardown client...")
    robo_obj.client.disconnect()


class TestClientBase:
    def test_connect(self, robo):
        assert robo.client.state is False
        robo.client.connect()
        assert robo.client.state is True
        assert len(robo.client.socket_topics.dialers) > 0

    def test_an_error_in_a_callback_does_not_stop_the_messages(self, robo):
        received = []

        def fail(_, message):
            received.append(message)
            raise ValueError("An error in the program of the user")

        robo.client.get_topic_info()
        clock = next(topic for topic in robo.client.topics if topic.endswith("/clock"))
        robo.client.subscribe(clock, fail)
        end = time.time() + 5
        while len(received) < 2 and time.time() < end:
            time.sleep(0.01)
        robo.client.unsubscribe(clock)
        assert len(received) >= 2

    def test_disconnect(self, robo):
        robo.client.disconnect()
        assert len(robo.client.subs) == 0
        assert robo.client.state is False
        assert len(robo.client.socket_topics.dialers) == 0
        robo.client.connect() # needed if the client will be teared down.

pytestmark = pytest.mark.runtime
