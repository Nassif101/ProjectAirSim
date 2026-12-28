"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests that several threads can use a client. Callbacks run in another one than the
program itself.
"""
from concurrent.futures import ThreadPoolExecutor

import msgpack
import pynng
import pytest

from projectairsim import ProjectAirSimClient

pytestmark = pytest.mark.offline

ADDRESS = "inproc://test_client_threads"


def answer(simulator, count):
    """Sends back what was asked"""
    for _ in range(count):
        request = msgpack.unpackb(simulator.recv())
        simulator.send(msgpack.packb({"result": request["params"]}))


def test_threads_can_ask_at_the_same_time():
    client = ProjectAirSimClient()
    client.request_id = client.request_id_generator()

    def ask(thread):
        return [client.request({"method": "/Sim/Echo", "params": [thread, i], "version": 1.0})
                for i in range(200)]

    with pynng.Rep0(listen=ADDRESS, recv_timeout=2000) as simulator, pynng.Req0(
            dial=ADDRESS, recv_timeout=2000) as client.socket_services:
        with ThreadPoolExecutor() as threads:
            threads.submit(answer, simulator, 600)
            for thread, answers in enumerate(threads.map(ask, range(3))):
                assert answers == [[thread, i] for i in range(200)]
