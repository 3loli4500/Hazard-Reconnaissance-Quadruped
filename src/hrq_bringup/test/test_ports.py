"""Tests for hrq_bringup.ports."""

import socket

from hrq_bringup.ports import port_is_free


def test_port_in_use_is_reported():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
        server.bind(('127.0.0.1', 0))
        server.listen()
        port = server.getsockname()[1]
        assert not port_is_free('127.0.0.1', port)
    assert port_is_free('127.0.0.1', port)
