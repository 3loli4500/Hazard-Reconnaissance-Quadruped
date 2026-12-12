"""Check that a server port is free, so a clash is reported instead of a silent crash."""

import errno
import socket


def port_is_free(address: str, port: int) -> bool:
    """Return False if another program already listens on address:port."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind((address, port))
        except OSError as error:
            if error.errno == errno.EADDRINUSE:
                return False
            raise
    return True
