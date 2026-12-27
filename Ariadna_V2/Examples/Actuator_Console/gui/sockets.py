"""Which socket on the Ariadna V2 board a PCA9685 channel comes out on.

S9..S15 run BACKWARDS (S9 = channel 15 ... S15 = channel 9), so the number
printed on the board is not the channel there. test/sockets_test.py checks
this against the board's netlist.
"""


def socket_label(ch: int) -> str:
    if 1 <= ch <= 8:
        return f"S{ch}"
    if 9 <= ch <= 15:
        return f"S{24 - ch}"
    return "—"                      # channel 0 is not brought out


def socket_number(ch: int) -> int:
    """The number printed on the board: S<n>. 0 for a channel without a socket."""
    return ch if 0 <= ch <= 8 else 24 - ch


def channel_of(socket: int) -> int:
    """Inverse of socket_number()."""
    return socket if socket <= 8 else 24 - socket
