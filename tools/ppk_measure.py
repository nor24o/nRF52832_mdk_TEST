import sys
import socket


def send_cmd(cmd_str, timeout=30.0):
    s = socket.create_connection(("127.0.0.1", 19876), timeout=timeout)
    s.sendall((cmd_str + "\n").encode("utf-8"))
    data = s.recv(4096).decode("utf-8").strip()
    s.close()
    return data


if __name__ == "__main__":
    cmd = " ".join(sys.argv[1:]) if len(sys.argv) > 1 else "measure 2.0"
    print(send_cmd(cmd))
