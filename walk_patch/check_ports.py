import socket

for port in (17531, 17532):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.bind(("127.0.0.1", port))
        except OSError as exc:
            raise SystemExit(
                f"STOP: UDP {port} is occupied: {exc}"
            )

    print(f"PASS: UDP {port} available")
