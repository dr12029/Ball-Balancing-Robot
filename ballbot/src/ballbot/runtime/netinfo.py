# src/ballbot/runtime/netinfo.py
"""Small helpers to find the Pi's address on the Wi-Fi network (stdlib only)."""

import socket
import subprocess


def lan_ips() -> list[str]:
    """Return the Pi's IPv4 addresses on the local network (best effort)."""
    ips: list[str] = []

    # 1) Ask the kernel which interface it would use to reach "outside".
    #    UDP connect() sends no packets; it only picks a route.
    for probe in ("8.8.8.8", "192.168.0.1", "10.0.0.1"):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.settimeout(0.2)
            s.connect((probe, 80))
            ip = s.getsockname()[0]
            s.close()
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
                break
        except Exception:
            continue

    # 2) Fall back to `hostname -I` (lists every address on Raspberry Pi OS).
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=1.0).stdout
        for ip in out.split():
            if "." in ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass

    return ips


def stream_urls(port: int) -> list[str]:
    """URLs a laptop on the same Wi-Fi can open."""
    urls = [f"http://{ip}:{port}" for ip in lan_ips()]
    try:
        urls.append(f"http://{socket.gethostname()}.local:{port}")
    except Exception:
        pass
    return urls
