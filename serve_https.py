import http.server
import os
import socket
import ssl
import subprocess
import sys

PORT = 8443
ROOT = os.path.dirname(os.path.abspath(__file__))
os.chdir(ROOT)

CERT_DIR = os.path.join(ROOT, ".tls")
os.makedirs(CERT_DIR, exist_ok=True)
CERT_FILE = os.path.join(CERT_DIR, "cert.pem")
KEY_FILE = os.path.join(CERT_DIR, "key.pem")


def get_lan_ips():
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.append(s.getsockname()[0])
        s.close()
    except Exception:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips or ["127.0.0.1"]


def ensure_cert():
    if os.path.exists(CERT_FILE) and os.path.exists(KEY_FILE):
        return
    openssl_candidates = [
        r"C:\Program Files\Git\usr\bin\openssl.exe",
        "openssl",
    ]
    openssl_bin = next((p for p in openssl_candidates if os.path.exists(p) or p == "openssl"), "openssl")
    subprocess.run(
        [
            openssl_bin, "req", "-x509", "-newkey", "rsa:2048",
            "-keyout", KEY_FILE, "-out", CERT_FILE,
            "-days", "3650", "-nodes",
            "-subj", "/CN=BoxVibroScanner"
        ],
        check=True,
    )


def main():
    ensure_cert()
    ips = get_lan_ips()
    print("=" * 64)
    print("  盒内声振层析仪 - 手机真机 HTTPS 硬件传感服务已启动 (零下载即开即用)")
    print("=" * 64)
    print("\n请确保【Android 手机】与【本电脑】连接同一 Wi-Fi（或手机开热点给电脑），")
    print("在手机 Chrome / Edge 浏览器输入以下任一地址打开：\n")
    for ip in ips:
        print(f"   👉  https://{ip}:{PORT}/mobile_app.html")
    print("\n提示：首次打开自签名 HTTPS 页面时，点击浏览器【高级】->【继续前往】即可解锁")
    print("      线性马达震动、48kHz 无损麦克风、扫频声呐与高频 6 轴陀螺仪权限！")
    print("=" * 64)

    server = http.server.ThreadingHTTPServer(("0.0.0.0", PORT), http.server.SimpleHTTPRequestHandler)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(certfile=CERT_FILE, keyfile=KEY_FILE)
    server.socket = ctx.wrap_socket(server.socket, server_side=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n服务已停止。")


if __name__ == "__main__":
    main()
