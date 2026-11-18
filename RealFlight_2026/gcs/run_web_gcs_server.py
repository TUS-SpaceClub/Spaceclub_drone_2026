#!/usr/bin/env python3
"""
run_web_gcs_server.py — Local HTTP Server for NTM Mobile Web GCS
Serves drone_web_gcs.html locally so you can open it on PC or smartphone on the same Wi-Fi.
"""

import http.server
import socketserver
import socket
import os

PORT = 8000
DIRECTORY = os.path.dirname(os.path.abspath(__file__))

def get_local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"

class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=DIRECTORY, **kwargs)

def main():
    local_ip = get_local_ip()
    print("=" * 65)
    print("  🛸 NTM DRONE MOBILE WEB GCS SERVER STARTED")
    print("=" * 65)
    print(f"\n[PC Browser URL]:")
    print(f"  👉 http://localhost:{PORT}/drone_web_gcs.html")
    print(f"\n[Smartphone on Same Wi-Fi URL]:")
    print(f"  👉 http://{local_ip}:{PORT}/drone_web_gcs.html")
    print("\n※ Web Bluetooth requires Chrome (Android/PC/Mac) or Bluefy (iOS).")
    print("  Press Ctrl+C to stop the server.\n" + "=" * 65)

    with socketserver.TCPServer(("", PORT), Handler) as httpd:
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\n[SERVER] Stopped.")

if __name__ == "__main__":
    main()
