from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from datetime import datetime

class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        raw = self.rfile.read(length).decode()
        ts = datetime.now().strftime("%H:%M:%S")
        try:
            d = json.loads(raw)
            print(f"[{ts}] {d['temperature_c']:.2f} °C | "
                  f"{d['humidity_pct']:.1f} % | device {d['device']}")
        except Exception:
            print(f"[{ts}] raw: {raw}")
        self.send_response(200)
        self.end_headers()
        self.wfile.write(b"ok")

    def log_message(self, *args):  # silence default access log
        pass

if __name__ == "__main__":
    print("Listening on 0.0.0.0:3030 ...")
    HTTPServer(("0.0.0.0", 3030), Handler).serve_forever()
