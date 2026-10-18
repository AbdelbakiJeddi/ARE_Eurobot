#!/usr/bin/env python3
"""
Lightweight HTTP Server for Eurobot Nav Studio.
Serves the web dashboard on port 8000 and provides REST endpoints for mission file storage.
Zero external dependencies (uses Python standard library http.server).
"""

import http.server
import json
import os
import socketserver
import sys
from pathlib import Path

PORT = 8000

# Locate web directory and waypoints directory
SCRIPT_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = SCRIPT_DIR.parent

# Check install directory vs source directory
if (PACKAGE_DIR / "web").exists():
    WEB_DIR = PACKAGE_DIR / "web"
else:
    # Installed in share/myrobot_nav_studio/web
    WEB_DIR = PACKAGE_DIR / "share" / "myrobot_nav_studio" / "web"

# Waypoints storage directory (defaults to myrobot_bringup/waypoints if found)
WORKSPACE_ROOT = PACKAGE_DIR.parent.parent
WAYPOINTS_DIR = WORKSPACE_ROOT / "src" / "myrobot_bringup" / "waypoints"
if not WAYPOINTS_DIR.exists():
    WAYPOINTS_DIR = PACKAGE_DIR / "saved_missions"
    WAYPOINTS_DIR.mkdir(parents=True, exist_ok=True)


class NavStudioHTTPHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB_DIR), **kwargs)

    def do_GET(self):
        # API: List saved missions
        if self.path == "/api/missions":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()

            missions = []
            if WAYPOINTS_DIR.exists():
                for f in WAYPOINTS_DIR.glob("*.json"):
                    missions.append({"name": f.stem, "filename": f.name})
            self.wfile.write(json.dumps(missions).encode("utf-8"))
            return

        # API: Get a specific mission file
        if self.path.startswith("/api/missions/"):
            filename = self.path.replace("/api/missions/", "").strip()
            filepath = WAYPOINTS_DIR / filename
            if filepath.exists() and filepath.suffix == ".json":
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                with open(filepath, "rb") as f:
                    self.wfile.write(f.read())
            else:
                self.send_error(404, "Mission file not found")
            return

        # Fallback to static file serving
        return super().do_GET()

    def do_POST(self):
        # API: Save a mission file
        if self.path == "/api/missions":
            content_length = int(self.headers.get("Content-Length", 0))
            body = self.rfile.read(content_length).decode("utf-8")
            try:
                data = json.loads(body)
                name = data.get("name", "mission").strip().replace(" ", "_")
                filename = f"{name}.json" if not name.endswith(".json") else name
                filepath = WAYPOINTS_DIR / filename

                with open(filepath, "w") as f:
                    json.dump(data.get("waypoints", []), f, indent=2)

                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(json.dumps({"success": True, "filename": filename}).encode("utf-8"))
            except Exception as e:
                self.send_error(400, f"Error saving mission: {e}")
            return

        return super().do_POST()

    def do_OPTIONS(self):
        self.send_response(200)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()


def run_server():
    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer(("", PORT), NavStudioHTTPHandler) as httpd:
        print(f"\n=======================================================")
        print(f" Eurobot Nav Studio Web Server running!")
        print(f" Open your browser at: http://localhost:{PORT}")
        print(f" Web root: {WEB_DIR}")
        print(f" Waypoints directory: {WAYPOINTS_DIR}")
        print(f"=======================================================\n")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nShutting down Eurobot Nav Studio server.")
            httpd.server_close()


if __name__ == "__main__":
    run_server()
