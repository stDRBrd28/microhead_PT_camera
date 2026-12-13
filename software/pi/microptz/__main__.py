"""python -m microptz [--config FILE] [--sim] [--port N]      run the web app
   python -m microptz passwd                                 print a password hash for config.toml"""
import argparse
import getpass
import logging
from pathlib import Path

from .support import hash_password, load_config


def main():
    ap = argparse.ArgumentParser(prog="microptz")
    ap.add_argument("command", nargs="?", choices=["serve", "passwd"], default="serve")
    ap.add_argument("--config", help="config.toml (see config.example.toml)")
    ap.add_argument("--sim", action="store_true", help="simulated device and camera (runs on a PC)")
    ap.add_argument("--host")
    ap.add_argument("--port", type=int)
    ap.add_argument("--data", help="data directory (presets, settings, session key)")
    a = ap.parse_args()

    if a.command == "passwd":
        pw = getpass.getpass("new password: ")
        if pw != getpass.getpass("again: "):
            raise SystemExit("passwords differ")
        print('\n[auth]\npassword_hash = "%s"' % hash_password(pw))
        return

    cfg = load_config(a.config)
    srv = cfg["server"]
    host = a.host or ("127.0.0.1" if a.sim and not a.config else srv["host"])
    port = a.port or (8000 if a.sim and not a.config else srv["port"])
    data = Path(a.data or ("sim-data" if a.sim and not a.config else srv["data_dir"]))
    srv["host"], srv["port"] = host, port             # the WebRTC encoder reads the simulator's stream from here
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    import uvicorn
    from .app import build
    uvicorn.run(build(cfg, a.sim, data), host=host, port=port, log_level="info")


if __name__ == "__main__":
    main()
