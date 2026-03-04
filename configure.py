#!/usr/bin/env python3
# ============================================================
#  ESP32 Relay Controller — configure.py
#
#  Usage:
#    python configure.py               → configure only
#    python configure.py --flash       → configure + build + upload
#    python configure.py --flash --port COM3
#    python configure.py --flash --port /dev/ttyUSB0
# ============================================================
import json, os, sys, argparse, subprocess, shutil
from pathlib import Path

# ── Colours ─────────────────────────────────────────────────
def c(text, code): return f"\033[{code}m{text}\033[0m" if sys.platform != "win32" or _has_ansi() else text
def _has_ansi():
    try:
        import ctypes
        return ctypes.windll.kernel32.GetConsoleMode(
            ctypes.windll.kernel32.GetStdHandle(-11), ctypes.byref(ctypes.c_ulong())) != 0
    except: return False

BOLD   = lambda t: c(t, "1")
DIM    = lambda t: c(t, "2")
GREEN  = lambda t: c(t, "32")
BLUE   = lambda t: c(t, "34")
CYAN   = lambda t: c(t, "36")
YELLOW = lambda t: c(t, "33")
RED    = lambda t: c(t, "31")
GREY   = lambda t: c(t, "90")
TEAL   = lambda t: c(t, "96")

DATA_DIR    = Path(__file__).parent / "data"
CONFIG_FILE = DATA_DIR / "config.json"
RELAYS_FILE = DATA_DIR / "relays.json"

# ── I2C address helpers ──────────────────────────────────────
I2C_ADDRESSES = [
    (0x20, "0x20 (A0=0,A1=0,A2=0)"),
    (0x21, "0x21 (A0=1,A1=0,A2=0)"),
    (0x22, "0x22 (A0=0,A1=1,A2=0)"),
    (0x23, "0x23 (A0=1,A1=1,A2=0)"),
    (0x24, "0x24 (A0=0,A1=0,A2=1)"),
    (0x25, "0x25 (A0=1,A1=0,A2=1)"),
    (0x26, "0x26 (A0=0,A1=1,A2=1)"),
    (0x27, "0x27 (A0=1,A1=1,A2=1)"),
]

# ── Input helpers ─────────────────────────────────────────────
def ask(prompt, default="", secret=False, cast=str):
    disp = "****" if (secret and default) else (str(default) if default != "" else "")
    hint = f" {GREY(f'[{disp}]')}" if disp else ""
    while True:
        try:
            if secret:
                import getpass
                val = getpass.getpass(f"  {CYAN('›')} {prompt}{hint}: ")
            else:
                val = input(f"  {CYAN('›')} {prompt}{hint}: ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n\nAborted."); sys.exit(0)
        if val == "":
            return default
        try:
            return cast(val)
        except ValueError:
            print(f"    {RED('✗')} Expected {cast.__name__}, try again.")

def ask_bool(prompt, default=False):
    hint = "Y/n" if default else "y/N"
    while True:
        try:
            val = input(f"  {CYAN('›')} {prompt} {GREY(f'[{hint}]')}: ").strip().lower()
        except (KeyboardInterrupt, EOFError):
            print("\n\nAborted."); sys.exit(0)
        if val == "":      return default
        if val in ("y","yes","1","true"):  return True
        if val in ("n","no","0","false"):  return False
        print(f"    {RED('✗')} Enter y or n.")

def ask_choice(prompt, choices, default):
    """choices: list of (key, label)"""
    print(f"  {CYAN('›')} {prompt}")
    for i, (k, label) in enumerate(choices):
        marker = GREEN("●") if k == default else GREY("○")
        print(f"    {marker} {BOLD(str(i+1))}. {label}  {GREY(str(k))}")
    keys = [k for k, _ in choices]
    while True:
        try:
            raw = input(f"    {GREY('number or key')} {GREY(f'[{default}]')}: ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n\nAborted."); sys.exit(0)
        if raw == "": return default
        if raw in keys: return raw
        try:
            idx = int(raw) - 1
            if 0 <= idx < len(choices): return keys[idx]
        except ValueError: pass
        print(f"    {RED('✗')} Invalid choice.")

def ask_int_range(prompt, lo, hi, default):
    while True:
        val = ask(prompt, default=default, cast=int)
        if lo <= val <= hi:
            return val
        print(f"    {RED('✗')} Enter a number between {lo} and {hi}.")

def section(title):
    print(f"\n{BOLD(BLUE('━' * 56))}")
    print(f"  {BOLD(YELLOW(title))}")
    print(f"{BOLD(BLUE('━' * 56))}")

# ── Config helpers ───────────────────────────────────────────
NET_DEFAULTS = {
    "wifi_ssid": "", "wifi_pass": "", "hostname": "relaycrtl",
    "mqtt_enabled": False, "mqtt_broker": "", "mqtt_port": 1883,
    "mqtt_user": "", "mqtt_pass": "", "mqtt_prefix": "home/relay",
    "gmt_offset": 0,
}

def load_json(path, default):
    if path.exists():
        try:
            with open(path) as f: return json.load(f)
        except Exception: pass
    return default

def save_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)

# ── Relay builder ────────────────────────────────────────────
def relay_type_label(r):
    t = r.get("type","gpio")
    if t == "pcf8574":
        return YELLOW(f"PCF8574 @ 0x{r.get('addr',0x20):02X}  pin {r.get('pin',0)}")
    if t == "mcp23017":
        port = "A" if r.get("pin",0) < 8 else "B"
        pin_b = r.get("pin",0) if r.get("pin",0) < 8 else r.get("pin",0) - 8
        return TEAL(f"MCP23017 @ 0x{r.get('addr',0x20):02X}  port{port} pin {pin_b}  (overall pin {r.get('pin',0)})")
    return BLUE(f"GPIO pin {r.get('pin',0)}")

def print_relay_list(relays):
    if not relays:
        print(f"  {GREY('(no relays defined)')}")
        return
    for i, r in enumerate(relays):
        al = "active-low" if r.get("activeLow", True) else "active-high"
        print(f"  {GREY(str(i).rjust(3)+'.')} {BOLD(r.get('name','?').ljust(20))} {relay_type_label(r)}  {GREY(al)}")

def add_relay_interactive():
    """Interactively build one relay definition. Returns dict or None."""
    print()
    name = ask("Name", default="Relay")

    exp_type = ask_choice("Backend type", [
        ("gpio",     "GPIO        — native ESP32 pin"),
        ("pcf8574",  "PCF8574     — I2C 8-bit expander  (8 relays per chip, up to 8 chips)"),
        ("mcp23017", "MCP23017    — I2C 16-bit expander (16 relays per chip, up to 8 chips)"),
    ], default="gpio")

    relay = {"name": name, "type": exp_type, "activeLow": True}

    if exp_type == "gpio":
        pin = ask_int_range("GPIO pin number", 0, 39, default=23)
        print(f"  {GREY('Common safe pins: 2,4,5,12–19,21–23,25–27,32–33')}")
        relay["pin"] = pin

    elif exp_type == "pcf8574":
        addr = ask_choice("I2C address (set via A0/A1/A2 pins on chip)", I2C_ADDRESSES, default=0x20)
        pin  = ask_int_range("Pin on PCF8574 (0–7)", 0, 7, default=0)
        relay["addr"] = addr
        relay["pin"]  = pin
        print(f"  {GREEN('→')} This relay = PCF8574 chip 0x{addr:02X}, pin {pin}")

    elif exp_type == "mcp23017":
        addr = ask_choice("I2C address (set via A0/A1/A2 pins on chip)", I2C_ADDRESSES, default=0x20)
        print(f"  {GREY('Pins 0–7 = Port A,  8–15 = Port B')}")
        pin  = ask_int_range("Pin on MCP23017 (0–15)", 0, 15, default=0)
        relay["addr"] = addr
        relay["pin"]  = pin
        port = "A" if pin < 8 else "B"
        pin_b = pin if pin < 8 else pin - 8
        print(f"  {GREEN('→')} This relay = MCP23017 chip 0x{addr:02X}, port {port} pin {pin_b}")

    relay["activeLow"] = ask_bool("Active low? (LOW = ON, for most relay modules)", default=True)
    relay["schedule"]  = {"enabled": False, "on": "00:00", "off": "00:00", "days": 127}
    return relay

def configure_relays():
    relays = load_json(RELAYS_FILE, [])

    section("3 · Relay Layout")
    print(f"  {GREY('Current relays:')}\n")
    print_relay_list(relays)

    while True:
        print()
        action = ask_choice("Action", [
            ("a", "Add a relay"),
            ("r", "Remove a relay"),
            ("d", "Done — continue to next section"),
        ], default="d")

        if action == "d":
            break

        elif action == "a":
            relay = add_relay_interactive()
            if relay:
                relays.append(relay)
                print(f"\n  {GREEN('✔')} Added: {BOLD(relay['name'])}  {relay_type_label(relay)}")
                print()
                print_relay_list(relays)

        elif action == "r":
            if not relays:
                print(f"  {YELLOW('!')} No relays to remove.")
                continue
            print_relay_list(relays)
            print()
            idx = ask_int_range(f"Index to remove (0–{len(relays)-1})", 0, len(relays)-1, default=0)
            removed = relays.pop(idx)
            print(f"  {RED('✖')} Removed: {BOLD(removed['name'])}")
            print_relay_list(relays)

    save_json(RELAYS_FILE, relays)
    print(f"\n  {GREEN('✔')} relays.json saved ({len(relays)} relays)")
    return relays

# ── Network configurator ──────────────────────────────────────
def configure_network():
    existing = load_json(CONFIG_FILE, {})
    cfg = {**NET_DEFAULTS, **existing}

    print(f"\n{BOLD(BLUE('════════════════════════════════════════════════════════'))}")
    print(f"  {BOLD('⚡  ESP32 Relay Controller — Pre-flash Configurator')}")
    print(f"{BOLD(BLUE('════════════════════════════════════════════════════════'))}")
    if CONFIG_FILE.exists():
        print(f"  {YELLOW('ℹ')}  Existing config loaded. Press {BOLD('Enter')} to keep current values.\n")
    else:
        print(f"  {GREY('No existing config — using defaults.')}\n")

    # 1 · WiFi
    section("1 · WiFi")
    cfg["wifi_ssid"] = ask("SSID",     default=cfg["wifi_ssid"])
    cfg["wifi_pass"] = ask("Password", default=cfg["wifi_pass"], secret=True)

    # 2 · mDNS
    section("2 · Local Access (mDNS)")
    cfg["hostname"] = ask("Hostname", default=cfg["hostname"])
    print(f"  {GREEN('→')}  http://{BOLD(cfg['hostname'])}.local  (on your local network)")

    # 3 · Relay layout (separate function)
    configure_relays()

    # 4 · MQTT
    section("4 · MQTT")
    cfg["mqtt_enabled"] = ask_bool("Enable MQTT?", default=cfg["mqtt_enabled"])
    if cfg["mqtt_enabled"]:
        cfg["mqtt_broker"] = ask("Broker IP or hostname", default=cfg["mqtt_broker"])
        cfg["mqtt_port"]   = ask("Port",                  default=cfg["mqtt_port"], cast=int)
        cfg["mqtt_user"]   = ask("Username (blank = none)", default=cfg["mqtt_user"])
        if cfg["mqtt_user"]:
            cfg["mqtt_pass"] = ask("Password", default=cfg["mqtt_pass"], secret=True)
        else:
            cfg["mqtt_pass"] = ""
        cfg["mqtt_prefix"] = ask("Topic prefix", default=cfg["mqtt_prefix"])
        cfg["mqtt_state_interval"] = ask("State push interval in sec (0=off, push when external web present)", default=cfg.get("mqtt_state_interval", 0), cast=int)
        print(f"  {GREEN('→')}  Control:  {BOLD(cfg['mqtt_prefix'])}/{{id}}/set  →  ON/OFF/TOGGLE/PULSE:ms/TIMER:sec")
        print(f"  {GREEN('→')}  State:    {BOLD(cfg['mqtt_prefix'])}/{{id}}/state  (retained)")

    # 5 · NTP
    section("5 · Time (NTP)")
    print(f"  {GREY('UTC+1=3600  UTC+2=7200  UTC-5=-18000  UTC=0')}")
    cfg["gmt_offset"] = ask("UTC offset in seconds", default=cfg["gmt_offset"], cast=int)

    # Summary
    show_summary(cfg)
    save_json(CONFIG_FILE, cfg)
    print(f"\n  {GREEN('✔')} config.json saved → {BOLD(str(CONFIG_FILE))}")
    print(f"  {CYAN('ℹ')}  Remote web dashboard: open  {BOLD('http://<device-ip>/remote.html')}  from any browser.")
    return cfg

def show_summary(cfg):
    section("SUMMARY")
    rows = [
        ("WiFi SSID",       cfg["wifi_ssid"] or RED("not set")),
        ("WiFi password",   "****" if cfg["wifi_pass"] else RED("not set")),
        ("mDNS hostname",   f"http://{cfg['hostname']}.local"),
        ("MQTT enabled",    GREEN("yes") if cfg["mqtt_enabled"] else GREY("no")),
        ("MQTT prefix",     cfg["mqtt_prefix"] if cfg["mqtt_enabled"] else GREY("—")),
        ("UTC offset",      f"{cfg['gmt_offset']} s  ({cfg['gmt_offset']//3600:+d}h)"),
    ]
    relays = load_json(RELAYS_FILE, [])
    rows.append(("Relays defined", str(len(relays))))
    for label, val in rows:
        print(f"  {GREY(label.ljust(22))} {val}")

# ── Flash ─────────────────────────────────────────────────────
def flash(port=None, env="esp32dev"):
    section("FLASHING")
    pio = shutil.which("pio") or shutil.which("platformio")
    if not pio:
        print(f"  {RED('✗')} 'pio' not found in PATH.")
        print(f"     Install: {BLUE('https://docs.platformio.org/en/latest/core/installation.html')}")
        sys.exit(1)

    port_args = ["--upload-port", port] if port else []
    steps = [
        ("Compiling & uploading firmware",
         [pio, "run", "-e", env, "-t", "upload"] + port_args),
        ("Uploading filesystem (web UI + config.json + relays.json)",
         [pio, "run", "-e", env, "-t", "uploadfs"] + port_args),
    ]
    for label, cmd in steps:
        print(f"\n  {YELLOW('▸')} {label}…")
        print(f"  {GREY(' '.join(cmd))}\n")
        result = subprocess.run(cmd)
        if result.returncode != 0:
            print(f"\n  {RED('✗')} Failed (exit {result.returncode}). Fix errors above and retry.")
            sys.exit(result.returncode)
        print(f"  {GREEN('✔')} Done.")

    section("ALL DONE 🎉")
    relays = load_json(RELAYS_FILE, [])
    print(f"  Relays flashed: {BOLD(str(len(relays)))}")
    print(f"  You can add/remove more later via the web UI.\n")

# ── Entry ─────────────────────────────────────────────────────
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ESP32 Relay Controller configurator")
    parser.add_argument("--flash", action="store_true", help="Build and flash after configuring")
    parser.add_argument("--port",  default=None,        help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--env",   default="esp32dev",  help="PlatformIO env (default: esp32dev)")
    args = parser.parse_args()

    configure_network()

    if args.flash:
        flash(port=args.port, env=args.env)
    else:
        print(f"\n  {GREY('To flash:')}")
        port_hint = f" --port {args.port}" if args.port else " --port YOUR_PORT"
        print(f"  {BOLD(f'python configure.py --flash{port_hint}')}\n")
