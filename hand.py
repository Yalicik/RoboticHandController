#!/usr/bin/env python3
"""Persistent terminal client for the CloseOpenHand Arduino firmware."""
import argparse
import queue
import re
import sys
import threading
import time

import serial
from serial.tools import list_ports

import grasp_library

HELP = """Commands (case-sensitive):
  homeall                      Home calibrated servos sequentially
  status | show | save          Read positions / display or save grasp in EEPROM
  save NAME                    Capture current grasp into grasps/NAME.json
  grasps                       List named grasps
  show NAME                    Display a named grasp's joint angles
  apply NAME [--d4]            Replay sequentially; optional D4 calibration joint
  closed | opened | grasp      Full close / open / predefined grasp
  close3 | open3               Move all calibrated servos by 3 degrees
  closedTogether | openedTogether | close3Together | open3Together
  q/a pinky, w/s ring, e/d middle, r/f index, t/g thumb (close/open)
  joint 5 45                   Move pin D5 to angle 45 (within calibrated bounds)
  d4 60 | y | h | d4           Uncalibrated D4 absolute / -1 / +1 / status
  stop | x                     Stop immediately and detach servo signals
  help | exit                  Local help / stop and exit
Wait for "Movement complete." before sending another movement.
"""

ANGLE_LINE = re.compile(r"^\s*(-?\d+),?\s*// D(\d+)\s*$")
REJECTION_PREFIXES = (
    "Run homeall first.", "Movement running.", "Finish movement",
    "Invalid servo", "Angle outside", "Unknown command.", "Use: joint",
    "Stopped;", "ROBOCOMBO -",
)


def available_ports():
    return sorted(list_ports.comports(), key=lambda port: port.device)


class GraspCancelled(Exception):
    pass


class HandSession:
    """Serialize grasp operations while allowing an immediate stop at any time."""

    def __init__(self, link):
        self.link = link
        self.done = threading.Event()
        self.cancel = threading.Event()
        self.lock = threading.Lock()
        self.responses = queue.Queue()
        self.worker = None

    def receive(self):
        buffer = bytearray()
        try:
            while not self.done.is_set():
                buffer.extend(self.link.read(max(1, self.link.in_waiting)))
                while b"\n" in buffer:
                    line, _, tail = buffer.partition(b"\n")
                    buffer = bytearray(tail)
                    message = line.decode("utf-8", errors="replace").rstrip()
                    print(message, flush=True)
                    if self.busy:
                        self.responses.put(message)
        except (serial.SerialException, OSError) as error:
            if not self.done.is_set():
                print(f"Serial connection lost: {error}", file=sys.stderr, flush=True)
                self.done.set()
                self.cancel.set()

    @property
    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def send(self, command, operation=False):
        with self.lock:
            if operation and (self.cancel.is_set() or self.done.is_set()):
                raise GraspCancelled()
            self.link.write((command + "\n").encode("ascii"))
            self.link.flush()

    def stop(self):
        # Set cancellation before acquiring the write lock. The worker checks it
        # inside that same lock before sending each subsequent movement.
        self.cancel.set()
        self.send("stop")

    def response(self, deadline):
        while not self.cancel.is_set() and not self.done.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Arduino did not confirm the command.")
            try:
                line = self.responses.get(timeout=min(remaining, 0.2))
            except queue.Empty:
                continue
            if line.startswith(REJECTION_PREFIXES):
                raise RuntimeError(line)
            return line
        raise GraspCancelled()

    def capture(self, name):
        path = grasp_library.path_for(name)
        if path.exists():
            raise FileExistsError(f"Grasp '{name}' already exists. Choose another name.")
        # The firmware's existing save command rejects captures before homing
        # or while a movement is active and reports its exact EEPROM snapshot.
        self.send("save", operation=True)
        deadline = time.monotonic() + 5
        angles = {}
        confirmed = False
        while True:
            line = self.response(deadline)
            if line == "Grasp saved to EEPROM.":
                confirmed = True
            if not confirmed:
                continue
            match = ANGLE_LINE.fullmatch(line)
            if match:
                angle, pin = map(int, match.groups())
                angles[pin] = angle
            if line == "};":
                break
        grasp_library.save(name, angles)
        print(f"Saved grasp '{name}': {grasp_library.describe(angles)}", flush=True)

    def replay(self, name):
        name, _, option = name.partition(" ")
        if option and option.strip() != "--d4":
            raise ValueError("Use: apply NAME [--d4]")
        include_d4 = option.strip() == "--d4"
        angles = grasp_library.load(name)
        # D4 has no verified mechanical limits. It is stored for reference if
        # commanded manually; replay is explicit via the existing d4 command.
        pins = [pin for pin in sorted(angles) if pin != 4 and angles[pin] != -1]
        if angles[4] != -1 and include_d4:
            pins.append(4)
            print(f"Explicit D4 replay enabled at {angles[4]}°.", flush=True)
        elif angles[4] != -1:
            print(f"D4 stored at {angles[4]}°; excluded from automatic replay. "
                  f"Use d4 {angles[4]} manually if appropriate.", flush=True)
        print(f"Applying '{name}' sequentially ({len(pins)} servos).", flush=True)
        for pin in pins:
            angle = angles[pin]
            self.send(f"joint {pin} {angle}", operation=True)
            deadline = time.monotonic() + 12
            acknowledged = False
            while True:
                line = self.response(deadline)
                if line == f"D{pin} moving to {angle}":
                    acknowledged = True
                if acknowledged and line == "Movement complete.":
                    break
        if self.cancel.is_set():
            raise GraspCancelled()
        print(f"Grasp '{name}' applied.", flush=True)

    def start(self, action, name):
        if self.busy:
            print("A grasp operation is running. Wait or send stop.")
            return
        self.cancel.clear()
        while True:
            try:
                self.responses.get_nowait()
            except queue.Empty:
                break

        def run():
            try:
                action(name)
            except GraspCancelled:
                print("Grasp operation cancelled.", flush=True)
            except (OSError, ValueError, RuntimeError) as error:
                print(f"Grasp operation failed: {error}", flush=True)
                if action == self.replay and not self.done.is_set():
                    try:
                        self.stop()
                    except OSError:
                        pass

        self.worker = threading.Thread(target=run, daemon=True)
        self.worker.start()


def show_names():
    names = grasp_library.list_names()
    print("\n".join(names) if names else "No named grasps saved yet.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB serial device, e.g. /dev/ttyACM0")
    parser.add_argument("--list", action="store_true", help="List detected serial ports")
    parser.add_argument("--grasps", action="store_true", help="List saved grasps without connecting")
    args = parser.parse_args()
    if args.grasps:
        show_names()
        return 0
    ports = available_ports()
    if args.list:
        print("\n".join(f"{port.device}  {port.description}" for port in ports)
              or "No serial ports detected.")
        return 0
    port = args.port
    if port is None:
        usb = [entry.device for entry in ports if entry.vid is not None]
        if len(usb) != 1:
            parser.error("Specify --port after running --list.")
        port = usb[0]

    try:
        link = serial.Serial(port, 9600, timeout=0.2, write_timeout=1, exclusive=True)
    except serial.SerialException as error:
        print(f"Serial connection failed: {error}", file=sys.stderr)
        return 1

    session = HandSession(link)
    reader = threading.Thread(target=session.receive, daemon=True)
    reader.start()
    try:
        print(f"Connected to {port}; waiting for Arduino startup...")
        time.sleep(2.5)
        print(HELP)
        while not session.done.is_set():
            command = input("hand> ").strip()
            if not command:
                continue
            if command in ("exit", "quit"):
                break
            if command == "help":
                print(HELP)
                continue
            if command == "grasps":
                show_names()
                continue
            verb, _, name = command.partition(" ")
            if verb == "show" and name:
                try:
                    print(grasp_library.describe(grasp_library.load(name.strip())))
                except (OSError, ValueError) as error:
                    print(f"Cannot display grasp: {error}")
                continue
            if command in ("stop", "x"):
                session.stop()
                continue
            if session.busy:
                print("A grasp operation is running. Wait or send stop.")
                continue
            if verb in ("save", "apply") and name:
                action = session.capture if verb == "save" else session.replay
                session.start(action, name.strip())
                continue
            if verb == "apply":
                print("Use: apply NAME")
                continue
            if not command.isascii() or len(command) > 31:
                print("Enter an ASCII command of at most 31 characters.")
                continue
            session.send(command)
    except (KeyboardInterrupt, EOFError):
        print("\nStopping.")
    except (serial.SerialException, OSError) as error:
        print(f"Serial connection failed: {error}", file=sys.stderr)
        return 1
    finally:
        if not session.done.is_set():
            try:
                session.stop()
                time.sleep(0.25)
            except (serial.SerialException, OSError):
                pass
        session.done.set()
        if session.worker is not None:
            session.worker.join(timeout=1)
        reader.join(timeout=1)
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
