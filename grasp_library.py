"""Named joint poses stored as individual JSON files on the host."""
import json
import re
from pathlib import Path

DIRECTORY = Path(__file__).resolve().parent / "grasps"
NAME_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,47}")
# The existing D4 calibration command accepts 0-180; other pins use
# the calibrated firmware bounds. Unknown positions are represented by -1.
LIMITS = {
    2: (10, 60), 3: (30, 80), 4: (0, 180), 5: (30, 80),
    6: (5, 55), 7: (0, 50), 8: (5, 55), 9: (0, 50),
    10: (0, 50), 11: (10, 60), 12: (20, 70),
}


def path_for(name):
    if not NAME_PATTERN.fullmatch(name):
        raise ValueError("Use a name of 1–48 letters, numbers, underscores or hyphens.")
    return DIRECTORY / f"{name}.json"


def validate(angles):
    if set(angles) != set(LIMITS):
        raise ValueError("A grasp must contain all 11 servo entries.")
    for pin, (low, high) in LIMITS.items():
        angle = angles[pin]
        if type(angle) is not int or (angle != -1 and not low <= angle <= high):
            raise ValueError(f"D{pin} angle {angle} is outside {low}–{high} degrees.")
        if angle == -1 and pin != 4:
            raise ValueError(f"D{pin} position is unknown; home the hand before saving.")


def save(name, angles):
    validate(angles)
    path = path_for(name)
    DIRECTORY.mkdir(parents=True, exist_ok=True)
    # Exclusive creation prevents accidental overwrites of an existing grasp.
    with path.open("x", encoding="utf-8") as file:
        json.dump({"name": name, "angles": angles}, file, indent=2)
        file.write("\n")
    return path


def load(name):
    path = path_for(name)
    with path.open(encoding="utf-8") as file:
        data = json.load(file)
    if not isinstance(data, dict) or data.get("name") != name:
        raise ValueError("Invalid grasp file.")
    try:
        angles = {int(pin): angle for pin, angle in data["angles"].items()}
    except (KeyError, TypeError, AttributeError) as error:
        raise ValueError("Invalid grasp angles.") from error
    validate(angles)
    return angles


def list_names():
    return sorted(path.stem for path in DIRECTORY.glob("*.json")
                  if NAME_PATTERN.fullmatch(path.stem))


def describe(angles):
    return " | ".join(f"D{pin}: {angle}°" if angle != -1 else f"D{pin}: skipped"
                      for pin, angle in sorted(angles.items()))
