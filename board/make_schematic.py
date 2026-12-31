"""Writes the KiCad project from circuit.py: interceptor.kicad_sch, and the symbol and footprint of the ESP32 board. Run through build.sh, inside KiCad's container.

Every pin gets a label with the name of its net instead of drawn wires. The parts are grouped by what they do.
"""
import json
import re
import uuid
from pathlib import Path

from circuit import ESP_PINS, LATER, PARTS

SYMBOLS = Path("/usr/share/kicad/symbols")
NAME = "interceptor"
ROOT = str(uuid.uuid5(uuid.NAMESPACE_DNS, NAME))

# Where each part stands on the sheet, in steps of 2.54 mm. U3 has five units
PLACES = {
    "J1": (14, 22), "K1": (34, 20), "R1": (30, 38), "R2": (24, 38), "Q1": (38, 38), "D1": (48, 38),
    "U1": (74, 28), "R3": (92, 16),
    "U2": (106, 40), "R4": (120, 36), "R5": (126, 36), "C1": (132, 36), "C2": (138, 36), "C3": (144, 36),
    "J2": (104, 60), "U4": (118, 60), "R6": (130, 60), "JP1": (140, 60), "C4": (148, 60),
    "J3": (14, 86), "D2": (24, 86), "C5": (34, 86), "U5": (48, 86), "D3": (66, 86),
}
U3_PLACES = {1: (104, 14), 2: (116, 14), 3: (128, 14), 4: (140, 14), 5: (150, 14)}
for i in range(4):
    PLACES[f"R{10 + i}"], PLACES[f"R{20 + i}"], PLACES[f"C{10 + i}"] = (14 + 20 * i, 58), (20 + 20 * i, 58), (26 + 20 * i, 58)
TITLES = [
    (8, 5, "Relay. At rest: RED-BLACK, GREEN-WHITE"),
    (62, 5, "ESP32"), (96, 5, "3.3 V to 5 V for the DAC's inputs"), (96, 27, "DAC: the two voltages for the steering computer"),
    (8, 49, "The four signal wires, measured: 4.7 V becomes 2.8 V"), (96, 49, "Car bus. Without the TALK jumper the chip can only listen"),
    (8, 77, "Supply from the car's 12 V, isolated. Left empty at first"),
]


def block(text, start):
    depth = 0
    for i in range(start, len(text)):
        depth += (text[i] == "(") - (text[i] == ")")
        if depth == 0:
            return text[start:i + 1]


def esp_symbol():
    pins = []
    for i, name in enumerate(ESP_PINS):
        left = i < 22
        kind = "power_out" if name in ("5V", "3V3") and i in (0, 20) else "passive" if name == "3V3" or name == "GND" else "bidirectional"
        y = 26.67 - 2.54 * (i % 22)
        pins.append(f'(pin {kind} line (at {-15.24 if left else 15.24} {y:.2f} {0 if left else 180}) (length 2.54) (name "{name}" (effects (font (size 1.27 1.27)))) (number "{i + 1}" (effects (font (size 1.27 1.27)))))')
    body = '(rectangle (start -12.7 29.21) (end 12.7 -29.21) (stroke (width 0.254) (type default)) (fill (type background)))'
    properties = "".join(f'(property "{k}" "{v}" (at 0 {y} 0) (effects (font (size 1.27 1.27))))' for k, v, y in [("Reference", "U", 31), ("Value", "ESP32-S3-DevKitC-1", -31)])
    return f'(symbol "ESP32-S3-DevKitC-1" (pin_names (offset 1.016)) (in_bom yes) (on_board yes) {properties} (symbol "ESP32-S3-DevKitC-1_0_1" {body}) (symbol "ESP32-S3-DevKitC-1_1_1" {" ".join(pins)}))'


def esp_footprint():
    """From Espressif's drawing DXF_ESP32-S3-DevKitC-1_V1.1: 25.40 x 62.74 mm, rows 22.86 mm apart, last pin 8.00 mm from the edge with the USB plugs. The antenna sticks out by about 6 mm."""
    pads = []
    for i in range(44):
        x, y = (0, i * 2.54) if i < 22 else (22.86, (i - 22) * 2.54)
        pads.append(f'(pad "{i + 1}" thru_hole {"rect" if i == 0 else "circle"} (at {x} {y:.2f}) (size 1.8 1.8) (drill 1.02) (layers "*.Cu" "*.Mask"))')
    top, bottom = 21 * 2.54 + 8 - 62.74, 21 * 2.54 + 8
    def box(layer, x1, y1, x2, y2, width):
        return f'(fp_rect (start {x1} {y1:.2f}) (end {x2} {y2:.2f}) (stroke (width {width}) (type solid)) (fill no) (layer "{layer}"))'
    shapes = [box("F.SilkS", -1.27, top, 24.13, bottom, 0.15), box("F.Fab", -1.27, top, 24.13, bottom, 0.1), box("F.Fab", 2.4, top - 6.2, 20.4, top, 0.1), box("F.CrtYd", -1.6, top - 6.5, 24.5, bottom + 1.5, 0.05)]
    texts = [f'(fp_text user "{t}" (at {x} {y:.2f}) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))' for t, x, y in [("antenna", 11.43, top + 3), ("UART", 5, bottom - 6), ("USB", 18, bottom - 6)]]
    return f'(footprint "ESP32-S3-DevKitC-1" (version 20241229) (generator "circuit") (layer "F.Cu") (descr "Espressif ESP32-S3-DevKitC-1 v1.1") (attr through_hole) (property "Reference" "U" (at 11.43 20) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15)))) (property "Value" "ESP32-S3-DevKitC-1" (at 11.43 24) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15)))) {" ".join(shapes + texts + pads)})'


def symbol(library, name):
    """A library symbol, with the parent's drawing filled in when it only extends another one."""
    if library == NAME:
        return esp_symbol()
    text = (SYMBOLS / f"{library}.kicad_sym").read_text()
    own = block(text, text.index(f'(symbol "{name}"'))
    parent = re.search(r'\(extends "([^"]+)"\)', own)
    if not parent:
        return own
    base = block(text, text.index(f'(symbol "{parent[1]}"'))
    assert "(extends" not in base, f"{name} extends twice"
    base = base.replace(f'(symbol "{parent[1]}', f'(symbol "{name}')
    for key in ("Reference", "Value", "Footprint", "Datasheet", "Description"):
        mine, theirs = own.find(f'(property "{key}"'), base.find(f'(property "{key}"')
        base = base.replace(block(base, theirs), block(own, mine))
    return base


def pins(text):
    """{number: (unit, x, y, angle)}"""
    found = {}
    for unit in re.finditer(r'\(symbol "[^"]+_(\d+)_\d+"', text):
        part = block(text, unit.start())
        for pin in re.finditer(r"\(pin \w+ \w+", part):
            p = block(part, pin.start())
            x, y, angle = map(float, re.search(r"\(at ([-\d.]+) ([-\d.]+) ([-\d.]+)\)", p).groups())
            found[re.search(r'\(number "([^"]*)"', p)[1]] = (int(unit[1]), x, y, int(angle))
    return found


def main():
    here = Path(".")
    (here / f"{NAME}.kicad_sym").write_text(f'(kicad_symbol_lib (version 20241209) (generator "circuit") {esp_symbol()})\n')
    (here / f"{NAME}.pretty").mkdir(exist_ok=True)
    (here / f"{NAME}.pretty/ESP32-S3-DevKitC-1.kicad_mod").write_text(esp_footprint() + "\n")
    for table, folder, ending, used in [("sym", "symbols", "kicad_sym", {part[0][0] for part in PARTS.values()} | {"power"}), ("fp", "footprints", "pretty", {part[0][2].split(":")[0] for part in PARTS.values()})]:
        rows = "".join(f'(lib (name "{lib}") (type "KiCad") (uri "{"${KIPRJMOD}" if lib == NAME else f"/usr/share/kicad/{folder}"}/{lib}.{ending}") (options "") (descr ""))' for lib in sorted(used))
        (here / f"{table}-lib-table").write_text(f"({table}_lib_table (version 7) {rows})\n")

    library, items = {}, []
    count = iter(range(100000))
    new = lambda: str(uuid.uuid5(uuid.NAMESPACE_DNS, f"{NAME}{next(count)}"))
    font = "(effects (font (size 1.27 1.27)){})"

    def place(ref, unit, x, y):
        (lib, name, footprint), value, nets = PARTS[ref]
        library[f"{lib}:{name}"] = text = symbol(lib, name)
        all_pins = pins(text)
        unknown = set(nets) - set(all_pins)
        assert not unknown, f"{ref} has no pins {unknown}"
        X, Y = x * 2.54, y * 2.54
        fields = "".join(f'(property "{k}" "{v}" (at {X + 2.54:.2f} {Y - dy:.2f} 0) {font.format(" (hide yes)" if hide else " (justify left)")})' for k, v, dy, hide in [("Reference", ref, 1.27, False), ("Value", value, -1.27, False), ("Footprint", footprint, 0, True)])
        if ref == "U1":
            fields = fields.replace(f"(at {X + 2.54:.2f}", f"(at {X - 6:.2f}")
        items.append(f'(symbol (lib_id "{lib}:{name}") (at {X:.2f} {Y:.2f} 0) (unit {unit}) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp {"yes" if ref in LATER else "no"}) (uuid "{new()}") {fields} (instances (project "{NAME}" (path "/{ROOT}" (reference "{ref}") (unit {unit})))))')
        for number, (pin_unit, px, py, angle) in all_pins.items():
            if pin_unit not in (0, unit):
                continue
            at = f"{X + px:.2f} {Y - py:.2f}"
            if number not in nets:
                items.append(f'(no_connect (at {at}) (uuid "{new()}"))')
                continue
            turn = {0: 180, 180: 0, 90: 270, 270: 90}[angle]
            items.append(f'(label "{nets[number]}" (at {at} {turn}) (effects (font (size 1.27 1.27)) (justify {"right" if turn in (180, 270) else "left"} bottom)) (uuid "{new()}"))')

    for ref in PARTS:
        for unit, (x, y) in (U3_PLACES if ref == "U3" else {1: PLACES[ref]}).items():
            place(ref, unit, x, y)
    # tells the electrical check that these are supplied from outside the drawing
    library["power:PWR_FLAG"] = symbol("power", "PWR_FLAG")
    for i, net in enumerate(["12V", "12V_RETURN"]):
        at = f"{(84 + 6 * i) * 2.54:.2f} {86 * 2.54:.2f}"
        items.append(f'(symbol (lib_id "power:PWR_FLAG") (at {at} 0) (unit 1) (exclude_from_sim no) (in_bom no) (on_board no) (dnp no) (uuid "{new()}") (property "Reference" "#FLG0{i + 1}" (at {at} 0) (effects (font (size 1.27 1.27)) (hide yes))) (property "Value" "PWR_FLAG" (at {(84 + 6 * i) * 2.54:.2f} {84 * 2.54:.2f} 0) {font.format("")}) (instances (project "{NAME}" (path "/{ROOT}" (reference "#FLG0{i + 1}") (unit 1)))))')
        items.append(f'(label "{net}" (at {at} 270) (effects (font (size 1.27 1.27)) (justify right bottom)) (uuid "{new()}"))')
    for x, y, title in TITLES:
        items.append(f'(text "{title}" (exclude_from_sim no) (at {x * 2.54:.2f} {y * 2.54:.2f} 0) (effects (font (size 1.8 1.8) (bold yes)) (justify left bottom)) (uuid "{new()}"))')

    embedded = "\n".join(re.sub(r'\(symbol "([^"]+)"', f'(symbol "{key}"', text, count=1) for key, text in library.items())
    sheet = f'(kicad_sch (version 20250114) (generator "circuit") (generator_version "9.0") (uuid "{ROOT}") (paper "A3") (title_block (title "Steering interceptor")) (lib_symbols {embedded})\n' + "\n".join(items) + '\n(sheet_instances (path "/" (page "1"))) (embedded_fonts no))\n'
    (here / f"{NAME}.kicad_sch").write_text(sheet)
    project = here / f"{NAME}.kicad_pro"
    if not project.exists():
        project.write_text(json.dumps({"meta": {"filename": project.name, "version": 3}}, indent=2) + "\n")


main()
