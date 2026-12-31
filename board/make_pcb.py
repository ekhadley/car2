"""Writes interceptor.kicad_pcb: places the parts of circuit.py, connects them as the schematic's netlist says, draws the tracks and fills the ground planes. Run through build.sh, inside KiCad's container.

The tracks come from a simple path search on a grid (route). It takes the nets in the order of ORDER, so when it finds no way for one, move it forward or move the parts.
"""
import heapq
import itertools
import re
from pathlib import Path

import pcbnew
from pcbnew import F_Cu, B_Cu, FromMM, ToMM, VECTOR2I

from circuit import LATER, PARTS

NAME = "interceptor"
LIBRARY = "/usr/share/kicad/footprints"
WIDTH, HEIGHT = 97, 80       # mm
HOLES = [(4, 4), (4, 76), (93, 30), (93, 76)]

# Position of pad 1, for U4 of its middle (mm from the top left corner), and rotation, counterclockwise
PLACES = {
    "J1": (10.54, 20, -90), "K1": (29, 23, -90),
    "Q1": (17, 36.5, 0), "D1": (22.5, 32.5, 0), "R1": (18.5, 41.5, 0), "R2": (33.5, 41.5, 0),
    "U1": (62, 18.66, 0), "R3": (57.6, 40, -90),
    "U2": (40.62, 56.62, 180), "R4": (29.5, 46, 180), "R5": (29.5, 50, 180), "C2": (40.6, 61, 180),
    "U3": (46, 47, 0), "C1": (53.6, 43, 180), "C3": (54, 72.5, 0),
    "J2": (21, 8.5, 180), "U4": (31, 6, 0), "C4": (37.5, 3, 0), "R6": (37.5, 7.5, 0), "JP1": (53, 4, -90),
    "J3": (12, 70, 0), "D2": (6.5, 57.5, 0), "C5": (25, 60, 0), "U5": (25, 72, 0), "D3": (56, 66.5, 180),
}
for i in range(4):
    PLACES[f"R{10 + i}"], PLACES[f"R{20 + i}"], PLACES[f"C{10 + i}"] = (33.5, 14 + 7 * i, 0), (46, 14 + 7 * i, 0), (46, 17.5 + 7 * i, 0)

SCREW = 3.5                  # mm around the middle of a mounting hole without copper, for the screw's head
GRID = 0.25                  # mm
CLEARANCE = 0.25
WIDTHS = {"5V": 0.8, "3V3": 0.6, "12V": 1.0, "12V_RETURN": 1.0, "5V_CONVERTER": 0.8, "COIL": 0.5}
SIGNAL = 0.4
VIA, DRILL = 0.8, 0.4
PRIMARY = (0, 53, 33, 80)  # the 12 V side. No ground plane here, so that the supply stays isolated
ORDER = ["12V", "12V_RETURN", "BLACK_OUT", "WHITE_OUT", "RED", "GREEN", "WHITE", "BLACK", "COIL", "BASE", "5V_CONVERTER"]


def at(x, y):
    return VECTOR2I(FromMM(x), FromMM(y))


def build():
    board = pcbnew.NewBoard(f"{NAME}.kicad_pcb")
    settings = board.GetDesignSettings()
    settings.m_MinClearance = FromMM(0.2)
    settings.m_CopperEdgeClearance = FromMM(0.5)
    nets, pins = {}, {}      # nets by name, and the net of each (part, pin)
    for net in Path("out/interceptor.net").read_text().split("(net\n")[1:]:
        name = re.search(r'\(name "([^"]+)"\)', net)[1]
        nets[name.lstrip("/")] = pcbnew.NETINFO_ITEM(board, name)
        board.Add(nets[name.lstrip("/")])
        for node in re.findall(r'\(ref "([^"]+)"\)\s*\(pin "([^"]+)"\)', net):
            pins[node] = nets[name.lstrip("/")]
    for ref, ((_, _, footprint), value, _) in PARTS.items():
        library, name = footprint.split(":")
        part = pcbnew.FootprintLoad(f"{library}.pretty" if library == NAME else f"{LIBRARY}/{library}.pretty", name)
        part.SetFPID(pcbnew.LIB_ID(library, name))
        part.SetReference(ref)
        part.SetValue(value)
        x, y, turn = PLACES[ref]
        part.SetPosition(at(x, y))
        part.SetOrientationDegrees(turn)
        part.SetDNP(ref in LATER)
        part.Reference().SetVisible(False)      # labels() prints the names
        for pad in part.Pads():
            if pad.GetNumber():
                pad.SetNet(pins[ref, pad.GetNumber()])
            if ref == "J1" and pad.GetNumber() != "SH":
                pad.SetDrillSize(at(1.1, 1.1))       # NorComp's drawing asks for 1.19, and KiCad's footprint has 1.0
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
        board.Add(part)
    for i, (x, y) in enumerate(HOLES):
        hole = pcbnew.FootprintLoad(f"{LIBRARY}/MountingHole.pretty", "MountingHole_3.2mm_M3")
        hole.SetFPID(pcbnew.LIB_ID("MountingHole", "MountingHole_3.2mm_M3"))
        hole.SetReference(f"H{i + 1}")
        hole.Reference().SetVisible(False)
        hole.SetPosition(at(x, y))
        hole.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_BOARD_ONLY)
        board.Add(hole)
    edge = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECT)
    edge.SetStart(at(0, 0))
    edge.SetEnd(at(WIDTH, HEIGHT))
    edge.SetLayer(pcbnew.Edge_Cuts)
    edge.SetWidth(FromMM(0.1))
    board.Add(edge)
    return board, nets


def keepout(board, x1, y1, x2, y2, everything):
    zone = pcbnew.ZONE(board)
    zone.SetIsRuleArea(True)
    zone.SetDoNotAllowZoneFills(True)
    zone.SetDoNotAllowTracks(everything)
    zone.SetDoNotAllowVias(everything)
    zone.SetDoNotAllowPads(False)
    zone.SetDoNotAllowFootprints(False)
    zone.SetLayerSet(pcbnew.LSET.AllCuMask())
    outline(zone, x1, y1, x2, y2)
    board.Add(zone)


def outline(zone, x1, y1, x2, y2):
    corners = zone.Outline()
    corners.NewOutline()
    for x, y in [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]:
        corners.Append(FromMM(x), FromMM(y))


ANTENNA = (60, 0, 87, 17.4)


class Router:
    """Finds paths on a grid with two layers. Everything that is not of the same net is an obstacle."""

    def __init__(self, board, nets):
        self.board, self.nets = board, nets
        self.columns, self.rows = int(WIDTH / GRID) + 1, int(HEIGHT / GRID) + 1
        self.things = []     # (net, layers, x1, y1, x2, y2, radius, half width, half height): a line with a radius, or a box around a point
        self.pads = {}
        for pad in board.GetPads():
            x, y = ToMM(pad.GetPosition().x), ToMM(pad.GetPosition().y)
            box = pad.GetBoundingBox()
            layers = (0, 1) if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) else (0,)
            self.things.append((pad.GetNetname().lstrip("/"), layers, x, y, x, y, 0, ToMM(box.GetWidth()) / 2, ToMM(box.GetHeight()) / 2))
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                self.things.append(("", layers, x, y, x, y, SCREW, 0, 0))
            if pad.GetNetname().lstrip("/"):
                self.pads.setdefault(pad.GetNetname().lstrip("/"), []).append((x, y, layers))

    def blocked(self, net, radius):
        """Grid points where the middle of a track or via of this radius may not be, one set per layer."""
        result = (set(), set())
        for other, layers, x1, y1, x2, y2, r, w, h in self.things:
            if other == net:
                continue
            gap = CLEARANCE + radius + r
            for row in range(max(0, int((min(y1, y2) - h - gap) / GRID)), min(self.rows, int((max(y1, y2) + h + gap) / GRID) + 2)):
                for column in range(max(0, int((min(x1, x2) - w - gap) / GRID)), min(self.columns, int((max(x1, x2) + w + gap) / GRID) + 2)):
                    x, y = column * GRID, row * GRID
                    if x1 == x2 and y1 == y2:
                        dx, dy = max(0, abs(x - x1) - w), max(0, abs(y - y1) - h)
                    else:
                        t = max(0, min(1, ((x - x1) * (x2 - x1) + (y - y1) * (y2 - y1)) / ((x2 - x1) ** 2 + (y2 - y1) ** 2)))
                        dx, dy = x - x1 - t * (x2 - x1), y - y1 - t * (y2 - y1)
                    if dx * dx + dy * dy < gap * gap:
                        for layer in layers:
                            result[layer].add((column, row))
        return result

    def allowed(self, net, column, row, margin):
        x, y = column * GRID, row * GRID
        if not (0.5 + margin <= x <= WIDTH - 0.5 - margin and 0.5 + margin <= y <= HEIGHT - 0.5 - margin):
            return False
        if ANTENNA[0] - margin < x < ANTENNA[2] + margin and y < ANTENNA[3] + margin:
            return False
        inside = PRIMARY[0] - 1 < x < PRIMARY[2] and y > PRIMARY[1] - 1
        return not inside or net.startswith("12V")

    def route(self, net):
        width = WIDTHS.get(net, SIGNAL)
        tracks, vias = self.blocked(net, width / 2), self.blocked(net, VIA / 2)
        pads = self.pads[net]
        joined, waiting = [pads[0]], pads[1:]
        tree = {(round(pads[0][0] / GRID), round(pads[0][1] / GRID), layer) for layer in pads[0][2]}
        while waiting:
            goals = {(round(x / GRID), round(y / GRID), layer): (x, y, layers) for x, y, layers in waiting for layer in layers}
            path = self.search(net, tree, goals, tracks, vias, width)
            assert path, f"no way for {net} to any of {[(round(x, 1), round(y, 1)) for x, y, _ in waiting]}"
            target = goals[path[-1]]
            self.draw(net, path, width, joined + [target])
            tree |= set(path) | {(round(target[0] / GRID), round(target[1] / GRID), layer) for layer in target[2]}
            joined.append(target)
            waiting.remove(target)

    def search(self, net, starts, goals, tracks, vias, width):
        """Back side costs a little more, so that its ground plane stays whole. Turns cost a little, so that paths stay straight."""
        targets = [(c, r) for c, r, _ in goals]
        def left(c, r):
            return min(max(abs(c - a), abs(r - b)) + 0.41 * min(abs(c - a), abs(r - b)) for a, b in targets)
        near = {(c, r) for c, r, _ in goals} | {(c, r) for c, r, _ in starts}
        best, came, heap, number = {}, {}, [], itertools.count()
        for s in starts:
            best[s, None] = 0
            heapq.heappush(heap, (left(s[0], s[1]), next(number), 0, s, None))
        while heap:
            _, _, cost, point, direction = heapq.heappop(heap)
            if cost > best[point, direction]:
                continue
            if point in goals:
                path, state = [point], (point, direction)
                while state in came:
                    state = came[state]
                    path.append(state[0])
                return path[::-1]
            c, r, layer = point
            steps = [((c + dc, r + dr, layer), (dc, dr), (1.41 if dc and dr else 1) * (1.3 if layer else 1)) for dc in (-1, 0, 1) for dr in (-1, 0, 1) if dc or dr]
            if (c, r) not in vias[0] and (c, r) not in vias[1] and self.allowed(net, c, r, VIA / 2):
                steps.append(((c, r, 1 - layer), None, 12))
            for after, way, price in steps:
                if after[:2] in tracks[after[2]] or not self.allowed(net, after[0], after[1], width / 2) and after[:2] not in near:
                    continue
                total = cost + price + (0.6 if way and direction and way != direction else 0)
                if total < best.get((after, way), 1e9):
                    best[after, way] = total
                    came[after, way] = (point, direction)
                    heapq.heappush(heap, (total + left(after[0], after[1]), next(number), total, after, way))

    def draw(self, net, path, width, pads):
        exact = {(round(x / GRID), round(y / GRID)): (x, y) for x, y, _ in pads}
        mm = lambda p: (p[0] * GRID, p[1] * GRID)
        corners = [path[0]] + [b for a, b, c in zip(path, path[1:], path[2:]) if (b[0] - a[0], b[1] - a[1], b[2] - a[2]) != (c[0] - b[0], c[1] - b[1], c[2] - b[2])] + [path[-1]]
        lines = [(mm(a), mm(b), a[2]) for a, b in zip(corners, corners[1:]) if a[2] == b[2]]
        for end in (path[0], path[-1]):      # from the grid to the exact middle of the pad
            if end[:2] in exact and exact[end[:2]] != mm(end):
                lines.append((exact[end[:2]], mm(end), end[2]))
        for (x1, y1), (x2, y2), layer in lines:
            track = pcbnew.PCB_TRACK(self.board)
            track.SetStart(at(x1, y1))
            track.SetEnd(at(x2, y2))
            track.SetWidth(FromMM(width))
            track.SetLayer(B_Cu if layer else F_Cu)
            track.SetNet(self.nets[net])
            self.board.Add(track)
            self.things.append((net, (layer,), x1, y1, x2, y2, width / 2, 0, 0))
        for a, b in zip(corners, corners[1:]):
            if a[2] != b[2] and mm(a) not in exact.values():
                x, y = mm(a)
                via = pcbnew.PCB_VIA(self.board)
                via.SetPosition(at(x, y))
                via.SetWidth(FromMM(VIA))
                via.SetDrill(FromMM(DRILL))
                via.SetNet(self.nets[net])
                self.board.Add(via)
                self.things.append((net, (0, 1), x, y, x, y, VIA / 2, 0, 0))


def text(board, words, x, y, size=1.0, layer=pcbnew.F_SilkS, turn=0):
    item = pcbnew.PCB_TEXT(board)
    item.SetText(words)
    item.SetPosition(at(x, y))
    item.SetTextSize(VECTOR2I(FromMM(size), FromMM(size)))
    item.SetTextThickness(FromMM(max(0.15, size * 0.15)))
    item.SetTextAngleDegrees(turn)
    item.SetLayer(layer)
    if layer == pcbnew.B_SilkS:
        item.SetMirrored(True)
    board.Add(item)


def labels(board):
    """Each part's name and value inside its outline, and what goes into each plug."""
    for ref, (_, value, _) in PARTS.items():
        part = board.FindFootprintByReference(ref)
        if ref[0] in "RCDUK" and ref not in ("U1", "C3", "C5", "U4"):
            box = part.GetBoundingBox(False)
            tall = box.GetHeight() > box.GetWidth()
            words = f"{ref} {value}".replace(" 1%", "")
            below = ToMM(box.GetHeight()) / 2 + 0.7 if ref[0] == "D" else 0      # a diode's body has a line across it
            text(board, words.replace("G6K-2P-Y ", ""), ToMM(box.Centre().x), ToMM(box.Centre().y) + below, 0.8, turn=90 if tall else 0)
    for words, x, y in [("C3 47u", 55.2, 77), ("C5 10u 50V", 26.3, 64.4), ("Q1 2N3904", 27, 36.8), ("U4 HVD230", 31, 1.8), ("JP1 on: can send", 54, 6.8)]:
        text(board, words, x, y, 0.8)
    for words, y in [("SENSOR PLUG", 43.5), ("1 2  red", 45.3), ("6 7  black", 46.8), ("4 5  green", 48.3), ("8 9  white", 49.8), ("3  ground", 51.3)]:
        text(board, words, 8, y, 1.0)
    for words, x, y in [("CAN H", 24, 12.3), ("L", 17.3, 12.3), ("+", 11.7, 66.4), ("-", 17.1, 66.4), ("12 V input", 14.5, 64.4), ("this plug", 67, 72)]:
        text(board, words, x, y, 1.0)
    text(board, "Steering interceptor 1", 74, 76.2, 1.2, pcbnew.B_SilkS)


def main():
    board, nets = build()
    keepout(board, *ANTENNA, True)
    keepout(board, *PRIMARY, False)
    for x, y in HOLES:
        keepout(board, x - SCREW, y - SCREW, x + SCREW, y + SCREW, True)
    router = Router(board, nets)
    rest = sorted((n for n in router.pads if n not in ORDER and n != "GND" and len(router.pads[n]) > 1), key=lambda n: sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for a, b in zip(router.pads[n], router.pads[n][1:])))
    for net in ORDER + rest:
        router.route(net)
        print("routed", net, flush=True)
    for layer in (F_Cu, B_Cu):
        zone = pcbnew.ZONE(board)
        zone.SetLayer(layer)
        zone.SetNet(nets["GND"])
        zone.SetLocalClearance(FromMM(0.3))
        zone.SetMinThickness(FromMM(0.3))
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        zone.SetThermalReliefGap(FromMM(0.4))
        zone.SetThermalReliefSpokeWidth(FromMM(0.6))
        zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        outline(zone, 0.5, 0.5, WIDTH - 0.5, HEIGHT - 0.5)
        board.Add(zone)
    labels(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(f"{NAME}.kicad_pcb", board)


main()
