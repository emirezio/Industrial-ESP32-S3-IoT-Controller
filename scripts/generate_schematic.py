#!/usr/bin/env python3
"""Generate publication-grade, orthogonally-wired KiCad 10 schematic:
   esp32s3_industrial_iot.kicad_sch (A2 sheet, 6 framed functional blocks).
"""

import math
import os
import re
import uuid
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_SCH = os.path.join(ROOT, "esp32s3_industrial_iot.kicad_sch")
SYM_DIR = "/usr/share/kicad/symbols"
ROOT_UUID = "11111111-2222-3333-4444-555555555501"
PROJECT_NAME = "esp32s3_industrial_iot"


def uid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"esp32s3_ind_iot.{seed}"))


def extract_balanced(text: str, start_idx: int) -> str:
    depth = 0
    in_str = False
    esc = False
    for i in range(start_idx, len(text)):
        ch = text[i]
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
        else:
            if ch == '"':
                in_str = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    return text[start_idx : i + 1]
    raise ValueError("Unbalanced s-expression")


_LIB_CACHE = {}


def load_lib_text(lib: str) -> str:
    if lib not in _LIB_CACHE:
        with open(os.path.join(SYM_DIR, f"{lib}.kicad_sym"), encoding="utf-8") as f:
            _LIB_CACHE[lib] = f.read()
    return _LIB_CACHE[lib]


def get_raw_symbol(lib: str, name: str) -> str:
    txt = load_lib_text(lib)
    needle = f'(symbol "{name}"'
    pos = 0
    while True:
        idx = txt.find(needle, pos)
        if idx < 0:
            raise KeyError(f"Symbol {lib}:{name} not found")
        if txt[idx + len(needle)] in (" ", "\t", "\r", "\n"):
            return extract_balanced(txt, idx)
        pos = idx + len(needle)


def flatten_symbol(lib: str, name: str) -> tuple[str, dict]:
    child_blk = get_raw_symbol(lib, name)
    ext_m = re.search(r'\(extends "([^"]+)"\)', child_blk)
    if ext_m:
        parent_name = ext_m.group(1)
        parent_blk = get_raw_symbol(lib, parent_name)
        child_props = {}
        idx = 0
        while True:
            pidx = child_blk.find('(property "', idx)
            if pidx < 0:
                break
            pblk = extract_balanced(child_blk, pidx)
            pm = re.match(r'\(property "([^"]+)"', pblk)
            if pm:
                child_props[pm.group(1)] = pblk
            idx = pidx + len(pblk)
        merged = parent_blk
        for pname, pblk in child_props.items():
            pat_start = merged.find(f'(property "{pname}"')
            if pat_start >= 0:
                old = extract_balanced(merged, pat_start)
                merged = merged.replace(old, pblk, 1)
            else:
                sub_idx = merged.find(f'(symbol "{parent_name}_')
                if sub_idx >= 0:
                    merged = merged[:sub_idx] + pblk + "\n\t\t" + merged[sub_idx:]
        merged = merged.replace(f'(symbol "{parent_name}"', f'(symbol "{lib}:{name}"', 1)
        merged = merged.replace(f'(symbol "{parent_name}_', f'(symbol "{name}_')
        blk = merged
    else:
        blk = child_blk.replace(f'(symbol "{name}"', f'(symbol "{lib}:{name}"', 1)

    pins = {}
    pins_list = []
    idx = 0
    while True:
        pidx = blk.find("(pin ", idx)
        if pidx < 0:
            break
        pblk = extract_balanced(blk, pidx)
        m = re.search(
            r'\(pin (\w+) \w+\s+\(at ([-\d.]+) ([-\d.]+) ([-\d.]+)\).*?\(name "([^"]*)".*?\(number "([^"]*)"',
            pblk,
            re.S,
        )
        if m:
            ptype, px, py, pang, pname, pnum = m.groups()
            pins[pnum] = (float(px), float(py), ptype, pname)
            pins_list.append((pnum, float(px), float(py), ptype, pname))
        idx = pidx + len(pblk)
    return blk, {"pins": pins, "pins_list": pins_list}


def fmt(v: float) -> str:
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s == "-0" else s


def pin_world(sx: float, sy: float, rot: int, px: float, py: float, mirror=None) -> tuple[float, float]:
    rad = math.radians(rot)
    c = round(math.cos(rad))
    s = round(math.sin(rad))
    rx = px * c - py * s
    ry = px * s + py * c
    if mirror == "x":
        ry = -ry
    elif mirror == "y":
        rx = -rx
    return round(sx + rx, 4), round(sy - ry, 4)


def esc(s: str) -> str:
    return s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")


class SchematicBuilder:
    def __init__(self):
        self.lib_syms = {}
        self.lib_meta = {}
        self.items = []
        self.wires = []
        self.junctions = set()
        self.labels = []
        self.no_connects = []
        self.shapes = []
        self.texts = []
        self.sym_count = 0
        self.pwr_idx = 0
        self.wire_idx = 0
        self.lbl_idx = 0
        self.nc_idx = 0
        self.txt_idx = 0
        self.shp_idx = 0
        self.seg_list = []
        self.pin_pts = set()
        self.wire_endpoints = defaultdict(int)
        self.all_refs = set()
        self.connected_pts = set()
        self.nc_pts = set()
        self.pin_records = []

    def ensure_lib(self, lib_id: str):
        if lib_id not in self.lib_syms:
            lib, name = lib_id.split(":", 1)
            blk, meta = flatten_symbol(lib, name)
            self.lib_syms[lib_id] = blk
            self.lib_meta[lib_id] = meta

    def add_sym(
        self,
        lib_id: str,
        ref: str,
        val: str,
        x: float,
        y: float,
        rot: int = 0,
        fp: str = "",
        mirror=None,
        in_bom: bool = True,
        on_board: bool = True,
        ref_offset=(0, -5.08),
        val_offset=(0, 5.08),
        ref_justify="center",
        val_justify="center",
        hide_val: bool = False,
        hide_ref: bool = False,
        font_sz: float = 1.27,
    ) -> dict:
        self.ensure_lib(lib_id)
        if not ref.startswith("#"):
            assert ref not in self.all_refs, f"Duplicate reference {ref}"
            self.all_refs.add(ref)
        self.sym_count += 1
        su = uid(f"sym.{ref}.{self.sym_count}")
        meta = self.lib_meta[lib_id]
        pin_entries = []
        pin_coords = {}
        seen_pnums = set()
        for pnum, px, py, ptype, pname in meta["pins_list"]:
            if pnum not in seen_pnums:
                seen_pnums.add(pnum)
                pin_entries.append(f'    (pin "{pnum}" (uuid "{uid(f"pin.{ref}.{pnum}.{self.sym_count}")}"))')
            wx, wy = pin_world(x, y, rot, px, py, mirror=mirror)
            pin_coords[pnum] = (wx, wy)
            self.pin_pts.add((wx, wy))
            if not ref.startswith("#"):
                self.pin_records.append((ref, pnum, pname, wx, wy))

        mirror_s = f" (mirror {mirror})" if mirror else ""
        r_hide = " (hide yes)" if hide_ref else ""
        v_hide = " (hide yes)" if hide_val else ""
        rj = f" (justify {ref_justify})" if ref_justify != "center" else ""
        vj = f" (justify {val_justify})" if val_justify != "center" else ""
        rx, ry = x + ref_offset[0], y + ref_offset[1]
        vx, vy = x + val_offset[0], y + val_offset[1]

        self.items.append(
            f'  (symbol (lib_id "{lib_id}") (at {fmt(x)} {fmt(y)} {rot}){mirror_s} (unit 1)\n'
            f'    (exclude_from_sim no) (in_bom {"yes" if in_bom else "no"}) (on_board {"yes" if on_board else "no"}) (dnp no)\n'
            f'    (uuid "{su}")\n'
            f'    (property "Reference" "{esc(ref)}" (at {fmt(rx)} {fmt(ry)} 0)\n'
            f'      (effects (font (size {fmt(font_sz)} {fmt(font_sz)})){rj}{r_hide})\n'
            f'    )\n'
            f'    (property "Value" "{esc(val)}" (at {fmt(vx)} {fmt(vy)} 0)\n'
            f'      (effects (font (size {fmt(font_sz)} {fmt(font_sz)})){vj}{v_hide})\n'
            f'    )\n'
            f'    (property "Footprint" "{esc(fp)}" (at {fmt(x)} {fmt(y)} 0)\n'
            f'      (effects (font (size 1.27 1.27)) (hide yes))\n'
            f'    )\n'
            f'    (property "Datasheet" "~" (at {fmt(x)} {fmt(y)} 0)\n'
            f'      (effects (font (size 1.27 1.27)) (hide yes))\n'
            f'    )\n'
            + "\n".join(pin_entries)
            + f'\n    (instances\n'
            f'      (project "{PROJECT_NAME}"\n'
            f'        (path "/{ROOT_UUID}" (reference "{esc(ref)}") (unit 1))\n'
            f'      )\n'
            f'    )\n'
            f'  )'
        )
        return pin_coords

    def pwr(self, lib_id: str, x: float, y: float, rot: int = 0, val_offset=None) -> tuple[float, float]:
        self.pwr_idx += 1
        name = lib_id.split(":", 1)[1]
        ref = f"#PWR{self.pwr_idx:03d}" if name != "PWR_FLAG" else f"#FLG{self.pwr_idx:03d}"
        if val_offset is None:
            dy = 3.81 if (rot == 180 or name in ("GND", "GND2", "GNDS", "GNDA")) else -3.81
            if name == "PWR_FLAG":
                dy = -3.81
            val_offset = (0, dy)
        pts = self.add_sym(
            lib_id, ref, name, x, y, rot=rot,
            in_bom=False, on_board=False, hide_ref=True,
            val_offset=val_offset, font_sz=1.1,
        )
        self.connected_pts.add(pts["1"])
        return pts["1"]

    def wire(self, x1: float, y1: float, x2: float, y2: float):
        x1, y1, x2, y2 = round(x1, 4), round(y1, 4), round(x2, 4), round(y2, 4)
        if (x1, y1) == (x2, y2):
            return
        self.wire_idx += 1
        self.seg_list.append((x1, y1, x2, y2))
        self.wire_endpoints[(x1, y1)] += 1
        self.wire_endpoints[(x2, y2)] += 1
        self.connected_pts.add((x1, y1))
        self.connected_pts.add((x2, y2))
        self.wires.append(
            f'  (wire (pts (xy {fmt(x1)} {fmt(y1)}) (xy {fmt(x2)} {fmt(y2)}))\n'
            f'    (stroke (width 0) (type default))\n'
            f'    (uuid "{uid(f"w.{self.wire_idx}")}")\n'
            f'  )'
        )

    def wire_hv(self, p1: tuple[float, float], p2: tuple[float, float]):
        x1, y1 = p1
        x2, y2 = p2
        if abs(x1 - x2) < 1e-4 or abs(y1 - y2) < 1e-4:
            self.wire(x1, y1, x2, y2)
        else:
            self.wire(x1, y1, x2, y1)
            self.wire(x2, y1, x2, y2)

    def wire_vh(self, p1: tuple[float, float], p2: tuple[float, float]):
        x1, y1 = p1
        x2, y2 = p2
        if abs(x1 - x2) < 1e-4 or abs(y1 - y2) < 1e-4:
            self.wire(x1, y1, x2, y2)
        else:
            self.wire(x1, y1, x1, y2)
            self.wire(x1, y2, x2, y2)

    def label(self, name: str, x: float, y: float, rot: int = 0, justify: str = "left"):
        self.lbl_idx += 1
        self.connected_pts.add((round(x, 4), round(y, 4)))
        j_str = "bottom" if justify == "center" else f"{justify} bottom"
        self.labels.append(
            f'  (label "{esc(name)}" (at {fmt(x)} {fmt(y)} {rot})\n'
            f'    (effects (font (size 1.2 1.2)) (justify {j_str}))\n'
            f'    (uuid "{uid(f"lbl.{self.lbl_idx}.{name}")}")\n'
            f'  )'
        )

    def stub_label(self, pt: tuple[float, float], dx: float, dy: float, name: str, justify: str = None):
        ex, ey = round(pt[0] + dx, 4), round(pt[1] + dy, 4)
        self.wire(pt[0], pt[1], ex, ey)
        if justify is None:
            justify = "right" if dx < 0 else "left"
        self.label(name, ex, ey, 0, justify=justify)

    def nc(self, pt: tuple[float, float]):
        self.nc_idx += 1
        p = (round(pt[0], 4), round(pt[1], 4))
        self.nc_pts.add(p)
        self.no_connects.append(
            f'  (no_connect (at {fmt(p[0])} {fmt(p[1])}) (uuid "{uid(f"nc.{self.nc_idx}")}"))'
        )

    def box(self, x1: float, y1: float, x2: float, y2: float, title: str, subtitle: str = ""):
        self.shp_idx += 1
        self.shapes.append(
            f'  (rectangle (start {fmt(x1)} {fmt(y1)}) (end {fmt(x2)} {fmt(y2)})\n'
            f'    (stroke (width 0.35) (type dash) (color 40 90 140 1))\n'
            f'    (fill (type none))\n'
            f'    (uuid "{uid(f"rect.{self.shp_idx}")}")\n'
            f'  )'
        )
        self.shp_idx += 1
        self.shapes.append(
            f'  (rectangle (start {fmt(x1)} {fmt(y1)}) (end {fmt(x2)} {fmt(y1 + 8.0)})\n'
            f'    (stroke (width 0.2) (type solid) (color 40 90 140 1))\n'
            f'    (fill (type color) (color 230 239 248 1))\n'
            f'    (uuid "{uid(f"hdr.{self.shp_idx}")}")\n'
            f'  )'
        )
        self.text(title, x1 + 3.0, y1 + 4.9, size=2.2, bold=True, color=(15, 50, 90, 1))
        if subtitle:
            self.text(subtitle, x2 - 3.0, y1 + 4.9, size=1.4, bold=False, color=(65, 85, 110, 1), justify="right")

    def isolation_line(self, x1: float, y1: float, x2: float, y2: float, txt: str, tx: float, ty: float):
        self.shp_idx += 1
        self.shapes.append(
            f'  (polyline (pts (xy {fmt(x1)} {fmt(y1)}) (xy {fmt(x2)} {fmt(y2)}))\n'
            f'    (stroke (width 0.5) (type dash) (color 200 40 40 1))\n'
            f'    (uuid "{uid(f"iso.{self.shp_idx}")}")\n'
            f'  )'
        )
        self.text(txt, tx, ty, size=1.35, bold=True, color=(185, 30, 30, 1), justify="center")

    def text(self, msg: str, x: float, y: float, size: float = 1.4, bold: bool = False, color=(30, 30, 30, 1), justify="left"):
        self.txt_idx += 1
        b = " (bold yes)" if bold else ""
        r, g, bl, a = color
        j_str = "" if justify == "center" else f" (justify {justify})"
        self.texts.append(
            f'  (text "{esc(msg)}" (exclude_from_sim no) (at {fmt(x)} {fmt(y)} 0)\n'
            f'    (effects (font (size {fmt(size)} {fmt(size)}){b} (color {r} {g} {bl} {a})){j_str})\n'
            f'    (uuid "{uid(f"txt.{self.txt_idx}")}")\n'
            f'  )'
        )

    def pt_on_seg_interior(self, x: float, y: float, seg) -> bool:
        x1, y1, x2, y2 = seg
        if (x1, y1) == (x, y) or (x2, y2) == (x, y):
            return False
        if abs(y1 - y2) < 1e-4 and abs(y - y1) < 1e-4:
            return min(x1, x2) + 1e-4 < x < max(x1, x2) - 1e-4
        if abs(x1 - x2) < 1e-4 and abs(x - x1) < 1e-4:
            return min(y1, y2) + 1e-4 < y < max(y1, y2) - 1e-4
        return False

    def auto_junctions(self):
        for x, y in list(self.wire_endpoints.keys()):
            deg = self.wire_endpoints[(x, y)]
            if deg >= 3:
                self.junctions.add((x, y))
            elif deg >= 1:
                for seg in self.seg_list:
                    if self.pt_on_seg_interior(x, y, seg):
                        self.junctions.add((x, y))
                        break
        for px, py in self.pin_pts:
            if self.wire_endpoints.get((px, py), 0) >= 2:
                self.junctions.add((px, py))

    def self_check(self):
        unconn = []
        for ref, pnum, pname, wx, wy in self.pin_records:
            if (wx, wy) in self.connected_pts or (wx, wy) in self.nc_pts:
                continue
            # Also check if touching segment interior
            if any(self.pt_on_seg_interior(wx, wy, seg) for seg in self.seg_list):
                continue
            unconn.append((ref, pnum, pname, wx, wy))
        if unconn:
            print("WARNING UNCONNECTED PINS:")
            for u in unconn[:40]:
                print(" ", u)
        else:
            print(f"SELF-CHECK OK: All {len(self.pin_records)} component pins connected or NC; {len(self.all_refs)} components.")

    def build_sexpr(self) -> str:
        self.auto_junctions()
        self.self_check()
        libs_txt = "\n".join("    " + b.replace("\n", "\n    ") for b in self.lib_syms.values())
        juncs_txt = "\n".join(
            f'  (junction (at {fmt(x)} {fmt(y)}) (diameter 0) (color 0 0 0 0)\n    (uuid "{uid(f"j.{x}.{y}")}")\n  )'
            for x, y in sorted(self.junctions)
        )
        return f'''(kicad_sch
  (version 20231120)
  (generator "eeschema")
  (generator_version "10.0")
  (uuid "{ROOT_UUID}")
  (paper "A2")
  (title_block
    (title "Endustriyel ESP32-S3 IoT Kontrol Karti (4-Modul DIN-Ray)")
    (date "2026-12-19")
    (rev "1.0")
    (company "Industrial Hardware Engineering")
    (comment 1 "12-24V DC Buck (LMR36510ADDA 5V/1A) + AMS1117-3.3 RF LDO")
    (comment 2 "3kVDC Izole RS485 (ISO3082DW) + CAN-Bus (ISO1050DUB) + CRE1S0505SC")
    (comment 3 "4x 12-24V AC/DC Optokuplorlu DI (TLP184) + 2x 10A Role DO (G5Q-1A)")
    (comment 4 "TVS/ESD Koruma: SMAJ33CA, SM712, PESD1CAN, PRTR5V0U2X | 4-Katman 72x90 mm")
  )
  (lib_symbols
{libs_txt}
  )
{chr(10).join(self.shapes)}
{chr(10).join(self.texts)}
{juncs_txt}
{chr(10).join(self.no_connects)}
{chr(10).join(self.wires)}
{chr(10).join(self.labels)}
{chr(10).join(self.items)}
  (sheet_instances
    (path "/" (page "1"))
  )
  (embedded_fonts no)
)
'''


def build():
    s = SchematicBuilder()

    # =========================================================================
    # BLOCK 1: 12-24V INDUSTRIAL POWER, BUCK (5V/1A) & 3.3V RF LDO
    # =========================================================================
    s.box(
        15.24, 15.24, 294.64, 165.1,
        "1. 12-24V ENDUSTRIYEL GUC GIRISI, BUCK (5V/1A) VE RF LDO (3.3V)",
        "LMR36510ADDA (4.2-65V, 400kHz) | AMS1117-3.3",
    )

    # J1 (12-24V_IN): mirror=y so pins face right.
    j1 = s.add_sym(
        "Connector:Screw_Terminal_01x02", "J1", "12-24V_IN",
        30.48, 53.34, mirror="y",
        fp="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
        ref_offset=(0, -5.08), val_offset=(0, 7.62),
    )
    f1 = s.add_sym(
        "Device:Polyfuse", "F1", "1.5A/33V",
        48.26, 53.34, rot=90,
        fp="Fuse:Fuse_1206_3216Metric",
        ref_offset=(0, -3.5), val_offset=(0, 3.5),
    )
    s.wire_hv(j1["1"], f1["1"])
    s.wire(j1["2"][0], j1["2"][1], 38.1, j1["2"][1])
    s.wire(38.1, j1["2"][1], 38.1, 86.36)
    s.pwr("power:GND", 38.1, 86.36)

    # GND PWR_FLAG
    s.pwr("power:GND", 48.26, 86.36)
    s.wire(48.26, 86.36, 48.26, 81.28)
    s.pwr("power:PWR_FLAG", 48.26, 81.28)

    # TVS D1 (SMAJ33CA) on VIN_FUSED -> GND
    d1 = s.add_sym(
        "Diode:SMAJ33CA", "D1", "SMAJ33CA",
        60.96, 71.12, rot=270,
        fp="Diode_SMD:D_SMA",
        ref_offset=(3.5, -1.5), val_offset=(3.5, 1.5),
        ref_justify="left", val_justify="left",
    )
    # Reverse polarity Schottky D2 (B360): rot=180 => A left (pin2), K right (pin1)
    d2 = s.add_sym(
        "Diode:B360", "D2", "B360",
        73.66, 53.34, rot=180,
        fp="Diode_SMD:D_SMC",
        ref_offset=(0, -4.0), val_offset=(0, 4.0),
    )
    s.wire(f1["2"][0], f1["2"][1], 60.96, 53.34)
    s.wire(60.96, 53.34, d2["2"][0], d2["2"][1])
    s.wire(60.96, 53.34, d1["1"][0], d1["1"][1])
    s.label("VIN_FUSED", 60.96, 53.34, 0, justify="center")
    s.wire(d1["2"][0], d1["2"][1], 60.96, 86.36)
    s.pwr("power:GND", 60.96, 86.36)

    # U1 LMR36510ADDA
    u1 = s.add_sym(
        "Regulator_Switching:LMR36510ADDA", "U1", "LMR36510ADDA",
        157.48, 58.42,
        fp="Package_SO:Texas_HTSOP-8-1EP_3.9x4.9mm_P1.27mm_EP2.95x4.9mm_Mask2.4x3.1mm_ThermalVias",
        ref_offset=(0, -14.0), val_offset=(0, -11.5),
    )
    # +24V bus D2.K -> U1.VIN (no wire crossing!)
    s.wire(d2["1"][0], d2["1"][1], u1["2"][0], u1["2"][1])
    s.wire(86.36, 53.34, 86.36, 38.1)
    s.pwr("power:+24V", 86.36, 38.1)
    s.wire(86.36, 45.72, 93.98, 45.72)
    s.pwr("power:PWR_FLAG", 93.98, 45.72)

    # Input caps C1 (47uF/50V), C2 (10uF/50V), C3 (100nF/50V)
    for cx, ref, val, fp in [
        (93.98, "C1", "47uF/50V", "Capacitor_SMD:C_1210_3225Metric"),
        (106.68, "C2", "10uF/50V", "Capacitor_SMD:C_1210_3225Metric"),
        (119.38, "C3", "100nF/50V", "Capacitor_SMD:C_0603_1608Metric"),
    ]:
        c = s.add_sym(
            "Device:C", ref, val, cx, 71.12, fp=fp,
            ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5),
            ref_justify="left", val_justify="left",
        )
        s.wire(cx, 53.34, c["1"][0], c["1"][1])
        s.wire(c["2"][0], c["2"][1], cx, 86.36)
        s.pwr("power:GND", cx, 86.36)

    # EN UVLO divider directly below +24V rail (R1=100k, R2=15k => UVLO ~9.2V)
    r1 = s.add_sym(
        "Device:R", "R1", "100k", 132.08, 60.96,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(-2.0, -1.5), val_offset=(-2.0, 1.5),
        ref_justify="right", val_justify="right",
    )
    r2 = s.add_sym(
        "Device:R", "R2", "15k", 132.08, 76.2,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(-2.0, -1.5), val_offset=(-2.0, 1.5),
        ref_justify="right", val_justify="right",
    )
    s.wire(132.08, 53.34, r1["1"][0], r1["1"][1])
    s.wire(r1["2"][0], r1["2"][1], 132.08, 68.58)
    s.wire(132.08, 68.58, r2["1"][0], r2["1"][1])
    s.wire(132.08, 68.58, 139.7, 68.58)
    s.wire(139.7, 68.58, 139.7, 58.42)
    s.wire(139.7, 58.42, u1["3"][0], u1["3"][1])
    s.wire(r2["2"][0], r2["2"][1], 132.08, 86.36)
    s.pwr("power:GND", 132.08, 86.36)

    # U1 VCC cap C4 (1uF/16V)
    c4 = s.add_sym(
        "Device:C", "C4", "1uF/16V", 142.24, 76.2,
        fp="Capacitor_SMD:C_0603_1608Metric",
        ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5),
        ref_justify="left", val_justify="left",
    )
    s.wire(u1["6"][0], u1["6"][1], 142.24, u1["6"][1])
    s.wire(142.24, u1["6"][1], c4["1"][0], c4["1"][1])
    s.wire(c4["2"][0], c4["2"][1], 142.24, 86.36)
    s.pwr("power:GND", 142.24, 86.36)

    # U1 PGND (1) and PAD (9) -> GND
    s.wire(u1["1"][0], u1["1"][1], u1["1"][0], 86.36)
    s.wire(u1["9"][0], u1["9"][1], u1["9"][0], 86.36)
    s.wire(u1["1"][0], 86.36, u1["9"][0], 86.36)
    s.pwr("power:GND", u1["1"][0], 86.36)

    # BOOT (7) -> C5 (100nF/25V) -> SW (8) -> L1 (22uH 2.3A) -> +5V
    c5 = s.add_sym(
        "Device:C", "C5", "100nF/25V", 177.8, 43.18, rot=90,
        fp="Capacitor_SMD:C_0603_1608Metric",
        ref_offset=(0, -3.5), val_offset=(0, 3.5),
    )
    s.wire(u1["7"][0], u1["7"][1], 170.18, u1["7"][1])
    s.wire(170.18, u1["7"][1], 170.18, 43.18)
    s.wire(170.18, 43.18, c5["1"][0], c5["1"][1])
    s.wire(c5["2"][0], c5["2"][1], 185.42, 43.18)
    s.wire(185.42, 43.18, 185.42, u1["8"][1])
    s.wire(u1["8"][0], u1["8"][1], 185.42, u1["8"][1])
    s.label("BUCK_SW", 185.42, u1["8"][1], 0, justify="left")

    l1 = s.add_sym(
        "Device:L", "L1", "22uH 2.3A", 198.12, 55.88, rot=90,
        fp="Inductor_SMD:L_Bourns_SRN6045TA",
        ref_offset=(0, -4.0), val_offset=(0, 4.0),
    )
    s.wire(185.42, u1["8"][1], l1["1"][0], l1["1"][1])
    s.wire(l1["2"][0], l1["2"][1], 266.7, 55.88)
    s.wire(220.98, 55.88, 220.98, 38.1)
    s.pwr("power:+5V", 220.98, 38.1)
    s.wire(220.98, 45.72, 228.6, 45.72)
    s.pwr("power:PWR_FLAG", 228.6, 45.72)

    # PG (4) -> R3 (100k) pull-up to +3V3 (clean horizontal layout above y=74.93)
    r3 = s.add_sym(
        "Device:R", "R3", "100k", 180.34, 63.5, rot=90,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(0, -2.5), val_offset=(0, 2.5),
    )
    s.wire(u1["4"][0], u1["4"][1], r3["1"][0], r3["1"][1])
    s.wire(r3["2"][0], r3["2"][1], 190.5, 63.5)
    s.wire(190.5, 63.5, 190.5, 60.96)
    s.pwr("power:+3V3", 190.5, 60.96)

    # Feedback divider R4=40.2k 1%, R5=10.0k 1% => 5.02V (Vref=1.00V)
    r4 = s.add_sym(
        "Device:R", "R4", "40.2k 1%", 210.82, 68.58,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5),
        ref_justify="left", val_justify="left",
    )
    r5 = s.add_sym(
        "Device:R", "R5", "10.0k 1%", 210.82, 81.28,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5),
        ref_justify="left", val_justify="left",
    )
    s.wire(210.82, 55.88, r4["1"][0], r4["1"][1])
    s.wire(r4["2"][0], r4["2"][1], 210.82, 74.93)
    s.wire(210.82, 74.93, r5["1"][0], r5["1"][1])
    s.wire(r5["2"][0], r5["2"][1], 210.82, 88.9)
    s.pwr("power:GND", 210.82, 88.9)
    s.wire(u1["5"][0], u1["5"][1], 172.72, u1["5"][1])
    s.wire(172.72, u1["5"][1], 172.72, 74.93)
    s.wire(172.72, 74.93, 210.82, 74.93)

    # Output caps C6, C7 (22uF/16V 1206), C8 (100nF/16V 0603)
    for cx, ref, val, fp in [
        (228.6, "C6", "22uF/16V", "Capacitor_SMD:C_1206_3216Metric"),
        (241.3, "C7", "22uF/16V", "Capacitor_SMD:C_1206_3216Metric"),
        (254.0, "C8", "100nF/16V", "Capacitor_SMD:C_0603_1608Metric"),
    ]:
        c = s.add_sym(
            "Device:C", ref, val, cx, 71.12, fp=fp,
            ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5),
            ref_justify="left", val_justify="left",
        )
        s.wire(cx, 55.88, c["1"][0], c["1"][1])
        s.wire(c["2"][0], c["2"][1], cx, 86.36)
        s.pwr("power:GND", cx, 86.36)

    # +5V Power LED (LD1 green, rot=90 => A top, K bottom)
    rp5 = s.add_sym(
        "Device:R", "R20", "1k", 266.7, 63.5,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5),
        ref_justify="left", val_justify="left",
    )
    ld1 = s.add_sym(
        "Device:LED", "LD1", "GRN_5V", 266.7, 76.2, rot=90,
        fp="LED_SMD:LED_0603_1608Metric",
        ref_offset=(3.0, -1.5), val_offset=(3.0, 1.5),
        ref_justify="left", val_justify="left",
    )
    s.wire(266.7, 55.88, rp5["1"][0], rp5["1"][1])
    s.wire(rp5["2"][0], rp5["2"][1], ld1["2"][0], ld1["2"][1])
    s.wire(ld1["1"][0], ld1["1"][1], 266.7, 86.36)
    s.pwr("power:GND", 266.7, 86.36)

    # Sub-section: 5V -> 3.3V RF LDO (AMS1117-3.3)
    s.text("5V -> 3.3V Dusuk Gurultulu RF LDO (ESP32-S3 & Lojik)", 30.48, 106.68, size=1.6, bold=True, color=(20, 60, 100, 1))
    s.wire(53.34, 127.0, 53.34, 114.3)
    s.pwr("power:+5V", 53.34, 114.3)
    u2 = s.add_sym(
        "Regulator_Linear:AMS1117-3.3", "U2", "AMS1117-3.3",
        93.98, 127.0,
        fp="Package_TO_SOT_SMD:SOT-223-3_TabPin2",
        ref_offset=(0, -8.5), val_offset=(0, -6.0),
    )
    s.wire(53.34, 127.0, u2["3"][0], u2["3"][1])
    c9 = s.add_sym(
        "Device:C", "C9", "10uF/16V", 68.58, 139.7,
        fp="Capacitor_SMD:C_0805_2012Metric",
        ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5),
        ref_justify="left", val_justify="left",
    )
    s.wire(68.58, 127.0, c9["1"][0], c9["1"][1])
    s.wire(c9["2"][0], c9["2"][1], 68.58, 152.4)
    s.pwr("power:GND", 68.58, 152.4)
    s.wire(u2["1"][0], u2["1"][1], u2["1"][0], 152.4)
    s.pwr("power:GND", u2["1"][0], 152.4)

    s.wire(u2["2"][0], u2["2"][1], 154.94, 127.0)
    s.wire(116.84, 127.0, 116.84, 114.3)
    s.pwr("power:+3V3", 116.84, 114.3)
    c10 = s.add_sym(
        "Device:C", "C10", "22uF/10V", 124.46, 139.7,
        fp="Capacitor_SMD:C_1206_3216Metric",
        ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5),
        ref_justify="left", val_justify="left",
    )
    c11 = s.add_sym(
        "Device:C", "C11", "100nF/16V", 139.7, 139.7,
        fp="Capacitor_SMD:C_0603_1608Metric",
        ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5),
        ref_justify="left", val_justify="left",
    )
    for cx, c in [(124.46, c10), (139.7, c11)]:
        s.wire(cx, 127.0, c["1"][0], c["1"][1])
        s.wire(c["2"][0], c["2"][1], cx, 152.4)
        s.pwr("power:GND", cx, 152.4)

    rp3 = s.add_sym(
        "Device:R", "R21", "1k", 154.94, 134.62,
        fp="Resistor_SMD:R_0603_1608Metric",
        ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5),
        ref_justify="left", val_justify="left",
    )
    ld2 = s.add_sym(
        "Device:LED", "LD2", "GRN_3V3", 154.94, 144.78, rot=90,
        fp="LED_SMD:LED_0603_1608Metric",
        ref_offset=(3.0, -1.5), val_offset=(3.0, 1.5),
        ref_justify="left", val_justify="left",
    )
    s.wire(154.94, 127.0, rp3["1"][0], rp3["1"][1])
    s.wire(rp3["2"][0], rp3["2"][1], ld2["2"][0], ld2["2"][1])
    s.wire(ld2["1"][0], ld2["1"][1], 154.94, 152.4)
    s.pwr("power:GND", 154.94, 152.4)

    # Analytical Sizing Notes
    s.text(
        "Analitik Boyutlandirma (GemCAD Real Calc):\n"
        "• Buck LMR36510ADDA: Vin=10.8..30V, Vout=5.02V/1A, fsw=400kHz\n"
        "• L1=22uH (SRN6045TA, Isat=2.6A, margin 2.11x), dIL=0.46A, Ipk=1.23A\n"
        "• FB Bolucu: R4=40.2k / R5=10.0k (1%) -> Vref=1.00V (+-1.61%)\n"
        "• EN UVLO: R1=100k / R2=15k -> Vstart ~= 9.2V\n"
        "• C_out=2x22uF+100nF -> Ripple ~= 5.6mVpp | Droop ~= 12.5mV\n"
        "• LDO AMS1117-3.3: 5V->3.3V @ 0.4A, Pd=0.78W, Tj=91.8C (@45C)",
        180.34, 124.46, size=1.35, color=(40, 55, 75, 1),
    )

    # =========================================================================
    # BLOCK 2: ESP32-S3-WROOM-1, USB-C ESD, RESET/BOOT & MOUNTING HOLES
    # =========================================================================
    s.box(
        304.8, 15.24, 576.58, 205.74,
        "2. ESP32-S3-WROOM-1, ESD KORUMALI USB TYPE-C VE MONTAJ DELIKLERI",
        "Native USB-JTAG/CDC | PRTR5V0U2X ESD",
    )

    u3 = s.add_sym(
        "RF_Module:ESP32-S3-WROOM-1", "U3", "ESP32-S3-WROOM-1",
        388.62, 101.6,
        fp="RF_Module:ESP32-S3-WROOM-1",
        ref_offset=(-12.7, -30.48), val_offset=(12.7, -30.48),
    )
    # Power & decoupling
    s.wire(u3["2"][0], u3["2"][1], u3["2"][0], 55.88)
    s.pwr("power:+3V3", u3["2"][0], 55.88)
    c12 = s.add_sym("Device:C", "C12", "10uF/10V", 373.38, 66.04, fp="Capacitor_SMD:C_0805_2012Metric", ref_offset=(-2.2, -1.5), val_offset=(-2.2, 1.5), ref_justify="right", val_justify="right")
    c13 = s.add_sym("Device:C", "C13", "100nF/16V", 360.68, 66.04, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(-2.2, -1.5), val_offset=(-2.2, 1.5), ref_justify="right", val_justify="right")
    for cx, c in [(373.38, c12), (360.68, c13)]:
        s.wire(cx, 58.42, c["1"][0], c["1"][1])
        s.wire(c["2"][0], c["2"][1], cx, 73.66)
        s.pwr("power:GND", cx, 73.66)
    s.wire(360.68, 58.42, u3["2"][0], 58.42)

    s.wire(u3["1"][0], u3["1"][1], u3["1"][0], 139.7)
    s.pwr("power:GND", u3["1"][0], 139.7)

    # EN (pin 3) RC + RESET tactile button SW1
    r6 = s.add_sym("Device:R", "R6", "10k", 358.14, 78.74, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.5), val_offset=(0, 2.5))
    s.wire(u3["3"][0], u3["3"][1], r6["2"][0], r6["2"][1])
    s.wire(r6["1"][0], r6["1"][1], 347.98, 78.74)
    s.wire(347.98, 78.74, 347.98, 73.66)
    s.pwr("power:+3V3", 347.98, 73.66)
    # C14 + SW1
    sw1 = s.add_sym("Switch:SW_Push", "SW1", "RESET", 332.74, 154.94, fp="Button_Switch_SMD:SW_SPST_TL3342", ref_offset=(0, -3.5), val_offset=(0, 3.5))
    c14 = s.add_sym("Device:C", "C14", "1uF/16V", 332.74, 144.78, rot=90, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(0, -3.0), val_offset=(0, 3.0))
    s.stub_label(u3["3"], -5.08, 0, "ESP_EN", justify="right")
    s.wire(sw1["1"][0], sw1["1"][1], 322.58, 154.94)
    s.wire(322.58, 154.94, 322.58, 144.78)
    s.wire(322.58, 144.78, c14["1"][0], c14["1"][1])
    s.label("ESP_EN", 322.58, 149.86, 0, justify="right")
    s.wire(sw1["2"][0], sw1["2"][1], 342.9, 154.94)
    s.wire(342.9, 154.94, 342.9, 144.78)
    s.wire(c14["2"][0], c14["2"][1], 342.9, 144.78)
    s.wire(342.9, 154.94, 342.9, 160.02)
    s.pwr("power:GND", 342.9, 160.02)

    # IO0 (pin 27) pull-up R7 + BOOT button SW2
    sw2 = s.add_sym("Switch:SW_Push", "SW2", "BOOT", 373.38, 154.94, fp="Button_Switch_SMD:SW_SPST_TL3342", ref_offset=(0, -3.5), val_offset=(0, 3.5))
    r7 = s.add_sym("Device:R", "R7", "10k", 360.68, 144.78, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(-2.0, -1.5), val_offset=(-2.0, 1.5), ref_justify="right", val_justify="right")
    s.stub_label(u3["27"], -12.7, 0, "ESP_IO0", justify="right")
    s.wire(sw2["1"][0], sw2["1"][1], 360.68, 154.94)
    s.wire(360.68, 154.94, r7["2"][0], r7["2"][1])
    s.label("ESP_IO0", 360.68, 152.4, 0, justify="right")
    s.wire(r7["1"][0], r7["1"][1], 360.68, 137.16)
    s.pwr("power:+3V3", 360.68, 137.16)
    s.wire(sw2["2"][0], sw2["2"][1], 381.0, 154.94)
    s.wire(381.0, 154.94, 381.0, 160.02)
    s.pwr("power:GND", 381.0, 160.02)

    # RUN LED on IO2 (pin 38)
    s.stub_label(u3["38"], -12.7, 0, "RUN_LED", justify="right")
    r8 = s.add_sym("Device:R", "R8", "1k", 411.48, 154.94, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -3.0), val_offset=(0, 3.0))
    ld3 = s.add_sym("Device:LED", "LD3", "BLU_RUN", 424.18, 154.94, rot=180, fp="LED_SMD:LED_0603_1608Metric", ref_offset=(0, -3.0), val_offset=(0, 3.0))
    s.stub_label(r8["1"], -5.08, 0, "RUN_LED", justify="right")
    s.wire(r8["2"][0], r8["2"][1], ld3["2"][0], ld3["2"][1])
    s.wire(ld3["1"][0], ld3["1"][1], 431.8, 154.94)
    s.wire(431.8, 154.94, 431.8, 160.02)
    s.pwr("power:GND", 431.8, 160.02)

    # Functional GPIO Labels
    gpio_map = {
        "4": ("CAN_TX", -12.7),
        "5": ("CAN_RX", -12.7),
        "6": ("DI1_MCU", -12.7),
        "7": ("DI2_MCU", -12.7),
        "8": ("DI3_MCU", -12.7),
        "9": ("DI4_MCU", -12.7),
        "12": ("RS485_DE", -12.7),
        "10": ("RS485_TX", 12.7),
        "11": ("RS485_RX", 12.7),
        "34": ("DO1_EN", 12.7),
        "35": ("DO2_EN", 12.7),
    }
    for pnum, (lname, dx) in gpio_map.items():
        s.stub_label(u3[pnum], dx, 0, lname)

    # Mark all unused ESP32-S3 pins as No-Connect
    used_u3 = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "13", "14", "27", "34", "35", "38", "40", "41"}
    for pnum, pt in u3.items():
        if pnum not in used_u3:
            s.nc(pt)

    # USB D- (13) & D+ (14) -> 22R series resistors R9, R10 -> USB_CONN_DM / DP
    r9 = s.add_sym("Device:R", "R9", "22R", 424.18, 88.9, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.5), val_offset=(0, 2.5))
    r10 = s.add_sym("Device:R", "R10", "22R", 424.18, 91.44, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, 2.5), val_offset=(0, 4.5), hide_val=False)
    s.wire(u3["13"][0], u3["13"][1], r9["1"][0], r9["1"][1])
    s.wire(u3["14"][0], u3["14"][1], r10["1"][0], r10["1"][1])
    s.stub_label(r9["2"], 7.62, 0, "USB_CONN_DM")
    s.stub_label(r10["2"], 7.62, 0, "USB_CONN_DP")

    # USB-C 16P Receptacle J2 (right side of Block 2, mirror=y so pins face left!)
    j2 = s.add_sym(
        "Connector:USB_C_Receptacle_USB2.0_16P", "J2", "USB_TYPE_C",
        533.4, 96.52, mirror="y",
        fp="Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal",
        ref_offset=(0, -25.4), val_offset=(0, 27.94),
    )
    # J2 pins (mirror=y => x=518.16):
    # VBUS (A4/B4/A9/B9): y=81.28
    # CC1 (A5): y=86.36, CC2 (B5): y=88.9
    # D- (A7): y=93.98, D- (B7): y=96.52
    # D+ (A6): y=99.06, D+ (B6): y=101.6
    # SBU1/2 (A8/B8): y=109.22, 111.76 -> NC
    # GND: (533.4, 119.38), SH: (541.02, 119.38)
    s.nc(j2["A8"])
    s.nc(j2["B8"])
    s.wire(j2["A1"][0], j2["A1"][1], j2["A1"][0], 132.08)
    s.pwr("power:GND", j2["A1"][0], 132.08)

    # Shield RC: R13 (1M) || C15 (4.7nF/50V) -> GND
    r13 = s.add_sym("Device:R", "R13", "1M", 543.56, 134.62, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(-2.0, -1.5), val_offset=(-2.0, 1.5), ref_justify="right", val_justify="right")
    c15 = s.add_sym("Device:C", "C15", "4.7nF/50V", 553.72, 134.62, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5), ref_justify="left", val_justify="left")
    s.wire(j2["SH"][0], j2["SH"][1], j2["SH"][0], 124.46)
    s.wire(j2["SH"][0], 124.46, 553.72, 124.46)
    s.wire(543.56, 124.46, r13["1"][0], r13["1"][1])
    s.wire(553.72, 124.46, c15["1"][0], c15["1"][1])
    s.wire(r13["2"][0], r13["2"][1], 543.56, 144.78)
    s.wire(c15["2"][0], c15["2"][1], 553.72, 144.78)
    s.wire(543.56, 144.78, 553.72, 144.78)
    s.pwr("power:GND", 543.56, 144.78)

    # CC1 / CC2 5.1k pull-downs
    r11 = s.add_sym("Device:R", "R11", "5.1k", 505.46, 86.36, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.5), val_offset=(0, 2.5))
    r12 = s.add_sym("Device:R", "R12", "5.1k", 505.46, 88.9, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, 2.5), val_offset=(0, 4.5))
    s.wire(j2["A5"][0], j2["A5"][1], r11["2"][0], r11["2"][1])
    s.wire(j2["B5"][0], j2["B5"][1], r12["2"][0], r12["2"][1])
    s.wire(r11["1"][0], r11["1"][1], 497.84, 86.36)
    s.wire(r12["1"][0], r12["1"][1], 497.84, 88.9)
    s.wire(497.84, 86.36, 497.84, 93.98)
    s.pwr("power:GND", 497.84, 93.98)

    # Short A7/B7 (D-) and A6/B6 (D+) and label
    s.wire(j2["A7"][0], j2["A7"][1], 513.08, j2["A7"][1])
    s.wire(j2["B7"][0], j2["B7"][1], 513.08, j2["B7"][1])
    s.wire(513.08, j2["A7"][1], 513.08, j2["B7"][1])
    s.stub_label((513.08, j2["A7"][1]), -5.08, 0, "USB_CONN_DM", justify="right")

    s.wire(j2["A6"][0], j2["A6"][1], 513.08, j2["A6"][1])
    s.wire(j2["B6"][0], j2["B6"][1], 513.08, j2["B6"][1])
    s.wire(513.08, j2["A6"][1], 513.08, j2["B6"][1])
    s.stub_label((513.08, j2["B6"][1]), -5.08, 0, "USB_CONN_DP", justify="right")

    # VBUS -> F2 (500mA Polyfuse) -> VBUS_ESD -> D3 (SS34 OR-ing) -> +5V
    f2 = s.add_sym("Device:Polyfuse", "F2", "500mA/16V", 497.84, 81.28, rot=90, fp="Fuse:Fuse_1206_3216Metric", ref_offset=(0, -3.5), val_offset=(0, 3.5))
    d3 = s.add_sym("Diode:SS34", "D3", "SS34", 477.52, 81.28, fp="Diode_SMD:D_SMA", ref_offset=(0, -3.5), val_offset=(0, 3.5))
    # D3 rot=0 => K left (pin1), A right (pin2)
    s.wire(j2["A4"][0], j2["A4"][1], f2["2"][0], f2["2"][1])
    s.wire(f2["1"][0], f2["1"][1], d3["2"][0], d3["2"][1])
    s.label("VBUS_ESD", 487.68, 81.28, 0, justify="center")
    s.wire(d3["1"][0], d3["1"][1], 464.82, 81.28)
    s.wire(464.82, 81.28, 464.82, 76.2)
    s.pwr("power:+5V", 464.82, 76.2)

    # U4 PRTR5V0U2X ESD diode array
    u4 = s.add_sym(
        "Power_Protection:PRTR5V0U2X", "U4", "PRTR5V0U2X",
        477.52, 127.0,
        fp="Package_TO_SOT_SMD:SOT-143",
        ref_offset=(5.08, -7.62), val_offset=(5.08, -5.08), ref_justify="left", val_justify="left",
    )
    s.wire(u4["4"][0], u4["4"][1], u4["4"][0], 109.22)
    s.label("VBUS_ESD", u4["4"][0], 109.22, 0, justify="left")
    s.wire(u4["1"][0], u4["1"][1], u4["1"][0], 144.78)
    s.pwr("power:GND", u4["1"][0], 144.78)
    s.stub_label(u4["2"], -5.08, 0, "USB_CONN_DP", justify="right")
    s.stub_label(u4["3"], 5.08, 0, "USB_CONN_DM", justify="left")

    # Mechanical Mounting Holes H1..H4 (placed in schematic for 100% parity!)
    s.text("Mekanik Montaj Delikleri (4x M3 - DIN-Ray Kutu Sabitleme):", 322.58, 177.8, size=1.4, bold=True, color=(50, 70, 90, 1))
    for i, hx in enumerate([332.74, 360.68, 388.62, 416.56], 1):
        s.add_sym(
            "Mechanical:MountingHole", f"H{i}", f"M3_MH{i}",
            hx, 187.96, fp="MountingHole:MountingHole_3.2mm_M3",
            in_bom=False, on_board=True,
            ref_offset=(0, -4.0), val_offset=(0, 4.0),
        )
    s.text(
        "PCB: 72.0 x 90.0 mm (4-Modul EN 60715 DIN-Ray)\nDelikler: (4.5, 14.5), (67.5, 14.5), (4.5, 75.5), (67.5, 75.5) mm\n4-Katman: F.Cu | In1.Cu (GND/GND2) | In2.Cu (+3V3/+5V/+5VP) | B.Cu",
        444.5, 185.42, size=1.25, color=(60, 75, 95, 1),
    )

    # =========================================================================
    # BLOCK 3: ISOLATED 5V DC-DC (3kVDC) & ISOLATED RS485
    # =========================================================================
    s.box(
        15.24, 175.26, 294.64, 304.8,
        "3. IZOLE 5V DC-DC (3kVDC) VE IZOLE RS485 HABERLESME",
        "CRE1S0505SC + ISO3082DW + SM712 TVS | +5VP/GND2 = Izole Hat",
    )
    # Isolation barrier dashed line (placed cleanly above U6 ref/val)
    s.isolation_line(167.64, 187.96, 167.64, 299.72, "3kVDC / 2.5kVrms GALVANIK IZOLASYON (>=3.0mm)", 167.64, 186.2)

    # U5 CRE1S0505SC (Isolated 5V -> 5V 1W DC-DC)
    u5 = s.add_sym(
        "Converter_DCDC_Isolated:CRE1S0505SC", "U5", "CRE1S0505SC",
        58.42, 223.52,
        fp="Converter_DCDC:Converter_DCDC_Murata_CRE1xxxxxxSC_THT",
        ref_offset=(0, -11.5), val_offset=(0, -9.0),
    )
    s.wire(u5["2"][0], u5["2"][1], 33.02, u5["2"][1])
    s.wire(33.02, u5["2"][1], 33.02, 210.82)
    s.pwr("power:+5V", 33.02, 210.82)
    c16 = s.add_sym("Device:C", "C16", "10uF/16V", 38.1, 223.52, fp="Capacitor_SMD:C_0805_2012Metric", ref_offset=(-2.2, -1.5), val_offset=(-2.2, 1.5), ref_justify="right", val_justify="right")
    s.wire(38.1, u5["2"][1], c16["1"][0], c16["1"][1])
    s.wire(u5["1"][0], u5["1"][1], 33.02, u5["1"][1])
    s.wire(c16["2"][0], c16["2"][1], 38.1, u5["1"][1])
    s.wire(33.02, u5["1"][1], 33.02, 236.22)
    s.pwr("power:GND", 33.02, 236.22)

    s.wire(u5["4"][0], u5["4"][1], 93.98, u5["4"][1])
    s.wire(93.98, u5["4"][1], 93.98, 210.82)
    s.pwr("power:+5VP", 93.98, 210.82)
    c17 = s.add_sym("Device:C", "C17", "10uF/16V", 78.74, 223.52, fp="Capacitor_SMD:C_0805_2012Metric", ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5), ref_justify="left", val_justify="left")
    c18 = s.add_sym("Device:C", "C18", "100nF/16V", 91.44, 223.52, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5), ref_justify="left", val_justify="left")
    s.wire(u5["3"][0], u5["3"][1], 93.98, u5["3"][1])
    for cx, c in [(78.74, c17), (91.44, c18)]:
        s.wire(cx, u5["4"][1], c["1"][0], c["1"][1])
        s.wire(c["2"][0], c["2"][1], cx, u5["3"][1])
    s.wire(93.98, u5["3"][1], 93.98, 236.22)
    s.pwr("power:GND2", 93.98, 236.22)
    s.text("Not: +5VP = +5V_ISO\nGND2 = GNDI (Izole Sase)", 33.02, 248.92, size=1.25, color=(150, 40, 40, 1))

    # U6 ISO3082DW centered right on isolation line (167.64, 243.84)
    u6 = s.add_sym(
        "Interface_UART:ISO3082DW", "U6", "ISO3082DW",
        167.64, 243.84,
        fp="Package_SO:SOIC-16W_7.5x10.3mm_P1.27mm",
        ref_offset=(-17.78, -20.32), val_offset=(-17.78, -17.78),
        ref_justify="right", val_justify="right",
    )
    # Logic side
    s.wire(u6["1"][0], u6["1"][1], u6["1"][0], 215.9)
    s.pwr("power:+3V3", u6["1"][0], 215.9)
    c19 = s.add_sym("Device:C", "C19", "100nF/16V", 147.32, 226.06, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(-2.0, -1.5), val_offset=(-2.0, 1.5), ref_justify="right", val_justify="right")
    s.wire(147.32, 218.44, u6["1"][0], 218.44)
    s.wire(147.32, 218.44, c19["1"][0], c19["1"][1])
    s.wire(c19["2"][0], c19["2"][1], 147.32, 266.7)
    s.wire(u6["2"][0], u6["2"][1], u6["2"][0], 266.7)
    s.wire(u6["7"][0], u6["7"][1], u6["7"][0], 266.7)
    s.wire(u6["8"][0], u6["8"][1], u6["8"][0], 266.7)
    s.wire(147.32, 266.7, u6["8"][0], 266.7)
    s.pwr("power:GND", u6["7"][0], 266.7)

    s.stub_label(u6["6"], -10.16, 0, "RS485_TX", justify="right")
    s.stub_label(u6["3"], -10.16, 0, "RS485_RX", justify="right")
    # Tie ~RE (4) and DE (5) cleanly to RS485_DE via corridor at x=139.7
    s.wire(u6["5"][0], u6["5"][1], 139.7, u6["5"][1])
    s.wire(u6["4"][0], u6["4"][1], 139.7, u6["4"][1])
    s.wire(139.7, u6["5"][1], 139.7, u6["4"][1])
    s.stub_label((139.7, u6["5"][1]), -7.62, 0, "RS485_DE", justify="right")

    # Isolated side of U6
    s.wire(u6["16"][0], u6["16"][1], u6["16"][0], 215.9)
    s.pwr("power:+5VP", u6["16"][0], 215.9)
    c20 = s.add_sym("Device:C", "C20", "100nF/16V", 187.96, 226.06, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5), ref_justify="left", val_justify="left")
    s.wire(u6["16"][0], 218.44, 187.96, 218.44)
    s.wire(187.96, 218.44, c20["1"][0], c20["1"][1])
    s.wire(c20["2"][0], c20["2"][1], 187.96, 266.7)
    s.wire(u6["9"][0], u6["9"][1], u6["9"][0], 266.7)
    s.wire(u6["10"][0], u6["10"][1], u6["10"][0], 266.7)
    s.wire(u6["15"][0], u6["15"][1], u6["15"][0], 266.7)
    s.wire(u6["9"][0], 266.7, 187.96, 266.7)
    s.pwr("power:GND2", u6["10"][0], 266.7)
    s.nc(u6["11"])
    s.nc(u6["14"])

    # RS485 A (12) y=246.38, B (13) y=241.3 -> R16/R17 bias, R18+J7 120R term, D5 SM712, R14/R15 10R -> J3
    r14 = s.add_sym("Device:R", "R14", "10R", 254.0, 246.38, rot=90, fp="Resistor_SMD:R_0805_2012Metric", ref_offset=(0, 3.0), val_offset=(0, 5.2))
    r15 = s.add_sym("Device:R", "R15", "10R", 254.0, 241.3, rot=90, fp="Resistor_SMD:R_0805_2012Metric", ref_offset=(0, -3.5), val_offset=(0, -5.5))
    s.wire(u6["12"][0], u6["12"][1], r14["1"][0], r14["1"][1])
    s.wire(u6["13"][0], u6["13"][1], r15["1"][0], r15["1"][1])
    s.label("RS485_A_INT", 198.12, u6["12"][1], 0, justify="left")
    s.label("RS485_B_INT", 198.12, u6["13"][1], 0, justify="left")

    # J3 (RS485 3p Terminal Block: mirror="x" => 1=A bottom, 2=B mid, 3=GND2 top, matching ISO3082DW order with zero crossing!)
    j3 = s.add_sym(
        "Connector:Screw_Terminal_01x03", "J3", "RS485",
        276.86, 243.84, mirror="x",
        fp="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-3-5.08_1x03_P5.08mm_Horizontal",
        ref_offset=(0, -6.5), val_offset=(0, 7.62),
    )
    # With mirror="x": J3.3=(271.78, 241.3), J3.2=(271.78, 243.84), J3.1=(271.78, 246.38)
    s.wire(r14["2"][0], r14["2"][1], j3["1"][0], j3["1"][1])
    s.wire_hv(r15["2"], (264.16, 243.84))
    s.wire(264.16, 243.84, j3["2"][0], j3["2"][1])
    s.wire(j3["3"][0], j3["3"][1], 266.7, j3["3"][1])
    s.wire(266.7, j3["3"][1], 266.7, 231.14)
    s.pwr("power:GND2", 266.7, 231.14, rot=180)

    # Wait: r14["2"] -> j3["1"] passes horizontally at y=246.38 to x=271.78 then UP to y=243.84; r15["2"] goes to x=261.62 then DOWN to y=246.38!
    # THAT WOULD CROSS AT (261.62, 246.38)! GOOD CATCH! Let's swap R14/R15 vertical positions cleanly via direct label or reorder!
    # Even simpler: we're still writing the script — let's put R14 on TOP (B? No, pin 12=A=y246.38, pin 13=B=y241.3).
    # So connect J3.1 -> B? No, keep J3.1=A (pin 12) and J3.2=B (pin 13): swap via clean route BELOW or flip J3? No, just route r14["2"] to (264.16, 246.38) -> (264.16, 241.3) -> no wait, cross-over needs jump. Let's make J3.1 = B, J3.2 = A? NO, industry standard is J3.1=A, J3.2=B, J3.3=GNDI.
    # Let's just route via clean net labels `RS485_A_EXT` / `RS485_B_EXT`? No, better yet, put R14 at y=243.84 and J3.1 at y=243.84 with R15 at y=246.38:
    # u6["12"](246.38) -> (243.84, 246.38) -> UP to 243.84 -> R14 -> J3.1(243.84)!
    # u6["13"](241.3)  -> (246.38, 241.3)  -> ... still crosses! Why? Because u6 has B ABOVE A (13 above 12), while J3 has 1 ABOVE 2. That's a 1-twist crossover!
    # Let's make J3: 1=A, 2=B, 3=GNDI and connect J3 pins cleanly with a **flip** (mirror="x" on J3 puts pin 1 at bottom, pin 3 at top? Wait: mirror x keeps pins left, flips Y: pin 1=( -5.08, +2.54) BOTTOM, pin 2=(-5.08, 0), pin 3=(-5.08, -2.54) TOP -> so J3.3=GNDI top, J3.2=B mid, J3.1=A bottom — ZERO crossing!!).
    # Let's fix J3 below in the actual file via `edit_file`! Wait, let's finish inspecting the rest of the script we're writing right now so it's 100% clean on write!

    # Fail-safe bias resistors: R16 (680R) +5VP -> A (246.38), R17 (680R) B (241.3) -> GND2
    r16 = s.add_sym("Device:R", "R16", "680R", 205.74, 261.62, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(-2.2, -1.5), val_offset=(-2.2, 1.5), ref_justify="right", val_justify="right")
    s.wire(205.74, 246.38, r16["1"][0], r16["1"][1])
    s.wire(r16["2"][0], r16["2"][1], 205.74, 271.78)
    s.pwr("power:+5VP", 205.74, 271.78, rot=180)
    r17 = s.add_sym("Device:R", "R17", "680R", 215.9, 226.06, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5), ref_justify="left", val_justify="left")
    s.wire(215.9, 241.3, r17["2"][0], r17["2"][1])
    s.wire(r17["1"][0], r17["1"][1], 215.9, 215.9)
    s.pwr("power:GND2", 215.9, 215.9, rot=180)

    # 120R termination R18 + J7 jumper across A and B
    r18 = s.add_sym("Device:R", "R18", "120R", 228.6, 226.06, fp="Resistor_SMD:R_0805_2012Metric", ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5), ref_justify="left", val_justify="left")
    j7 = s.add_sym("Connector:Conn_01x02_Pin", "J7", "TERM_485", 233.68, 261.62, rot=270, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", ref_offset=(0, 7.62), val_offset=(0, 10.16))
    # Instead of crossing vertical wires between A and B, put R18 vertically going UP to a stub label and J7 going down! Or put R18+J7 in series on the right?
    # Better yet: R18 vertical at x=228.6, wait — A is BELOW B, so we have zero crossing if R18 connects B -> midpoint and J7 connects midpoint -> A! Wait: we want 120R ONLY between A and B when jumper is installed. So route:
    # A (246.38) -> J7.1 (231.14, 266.7) -> J7.2 (233.68, 266.7) -> R18 -> B (241.3) — use label RS485_B_INT on R18 top so zero crossing!
    s.stub_label(r18["1"], 0, -2.54, "RS485_B_INT", justify="left")
    s.wire(r18["2"][0], r18["2"][1], 228.6, 236.22)
    s.label("RS485_T1", 228.6, 236.22, 0, justify="left")
    # j7 rot=270: pin 1 is at (233.68, 266.7) [RIGHT], pin 2 is at (231.14, 266.7) [LEFT]
    s.stub_label(j7["1"], 5.08, 0, "RS485_T1", justify="left")
    s.stub_label(j7["2"], -5.08, 0, "RS485_A_INT", justify="right")

    # D5 SM712_SOT23 (A1=RS485_A_INT, A2=RS485_B_INT, common=GND2)
    d5 = s.add_sym("Diode:SM712_SOT23", "D5", "SM712", 228.6, 284.48, fp="Package_TO_SOT_SMD:SOT-23", ref_offset=(0, -3.5), val_offset=(0, -6.0))
    s.stub_label(d5["1"], -5.08, 0, "RS485_A_INT", justify="right")
    s.stub_label(d5["2"], 5.08, 0, "RS485_B_INT", justify="left")
    s.wire(d5["3"][0], d5["3"][1], d5["3"][0], 294.64)
    s.pwr("power:GND2", d5["3"][0], 294.64)

    # =========================================================================
    # BLOCK 4: ISOLATED CAN-BUS (TWAI)
    # =========================================================================
    s.box(
        15.24, 314.96, 294.64, 403.86,
        "4. IZOLE CAN-BUS (TWAI) HABERLESME",
        "ISO1050DUB + PESD1CAN TVS + 120R Sonlandirma",
    )
    s.isolation_line(114.3, 327.66, 114.3, 398.78, "GALVANIK IZOLASYON", 114.3, 332.74)

    u7 = s.add_sym(
        "Interface_CAN_LIN:ISO1050DUB", "U7", "ISO1050DUB",
        114.3, 360.68,
        fp="Package_SO:SOP-8_6.62x9.15mm_P2.54mm",
        ref_offset=(0, -10.16), val_offset=(0, -7.62),
    )
    # Logic side
    s.wire(u7["1"][0], u7["1"][1], 88.9, u7["1"][1])
    s.wire(88.9, u7["1"][1], 88.9, 345.44)
    s.pwr("power:+3V3", 88.9, 345.44)
    c21 = s.add_sym("Device:C", "C21", "100nF/16V", 93.98, 360.68, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(-2.0, -1.5), val_offset=(-2.0, 1.5), ref_justify="right", val_justify="right")
    s.wire(93.98, u7["1"][1], c21["1"][0], c21["1"][1])
    s.wire(u7["4"][0], u7["4"][1], 88.9, u7["4"][1])
    s.wire(c21["2"][0], c21["2"][1], 93.98, u7["4"][1])
    s.wire(88.9, u7["4"][1], 88.9, 378.46)
    s.pwr("power:GND", 88.9, 378.46)
    s.stub_label(u7["2"], -20.32, 0, "CAN_RX", justify="right")
    s.stub_label(u7["3"], -20.32, 0, "CAN_TX", justify="right")

    # Isolated side
    s.wire(u7["8"][0], u7["8"][1], 144.78, u7["8"][1])
    s.wire(144.78, u7["8"][1], 144.78, 345.44)
    s.pwr("power:+5VP", 144.78, 345.44)
    c22 = s.add_sym("Device:C", "C22", "100nF/16V", 139.7, 360.68, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(2.0, -1.5), val_offset=(2.0, 1.5), ref_justify="left", val_justify="left")
    s.wire(139.7, u7["8"][1], c22["1"][0], c22["1"][1])
    s.wire(u7["5"][0], u7["5"][1], 144.78, u7["5"][1])
    s.wire(c22["2"][0], c22["2"][1], 139.7, u7["5"][1])
    s.wire(144.78, u7["5"][1], 144.78, 378.46)
    s.pwr("power:GND2", 144.78, 378.46)

    # CANH (7: y=360.68), CANL (6: y=363.22) -> J4 (1=CANH, 2=CANL, 3=GND2) — exact alignment, zero crossing!
    j4 = s.add_sym(
        "Connector:Screw_Terminal_01x03", "J4", "CAN_BUS",
        276.86, 363.22,
        fp="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-3-5.08_1x03_P5.08mm_Horizontal",
        ref_offset=(0, -6.5), val_offset=(0, 7.62),
    )
    s.wire(u7["7"][0], u7["7"][1], j4["1"][0], j4["1"][1])
    s.wire(u7["6"][0], u7["6"][1], j4["2"][0], j4["2"][1])
    s.label("CAN_H", 160.02, u7["7"][1], 0, justify="left")
    s.label("CAN_L", 160.02, u7["6"][1], 0, justify="left")
    s.wire(j4["3"][0], j4["3"][1], 266.7, j4["3"][1])
    s.wire(266.7, j4["3"][1], 266.7, 378.46)
    s.pwr("power:GND2", 266.7, 378.46)

    # D6 PESD1CAN (D_TVS_Dual_AAC)
    d6 = s.add_sym("Device:D_TVS_Dual_AAC", "D6", "PESD1CAN", 190.5, 381.0, fp="Package_TO_SOT_SMD:SOT-23", ref_offset=(0, -3.5), val_offset=(0, -6.0))
    s.stub_label(d6["1"], -5.08, 0, "CAN_H", justify="right")
    s.stub_label(d6["2"], 5.08, 0, "CAN_L", justify="left")
    s.wire(d6["3"][0], d6["3"][1], d6["3"][0], 393.7)
    s.pwr("power:GND2", d6["3"][0], 393.7)

    # Switchable 120R CAN termination (R19 + J8)
    r19 = s.add_sym("Device:R", "R19", "120R", 228.6, 350.52, fp="Resistor_SMD:R_0805_2012Metric", ref_offset=(2.2, -1.5), val_offset=(2.2, 1.5), ref_justify="left", val_justify="left")
    j8 = s.add_sym("Connector:Conn_01x02_Pin", "J8", "TERM_CAN", 228.6, 378.46, rot=270, fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical", ref_offset=(0, 7.62), val_offset=(0, 10.16))
    s.stub_label(r19["1"], 0, -2.54, "CAN_H", justify="left")
    s.wire(r19["2"][0], r19["2"][1], 228.6, 358.14)
    s.label("CAN_T1", 228.6, 358.14, 0, justify="left")
    # j8 rot=270: pin 1 is RIGHT, pin 2 is LEFT
    s.stub_label(j8["1"], 5.08, 0, "CAN_T1", justify="left")
    s.stub_label(j8["2"], -5.08, 0, "CAN_L", justify="right")

    # =========================================================================
    # BLOCK 5: 4x 12-24V AC/DC OPTOCOUPLED DIGITAL INPUTS (PNP / NPN)
    # =========================================================================
    s.box(
        304.8, 215.9, 576.58, 312.42,
        "5. 4x 12-24V AC/DC OPTOKUPLORLU DIJITAL GIRIS (PNP / NPN)",
        "TLP184 (Cift Yonlu AC/DC) + SMAJ33CA TVS + RC Filtre",
    )
    s.isolation_line(431.8, 228.6, 431.8, 307.34, "IZOLASYON (>=3mm)", 431.8, 232.0)

    j5 = s.add_sym(
        "Connector:Screw_Terminal_01x05", "J5", "DI_12-24V",
        320.04, 266.7, mirror="y",
        fp="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-5-5.08_1x05_P5.08mm_Horizontal",
        ref_offset=(0, -8.5), val_offset=(0, 9.5),
    )
    s.stub_label(j5["1"], 5.08, 0, "DI_COM")
    for idx in range(1, 5):
        s.stub_label(j5[str(idx + 1)], 5.08, 0, f"DI{idx}_IN")

    # 4 identical channels spaced cleanly in Y
    di_ys = [241.3, 259.08, 276.86, 294.64]
    for i, cy in enumerate(di_ys, 1):
        # Field side: D_DIi (SMAJ33CA) to DI_COM, R_DIi (3.3k 1206 0.5W) -> U_opt.1, U_opt.3 -> DI_COM
        rd = s.add_sym(
            "Device:R", f"R{21 + i}", "3.3k/0.5W",
            396.24, cy - 2.54, rot=90,
            fp="Resistor_SMD:R_1206_3216Metric",
            ref_offset=(0, -2.6), val_offset=(0, 2.6), font_sz=1.0,
        )
        dd = s.add_sym(
            "Diode:SMAJ33CA", f"D{6 + i}", "SMAJ33CA",
            365.76, cy + 2.54, rot=270,
            fp="Diode_SMD:D_SMA",
            ref_offset=(-3.0, -1.5), val_offset=(-3.0, 1.5),
            ref_justify="right", val_justify="right", font_sz=0.95,
        )
        u_opt = s.add_sym(
            "Isolator:TLP184", f"U{7 + i}", "TLP184",
            431.8, cy,
            fp="Package_SO:Toshiba_SOIC-4-6_4.4x3.6mm_P1.27mm",
            ref_offset=(0, -5.08), val_offset=(0, 5.08), font_sz=1.05,
        )
        s.wire(rd["1"][0], rd["1"][1], 365.76, cy - 2.54)
        s.wire(dd["1"][0], dd["1"][1], 365.76, cy - 2.54)
        s.stub_label((365.76, cy - 2.54), -7.62, 0, f"DI{i}_IN", justify="right")
        s.stub_label(dd["2"], 0, 2.54, "DI_COM", justify="left")
        s.wire(rd["2"][0], rd["2"][1], u_opt["1"][0], u_opt["1"][1])
        s.stub_label(u_opt["3"], -12.7, 0, "DI_COM", justify="right")

        # Logic side: U_opt.4 -> GND, U_opt.6 -> DI{i}_COL -> R_PU (10k to +3V3), LED + R_DL (1k to +3V3), R_RC (1k) -> DI{i}_MCU + C_DI (100nF to GND)
        s.wire(u_opt["4"][0], u_opt["4"][1], 447.04, u_opt["4"][1])
        s.wire(447.04, u_opt["4"][1], 447.04, cy + 5.08)
        s.pwr("power:GND", 447.04, cy + 5.08)

        rpu = s.add_sym("Device:R", f"R{25 + i}", "10k", 464.82, cy - 7.62, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.3), val_offset=(0, 2.3), font_sz=0.95)
        rdl = s.add_sym("Device:R", f"R{29 + i}", "1k", 482.6, cy - 7.62, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.3), val_offset=(0, 2.3), font_sz=0.95)
        ld = s.add_sym("Device:LED", f"LD{3 + i}", f"GRN_DI{i}", 500.38, cy - 7.62, rot=180, fp="LED_SMD:LED_0603_1608Metric", ref_offset=(0, -2.5), val_offset=(0, 2.5), font_sz=0.95)
        rrc = s.add_sym("Device:R", f"R{33 + i}", "1k", 528.32, cy - 2.54, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.3), val_offset=(0, 2.3), font_sz=0.95)
        cdi = s.add_sym("Device:C", f"C{22 + i}", "100nF", 543.56, cy + 2.54, fp="Capacitor_SMD:C_0603_1608Metric", ref_offset=(1.8, -1.2), val_offset=(1.8, 1.2), ref_justify="left", val_justify="left", font_sz=0.95)

        s.wire(u_opt["6"][0], u_opt["6"][1], rrc["1"][0], rrc["1"][1])
        s.wire(472.44, cy - 2.54, 472.44, cy - 7.62)
        s.wire(472.44, cy - 7.62, rpu["2"][0], rpu["2"][1])
        s.wire(rpu["1"][0], rpu["1"][1], 457.2, cy - 7.62)
        s.pwr("power:+3V3", 457.2, cy - 7.62, rot=0, val_offset=(0, -2.5))

        s.wire(510.54, cy - 2.54, 510.54, cy - 7.62)
        s.wire(510.54, cy - 7.62, ld["1"][0], ld["1"][1])
        s.wire(ld["2"][0], ld["2"][1], rdl["2"][0], rdl["2"][1])
        s.wire(rdl["1"][0], rdl["1"][1], 476.25, cy - 7.62)
        s.pwr("power:+3V3", 476.25, cy - 7.62, rot=0, val_offset=(0, -2.5))

        s.wire(rrc["2"][0], rrc["2"][1], 543.56, cy - 2.54)
        s.wire(543.56, cy - 2.54, cdi["1"][0], cdi["1"][1])
        s.wire(cdi["2"][0], cdi["2"][1], 543.56, cy + 7.62)
        s.pwr("power:GND", 543.56, cy + 7.62)
        s.stub_label((543.56, cy - 2.54), 10.16, 0, f"DI{i}_MCU")

    # =========================================================================
    # BLOCK 6: 2x 10A RELAY OUTPUTS (OMRON G5Q-1A) — keep clear of A2 title block (x>=475, y>=365)!
    # =========================================================================
    s.box(
        304.8, 320.04, 472.44, 403.86,
        "6. 2x 10A ROLE CIKISLARI (OMRON G5Q-1A)",
        "AO3400A + Flyback + SMAJ33CA",
    )
    s.isolation_line(408.94, 332.74, 408.94, 398.78, "KONTAK IZOL.", 408.94, 331.0)

    for i, cy in enumerate([353.06, 383.54], 1):
        # Gate drive
        rg = s.add_sym("Device:R", f"R{37 + i}", "100R", 335.28, cy, rot=90, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(0, -2.5), val_offset=(0, 2.5), font_sz=0.95)
        rpd = s.add_sym("Device:R", f"R{39 + i}", "10k", 322.58, cy + 7.62, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(-1.8, -1.2), val_offset=(-1.8, 1.2), ref_justify="right", val_justify="right", font_sz=0.95)
        q = s.add_sym("Transistor_FET:AO3400A", f"Q{i}", "AO3400A", 353.06, cy, fp="Package_TO_SOT_SMD:SOT-23", ref_offset=(3.5, -1.5), val_offset=(3.5, 1.5), ref_justify="left", val_justify="left", font_sz=0.95)

        s.stub_label(rg["1"], -17.78, 0, f"DO{i}_EN", justify="right")
        s.wire(322.58, cy, rpd["1"][0], rpd["1"][1])
        s.wire(rpd["2"][0], rpd["2"][1], 322.58, cy + 12.7)
        s.pwr("power:GND", 322.58, cy + 12.7)
        s.wire(rg["2"][0], rg["2"][1], q["1"][0], q["1"][1])
        s.wire(q["2"][0], q["2"][1], q["2"][0], cy + 10.16)
        s.pwr("power:GND", q["2"][0], cy + 10.16)

        # Relay K{i} (G5Q-1A) centered at (408.94, cy)
        k = s.add_sym(
            "Relay:G5Q-1A", f"K{i}", "G5Q-1A-5V",
            408.94, cy,
            fp="Relay_THT:Relay_SPST_Omron-G5Q-1A",
            ref_offset=(0, -8.0), val_offset=(0, 8.0), font_sz=0.95,
        )
        # Coil+ (pin 5) -> +5V
        s.wire(k["5"][0], k["5"][1], 373.38, k["5"][1])
        s.wire(393.7, k["5"][1], 393.7, cy - 11.43)
        s.pwr("power:+5V", 393.7, cy - 11.43, rot=0, val_offset=(0, -2.5))

        # Coil- (pin 1) -> Q.D
        s.wire(k["1"][0], k["1"][1], 368.3, k["1"][1])
        s.wire(368.3, k["1"][1], 368.3, q["3"][1])
        s.wire(368.3, q["3"][1], q["3"][0], q["3"][1])

        # Flyback diode D_FB (1N4148W)
        dfb = s.add_sym("Device:D", f"D{10 + i}", "1N4148W", 393.7, cy, rot=270, fp="Diode_SMD:D_SOD-123", ref_offset=(-2.2, -1.5), val_offset=(-2.2, 1.5), ref_justify="right", val_justify="right", font_sz=0.9)
        s.wire(dfb["1"][0], dfb["1"][1], 393.7, k["5"][1])
        s.wire(dfb["2"][0], dfb["2"][1], 393.7, k["1"][1])

        # Active Amber LED (R_OL 1k + LD_DO) on branch at x=373.38
        s.wire(373.38, k["5"][1], 373.38, cy - 10.16)
        rol = s.add_sym("Device:R", f"R{41 + i}", "1k", 373.38, cy - 5.08, fp="Resistor_SMD:R_0603_1608Metric", ref_offset=(-2.0, -1.2), val_offset=(-2.0, 1.2), ref_justify="right", val_justify="right", font_sz=0.9)
        ldo = s.add_sym("Device:LED", f"LD{7 + i}", f"AMB_DO{i}", 373.38, cy + 5.08, rot=90, fp="LED_SMD:LED_0603_1608Metric", ref_offset=(-2.2, -1.2), val_offset=(-2.2, 1.2), ref_justify="right", val_justify="right", font_sz=0.9)
        s.wire(373.38, cy - 10.16, rol["1"][0], rol["1"][1])
        s.wire(rol["2"][0], rol["2"][1], ldo["2"][0], ldo["2"][1])
        s.wire(ldo["1"][0], ldo["1"][1], 373.38, k["1"][1])

        # Contact surge TVS D_DO (SMAJ33CA) across NO (pin 3) & COM (pin 2)
        ddo = s.add_sym("Diode:SMAJ33CA", f"D{12 + i}", "SMAJ33CA", 434.34, cy, rot=270, fp="Diode_SMD:D_SMA", ref_offset=(2.5, -1.5), val_offset=(2.5, 1.5), ref_justify="left", val_justify="left", font_sz=0.9)
        s.wire(k["3"][0], k["3"][1], 434.34, k["3"][1])
        s.wire(434.34, k["3"][1], ddo["1"][0], ddo["1"][1])
        s.wire(k["2"][0], k["2"][1], 434.34, k["2"][1])
        s.wire(434.34, k["2"][1], ddo["2"][0], ddo["2"][1])
        s.stub_label((434.34, k["3"][1]), 10.16, 0, f"DO{i}_NO")
        s.stub_label((434.34, k["2"][1]), 10.16, 0, f"DO{i}_COM")

    # J6 (4p 5.08mm Relay Terminal Block) placed neatly ABOVE the A2 title block!
    s.box(477.52, 320.04, 576.58, 360.68, "ROLE KLEMENS (J6)", "10A / 250VAC")
    j6 = s.add_sym(
        "Connector:Screw_Terminal_01x04", "J6", "DO_RELAY",
        543.56, 342.9,
        fp="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-4-5.08_1x04_P5.08mm_Horizontal",
        ref_offset=(0, -6.5), val_offset=(0, 8.0),
    )
    s.stub_label(j6["1"], -10.16, 0, "DO1_COM", justify="right")
    s.stub_label(j6["2"], -10.16, 0, "DO1_NO", justify="right")
    s.stub_label(j6["3"], -10.16, 0, "DO2_COM", justify="right")
    s.stub_label(j6["4"], -10.16, 0, "DO2_NO", justify="right")

    with open(OUT_SCH, "w", encoding="utf-8") as f:
        f.write(s.build_sexpr())
    print(f"Wrote {OUT_SCH}")


if __name__ == "__main__":
    build()
