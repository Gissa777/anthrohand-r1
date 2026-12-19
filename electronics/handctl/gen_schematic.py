#!/usr/bin/env python3
"""Generate the HandCtl schematic (KiCad 10) from one netlist table.

HandCtl: RP2350B + 24 x DRV8876 brushed-motor channels with quadrature encoders, built to
../CONTRACT.md. Every connection is made by a net label placed on the pin's connection point,
so the 24 identical channels come out of one loop. Standard library only; symbols are copied
from the stock KiCad libraries (/usr/share/kicad/symbols) plus handctl.kicad_sym (DRV8876).

Outputs (next to this file): handctl.kicad_sch, handctl.kicad_sym, sym-lib-table,
handctl.kicad_pro (if absent), netlist.json (the same netlist, for the board script and tests).
"""
import json
import os
import re
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
KLIB = "/usr/share/kicad/symbols"
NS = uuid.UUID("6d1f6a52-77b0-4e4b-9a8e-1c0de5a1a2b3")     # deterministic UUIDs


def uid(*key):
    return str(uuid.uuid5(NS, "/".join(str(k) for k in key)))


# ----------------------------------------------------------------- s-expressions
def parse(s):
    toks = re.findall(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+', s)
    st = [[]]
    for t in toks:
        if t == "(":
            st.append([])
        elif t == ")":
            x = st.pop()
            st[-1].append(x)
        else:
            st[-1].append(t)
    return st[0]


def dump(x, ind=0):
    if not isinstance(x, list):
        return x
    if all(not isinstance(y, list) for y in x) and len(x) < 12:
        return "(" + " ".join(x) + ")"
    pad = "\t" * (ind + 1)
    parts = [x[0]] if x and not isinstance(x[0], list) else []
    body = x[1:] if parts else x
    out = "(" + " ".join(parts)
    for y in body:
        if isinstance(y, list):
            out += "\n" + pad + dump(y, ind + 1)
        else:
            out += " " + y
    return out + "\n" + "\t" * ind + ")"


def q(s):
    return '"' + str(s).replace("\\", "\\\\").replace('"', '\\"') + '"'


def node(name, *rest):
    return [name] + list(rest)


def find(lst, key):
    return [x for x in lst if isinstance(x, list) and x and x[0] == key]


# ----------------------------------------------------------------- symbol library
_LIBS = {}


def lib_tree(lib):
    if lib not in _LIBS:
        path = os.path.join(HERE, "handctl.kicad_sym") if lib == "handctl" else os.path.join(KLIB, lib + ".kicad_sym")
        _LIBS[lib] = {x[1].strip('"'): x for x in parse(open(path).read())[0] if isinstance(x, list) and x[0] == "symbol"}
    return _LIBS[lib]


def flat_symbol(lib, name):
    """Return the symbol flattened (extends resolved) and named 'lib:name' for lib_symbols."""
    syms = lib_tree(lib)
    s = syms[name]
    ext = find(s, "extends")
    if ext:
        base = flat_symbol(lib, ext[0][1].strip('"'))
        bname = base[1].strip('"').split(":", 1)[1]
        out = ["symbol", q(lib + ":" + name)]
        props = {p[1]: p for p in find(s, "property")}
        for item in base[2:]:
            if isinstance(item, list) and item[0] == "property" and item[1] in props:
                out.append(props.pop(item[1]))
            elif isinstance(item, list) and item[0] == "symbol":
                sub = list(item)
                sub[1] = sub[1].replace(bname, name, 1)
                out.append(sub)
            else:
                out.append(item)
        out.extend(props.values())
        return out
    out = list(s)
    out[1] = q(lib + ":" + name)
    return out


def pins_of(sym):
    """{number: (name, type, x, y, rot)} for units 0 and 1 of a flattened symbol."""
    res = {}
    for sub in find(sym, "symbol"):
        unit = sub[1].strip('"').rsplit("_", 2)[-2]
        if unit not in ("0", "1"):
            continue
        for p in find(sub, "pin"):
            at = find(p, "at")[0]
            nm = find(p, "name")[0][1].strip('"')
            nu = find(p, "number")[0][1].strip('"')
            res[nu] = (nm, p[1], float(at[1]), float(at[2]), int(float(at[3])) if len(at) > 3 else 0)
    return res


# ----------------------------------------------------------------- the DRV8876 symbol
DRV_PINS = [  # number, name, type, side (L/R), slot   -- TI SLVSDS7B table 5-1, PWP package
    ("1", "EN/IN1", "input", "L", 0), ("2", "PH/IN2", "input", "L", 1), ("3", "~{nSLEEP}", "input", "L", 2),
    ("16", "PMODE", "input", "L", 3), ("7", "IMODE", "input", "L", 4), ("5", "VREF", "input", "L", 5),
    ("4", "~{nFAULT}", "open_collector", "L", 6), ("6", "IPROPI", "output", "L", 7),
    ("11", "VM", "power_in", "R", 0), ("12", "VCP", "passive", "R", 1), ("13", "CPH", "passive", "R", 2),
    ("14", "CPL", "passive", "R", 3), ("8", "OUT1", "output", "R", 4), ("10", "OUT2", "output", "R", 5),
    ("9", "PGND", "power_in", "R", 6), ("15", "GND", "power_in", "R", 7), ("17", "PAD", "passive", "R", 8),
]


def write_drv_lib():
    pins = []
    for num, nm, typ, side, slot in DRV_PINS:
        x = -12.7 if side == "L" else 12.7
        y = 10.16 - 2.54 * slot
        rot = 0 if side == "L" else 180
        pins.append('\t\t\t(pin %s line (at %.2f %.2f %d) (length 2.54) (name %s (effects (font (size 1.27 1.27)))) '
                    '(number %s (effects (font (size 1.27 1.27)))))' % (typ, x, y, rot, q(nm), q(num)))
    txt = """(kicad_symbol_lib
	(version 20231120)
	(generator "handctl_gen")
	(symbol "DRV8876PWP"
		(pin_names (offset 1.016))
		(exclude_from_sim no) (in_bom yes) (on_board yes)
		(property "Reference" "U" (at 0 13.97 0) (effects (font (size 1.27 1.27))))
		(property "Value" "DRV8876PWPR" (at 0 -13.97 0) (effects (font (size 1.27 1.27))))
		(property "Footprint" "Package_SO:HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP3.4x5mm_Mask2.46x2.31mm_ThermalVias" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
		(property "Datasheet" "https://www.ti.com/lit/ds/symlink/drv8876.pdf" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
		(property "Description" "H-bridge brushed DC motor driver, 4.5-37 V, 3.5 A peak, integrated current sense (IPROPI) and regulation, HTSSOP-16 PWP" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))
		(symbol "DRV8876PWP_0_1"
			(rectangle (start -10.16 12.7) (end 10.16 -12.7) (stroke (width 0.254) (type default)) (fill (type background)))
		)
		(symbol "DRV8876PWP_1_1"
%s
		)
	)
)
""" % "\n".join(pins)
    with open(os.path.join(HERE, "handctl.kicad_sym"), "w") as f:
        f.write(txt)


# ----------------------------------------------------------------- the design
# Each part: ref, lib, symbol, value, footprint, lcsc, {pin number: net or None (no-connect)}
PARTS = []


def part(ref, lib, sym, value, fp, lcsc, pins, group="misc", note=""):
    PARTS.append({"ref": ref, "lib": lib, "sym": sym, "value": value, "footprint": fp, "lcsc": lcsc,
                  "pins": pins, "group": group, "note": note})


FP_R = "Resistor_SMD:R_0603_1608Metric"
FP_C = "Capacitor_SMD:C_0603_1608Metric"
FP_C08 = "Capacitor_SMD:C_0805_2012Metric"
FP_TSSOP16 = "Package_SO:TSSOP-16_4.4x5mm_P0.65mm"
# LCSC numbers. JLCPCB "basic" passives; ICs extended. See README for which were checked online.
L_R = {"10k": "C25804", "1k": "C21190", "5.1k": "C23186", "27": "C25190", "100k": "C25803", "3.3k": "C22978",
       "2.2k": "C4190", "330": "C23138", "4.7k": "C23162", "33": "C23140"}
L_C = {"100n": "C14663", "1u": "C15849", "4.7u": "C19666", "10u25": "C15850", "22n": "C21122", "15p": "C1644",
       "22u": "C45783", "1n": "C1588"}

_n = {"R": 0, "C": 0}


def R(val, a, b, group="misc", fp=FP_R):
    _n["R"] += 1
    part("R%d" % _n["R"], "Device", "R", val, fp, L_R.get(val, ""), {"1": a, "2": b}, group)


def C(val, a, b="GND", group="misc", fp=None, label=None, lcsc=None):
    _n["C"] += 1
    fp = fp or (FP_C08 if val in ("10u25", "22u") else FP_C)
    shown = {"10u25": "10u 25V", "22n": "22n 50V", "100n": "100n"}.get(val, val)
    part("C%d" % _n["C"], "Device", "C", label or shown, fp, lcsc or L_C.get(val, ""), {"1": a, "2": b}, group)


def flag(net):
    PARTS.append({"ref": "#FLG_" + net, "lib": "power", "sym": "PWR_FLAG", "value": "PWR_FLAG", "footprint": "",
                  "lcsc": "", "pins": {"1": net}, "group": "flags", "note": ""})


def build():
    # --------------------------------------------------------------- power entry (12 V, 10 A)
    g = "power"
    part("J1", "Connector_Generic", "Conn_01x02", "XT30PW-M 12V IN", "Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal",
         "C431092", {"1": "VIN_RAW", "2": "GND"}, g)
    part("F1", "Device", "Fuse", "10A mini blade", "Fuse:Fuse_Blade_Mini_directSolder", "C3164524",
         {"1": "VIN_RAW", "2": "VIN_F"}, g, "solder-in mini blade fuse clips; fit a 10 A ATM fuse")
    part("Q1", "Transistor_FET", "SUD19P06-60", "AOD4185", "Package_TO_SOT_SMD:TO-252-2", "C400894",
         {"1": "Q1_G", "2": "VIN_F", "3": "VM_P"}, g, "reverse-polarity P-FET, -40 V, 15 mOhm")
    R("10k", "Q1_G", "GND", g)
    part("D1", "Device", "D_Zener", "BZT52C12", "Diode_SMD:D_SOD-123", "C8062", {"1": "VM_P", "2": "Q1_G"}, g,
         "clamps P-FET gate-source to 12 V")
    part("D2", "Device", "D_TVS", "SMBJ15CA", "Diode_SMD:D_SMB", "C113989", {"1": "VM_P", "2": "GND"}, g)
    part("R_SH", "Device", "R", "5m 1W", "Resistor_SMD:R_2512_6332Metric", "C2933920", {"1": "VM_P", "2": "VM"}, g,
         "12 V feed shunt for IBUS_SENSE")
    part("U4", "Amplifier_Current", "INA180A2", "INA180A2", "Package_TO_SOT_SMD:SOT-23-5", "C192764",
         {"1": "IBUS_SENSE", "2": "GND", "3": "VM_P", "4": "VM", "5": "3V3"}, g)
    C("100n", "3V3", group=g)
    C("100n", "IBUS_SENSE", group=g)
    for i in range(2):
        part("C_B%d" % (i + 1), "Device", "C_Polarized", "470u 25V", "Capacitor_SMD:CP_Elec_10x10", "C3343",
             {"1": "VM", "2": "GND"}, g)
    R("10k", "VM", "VM_SENSE", g)
    R("2.2k", "VM_SENSE", "GND", g)
    C("100n", "VM_SENSE", group=g)
    part("D_VM", "Device", "LED", "red VM", "LED_SMD:LED_0603_1608Metric", "C2286", {"1": "GND", "2": "LED_VM"}, g)
    R("4.7k", "VM", "LED_VM", g)
    # E-stop: NC switch between ESTOP_N and GND. Open (pressed, or unplugged) -> ESTOP_N high ->
    # Q2 pulls DRV_SLEEP_N low, overriding the MCU, which drives it only through 1k.
    part("J_ESTOP", "Connector_Generic", "Conn_01x02", "E-STOP (NC)", "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
         "C158012", {"1": "ESTOP_N", "2": "GND"}, g)
    R("10k", "ESTOP_N", "3V3", g)
    C("100n", "ESTOP_N", group=g)
    part("Q2", "Transistor_FET", "2N7002", "2N7002", "Package_TO_SOT_SMD:SOT-23", "C8545",
         {"1": "ESTOP_N", "2": "GND", "3": "DRV_SLEEP_N"}, g, "E-stop override of DRV_SLEEP_N")
    R("1k", "SLEEP_CMD", "DRV_SLEEP_N", g)
    R("100k", "DRV_SLEEP_N", "GND", g)
    R("10k", "DRV_FAULT_N", "3V3", g)
    # VREF for all DRV8876 current regulators: 3V3 / 2 = 1.65 V; ITRIP = VREF / (R_IPROPI * 1000 uA/A)
    R("10k", "3V3", "VREF", g)
    R("10k", "VREF", "GND", g)
    C("1u", "VREF", group=g)

    # --------------------------------------------------------------- logic supply 3V3
    g = "logic_power"
    part("D3", "Device", "D_Schottky", "B5819W", "Diode_SMD:D_SOD-123", "C8598", {"1": "VIN_LOGIC", "2": "VM"}, g)
    part("D4", "Device", "D_Schottky", "B5819W", "Diode_SMD:D_SOD-123", "C8598", {"1": "VIN_LOGIC", "2": "VBUS"}, g)
    part("U5", "Regulator_Switching", "AP63203WU", "AP63203WU-7", "Package_TO_SOT_SMD:TSOT-23-6", "C780769",
         {"1": "3V3", "2": "VIN_LOGIC", "3": "VIN_LOGIC", "4": "GND", "5": "SW_3V3", "6": "BST_3V3"}, g)
    C("10u25", "VIN_LOGIC", group=g)
    C("100n", "VIN_LOGIC", group=g)
    C("100n", "BST_3V3", "SW_3V3", group=g)
    part("L1", "Device", "L", "4.7uH 2A", "Inductor_SMD:L_Bourns-SRN4018", "C339747", {"1": "SW_3V3", "2": "3V3"}, g)
    C("22u", "3V3", group=g)
    C("22u", "3V3", group=g)

    # --------------------------------------------------------------- MCU
    g = "mcu"
    gp = {}
    for n in range(1, 17):
        gp[n - 1] = "EN%d" % n
    for n in range(17, 25):
        gp[n + 15] = "EN%d" % n
    gp.update({16: "ENC_DATA", 17: "ENC_CLK", 18: "ENC_LOAD_N", 19: "DIR_DATA", 20: "DIR_CLK", 21: "DIR_LATCH",
               22: "DIR_OE_N", 23: "IMUX_S0", 24: "IMUX_S1", 25: "IMUX_S2", 26: "SLEEP_CMD", 27: "DRV_FAULT_N",
               28: "UART_TX", 29: "UART_RX", 30: "ESTOP_N", 31: "LED_STATUS", 40: "IMUX0", 41: "IMUX1",
               42: "IMUX2", 43: "VM_SENSE", 44: "IBUS_SENSE", 45: "SPARE45", 46: "I2C_SDA", 47: "I2C_SCL"})
    mcu_syms = pins_of(flat_symbol("MCU_RaspberryPi", "RP2350B"))
    mp = {}
    for num, (nm, typ, x, y, r) in mcu_syms.items():
        m = re.match(r"GPIO(\d+)", nm)
        if m:
            mp[num] = gp[int(m.group(1))]
        elif nm == "IOVDD" or nm in ("USB_OTP_VDD", "QSPI_IOVDD", "ADC_AVDD", "VREG_VIN"):
            mp[num] = "3V3"
        elif nm == "DVDD" or nm == "VREG_FB":
            mp[num] = "DVDD"
        else:
            mp[num] = {"VREG_AVDD": "VREG_AVDD", "VREG_PGND": "GND", "VREG_LX": "VREG_LX", "GND": "GND",
                       "XIN": "XIN", "XOUT": "XOUT", "SWCLK": "SWCLK", "SWDIO": "SWDIO", "RUN": "RUN",
                       "USB_DM": "USB_DM_MCU", "USB_DP": "USB_DP_MCU", "QSPI_SD0": "QSPI_SD0", "QSPI_SD1": "QSPI_SD1",
                       "QSPI_SD2": "QSPI_SD2", "QSPI_SD3": "QSPI_SD3", "QSPI_SCLK": "QSPI_SCLK",
                       "~{QSPI_SS}": "QSPI_SS"}[nm]
    part("U1", "MCU_RaspberryPi", "RP2350B", "RP2350B", "Package_DFN_QFN:QFN-80-1EP_10x10mm_P0.4mm_EP3.4x3.4mm",
         "C42415655", mp, g)
    for _ in range(8):
        C("100n", "3V3", group=g)                    # one per IOVDD pin
    C("4.7u", "3V3", group=g)                        # VREG_VIN
    for _ in range(3):
        C("100n", "DVDD", group=g)
    C("4.7u", "DVDD", group=g)
    part("L2", "Device", "L", "3.3uH", "Inductor_SMD:L_Abracon_AOTA-B201610S", "C5832368", {"1": "VREG_LX", "2": "DVDD"}, g,
         "RP2350 core SMPS inductor (Pico 2 uses Abracon AOTA-B201610S3R3-101-T, polarity marked)")
    R("33", "3V3", "VREG_AVDD", g)
    C("4.7u", "VREG_AVDD", group=g)
    # crystal
    part("Y1", "Device", "Crystal_GND24", "12MHz", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", "C9002",
         {"1": "XIN", "2": "GND", "3": "XOUT_X", "4": "GND"}, g)
    R("1k", "XOUT", "XOUT_X", g)
    C("15p", "XIN", group=g)
    C("15p", "XOUT_X", group=g)
    # flash
    part("U2", "Memory_Flash", "W25Q128JVS", "W25Q128JVSIQ", "Package_SO:SOIC-8_5.3x5.3mm_P1.27mm", "C97521",
         {"1": "QSPI_SS", "2": "QSPI_SD1", "3": "QSPI_SD2", "4": "GND", "5": "QSPI_SD0", "6": "QSPI_SCLK",
          "7": "QSPI_SD3", "8": "3V3"}, g)
    C("100n", "3V3", group=g)
    R("10k", "QSPI_SS", "3V3", g)
    R("1k", "QSPI_SS", "BOOT_SW", g)
    part("SW1", "Switch", "SW_Push", "BOOTSEL", "Button_Switch_SMD:SW_Push_1P1T_NO_CK_KMR2", "C72443",
         {"1": "BOOT_SW", "2": "GND"}, g)
    part("SW2", "Switch", "SW_Push", "RESET", "Button_Switch_SMD:SW_Push_1P1T_NO_CK_KMR2", "C72443",
         {"1": "RUN", "2": "GND"}, g)
    R("10k", "RUN", "3V3", g)
    C("100n", "RUN", group=g)
    # USB-C (device, USB 2.0 FS)
    part("J2", "Connector", "USB_C_Receptacle_USB2.0_16P", "USB-C", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
         "C165948", {"A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "A4": "VBUS", "A9": "VBUS", "B4": "VBUS",
                     "B9": "VBUS", "A5": "CC1", "B5": "CC2", "A6": "USB_DP", "B6": "USB_DP", "A7": "USB_DM",
                     "B7": "USB_DM", "A8": None, "B8": None, "SH": "GND"}, g)
    R("5.1k", "CC1", "GND", g)
    R("5.1k", "CC2", "GND", g)
    R("27", "USB_DP_MCU", "USB_DP", g)
    R("27", "USB_DM_MCU", "USB_DM", g)
    part("U3", "Power_Protection", "USBLC6-2SC6", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6", "C7519",
         {"1": "USB_DP", "2": "GND", "3": "USB_DM", "4": "USB_DM", "5": "VBUS", "6": "USB_DP"}, g)
    C("4.7u", "VBUS", group=g)
    # debug / expansion
    part("J3", "Connector_Generic", "Conn_01x03", "SWD", "Connector_JST:JST_SH_SM03B-SRSS-TB_1x03-1MP_P1.00mm_Horizontal",
         "C160403", {"1": "SWCLK", "2": "GND", "3": "SWDIO"}, g, "Raspberry Pi debug connector order")
    part("J4", "Connector_Generic", "Conn_01x05", "AUX UART", "Connector_PinHeader_2.54mm:PinHeader_1x05_P2.54mm_Vertical",
         "C2337", {"1": "3V3", "2": "GND", "3": "UART_TX", "4": "UART_RX", "5": "SPARE45"}, g)
    part("J5", "Connector_Generic", "Conn_01x04", "Qwiic", "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
         "C160404", {"1": "GND", "2": "3V3", "3": "I2C_SDA", "4": "I2C_SCL"}, g)
    R("4.7k", "I2C_SDA", "3V3", g)
    R("4.7k", "I2C_SCL", "3V3", g)
    part("D_ST", "Device", "LED", "green STATUS", "LED_SMD:LED_0603_1608Metric", "C72043",
         {"1": "GND", "2": "LED_ST"}, g)
    R("330", "LED_STATUS", "LED_ST", g)
    for i in range(4):
        part("H%d" % (i + 1), "Mechanical", "MountingHole_Pad", "M3", "MountingHole:MountingHole_3.2mm_M3_Pad_Via", "",
             {"1": "GND"}, "mech")

    # --------------------------------------------------------------- encoder input chain (6 x 74HC165)
    g = "logic"
    for k in range(6):
        pins = {"1": "ENC_LOAD_N", "2": "ENC_CLK", "15": "GND", "8": "GND", "16": "3V3", "7": None,
                "9": "ENC_DATA" if k == 0 else "ENC_CH%d" % k,
                "10": "GND" if k == 5 else "ENC_CH%d" % (k + 1)}
        dn = {"D0": "11", "D1": "12", "D2": "13", "D3": "14", "D4": "3", "D5": "4", "D6": "5", "D7": "6"}
        for d in range(8):
            b = 8 * k + (7 - d)                       # first bit out after load = D7 of chip 0
            ch, s = b // 2 + 1, "AB"[b % 2]
            pins[dn["D%d" % d]] = "ENC%d_%s" % (ch, s)
        part("U_E%d" % k, "74xx", "74HC165", "74HC165PW", FP_TSSOP16, "C80696", pins, g)
        C("100n", "3V3", group=g)
    for a in range(12):                               # 10k pull-ups, 4 per array
        sig = ["ENC%d_%s" % (4 * a // 2 + i // 2 + 1, "AB"[i % 2]) for i in range(4)]
        part("RN%d" % (a + 1), "Device", "R_Pack04", "4x10k", "Resistor_SMD:R_Array_Convex_4x0603", "C29718",
             {"1": sig[0], "2": sig[1], "3": sig[2], "4": sig[3], "5": "3V3", "6": "3V3", "7": "3V3", "8": "3V3"}, g)
    # --------------------------------------------------------------- direction chain (3 x 74HC595)
    q_pins = ["15", "1", "2", "3", "4", "5", "6", "7"]   # QA..QH
    for k in range(3):
        pins = {"8": "GND", "16": "3V3", "10": "3V3", "11": "DIR_CLK", "12": "DIR_LATCH", "13": "DIR_OE_N",
                "14": "DIR_DATA" if k == 0 else "DIR_CH%d" % k, "9": None if k == 2 else "DIR_CH%d" % (k + 1)}
        for i in range(8):
            pins[q_pins[i]] = "PH%d" % (8 * k + i + 1)
        part("U_P%d" % k, "74xx", "74HC595", "74HC595PW", FP_TSSOP16, "C5948", pins, g)
        C("100n", "3V3", group=g)
    R("10k", "DIR_OE_N", "3V3", g)
    # --------------------------------------------------------------- current-sense muxes (3 x 74HC4051)
    a_pins = ["13", "14", "15", "12", "1", "5", "2", "4"]   # A0..A7
    for m in range(3):
        pins = {"16": "3V3", "8": "GND", "7": "GND", "6": "GND", "11": "IMUX_S0", "10": "IMUX_S1", "9": "IMUX_S2",
                "3": "IMUX%d" % m}
        for i in range(8):
            pins[a_pins[i]] = "IPROPI%d" % (8 * m + i + 1)
        part("U_M%d" % m, "74xx", "74HC4051", "74HC4051PW", FP_TSSOP16, "C5645", pins, g)
        C("100n", "3V3", group=g)
        C("1n", "IMUX%d" % m, group=g)

    # --------------------------------------------------------------- 24 motor channels
    for n in range(1, 25):
        g = "ch%d" % n
        part("U_D%d" % n, "handctl", "DRV8876PWP", "DRV8876PWPR",
             "Package_SO:HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP3.4x5mm_Mask2.46x2.31mm_ThermalVias", "C575551",
             {"1": "EN%d" % n, "2": "PH%d" % n, "3": "DRV_SLEEP_N", "4": "DRV_FAULT_N", "5": "VREF",
              "6": "IPROPI%d" % n, "7": "GND", "8": "M%d_1" % n, "9": "GND", "10": "M%d_2" % n, "11": "VM",
              "12": "VCP%d" % n, "13": "CPH%d" % n, "14": "CPL%d" % n, "15": "GND", "16": "GND", "17": "GND"}, g)
        C("22n", "CPH%d" % n, "CPL%d" % n, group=g)
        C("100n", "VCP%d" % n, "VM", group=g, label="100n 25V")
        C("100n", "VM", group=g, label="100n 25V")
        C("10u25", "VM", group=g)
        R("3.3k", "IPROPI%d" % n, "GND", g)
        part("J_M%d" % n, "Connector_Generic", "Conn_01x06", "MOTOR %d" % n,
             "Connector_JST:JST_PH_B6B-PH-K_1x06_P2.00mm_Vertical", "C131342",
             {"1": "M%d_1" % n, "2": "GND", "3": "ENC%d_A" % n, "4": "ENC%d_B" % n, "5": "3V3", "6": "M%d_2" % n}, g)

    for net in ("VM", "3V3", "GND", "DVDD", "VREG_AVDD", "VIN_LOGIC", "VM_P"):
        flag(net)


# ----------------------------------------------------------------- emit
def emit():
    root = uid("root")
    used = {}
    for p in PARTS:
        used[(p["lib"], p["sym"])] = flat_symbol(p["lib"], p["sym"])
    lib_symbols = ["lib_symbols"] + list(used.values())
    items = []
    # layout: groups in columns on an A0 sheet
    order = ["power", "logic_power", "mcu", "logic", "mech", "flags"] + ["ch%d" % n for n in range(1, 25)]
    gx, gy = 25.4, 25.4
    col_w = 76.2
    x0 = {}
    col = 0
    groups = {}
    for p in PARTS:
        groups.setdefault(p["group"], []).append(p)
    for gname in order:
        ps = groups.get(gname, [])
        if not ps:
            continue
        x, y = gx + col * col_w, gy
        for p in ps:
            sym = used[(p["lib"], p["sym"])]
            pins = pins_of(sym)
            ys = [v[3] for v in pins.values()] or [0]
            h = max(ys) - min(ys) + 15.24
            if p["sym"] == "RP2350B":
                h += 10
            if y + h > 800:
                col += 1
                x, y = gx + col * col_w, gy
            if p["sym"] in ("RP2350B",):
                x += 0
            X, Y = round(x / 2.54) * 2.54 + 25.4, round((y + max(ys) + 5.08) / 2.54) * 2.54
            p["_at"] = (X, Y)
            y += h
        col += 1 if gname not in ("flags",) else 1
    for p in PARTS:
        X, Y = p["_at"]
        sym = used[(p["lib"], p["sym"])]
        pins = pins_of(sym)
        is_flag = p["lib"] == "power"
        props = [
            ["property", q("Reference"), q(p["ref"] if not is_flag else "#FLG%02d" % PARTS.index(p)),
             ["at", "%.2f" % (X + 3.81), "%.2f" % (Y - 1.27), "0"], ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", "left"]] + ([] if not is_flag else ["hide"])],
            ["property", q("Value"), q(p["value"]), ["at", "%.2f" % (X + 3.81), "%.2f" % (Y + 1.27), "0"],
             ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", "left"]]],
            ["property", q("Footprint"), q(p["footprint"]), ["at", "%.2f" % X, "%.2f" % Y, "0"], ["effects", ["font", ["size", "1.27", "1.27"]], "hide"]],
            ["property", q("Datasheet"), q(""), ["at", "%.2f" % X, "%.2f" % Y, "0"], ["effects", ["font", ["size", "1.27", "1.27"]], "hide"]],
        ]
        if p["lcsc"]:
            props.append(["property", q("LCSC"), q(p["lcsc"]), ["at", "%.2f" % X, "%.2f" % Y, "0"], ["effects", ["font", ["size", "1.27", "1.27"]], "hide"]])
        ref = props[0][2].strip('"')
        s = ["symbol", ["lib_id", q(p["lib"] + ":" + p["sym"])], ["at", "%.2f" % X, "%.2f" % Y, "0"], ["unit", "1"],
             ["exclude_from_sim", "no"], ["in_bom", "no" if (is_flag or p["ref"].startswith("H")) else "yes"],
             ["on_board", "no" if is_flag else "yes"], ["dnp", "no"], ["uuid", q(uid("sym", ref))]] + props
        for num in pins:
            s.append(["pin", q(num), ["uuid", q(uid("pin", ref, num))]])
        s.append(["instances", ["project", q("handctl"), ["path", q("/" + root), ["reference", q(ref)], ["unit", "1"]]]])
        items.append(s)
        for num, (nm, typ, px, py, rot) in pins.items():
            if num not in p["pins"]:
                raise SystemExit("%s pin %s (%s) not assigned" % (p["ref"], num, nm))
            net = p["pins"][num]
            ax, ay = round(X + px, 2), round(Y - py, 2)
            if net is None:
                items.append(["no_connect", ["at", "%.2f" % ax, "%.2f" % ay], ["uuid", q(uid("nc", ref, num))]])
                continue
            lang = {0: 180, 180: 0, 90: 270, 270: 90}[rot]
            just = "right" if lang in (180, 270) else "left"
            items.append(["label", q(net), ["at", "%.2f" % ax, "%.2f" % ay, str(lang)], ["fields_autoplaced", "yes"],
                          ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", just, "bottom"]],
                          ["uuid", q(uid("lab", ref, num))]])
        extra = set(p["pins"]) - set(pins)
        if extra:
            raise SystemExit("%s has no pins %s" % (p["ref"], extra))
    title = ["title_block", ["title", q("HandCtl - ANTHROHAND R3 motor controller")], ["date", q("2026-12-18")],
             ["rev", q("A")], ["comment", "1", q("RP2350B + 24 x DRV8876, generated by gen_schematic.py - do not hand-edit")]]
    doc = ["kicad_sch", ["version", "20231120"], ["generator", q("eeschema")], ["generator_version", q("8.0")],
           ["uuid", q(root)], ["paper", q("A0")], title, lib_symbols] + items + \
          [["sheet_instances", ["path", q("/"), ["page", q("1")]]]]
    with open(os.path.join(HERE, "handctl.kicad_sch"), "w") as f:
        f.write(dump(doc) + "\n")
    # Project library tables: the project names every stock library it uses, so it opens and
    # passes ERC/DRC on a machine whose global KiCad tables are empty (kicad-cli on a fresh install).
    libs = sorted({p["lib"] for p in PARTS} - {"handctl"})
    with open(os.path.join(HERE, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table\n\t(version 7)\n\t(lib (name "handctl")(type "KiCad")(uri "${KIPRJMOD}/handctl.kicad_sym")(options "")(descr "HandCtl project symbols"))\n')
        for l in libs:
            f.write('\t(lib (name "%s")(type "KiCad")(uri "${KICAD10_SYMBOL_DIR}/%s.kicad_sym")(options "")(descr ""))\n' % (l, l))
        f.write(')\n')
    fps = sorted({p["footprint"].split(":")[0] for p in PARTS if p["footprint"]})
    with open(os.path.join(HERE, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table\n\t(version 7)\n')
        for l in fps:
            f.write('\t(lib (name "%s")(type "KiCad")(uri "${KICAD10_FOOTPRINT_DIR}/%s.pretty")(options "")(descr ""))\n' % (l, l))
        f.write(')\n')
    pro = os.path.join(HERE, "handctl.kicad_pro")
    if not os.path.exists(pro):
        with open(pro, "w") as f:
            json.dump({"meta": {"filename": "handctl.kicad_pro", "version": 1}}, f, indent=2)
    nets = {}
    for p in PARTS:
        if p["lib"] == "power":
            continue
        for num, net in p["pins"].items():
            if net:
                nets.setdefault(net, []).append([p["ref"], num])
    with open(os.path.join(HERE, "netlist.json"), "w") as f:
        json.dump({"parts": [{k: v for k, v in p.items() if not k.startswith("_")} for p in PARTS if p["lib"] != "power"],
                   "nets": nets}, f, indent=1)
    print("parts:", sum(1 for p in PARTS if p["lib"] != "power"), "nets:", len(nets))


if __name__ == "__main__":
    write_drv_lib()
    build()
    emit()
