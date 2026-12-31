"""The steering interceptor's circuit: every part, and the net on each of its pins. make_schematic.py and make_pcb.py both read this, so it is the one place to change the circuit.

Nets named after the wires: RED and GREEN come from the torque sensor, BLACK and WHITE go to the power steering computer.
Where the values come from: README.md in this folder.
"""

ESP_PINS = ["3V3", "3V3", "RST", "IO4", "IO5", "IO6", "IO7", "IO15", "IO16", "IO17", "IO18", "IO8", "IO3", "IO46", "IO9", "IO10", "IO11", "IO12", "IO13", "IO14", "5V", "GND",
            "GND", "TX", "RX", "IO1", "IO2", "IO42", "IO41", "IO40", "IO39", "IO38", "IO37", "IO36", "IO35", "IO0", "IO45", "IO48", "IO47", "IO21", "IO20", "IO19", "GND", "GND"]   # J1 1-22, then J3 1-22

R = ("Device", "R", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal")
C = ("Device", "C", "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm")

# ref: ((symbol library, symbol, footprint), value, {pin: net}). Pins that are not listed are unconnected.
PARTS = {
    "J1": (("Connector", "DE9_Pins_MountingHoles", "Connector_Dsub:DSUB-9_Pins_Horizontal_P2.77x2.84mm_EdgePinOffset7.70mm_Housed_MountingHolesOffset9.12mm"), "SENSOR DE-9 male",
           {"1": "RED", "2": "RED", "3": "GND", "4": "GREEN", "5": "GREEN", "6": "BLACK", "7": "BLACK", "8": "WHITE", "9": "WHITE"}),
    "K1": (("Relay", "Relay_DPDT", "Relay_THT:Relay_DPDT_Omron_G6K-2P-Y"), "G6K-2P-Y DC4.5",
           {"A1": "5V", "A2": "COIL", "11": "BLACK", "12": "RED", "14": "BLACK_OUT", "21": "WHITE", "22": "GREEN", "24": "WHITE_OUT"}),
    "Q1": (("Transistor_BJT", "2N3904", "Package_TO_SOT_THT:TO-92_Inline_Wide"), "2N3904", {"1": "GND", "2": "BASE", "3": "COIL"}),
    "R1": (R, "1k", {"1": "RELAY", "2": "BASE"}),
    "R2": (R, "10k", {"1": "RELAY", "2": "GND"}),
    "D1": (("Device", "D_Zener", "Diode_THT:D_DO-35_SOD27_P7.62mm_Horizontal"), "1N5245B 15V", {"1": "COIL", "2": "GND"}),

    "U1": (("interceptor", "ESP32-S3-DevKitC-1", "interceptor:ESP32-S3-DevKitC-1"), "ESP32-S3-DevKitC-1",
           {"1": "3V3", "2": "3V3", "4": "RED_ADC", "5": "GREEN_ADC", "6": "BLACK_ADC", "7": "WHITE_ADC", "8": "CAN_RX", "9": "CAN_TX", "16": "CS", "17": "SDI", "18": "SCK", "20": "RELAY", "21": "5V", "22": "GND",
            "23": "GND", "43": "GND", "44": "GND"}),

    "U2": (("Analog_DAC", "MCP4822", "Package_DIP:DIP-8_W7.62mm"), "MCP4822-E/P", {"1": "5V", "2": "CS_5V", "3": "SCK_5V", "4": "SDI_5V", "5": "GND", "6": "WHITE_DAC", "7": "GND", "8": "BLACK_DAC"}),
    "U3": (("74xx", "74AHCT125", "Package_DIP:DIP-14_W7.62mm"), "SN74AHCT125N",
           {"1": "GND", "2": "CS", "3": "CS_5V", "4": "GND", "5": "SCK", "6": "SCK_5V", "7": "GND", "9": "GND", "10": "GND", "11": "SDI_5V", "12": "SDI", "13": "GND", "14": "5V"}),
    "R3": (R, "10k", {"1": "3V3", "2": "CS"}),
    "R4": (R, "22", {"1": "BLACK_DAC", "2": "BLACK_OUT"}),
    "R5": (R, "22", {"1": "WHITE_DAC", "2": "WHITE_OUT"}),
    "C1": (C, "100n", {"1": "5V", "2": "GND"}),
    "C2": (C, "100n", {"1": "5V", "2": "GND"}),
    "C3": (("Device", "C_Polarized", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm"), "47u 16V", {"1": "5V", "2": "GND"}),

    "J2": (("Connector_Generic", "Conn_01x02", "Connector_Phoenix_MC:PhoenixContact_MC_1,5_2-G-3.5_1x02_P3.50mm_Horizontal"), "CAN", {"1": "CANH", "2": "CANL"}),
    "U4": (("Interface_CAN_LIN", "SN65HVD230", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm"), "SN65HVD230DR", {"1": "CAN_TX", "2": "GND", "3": "3V3", "4": "CAN_RX", "6": "CANL", "7": "CANH", "8": "LISTEN"}),
    "R6": (R, "1k", {"1": "3V3", "2": "LISTEN"}),
    "JP1": (("Connector_Generic", "Conn_01x02", "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"), "TALK", {"1": "LISTEN", "2": "GND"}),
    "C4": (C, "100n", {"1": "3V3", "2": "GND"}),

    # 12 V supply, left empty at first
    "J3": (("Connector_Generic", "Conn_01x02", "Connector_Phoenix_MSTB:PhoenixContact_MSTBA_2,5_2-G-5,08_1x02_P5.08mm_Horizontal"), "12V", {"1": "12V", "2": "12V_RETURN"}),
    "D2": (("Device", "D_Zener", "Diode_THT:D_DO-15_P12.70mm_Horizontal"), "P6KE33A", {"1": "12V", "2": "12V_RETURN"}),
    "C5": (("Device", "C_Polarized", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm"), "10u 50V", {"1": "12V", "2": "12V_RETURN"}),
    "U5": (("Converter_DCDC_Isolated", "TMR4-2411WI", "Converter_DCDC:Converter_DCDC_TRACO_TMR4-xxxxWI_THT"), "TMR4-2411WI", {"1": "12V_RETURN", "2": "12V", "6": "5V_CONVERTER", "7": "GND"}),
    "D3": (("Device", "D_Schottky", "Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal"), "1N5817", {"1": "5V", "2": "5V_CONVERTER"}),
}
LATER = {"J3", "D2", "C5", "U5", "D3"}   # not fitted at first

# Each signal wire: a divider that takes 4.7 V down to 2.8 V, and a small capacitor at the ESP's pin
for i, wire in enumerate(["RED", "GREEN", "BLACK", "WHITE"]):
    PARTS[f"R{10 + i}"] = (R, "15k 1%", {"1": wire, "2": f"{wire}_ADC"})
    PARTS[f"R{20 + i}"] = (R, "22k 1%", {"1": f"{wire}_ADC", "2": "GND"})
    PARTS[f"C{10 + i}"] = (C, "10n", {"1": f"{wire}_ADC", "2": "GND"})
