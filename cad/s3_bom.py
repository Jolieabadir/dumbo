# BOM from the model: component instances (grouped by base name), hardware bodies (by size/type), plus kit items.
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
import re, csv
try:
    TAGS = r" (FL|FR|RL|RR)$"
    PRINTED = {"Thigh": "Thigh U-bracket (2 plates + brace)", "Shank": "Shank with lug + ankle", "Crank": "Crank arm", "Pushrod": "Pushrod",
               "Pod cage": "Servo pod cage", "Caster housing": "Caster sleeve + flange", "Caster arm": "Caster arm (swept) + rod + ball cup",
               "Battery tray": "Battery tray", "Electronics deck": "Electronics deck", "Mantle skin": "Mantle shell", "Ear fin": "Ear fin", "Chassis": "Spine frame"}
    PURCH = {"HTD-35H servo": ("Hiwonder HTD-35H bus servo", "kit"), "LiPo 3S 2200mAh": ("Ovonic 3S 2200 mAh LiPo (XT60)", "kit"),
             "LiPo 3S 650mAh": ("Ovonic 3S 650 mAh LiPo (XT30)", "kit"), "Raspberry Pi 4B (STEP)": ("Raspberry Pi 4B", "kit"),
             "BusLinker": ("BusLinker / TTL-USB debug board", "kit"), "5V regulator": ("DC converter / 5 V regulator", "kit"),
             "Battery straps": ("Velcro strap 20 mm", "buy"), "Caster lock": ("3 mm steel cross-pin + pull ring + clip", "buy")}
    counts = {}
    for o in root.occurrences:
        n = o.component.name
        if not o.isLightBulbOn and "STEP" not in n: continue
        base = re.sub(TAGS, "", n); base = re.sub(r" \(\d+\)$", "", base)
        base = re.sub(r" (hip|crank)$", "", base); base = re.sub(r" (L|R)$", "", base)
        counts[base] = counts.get(base, 0) + 1
    rows = []
    for k, v in counts.items():
        for p, d in PRINTED.items():
            if k.startswith(p): rows.append(["Printed", d, v, "PLA (PETG for shell)", "print"]); break
        else:
            for p, (d, src) in PURCH.items():
                if k.startswith(p): rows.append(["Purchased", d, v * (1 if p != "Battery straps" else 4) if False else v, "-", src]); break
    hw = {}
    for o in root.allOccurrences:
        for b in o.component.bRepBodies:
            nm = b.name[3:] if b.name.startswith("HW ") else b.name
            m = re.match(r"(M[\d.]+x?\d* (?:SHCS|shoulder bolt)|M[\d.]+ (?:washer|heat-set insert|nylock nut))", nm)
            if m: hw[m.group(1)] = hw.get(m.group(1), 0) + 1
            if nm.startswith("bearing"): hw["MR83ZZ bearing 3x8x4"] = hw.get("MR83ZZ bearing 3x8x4", 0) + 1
            if nm == "ball caster": hw["20 mm Delrin (POM) ball"] = hw.get("20 mm Delrin (POM) ball", 0) + 1
            if nm.startswith("horn"): hw["Servo metal disc horn (with servo)"] = hw.get("Servo metal disc horn (with servo)", 0) + 1
    for k, v in sorted(hw.items()):
        src = "kit" if k.startswith(("M2x8", "M2x12")) or "horn" in k else "buy"
        rows.append(["Hardware", k, v, "steel/brass", src])
    rows.append(["Purchased", "XT60 + XT30 plugs", 2, "-", "kit"]); rows.append(["Purchased", "Micro SD card", 1, "-", "kit"])
    rows.append(["Purchased", "Servo daisy-chain leads 3-pin", 8, "-", "with servos"]); rows.append(["Purchased", "18 AWG silicone wire (power harness)", 1, "~0.5 m", "buy"])
    with open(B + 'bom.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(["Category", "Item", "Qty", "Material/Spec", "Source"]); w.writerows(rows)
    log(f"bom rows {len(rows)}", *[", ".join(map(str, r)) for r in rows])
except Exception: log(traceback.format_exc())
