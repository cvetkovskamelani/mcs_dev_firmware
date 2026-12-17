# Fusion script: dumps mass, volume, material, centre of mass and inertia of every body in the
# active design (in the top assembly's coordinates) to mass_dump.json in the Vibration testing folder.
# Read-only: it changes nothing in the design.
import adsk.core, adsk.fusion, json, traceback

OUT = r"C:\Users\MelaniCvetkovska\DPhi Space\R&D-OmniSat - SystemEngineering\Modulatiry Camera System\Software\Vibration testing\mass_dump.json"

def props(p):
    ok, xx, yy, zz, xy, yz, xz = p.getXYZMomentsOfInertia()
    c = p.centerOfMass
    return {"mass_kg": p.mass, "volume_cm3": p.volume, "com_cm": [c.x, c.y, c.z],
            "I_origin_kgcm2": {"xx": xx, "yy": yy, "zz": zz, "xy": xy, "yz": yz, "xz": xz}}

def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        acc = adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy
        root = design.rootComponent
        out = {"document": app.activeDocument.name,
               "root": props(root.getPhysicalProperties(acc)), "bodies": []}
        def add(body, path):
            if not body.isSolid:
                return
            d = props(body.getPhysicalProperties(acc))
            d.update({"path": path, "body": body.name,
                      "material": body.material.name if body.material else "",
                      "visible": body.isVisible})
            out["bodies"].append(d)
        for b in root.bRepBodies:
            add(b, "(root)")
        for occ in root.allOccurrences:
            for b in occ.bRepBodies:
                add(b, occ.fullPathName)
        with open(OUT, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=1)
        ui.messageBox(f"Saved {len(out['bodies'])} bodies to\n{OUT}")
    except Exception:
        ui.messageBox("MassDump failed:\n" + traceback.format_exc())
