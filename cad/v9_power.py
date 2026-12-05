# v9 power (Oct 26, after review): battery tray + electronics deck + 4 pillars -> ONE deck plate 170 x 140 x 3 on the frame
# top (FT=56 from params FRAME), bolted down through the 4 quadrants with 12 x M3x16 from below + nylocks. One 3S 2200 mAh pack
# (servos AND Pi via the LM2596). Layout (keep-out line from the thighs/cranks is 0.94|x| + 0.342|y| < 70):
#   battery pocket y 17..51 (top band), 2 zip ties through deck+frame | middle band y -8..14: BusLinker B / A on zip-tie pads
#   Pi 4 centred (0,-36) on 18 mm standoffs (M2.5 nut captured in the standoff top, M2.5x8 from above) with the LM2596
#   zip-tied to the deck UNDER the Pi. No centre hole: servo cables come across the plate from the cages (outside the deck).
exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    P_ = json.load(open(B + 'params.json')); FT = P_['FRAME']['FT']; FB = P_['FRAME']['FB']
    n = drop(["Battery 12V", "DC-DC converter", "LiPo", "5V regulator", "Battery tray", "Electronics deck", "Battery strap", "Deck plate", "BusLinker"])
    DX, DY, DT = 85.0, 70.0, 3.0; Z0 = FT; Z1 = FT + DT
    SCREWS = [tuple(s) for s in P_['DECK_SCREWS']]                 # written by v9_frame: (±44,±62) (±20,±62) (±68,±8)
    deck = box(-DX, DX, -DY, DY, Z0, Z1)
    holes = []
    for sx, sy in SCREWS:
        cut(deck, cyl((sx, sy, Z0-1), 1.7, (sx, sy, Z1+1)))          # the screws themselves are registered by v9_frame (M3x16 from below)
    def hexpocket(cx, cy, z0, z1, af):
        """hexagonal nut pocket = intersection of three strips af wide, rotated 60 deg"""
        hx_ = None
        for k in range(3):
            a = math.radians(60*k); hb = obox((cx, cy, (z0+z1)/2), (math.cos(a), math.sin(a), 0.0), (-math.sin(a), math.cos(a), 0.0), 30.0, af, abs(z1-z0))
            if hx_ is None: hx_ = hb
            else: tmp.booleanOperation(hx_, hb, adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return hx_
    # ---- battery pocket: 3S 2200 mAh 105 x 33 x 19, 2 mm walls 8 tall, strap slots, lead notch on the -X wall ----
    B1 = (-53.0, 53.0, 17.0, 51.0, Z1, Z1+19.0)                                              # walls 15..53: corners stay inside the keep-out line
    walls = [box(B1[0]-2, B1[1]+2, B1[2]-2, B1[2], Z1, Z1+8), box(B1[0]-2, B1[1]+2, B1[3], B1[3]+2, Z1, Z1+8),
             box(B1[0]-2, B1[0], B1[2], B1[3], Z1, Z1+8), box(B1[1], B1[1]+2, B1[2], B1[3], Z1, Z1+8)]
    deck = union(deck, *walls)
    cut(deck, box(B1[0]-3, B1[0]+1, 23.0, 37.0, Z1, Z1+9))                                  # XT60 lead exit (-X wall)
    for xs in (-30.0, 30.0):                                                                 # 2 zip ties over the pack: slots through deck AND frame (v9_frame cuts the same)
        cut(deck, box(xs-3, xs+3, 18.0, 20.2, Z0-1, Z1+1), box(xs-3, xs+3, 54.0, 56.2, Z0-1, Z1+1))
    o = new_comp("LiPo 3S 2200mAh"); put(o.component, [("pack", box(*B1)), ("XT60 plug", box(-62.0, -46.0, 16.0, 24.0, Z1, Z1+8.0))]); rigid(o)
    # ---- Raspberry Pi 4 (85 x 56), centre (0,-34): 18 mm standoffs 8 dia, M2.5 nut captured in the standoff top, M2.5x8 from above ----
    PC = (0.0, -36.0); SO = 18.0
    PH = P_['PI_HOLES']; pcx = sum(h[0] for h in PH)/4.0; pcy = sum(h[1] for h in PH)/4.0            # params PI_HOLES are absolute (v8 placement)
    pi_holes = [(h[0] - pcx + PC[0], h[1] - pcy + PC[1]) for h in PH]                                 # same pattern about the new centre
    for hx, hy in pi_holes:
        deck = union(deck, cyl((hx, hy, Z1), 4.0, (hx, hy, Z1+SO)))
        cut(deck, cyl((hx, hy, Z1+SO-8.5), 1.45, (hx, hy, Z1+SO+1)))                               # M2.5 clearance, 8.5 deep (M2.5x8 never bottoms)
        cut(deck, hexpocket(hx, hy, Z1+SO-2.4, Z1+SO+0.1, 5.3))                                     # M2.5 nut (5.0 AF + 0.3 fit) sits in the standoff top
        holes.append(dict(pos=[hx, hy, Z1+SO+1.6], axis=[0,0,-1], size="M2.5", length=8, insert=False, nut=True, part="Pi -> deck standoff (nut in standoff top)"))
    # ---- zip-tie pads: BusLinker x2 (board ~45 x 25, ASSUMED), LM2596 (43 x 21) under the Pi ----
    def tie_pad(deck, x0, x1, y0, y1, name, h=12.0):
        deck = union(deck, box(x0, x1, y0, y0+2, Z1, Z1+2), box(x0, x1, y1-2, y1, Z1, Z1+2))
        for yy in ((y0+y1)/2 - 8, (y0+y1)/2 + 8):
            cut(deck, box(x0-5, x0-2, yy-1.5, yy+1.5, Z0-1, Z1+3), box(x1+2, x1+5, yy-1.5, yy+1.5, Z0-1, Z1+3))
        o = new_comp(name); put(o.component, [("board", box(x0, x1, y0, y1, Z1+2.0, Z1+3.6)), ("parts", box(x0+2, x1-2, y0+2, y1-2, Z1+3.6, Z1+h))]); rigid(o)
        return deck
    deck = tie_pad(deck, 5.0, 49.0, -8.0, 14.0, "BusLinker A (servos 1-4)")
    deck = tie_pad(deck, -49.0, -5.0, -8.0, 14.0, "BusLinker B (servos 5-8)")
    deck = tie_pad(deck, -21.5, 21.5, -47.0, -26.0, "DC-DC converter LM2596 (under Pi)", h=14.0)
    for k in (-1, 1):                                                                           # vents beside the LM2596
        cut(deck, box(k*34 - 1.5, k*34 + 1.5, -52.0, -22.0, Z0-1, Z1+1))
    # keep-out: thigh plates / cranks / cages near each hip (same block as v8_power) + the pod cage bodies + flange footprint (+1 mm)
    exec(open(B + 's3_legframe.py').read())
    Cu, Cv = P_['FB4']['C']
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        def Q(u, v, o): return tuple(H[i] + e_f[i]*u + e_d[i]*v + e_o[i]*o for i in range(3))
        cut(deck, obox(Q((Cu-13.6-3.0 + 13.6+3.0)/2, -25, (-62.0 - 4.0)/2), e_f, e_d, (13.6+3.0)*2 - Cu, 130, 58.0))
        hu = 20.14/2 + 0.6; t = 2.5; fl_u0, fl_u1 = Cu - hu - t - 8, hu + t + 12
        eh = (e_f[0], e_f[1], 0.0); nh = (-e_f[1], e_f[0], 0.0)
        if (nh[0]*e_o[0] + nh[1]*e_o[1]) < 0: nh = (-nh[0], -nh[1], 0.0)
        Qc = Q((fl_u0+fl_u1)/2, 0, 0); half = (fl_u1 - fl_u0)/2 + 1.0
        c = (Qc[0] + nh[0]*-37.0, Qc[1] + nh[1]*-37.0, (Z0 - 1 + Z1 + 9)/2)
        cut(deck, obox(c, eh, nh, 2*half, 60.0, Z1 + 9 - Z0 + 1))         # flange footprint + 1 mm, full height: also trims the battery-wall corner so nothing floats
    for o2 in root.occurrences:
        if o2.component.name.startswith("Pod cage"):
            for b2 in o2.component.bRepBodies: cut(deck, tmp.copy(b2))
    o = new_comp("Deck plate"); put(o.component, [("deck", deck)]); rigid(o)
    # move the Pi STEP model to the new centre / height (whole-STEP bounding box: visual placement only, +-2 mm)
    for occ in root.occurrences:
        if "Pi" in occ.component.name and "STEP" in occ.component.name:
            bb = occ.boundingBox; mn, mx = R(bb.minPoint), R(bb.maxPoint)
            cx, cy = (mn[0]+mx[0])/2, (mn[1]+mx[1])/2
            Tm = occ.transform.copy(); tr = Tm.translation
            tr.x += (PC[0]-cx)/10; tr.z += -(PC[1]-cy)/10; tr.y += (Z1 + SO - mn[2])/10; Tm.translation = tr
            try: occ.isGrounded = False
            except Exception: pass
            occ.transform = Tm
    holes_set("power", holes)
    log(f"dropped {n}; deck {Z0}-{Z1}; screws {SCREWS}; pi holes {[(round(a,1), round(b,1)) for a, b in pi_holes]}; holes {len(holes)}")
except Exception: log(traceback.format_exc())
