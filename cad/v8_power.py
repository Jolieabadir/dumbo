exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    n = drop(["Battery 12V", "DC-DC converter", "LiPo", "5V regulator", "Battery tray", "Electronics deck", "Battery strap"])
    T0 = FT                     # tray sits on the frame top
    TB = T0 + 2.0               # tray floor top = battery bottom
    # ---- batteries (kit): Ovonic 3S 2200 mAh 105x33x19 (servos), Ovonic 3S 650 mAh 58x31x17 (Pi) ----
    B1 = (-52.5, 52.5, 4.0, 37.0, TB, TB+19.0)
    B2 = (-29.0, 29.0, -37.0, -6.0, TB, TB+17.0)
    o = new_comp("LiPo 3S 2200mAh (servo)"); put(o.component, [("pack", box(*B1)),
        ("XT60 lead", cyl((52.5, 12.5, TB+9.5), 2.5, (56.0, 12.5, TB+9.5))),
        ("XT60 plug", box(56.0, 72.0, 8.5, 16.5, TB+1.5, TB+17.5))]); rigid(o)
    o = new_comp("LiPo 3S 650mAh (Pi)"); put(o.component, [("pack", box(*B2)),
        ("XT30 lead", cyl((-29.0, -21.5, TB+8.5), 2.0, (-36.0, -21.5, TB+8.5))),
        ("XT30 plug", box(-48.0, -36.0, -24.5, -18.5, TB+3.5, TB+13.5))]); rigid(o)
    # ---- 5V regulator for the Pi (kit "DC converter / 5V regulator"; size assumed 43x21x14, VERIFY) ----
    deckZ0 = TB + 21.0; deckZ1 = deckZ0 + 2.5
    RG = (-67.0, -46.0, -21.5, 21.5, deckZ1, deckZ1+14.0)        # on the deck, behind the Pi
    rboard = box(RG[0], RG[1], RG[2], RG[3], RG[4]+2.0, RG[4]+3.6)
    for rx, ry in ((RG[0]+3, RG[2]+3), (RG[1]-3, RG[2]+3), (RG[0]+3, RG[3]-3), (RG[1]-3, RG[3]-3)): cut(rboard, cyl((rx, ry, RG[4]), 1.1, (rx, ry, RG[4]+5)))
    o = new_comp("5V regulator"); put(o.component, [("board", rboard),
        ("components", box(RG[0]+3, RG[1]-3, RG[2]+5, RG[3]-6, RG[4]+3.6, RG[5]))]); rigid(o)
    # ---- tray: 2 mm floor, 8 mm pocket walls, 4 deck pillars, strap slots, regulator standoffs ----
    floor = box(-68.0, 68.0, -42.0, 42.0, T0, TB)
    walls = []
    def ring(x0, x1, y0, y1, h, t=2.0, gap=None):
        r = [box(x0-t, x1+t, y0-t, y0, TB, TB+h), box(x0-t, x1+t, y1, y1+t, TB, TB+h),
             box(x0-t, x0, y0, y1, TB, TB+h), box(x1, x1+t, y0, y1, TB, TB+h)]
        return r
    walls += ring(B1[0]-0.5, B1[1]+0.5, B1[2]-0.5, B1[3]+0.5, 8.0)
    walls += ring(B2[0]-0.5, B2[1]+0.5, B2[2]-0.5, B2[3]+0.5, 8.0)
    tray = union(floor, *walls)
    # lead exits: notch the +X wall of B1 and -X wall of B2
    cut(tray, box(B1[1]-1, B1[1]+4, 14.0, 27.0, TB, TB+9.0), box(B2[0]-4, B2[0]+1, -27.0, -16.0, TB, TB+9.0))
    # strap anchor lugs (20 mm velcro loops through them), 2 per side per pack, outside the pocket walls
    lugs = []
    for xs, (y0, y1) in ((-30.0, (B1[2], B1[3])), (30.0, (B1[2], B1[3])), (-14.0, (B2[2], B2[3])), (14.0, (B2[2], B2[3]))):
        for ya, yb in ((y0-7.5, y0-2.5), (y1+2.5, y1+7.5)):
            if -44.0 < ya and yb < 44.0 or True:
                lug = box(xs-12.0, xs+12.0, ya, yb, TB, TB+6.0)
                cut(lug, box(xs-10.5, xs+10.5, ya-1, yb+1, TB+1.5, TB+3.5))
                lugs.append(lug)
    tray = union(tray, *lugs)
    pillars = []; holes = []
    for px, py in ((-61.0, -30.0), (-61.0, 30.0), (61.0, -30.0), (61.0, 30.0)):
        pillars.append(cyl((px, py, TB), 4.5, (px, py, deckZ0)))
        holes.append(dict(pos=[px, py, deckZ1], axis=[0,0,-1], size="M2", length=8, insert=True, part="deck->pillar"))
        holes.append(dict(pos=[px, py, FB], axis=[0,0,1], size="M2", length=12, insert=True, part="frame->tray pillar"))
    tray = union(tray, *pillars)
    for px, py in ((-61.0, -30.0), (-61.0, 30.0), (61.0, -30.0), (61.0, 30.0)):
        cut(tray, cyl((px, py, deckZ0-5.0), 1.8, (px, py, deckZ0+0.1)))           # M2 insert bore 3.2 x 5
        cut(tray, cyl((px, py, T0-0.1), 1.8, (px, py, T0+8.5)))
    exec(open(B + 's3_legframe.py').read())
    P_ = json.load(open(B + 'params.json')); Cu, Cv = P_['FB4']['C']
    keepout = []
    for fx, fy, tag in LEGS:
        H, e_f, e_o, e_d = leg_frame(fx, fy)
        def Q(u, v, o): return tuple(H[i] + e_f[i]*u + e_d[i]*v + e_o[i]*o for i in range(3))
        keepout.append(obox(Q((Cu-13.6-3.0 + 13.6+3.0)/2, -25, (-62.0 - 4.0)/2), e_f, e_d, (13.6+3.0)*2 - Cu, 130, 58.0))
    for k in keepout: cut(tray, k)
    for o2 in root.occurrences:                                   # also clear the pod cage flanges (built by v8_frame)
        if o2.component.name.startswith("Pod cage"):
            for b2 in o2.component.bRepBodies:
                cb = tmp.copy(b2); keepout.append(cb); cut(tray, tmp.copy(b2))
    o = new_comp("Battery tray"); put(o.component, [("tray", tray)]); rigid(o)
    # ---- electronics deck: plate over the packs with Pi + BusLinker standoffs, vents ----
    deck = box(-70.0, 66.0, -36.0, 36.0, deckZ0, deckZ1)
    for px, py in ((-61.0, -30.0), (-61.0, 30.0), (61.0, -30.0), (61.0, 30.0)):
        cut(deck, cyl((px, py, deckZ0-1), 1.2, (px, py, deckZ1+1)))
    pi_holes = [tuple(h) for h in json.load(open(B + 'params.json')).get('PI_HOLES', [(-39.0, -24.5), (19.0, -24.5), (-39.0, 24.5), (19.0, 24.5)])]
    PI_Z0 = json.load(open(B + 'params.json')).get('PI_Z0', 83.6)
    for hx, hy in pi_holes:
        deck = union(deck, cyl((hx, hy, deckZ1), 3.0, (hx, hy, PI_Z0)))
        cut(deck, cyl((hx, hy, deckZ1-3.0), 2.0, (hx, hy, PI_Z0+0.1)))
        holes.append(dict(pos=[hx, hy, PI_Z0+1.6], axis=[0,0,-1], size="M2.5", length=8, insert=True, part="Pi->deck"))
    # vent slots between the standoffs (cooling for the packs, per feedback)
    for k in range(-3, 4):
        cut(deck, box(-30.0+k*0.0 - 1.5 + k*10.0, -30.0 + 1.5 + k*10.0, -18.0, 18.0, deckZ0-1, deckZ1+1))
    for k in keepout: cut(deck, k)
    for rx, ry in ((RG[0]+3, RG[2]+3), (RG[1]-3, RG[2]+3), (RG[0]+3, RG[3]-3), (RG[1]-3, RG[3]-3)):
        deck = union(deck, cyl((rx, ry, deckZ1), 3.0, (rx, ry, deckZ1+2.0)))
        cut(deck, cyl((rx, ry, deckZ1-2.0), 1.8, (rx, ry, deckZ1+2.1)))
        holes.append(dict(pos=[rx, ry, RG[4]+3.6], axis=[0,0,-1], size="M2", length=8, insert=True, part="regulator->deck"))
    o = new_comp("Electronics deck"); put(o.component, [("deck", deck)]); rigid(o)
    # ---- velcro straps over each pack ----
    st = []
    for xs, (y0, y1), h in ((-30.0, (B1[2], B1[3]), B1[5]), (30.0, (B1[2], B1[3]), B1[5]), (-14.0, (B2[2], B2[3]), B2[5]), (14.0, (B2[2], B2[3]), B2[5])):
        st.append(union(box(xs-10, xs+10, y0-5.5, y1+5.5, h, h+1.2), box(xs-10, xs+10, y0-5.5, y0-4.3, TB+6.2, h), box(xs-10, xs+10, y1+4.3, y1+5.5, TB+6.2, h)))
    o = new_comp("Battery straps"); put(o.component, [(f"strap {i}", s) for i, s in enumerate(st)]); rigid(o)
    holes_set("power", holes)
    log(f"dropped {n}; deck z {deckZ0}-{deckZ1}; holes {len(holes)}")
except Exception:
    log(traceback.format_exc())
