exec(open('/Users/jolie/Downloads/dumbo_build/s3_lib.py').read())
try:
    def bb_of(prefixes):
        mn = [1e9]*3; mx = [-1e9]*3
        for o in root.occurrences:
            if not o.isLightBulbOn or not o.component.name.startswith(tuple(prefixes)): continue
            b = o.boundingBox; a = R(b.minPoint); c = R(b.maxPoint)
            for i in range(3): mn[i] = min(mn[i], a[i], c[i]); mx[i] = max(mx[i], a[i], c[i])
        return mn, mx
    allp = [o.component.name for o in root.occurrences if o.isLightBulbOn]
    A = bb_of([n for n in allp])
    M = bb_of(["Mantle"]); E = bb_of(["Ear"]); Cs = bb_of(["Caster arm"]); S = bb_of(["Shank"])
    out = dict(overall_mm=[round(A[1][i]-A[0][i], 1) for i in range(3)], overall_min=[round(v,1) for v in A[0]], overall_max=[round(v,1) for v in A[1]],
               mantle_L=round(M[1][0]-M[0][0],1), mantle_W=round(M[1][1]-M[0][1],1), mantle_rim_above_ground=round(M[0][2]-GROUND,1), mantle_top_above_ground=round(M[1][2]-GROUND,1),
               ear_span=round(E[1][1]-E[0][1],1), ear_top_above_ground=round(E[1][2]-GROUND,1), caster_span_X=round(Cs[1][0]-Cs[0][0],1), caster_span_Y=round(Cs[1][1]-Cs[0][1],1),
               foot_span_X=round(S[1][0]-S[0][0],1), foot_span_Y=round(S[1][1]-S[0][1],1), hip_above_ground=round(54.1-GROUND,1))
    json.dump(out, open(B + 'dims.json', 'w'), indent=1); log(json.dumps(out))
except Exception: log(traceback.format_exc())
