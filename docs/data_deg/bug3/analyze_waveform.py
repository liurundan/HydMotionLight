import sys, csv, glob

d = '/home/dan/project/hdy-motion-light/docs/data_deg/bug3'
fname = sorted(glob.glob(d + '/vofa_waveform_20261205_152514_pi*.csv'))[0]
print('Using:', fname)
with open(fname, newline='', encoding='utf-8-sig') as f:
    reader = csv.reader(f)
    header = next(reader)
    col = {h.strip(): i for i, h in enumerate(header)}

    rows = list(reader)
    print(f"Total data rows: {len(rows)}")

    keys = ['stDebug.bAxisStart','G_Clamp.ClampHydAxisRef.rActPosition',
            'G_Clamp.ClampHydAxisRef.rActPressure','rTargetPressureRate','rError0',
            'feedforwardFlow','feedbackFlow','fbGetPumpRequest.PUMPSPEED',
            'stDebug.uiAxisMode','stDebug.uiPresCmd','stDebug.uiSpdCmd','G_Clamp.ClampHydAxisRef.rActVelocity']
    print("Column map:", {k: col.get(k) for k in keys})

    iStart = col['stDebug.bAxisStart']
    iPos   = col['G_Clamp.ClampHydAxisRef.rActPosition']
    iMode  = col['stDebug.uiAxisMode']

    prev_start = '0'
    for i, row in enumerate(rows):
        lineno = i + 2
        try:
            start = row[iStart]
            pos = float(row[iPos])
            mode = row[iMode]
        except Exception:
            continue
        if start != prev_start:
            print(f"line {lineno}: bAxisStart {prev_start}->{start}, pos={pos:.2f}, mode={mode}")
            prev_start = start
        if i > 0:
            try:
                ppos = float(rows[i-1][iPos])
                if ppos > 10.0 and pos <= 10.0:
                    print(f"line {lineno}: pos crossed 10mm down to {pos:.3f}, mode={mode}, start={row[iStart]}")
                if ppos > 1.5 and pos <= 1.5:
                    print(f"line {lineno}: pos crossed 1.5mm down to {pos:.3f}, mode={mode}, start={row[iStart]}")
            except Exception:
                pass
