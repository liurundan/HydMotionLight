import sys, csv
src, dst, a, b = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
with open(src, encoding='utf-8') as f:
    r = csv.reader(f)
    hdr = next(r)
    rows = [row for row in r if len(row) == len(hdr) and all(c != '' for c in row)]
ci = {h: i for i, h in enumerate(hdr)}
with open(dst, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['rTargetPressure', 'ActPressure', 'rTargetSpeedRPM'])
    for row in rows[a:b]:
        w.writerow([row[ci['stDebug.uiPresCmd']], row[ci['G_Clamp.ClampHydAxisRef.rActPressure']],
                    f"{float(row[ci['fbGetPumpRequest.PUMPSPEED']]) * 10.0:.3f}"])
print('rows', b - a)
