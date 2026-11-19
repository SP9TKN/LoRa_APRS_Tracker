# Drogi lokalne z pliku OSM PBF dla jednego wojewodztwa (14.11): obrys z relacji granicy (boundary=administrative,
# admin_level=4), drogi highway=... wewnatrz obrysu (z marginesem ok. 0,5 km). Zapis jak Overpass JSON + "region".
# Wymaga pyosmium. Uzycie: python drogi_lokalne_pbf.py poland.osm.pbf "województwo śląskie" raw_lokalne/slaskie.json
import json, math, sys, time
import osmium

src, region, dst = sys.argv[1], sys.argv[2], sys.argv[3]
LOCAL = ('tertiary', 'tertiary_link', 'unclassified', 'residential', 'living_street', 'pedestrian', 'service',
         'track', 'path', 'footway', 'cycleway', 'bridleway')
t0 = time.time()

# 1) relacja wojewodztwa: odcinki obrysu (outer)
rel_ways = set()
for r in osmium.FileProcessor(src, osmium.osm.RELATION).with_filter(osmium.filter.TagFilter(('boundary', 'administrative'))):
    if r.tags.get('admin_level') == '4' and r.tags.get('name') == region:
        for m in r.members:
            if m.type == 'w' and m.role in ('outer', ''):
                rel_ways.add(m.ref)
if not rel_ways:
    sys.exit('nie znaleziono relacji: %s' % region)
print('obrys: %d odcinkow (%.0f s)' % (len(rel_ways), time.time() - t0), flush=True)

# 2) geometria obrysu i sklejenie w pierscienie
segs = []
for w in osmium.FileProcessor(src).with_locations().with_filter(osmium.filter.EntityFilter(osmium.osm.WAY)) \
                                   .with_filter(osmium.filter.IdFilter(rel_ways)):
    pts = [(x.location.lat, x.location.lon) for x in w.nodes if x.location.valid()]
    if len(pts) >= 2:
        segs.append(pts)
rings, used = [], [False] * len(segs)
key = lambda p: (round(p[0], 7), round(p[1], 7))
for i in range(len(segs)):
    if used[i]:
        continue
    used[i] = True
    ring = list(segs[i])
    grown = True
    while grown and key(ring[0]) != key(ring[-1]):
        grown = False
        for j in range(len(segs)):
            if used[j]:
                continue
            s = segs[j]
            if key(s[0]) == key(ring[-1]):
                ring.extend(s[1:])
            elif key(s[-1]) == key(ring[-1]):
                ring.extend(s[::-1][1:])
            else:
                continue
            used[j] = True
            grown = True
            break
    rings.append(ring)
closed = [r for r in rings if key(r[0]) == key(r[-1])]
print('pierscienie: %d (zamkniete %d), punktow %d (%.0f s)' % (len(rings), len(closed), sum(map(len, rings)),
      time.time() - t0), flush=True)
if not closed:
    sys.exit('obrys niezamkniety')
la_min = min(p[0] for r in closed for p in r); la_max = max(p[0] for r in closed for p in r)
lo_min = min(p[1] for r in closed for p in r); lo_max = max(p[1] for r in closed for p in r)

# 3) siatka "w srodku" (wiersze 0,005 st. x kolumny 0,0075 st., ok. 550 m), wypelnienie wierszami + 1 kratka marginesu
DLA, DLO = 0.005, 0.0075
NY = int(math.ceil((la_max - la_min) / DLA)) + 3
NX = int(math.ceil((lo_max - lo_min) / DLO)) + 3
LA0, LO0 = la_min - DLA, lo_min - DLO
inside = [[False] * NX for _ in range(NY)]
for iy in range(NY):
    lat = LA0 + (iy + 0.5) * DLA
    xs = []
    for r in closed:
        for k in range(len(r) - 1):
            (a1, o1), (a2, o2) = r[k], r[k + 1]
            if (a1 <= lat < a2) or (a2 <= lat < a1):
                xs.append(o1 + (lat - a1) * (o2 - o1) / (a2 - a1))
    xs.sort()
    for k in range(0, len(xs) - 1, 2):
        for ix in range(max(0, int((xs[k] - LO0) / DLO)), min(NX, int((xs[k + 1] - LO0) / DLO) + 1)):
            inside[iy][ix] = True
grow = [[inside[y][x] or any(inside[yy][xx] for yy in (y - 1, y, y + 1) for xx in (x - 1, x, x + 1)
                                 if 0 <= yy < NY and 0 <= xx < NX) for x in range(NX)] for y in range(NY)]

def in_region(lat, lon):
    iy, ix = int((lat - LA0) / DLA), int((lon - LO0) / DLO)
    return 0 <= iy < NY and 0 <= ix < NX and grow[iy][ix]

# 4) drogi lokalne w obrysie
flt = osmium.filter.TagFilter(*[('highway', h) for h in LOCAL])
n, stat = 0, {}
M_LAT = 111132.0
M_LON = 111320.0 * math.cos(math.radians((la_min + la_max) / 2))
with open(dst, 'w', encoding='utf-8') as f:
    f.write('{"region":%s,"elements":[\n' % json.dumps({'name': region, 'bbox': [la_min, lo_min, la_max, lo_max],
                                                         'ring': [[round(a, 5), round(o, 5)] for (a, o) in closed[0][::4]]}))
    first = True
    for w in osmium.FileProcessor(src).with_locations().with_filter(osmium.filter.EntityFilter(osmium.osm.WAY)).with_filter(flt):
        pts = [(x.location.lat, x.location.lon) for x in w.nodes if x.location.valid()]
        if len(pts) < 2 or not any(in_region(a, o) for (a, o) in pts):
            continue
        h = w.tags.get('highway')
        tags = {'highway': h}
        for k in ('service', 'tracktype', 'access', 'area'):
            if k in w.tags:
                tags[k] = w.tags[k]
        L = sum(math.hypot((pts[i + 1][0] - pts[i][0]) * M_LAT, (pts[i + 1][1] - pts[i][1]) * M_LON) for i in range(len(pts) - 1))
        c = stat.setdefault(h, [0, 0.0, 0])
        c[0] += 1; c[1] += L / 1000.0; c[2] += len(pts)
        e = {'type': 'way', 'id': w.id, 'tags': tags, 'geometry': [{'lat': round(a, 7), 'lon': round(o, 7)} for (a, o) in pts]}
        f.write(('' if first else ',\n') + json.dumps(e, separators=(',', ':')))
        first = False
        n += 1
    f.write('\n]}\n')
print('drogi lokalne: %d, %.0f s -> %s' % (n, time.time() - t0, dst))
for h, (cnt, km, npt) in sorted(stat.items(), key=lambda kv: -kv[1][1]):
    print('  %-14s %7d drog %9.0f km %9d punktow' % (h, cnt, km, npt))
