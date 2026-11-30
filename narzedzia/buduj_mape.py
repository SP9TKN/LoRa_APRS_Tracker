# Budowa pliku mapy T-Decka z danych OSM pobranych przez pobierz_osm.py. 22.11: wynik (TDMAP02) przekonwertuj na TDMAP03
# (python mapa_tdmap03.py mapa.bin mapa3.bin) - partycja "mapa" ma od 22.11 0x940000 B (9,25 MB) pod 0x6C0000;
# wgrywanie: kopia_tdeck.py wgraj COMx firmware.bin partitions.bin mapa3.bin (MAXSIZE nizej = limit pliku TDMAP02).
# Format "TDMAP01" (little endian), czytany na urzadzeniu przez mmap partycji:
#   naglowek 64 B: magic[8], rozmiar u32, crc32 u32 (od bajtu 64 do konca), lat0_e5 i32, lon0_e5 i32,
#                  2 poziomy x {dlat_e5 i32, dlon_e5 i32, nx u16, ny u16, indeks u32}, atrybucja u32, data u32
#   indeks poziomu: (nx*ny + 1) x u32 przesuniec kafli (kafel i = [off[i], off[i+1]) )
#   kafel: rekordy; linia: klasa u8 (0..63), n u16, n x (x u16, y u16) w ulamku kafla (0..65535)
#          miejscowosc: 0x80|klasa u8, x u16, y u16, dl u8, nazwa (ASCII)
# Klasy linii (= kolejnosc rysowania): 0 jezioro, 1 rzeka, 2 wybrzeze, 3 kolej, 4 droga woj., 5 krajowa, 6 ekspresowa,
#   7 autostrada, 8 granica; w kaflu rekordy posortowane wg klasy, miejscowosci na koncu
# Miejscowosci: 0 miasto >= 100 tys., 1 miasto, 2 miasteczko, 3 wies
# "TDMAP02" (14.11, gdy sa dane w raw_lokalne/ z drogi_lokalne_pbf.py): pierwsze 64 B naglowka jak TDMAP01, pod 64:
#   poziom 2 (drogi lokalne regionu) {lat0_e5 i32, lon0_e5 i32, dlat_e5 i32, dlon_e5 i32, nx u16, ny u16, indeks u32},
#   naglowek ma 128 B (crc32 od bajtu 128). Klasy poziomu 2: 10 gminna/osiedlowa (unclassified, residential,
#   living_street), 11 polna/lesna (track), 12 sciezka (path, bridleway, cycleway), 13 chodnik (footway, pedestrian);
#   rysowane pod poziomem 1 przy duzym przyblizeniu.
# Klasa 9 = droga powiatowa (tertiary) na poziomie 1 dla calej Polski (raw/pbf_powiatowe.json z drogi_powiatowe_pbf.py),
#   w kaflu rysowana przed koleja i drogami glownymi (pod nimi).
import glob, json, math, os, struct, sys, time, unicodedata, zlib

D = os.path.dirname(os.path.abspath(__file__))
LAT0, LON0 = 48.5, 13.5
LEVELS = [(1.0, 1.5, 7, 8), (0.1, 0.15, 70, 80)]       # dlat, dlon, ny, nx
MAXSIZE = 0xC00000
L2_DLAT, L2_DLON = 0.01, 0.015                          # kafel poziomu 2: ok. 1,1 x 1,1 km
L2_CLASS = {'tertiary': 9, 'tertiary_link': 9, 'unclassified': 10, 'residential': 10, 'living_street': 10,
            'track': 11, 'path': 12, 'bridleway': 12, 'cycleway': 12, 'footway': 13, 'pedestrian': 13}
TOL2 = {9: 4, 10: 3, 11: 4, 12: 3, 13: 3}
L2_SKIP = set(int(c) for c in os.environ.get('L2_SKIP', '9').split(',') if c)   # domyslnie bez powiatowych (sa na
                                                                                 # poziomie 1); chodniki od 14.11 wieczorem znow sa
DRAW_KEY = {9: 2.5}                                     # kolejnosc rysowania w kaflu: powiatowe przed koleja i glownymi

def to_ascii(s):
    s = s.replace('ł', 'l').replace('Ł', 'L').replace('ß', 'ss').replace('đ', 'd').replace('Đ', 'D')
    s = unicodedata.normalize('NFKD', s)
    s = ''.join(c for c in s if not unicodedata.combining(c))
    return ''.join(c if 32 <= ord(c) < 127 else '?' for c in s)[:24]

CYR = dict(zip('абвгґдеєёжзиіїйклмнопрстуфхцчшщъыьэюя',
               ['a', 'b', 'w', 'h', 'g', 'd', 'e', 'je', 'jo', 'z', 'z', 'y', 'i', 'ji', 'j', 'k', 'l', 'm', 'n', 'o', 'p',
                'r', 's', 't', 'u', 'f', 'ch', 'c', 'cz', 'sz', 'szcz', '', 'y', '', 'e', 'ju', 'ja']))

def translit(s):                        # cyrylica -> lacinka (po polsku, bez znakow diakrytycznych)
    out = []
    for ch in s:
        lo = ch.lower()
        if lo in CYR:
            t = CYR[lo]
            out.append(t.capitalize() if ch != lo else t)
        else:
            out.append(ch)
    return ''.join(out)

def pick_name(t, cls):                  # cyrylica: nazwa polska (Lwow, Grodno, Kowno) albo transliteracja; duze miasta
    n = t.get('name') or ''             # po polsku (Praga, Drezno); reszta po miejscowemu, jak na znakach drogowych
    cyr = any(0x370 <= ord(c) < 0x530 for c in n)
    if cyr or cls <= 1:
        n = t.get('name:pl') or n
    if any(0x370 <= ord(c) < 0x530 for c in n):
        n = t.get('name:en') or t.get('int_name') or translit(n)
    return to_ascii(n)

# ---------------------------------------------------------------- wczytanie
ways, nodes = {}, {}
for fn in sorted(glob.glob(os.path.join(D, 'raw', '*.json'))):     # kafle Overpass (k_*) i wyciagi PBF (pbf_*)
    d = json.load(open(fn, encoding='utf-8'))
    for e in d['elements']:
        if e['type'] == 'way' and 'geometry' in e:
            ways[e['id']] = e
        elif e['type'] == 'node':
            nodes[e['id']] = e
print('drog/linii %d, wezlow %d' % (len(ways), len(nodes)))

M_LAT = 111132.0
M_LON = 111320.0 * math.cos(math.radians(52.0))

def dp(pts, tol):                       # Douglas-Peucker w metrach (lokalnie plasko)
    if len(pts) < 3:
        return pts
    xy = [((p[1] - pts[0][1]) * M_LON, (p[0] - pts[0][0]) * M_LAT) for p in pts]
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        ax, ay = xy[a]; bx, by = xy[b]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        best, bi = -1.0, -1
        for i in range(a + 1, b):
            px, py = xy[i]
            if L < 1e-9:
                dist = math.hypot(px - ax, py - ay)
            else:
                dist = abs(dy * (px - ax) - dx * (py - ay)) / L
            if dist > best:
                best, bi = dist, i
        if best > tol:
            keep[bi] = True
            stack.append((a, bi)); stack.append((bi, b))
    return [p for p, k in zip(pts, keep) if k]

def area_km2(pts):
    s = 0.0
    for i in range(len(pts) - 1):
        x1, y1 = pts[i][1] * M_LON, pts[i][0] * M_LAT
        x2, y2 = pts[i + 1][1] * M_LON, pts[i + 1][0] * M_LAT
        s += x1 * y2 - x2 * y1
    return abs(s) / 2e6

def classify(e):
    t = e.get('tags', {})
    h = t.get('highway')
    if h == 'motorway': return 7
    if h == 'trunk': return 6
    if h == 'primary': return 5
    if h == 'secondary': return 4
    if t.get('railway') == 'rail': return 3
    if t.get('natural') == 'water': return 0
    if t.get('waterway') == 'river': return 1
    if t.get('natural') == 'coastline': return 2
    if t.get('boundary') == 'administrative' and t.get('admin_level') == '2': return 8
    if h in ('tertiary', 'tertiary_link'): return 9
    return -1

# tolerancje [m] i co trafia na poziom 0 (przeglad) / 1 (szczegoly)
TOL0 = {8: 300, 2: 300, 1: 400, 0: 300, 5: 250, 6: 200, 7: 200}
TOL1 = {8: 30, 2: 30, 1: 50, 0: 25, 3: 20, 4: 15, 5: 15, 6: 15, 7: 15, 9: 10}

def merge(polys):
    """Skleja linie o wspolnych koncach (te same wezly OSM) w dluzsze lancuchy: mniej rekordow i rysowania."""
    key = lambda p: (round(p[0], 7), round(p[1], 7))
    ends = {}
    for i, pl in enumerate(polys):
        ends.setdefault(key(pl[0]), []).append(i)
        ends.setdefault(key(pl[-1]), []).append(i)
    used = [False] * len(polys)
    out = []
    def take(k):
        for j in ends.get(k, []):
            if not used[j]:
                used[j] = True
                return j
        return -1
    for i in range(len(polys)):
        if used[i]:
            continue
        used[i] = True
        chain = list(polys[i])
        for side in (1, 0):             # dokladaj na koncu, potem na poczatku
            while True:
                k = key(chain[-1] if side else chain[0])
                j = take(k)
                if j < 0:
                    break
                q = polys[j]
                if key(q[0]) != k:
                    q = q[::-1]
                if side:
                    chain.extend(q[1:])
                else:
                    rq = q[::-1]        # q zaczyna sie w k -> odwrocone konczy sie w k
                    chain[:0] = rq[:-1]
        out.append(chain)
    return out

lines = [[], []]                       # poziom -> [(klasa, [(lat, lon)...])]
stat_in = {}
raw_by_class = {}
for e in ways.values():
    c = classify(e)
    if c < 0:
        continue
    pts = [(g['lat'], g['lon']) for g in e['geometry']]
    if len(pts) < 2:
        continue
    if c == 0:                          # woda: tylko zamkniete i duze
        if pts[0] != pts[-1]:
            continue
        a = area_km2(pts)
        if a < 0.5:
            continue
        if a >= 10.0:
            lines[0].append((c, dp(pts, TOL0[c])))
        lines[1].append((c, dp(pts, TOL1[c])))
        stat_in[c] = stat_in.get(c, 0) + 1
        continue
    stat_in[c] = stat_in.get(c, 0) + 1
    raw_by_class.setdefault(c, []).append(pts)
stat_m = {}
for c, polys in raw_by_class.items():
    chains = merge(polys)
    stat_m[c] = len(chains)
    for pts in chains:
        if c in TOL0:
            lines[0].append((c, dp(pts, TOL0[c])))
        lines[1].append((c, dp(pts, TOL1[c])))
print('linie wg klas:', dict(sorted(stat_in.items())))
print('po sklejeniu:', dict(sorted(stat_m.items())))

places = [[], []]
for e in nodes.values():
    t = e.get('tags', {})
    name = t.get('name')
    p = t.get('place')
    if not name or p not in ('city', 'town', 'village'):
        continue
    try:
        pop = int(str(t.get('population', '0')).replace(' ', '').split(';')[0] or 0)
    except ValueError:
        pop = 0
    if p == 'city':
        cls = 0 if pop >= 100000 else 1
    elif p == 'town':
        cls = 2
    else:
        cls = 3
    rec = (cls, e['lat'], e['lon'], pick_name(t, cls))
    if cls <= 2:
        places[0].append(rec)
    places[1].append(rec)
print('miejscowosci: przeglad %d, szczegoly %d' % (len(places[0]), len(places[1])))

# ---------------------------------------------------------------- ciecie na kafle
def clip_to_tiles(pts, dlat, dlon, ny, nx, LAT0=LAT0, LON0=LON0):
    """Dzieli linie na odcinki w kaflach (punkty przeciecia z siatka dodane). -> {kafel: [[(fy, fx)...], ...]}"""
    out = {}
    cur_tile, cur = None, None

    def cell(lat, lon):
        return (math.floor((lat - LAT0) / dlat), math.floor((lon - LON0) / dlon))

    def emit(tile, a, b):
        nonlocal cur_tile, cur
        if tile != cur_tile:
            if cur and len(cur) >= 2:
                out.setdefault(cur_tile, []).append(cur)
            cur_tile, cur = tile, [a]
        elif not cur or cur[-1] != a:
            cur.append(a)
        cur.append(b)

    for i in range(len(pts) - 1):
        (la1, lo1), (la2, lo2) = pts[i], pts[i + 1]
        ts = [0.0, 1.0]
        for (v1, v2, o, st) in ((la1, la2, LAT0, dlat), (lo1, lo2, LON0, dlon)):
            if v1 != v2:
                k1, k2 = sorted(((v1 - o) / st, (v2 - o) / st))
                for k in range(math.floor(k1) + 1, math.ceil(k2)):
                    t = (o + k * st - v1) / (v2 - v1)
                    if 0.0 < t < 1.0:
                        ts.append(t)
        ts.sort()
        for j in range(len(ts) - 1):
            t1, t2 = ts[j], ts[j + 1]
            if t2 - t1 < 1e-12:
                continue
            a = (la1 + (la2 - la1) * t1, lo1 + (lo2 - lo1) * t1)
            b = (la1 + (la2 - la1) * t2, lo1 + (lo2 - lo1) * t2)
            tm = (t1 + t2) / 2
            tile = cell(la1 + (la2 - la1) * tm, lo1 + (lo2 - lo1) * tm)
            if not (0 <= tile[0] < ny and 0 <= tile[1] < nx):   # poza siatka: zamknij biezacy odcinek
                if cur and len(cur) >= 2 and cur_tile is not None:
                    out.setdefault(cur_tile, []).append(cur)
                cur_tile, cur = None, None
                continue
            emit(tile, a, b)
    if cur and len(cur) >= 2 and cur_tile is not None:
        out.setdefault(cur_tile, []).append(cur)
    return out

def q16(v):
    return max(0, min(65535, int(round(v * 65535))))

blobs = []
level_desc = []
stat_bytes = {}
for lv, (dlat, dlon, ny, nx) in enumerate(LEVELS):
    tiles = {}
    for (c, pts) in lines[lv]:
        for tile, segs in clip_to_tiles(pts, dlat, dlon, ny, nx).items():
            ty, tx = tile
            la0, lo0 = LAT0 + ty * dlat, LON0 + tx * dlon
            for seg in segs:
                q = [(q16((lo - lo0) / dlon), q16((la - la0) / dlat)) for (la, lo) in seg]
                qq = [q[0]]
                for p in q[1:]:
                    if p != qq[-1]:
                        qq.append(p)
                if len(qq) < 2:
                    continue
                for k in range(0, len(qq) - 1, 65000):
                    part = qq[k:k + 65001]
                    b = struct.pack('<BH', c, len(part)) + b''.join(struct.pack('<HH', x, y) for x, y in part)
                    tiles.setdefault(tile, []).append((c, b))
                    stat_bytes[(lv, c)] = stat_bytes.get((lv, c), 0) + len(b)
    for (cls, la, lo, name) in sorted(places[lv]):
        ty, tx = math.floor((la - LAT0) / dlat), math.floor((lo - LON0) / dlon)
        if not (0 <= ty < ny and 0 <= tx < nx):
            continue
        nb = name.encode('ascii')
        b = struct.pack('<BHHB', 0x80 | cls, q16((lo - LON0 - tx * dlon) / dlon), q16((la - LAT0 - ty * dlat) / dlat), len(nb)) + nb
        tiles.setdefault((ty, tx), []).append((0x80 | cls, b))
        stat_bytes[(lv, 'p%d' % cls)] = stat_bytes.get((lv, 'p%d' % cls), 0) + len(b)
    level_desc.append((dlat, dlon, ny, nx, tiles))

# ---------------------------------------------------------------- poziom 2: drogi lokalne regionu (raw_lokalne/*.json)
L2 = None
loc_files = sorted(glob.glob(os.path.join(D, 'raw_lokalne', '*.json')))
if loc_files:
    raw2, bb = {}, None
    for fn in loc_files:
        with open(fn, encoding='utf-8') as f:
            first = f.readline()
            reg = json.loads(first[len('{"region":'):first.rindex(',"elements":[')])
            b = reg['bbox']
            bb = b if bb is None else [min(bb[0], b[0]), min(bb[1], b[1]), max(bb[2], b[2]), max(bb[3], b[3])]
            for line in f:
                line = line.strip().rstrip(',')
                if not line.startswith('{'):
                    continue
                e = json.loads(line)
                t = e['tags']
                c = L2_CLASS.get(t.get('highway'))
                if c is None or c in L2_SKIP or t.get('area') == 'yes':
                    continue
                raw2.setdefault(c, []).append([(g['lat'], g['lon']) for g in e['geometry']])
    lat2 = math.floor(bb[0] / L2_DLAT) * L2_DLAT
    lon2 = math.floor(bb[1] / L2_DLON) * L2_DLON
    ny2 = int(math.ceil((bb[2] - lat2) / L2_DLAT)) + 1
    nx2 = int(math.ceil((bb[3] - lon2) / L2_DLON)) + 1
    tiles2 = {}
    for c in sorted(raw2):
        chains = merge(raw2[c])
        npt = 0
        for pts in chains:
            pts = dp(pts, TOL2[c])
            npt += len(pts)
            for tile, segs in clip_to_tiles(pts, L2_DLAT, L2_DLON, ny2, nx2, lat2, lon2).items():
                ty, tx = tile
                la0, lo0 = lat2 + ty * L2_DLAT, lon2 + tx * L2_DLON
                for seg in segs:
                    q = [(q16((lo - lo0) / L2_DLON), q16((la - la0) / L2_DLAT)) for (la, lo) in seg]
                    qq = [q[0]]
                    for pnt in q[1:]:
                        if pnt != qq[-1]:
                            qq.append(pnt)
                    if len(qq) < 2:
                        continue
                    for k in range(0, len(qq) - 1, 65000):
                        part = qq[k:k + 65001]
                        bb2 = struct.pack('<BH', c, len(part)) + b''.join(struct.pack('<HH', x, y) for x, y in part)
                        tiles2.setdefault(tile, []).append((c, bb2))
                        stat_bytes[(2, c)] = stat_bytes.get((2, c), 0) + len(bb2)
        print('poziom 2 klasa %d: drog %d, po sklejeniu %d, punktow po uproszczeniu %d' % (c, len(raw2[c]), len(chains), npt),
              flush=True)
    L2 = (lat2, lon2, ny2, nx2, tiles2)
    print('poziom 2: siatka %d x %d od %.3f %.3f' % (ny2, nx2, lat2, lon2))

ATTR = b'(c) OpenStreetMap contributors, ODbL\x00'
HDR = 128 if L2 else 64
off = HDR
idx_off = []
for (dlat, dlon, ny, nx, tiles) in level_desc:
    idx_off.append(off)
    off += (nx * ny + 1) * 4
if L2:
    idx2_off = off
    off += (L2[3] * L2[2] + 1) * 4
attr_off = off
off += len(ATTR)
body = bytearray()
indexes = []
for (dlat, dlon, ny, nx, tiles) in level_desc:
    idx = []
    for ty in range(ny):
        for tx in range(nx):
            idx.append(off + len(body))
            for _, b in sorted(tiles.get((ty, tx), []), key=lambda r: DRAW_KEY.get(r[0], r[0])):
                body += b
    idx.append(off + len(body))
    indexes.append(idx)
if L2:
    lat2, lon2, ny2, nx2, tiles2 = L2
    idx = []
    for ty in range(ny2):
        for tx in range(nx2):
            idx.append(off + len(body))
            for _, b in sorted(tiles2.get((ty, tx), []), key=lambda r: r[0]):
                body += b
    idx.append(off + len(body))
    indexes.append(idx)
data = bytearray()
for idx in indexes:
    data += struct.pack('<%dI' % len(idx), *idx)
data += ATTR
data += body
total = HDR + len(data)
crc = zlib.crc32(bytes(data)) & 0xFFFFFFFF
hdr = bytearray(b'TDMAP02\x00' if L2 else b'TDMAP01\x00')
hdr += struct.pack('<IIii', total, crc, int(round(LAT0 * 1e5)), int(round(LON0 * 1e5)))
for lv, (dlat, dlon, ny, nx, tiles) in enumerate(level_desc):
    hdr += struct.pack('<iiHHI', int(round(dlat * 1e5)), int(round(dlon * 1e5)), nx, ny, idx_off[lv])
hdr += struct.pack('<II', attr_off, int(time.time()))
if L2:
    hdr += struct.pack('<iiiiHHI', int(round(L2[0] * 1e5)), int(round(L2[1] * 1e5)), int(round(L2_DLAT * 1e5)),
                       int(round(L2_DLON * 1e5)), L2[3], L2[2], idx2_off)
hdr += b'\x00' * (HDR - len(hdr))
assert len(hdr) == HDR
out = bytes(hdr) + bytes(data)
fn = os.path.join(D, 'mapa.bin')
open(fn, 'wb').write(out)
print('ROZMIAR %d B (%.2f MB), limit %d -> %s' % (len(out), len(out) / 1048576, MAXSIZE, 'OK' if len(out) <= MAXSIZE else 'ZA DUZO'))
for k in sorted(stat_bytes, key=lambda k: (k[0], str(k[1]))):
    print('  poziom %d klasa %s: %.0f kB' % (k[0], k[1], stat_bytes[k] / 1024))
