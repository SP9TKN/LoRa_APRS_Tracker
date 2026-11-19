# Podglad mapa.bin tym samym algorytmem co map_utils.cpp (320x216, PNG powiekszony 2x); TDMAP01 i TDMAP02
# (14.11: poziom 2 = drogi lokalne regionu, rysowany pod poziomem 1 przy przyblizeniu do 32 m/px).
# python podglad_mapy.py mapa.bin lat lon mpp wynik.png
import math, struct, sys, zlib
from PIL import Image, ImageDraw

fn, clat, clon, mpp, out = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
d = open(fn, 'rb').read()
assert d[:8] in (b'TDMAP01\x00', b'TDMAP02\x00')
HDR = 128 if d[:8] == b'TDMAP02\x00' else 64
total, crc, lat0, lon0 = struct.unpack_from('<IIii', d, 8)
assert total == len(d) and zlib.crc32(d[HDR:]) & 0xFFFFFFFF == crc, 'CRC'
lv = [struct.unpack_from('<iiHHI', d, 24 + 16 * i) for i in range(2)]
lv2 = struct.unpack_from('<iiiiHHI', d, 64) if HDR == 128 else None
MAP_H, CX, CY = 216, 160, 118
ky = 111132.0 / mpp
kx = 111320.0 * math.cos(math.radians(clat)) / mpp
def rgb(c):
    return (((c >> 11) & 31) * 255 // 31, ((c >> 5) & 63) * 255 // 63, (c & 31) * 255 // 31)
#        jezioro rzeka   brzeg   kolej   woj.    kraj.   ekspr.  autostr. granica | powiat. ulica  polna   sciezka chodnik
LCOL = [0x1A9F, 0x2B3F, 0x5EDF, 0x8410, 0xCE59, 0xFE60, 0xFC60, 0xF8A0, 0xC81F, 0xA514, 0x6B4D, 0x9A66, 0x5ACB, 0x4228]
LMAX = [1e9, 600, 1e9, 130, 130, 1100, 1e9, 1e9, 1e9, 130, 16, 16, 8, 16]
LW = [1, 1, 1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 1, 1]
LDASH = [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 2, 3, 3]
ON, PER = [0, 4, 3, 1], [1, 7, 5, 3]
PMAX = [1e9, 2100, 520, 70]
img = Image.new('RGB', (320, 240), (0, 0, 0))
dr = ImageDraw.Draw(img)
pix = img.load()
places, stat = [], [0, 0]

def dash_line(x0, y0, x1, y1, col, style, ph):
    x0, y0, x1, y1 = int(round(x0)), int(round(y0)), int(round(x1)), int(round(y1))
    dx, sx, dy, sy = abs(x1 - x0), 1 if x0 < x1 else -1, -abs(y1 - y0), 1 if y0 < y1 else -1
    err = dx + dy
    while True:
        if ph[0] % PER[style] < ON[style] and 0 <= x0 < 320 and 22 <= y0 < MAP_H:
            pix[x0, y0] = col
        ph[0] += 1
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 >= dy: err += dy; x0 += sx
        if e2 <= dx: err += dx; y0 += sy

def draw_level(la0, lo0, dlat, dlon, nx, ny, idx):
    latMax, latMin = clat + CY / ky, clat - (MAP_H - CY) / ky
    lonMin, lonMax = clon - CX / kx, clon + (320 - CX) / kx
    ty0, ty1 = max(0, math.floor((latMin - la0) / dlat)), min(ny - 1, math.floor((latMax - la0) / dlat))
    tx0, tx1 = max(0, math.floor((lonMin - lo0) / dlon)), min(nx - 1, math.floor((lonMax - lo0) / dlon))
    for ty in range(ty0, ty1 + 1):
        for tx in range(tx0, tx1 + 1):
            t = ty * nx + tx
            a, b = struct.unpack_from('<II', d, idx + 4 * t)
            sx0 = CX + (lo0 + tx * dlon - clon) * kx; fx = dlon * kx / 65535
            sy0 = CY - (la0 + ty * dlat - clat) * ky; fy = dlat * ky / 65535
            p = a
            while p < b:
                c = d[p]
                if c & 0x80:
                    cls, x, y, n = c & 0x7F, *struct.unpack_from('<HHB', d, p + 1)
                    name = d[p + 6:p + 6 + n].decode('ascii')
                    p += 6 + n
                    if mpp <= PMAX[cls]:
                        X, Y = sx0 + x * fx, sy0 - y * fy
                        if 0 <= X < 320 and 22 <= Y < MAP_H:
                            places.append((cls, int(X), int(Y), name))
                    continue
                n = struct.unpack_from('<H', d, p + 1)[0]
                pts = struct.unpack_from('<%dH' % (2 * n), d, p + 3)
                p += 3 + 4 * n
                if c > 13 or mpp > LMAX[c]:
                    continue
                xy = [(sx0 + pts[2 * i] * fx, sy0 - pts[2 * i + 1] * fy) for i in range(n)]
                if LDASH[c]:
                    ph = [0]
                    for i in range(n - 1):
                        dash_line(*xy[i], *xy[i + 1], rgb(LCOL[c]), LDASH[c], ph)
                else:
                    dr.line(xy, fill=rgb(LCOL[c]), width=LW[c])
                stat[0] += 1; stat[1] += n

if lv2 and mpp <= 32:
    draw_level(lv2[0] * 1e-5, lv2[1] * 1e-5, lv2[2] * 1e-5, lv2[3] * 1e-5, lv2[4], lv2[5], lv2[6])
L = lv[1 if mpp <= 128 else 0]
draw_level(lat0 * 1e-5, lon0 * 1e-5, L[0] * 1e-5, L[1] * 1e-5, L[2], L[3], L[4])
dr.rectangle([0, MAP_H, 319, 239], fill=rgb(0x39E7))
dr.rectangle([0, 0, 319, 21], fill=rgb(0x0410))
rects = []
def take(x0, y0, x1, y1):
    if x0 < 0 or x1 > 319 or y0 < 22 or y1 > MAP_H - 1:
        return False
    for r in rects:
        if x0 <= r[2] and x1 >= r[0] and y0 <= r[3] and y1 >= r[1]:
            return False
    rects.append((x0, y0, x1, y1))
    return True
for k in range(4):
    for (cls, x, y, name) in places:
        if cls != k:
            continue
        col = rgb([0xFFFF, 0xEF7D, 0xC618, 0x8C51][k])
        dr.ellipse([x - 2, y - 2, x + 2, y + 2], fill=col) if k <= 1 else dr.rectangle([x - 1, y - 1, x + 1, y + 1], fill=col)
        w = len(name) * 6
        if take(x + 4, y - 4, x + 4 + w, y + 4):
            dr.text((x + 4, y - 5), name, fill=col)
        elif take(x - 4 - w, y - 4, x - 4, y + 4):
            dr.text((x - 4 - w, y - 5), name, fill=col)
dr.text((3, 4), 'MAPA %.4f %.4f  %g m/px  linie %d pkt %d' % (clat, clon, mpp, stat[0], stat[1]), fill=(255, 255, 255))
img.resize((640, 480), Image.NEAREST).save(out)
print(out, 'linie', stat[0], 'punkty', stat[1], 'miejscowosci', len(places))
