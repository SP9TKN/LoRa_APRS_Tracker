"""Symbole APRS dla T-Decka (21.11, SP9TKN): arkusze aprs.fi (hessu/aprs-symbols, https://github.com/hessu/aprs-symbols)
-> src/aprs_sym_data.h (ikony 24x24 z przezroczystoscia, 16 kolorow z alfa na ikone, RLE; znaki nakladek 0-9 A-Z z alfa).

Zrodlo: aprs-symbols-48-0/1/2.png (48 px; tu zmniejszone 2:1 ze srednia z alfa -> ostre 24 px). Lista na T-Decku zmniejsza
w locie 2x2 -> 12 px. 21.11 (uzytkownik: "nie chce tych bialych obwodek na ikonach"): bez bialego kafelka - symbol na tle
ekranu; bardzo ciemne piksele (czarne kontury, czarny romb L&) rozjasnione do szarosci, inaczej znikalyby na czarnym tle.
Uzycie: python narzedzia/symbole_aprs.py <katalog_png> [plik_wyjscia]   (brakujace PNG pobiera z GitHuba)
"""
import os
import sys
import urllib.request

from PIL import Image

URL = 'https://raw.githubusercontent.com/hessu/aprs-symbols/master/png/'
SZ = 48                 # arkusz zrodlowy
OUT_SZ = 24             # ikona w firmware
LIFT_V, LIFT_G = 70, 110    # piksel z max(R,G,B) < 70 przesuwany w strone szarosci 110 (czern -> 110, kolory bez zmian)
OVL = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ'


def sheet(src, t):
    p = os.path.join(src, 'aprs-symbols-%d-%d.png' % (SZ, t))
    if not os.path.exists(p):
        os.makedirs(src, exist_ok=True)
        print('pobieram', URL + os.path.basename(p))
        urllib.request.urlretrieve(URL + os.path.basename(p), p)
    return Image.open(p).convert('RGBA')


def cell(im, i):
    c, r = i % 16, i // 16
    return im.crop((c * SZ, r * SZ, c * SZ + SZ, r * SZ + SZ))


def rgb565(r, g, b):
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)


def reduce_alpha(rgba):
    """2:1 srednia z alfa (premultiplied) + rozjasnienie ciemnych pikseli; prawie przezroczyste = (0,0,0,0)"""
    px = rgba.load()
    n = SZ // OUT_SZ
    out = Image.new('RGBA', (OUT_SZ, OUT_SZ))
    po = out.load()
    for y in range(OUT_SZ):
        for x in range(OUT_SZ):
            sa = sr = sg = sb = 0
            for dy in range(n):
                for dx in range(n):
                    r, g, b, a = px[x * n + dx, y * n + dy]
                    sa += a
                    sr += r * a
                    sg += g * a
                    sb += b * a
            a = sa / (n * n)
            if a < 8:
                po[x, y] = (0, 0, 0, 0)
                continue
            r, g, b = sr / sa, sg / sa, sb / sa
            v = max(r, g, b)
            if v < LIFT_V:
                k = (LIFT_V - v) / LIFT_V
                r, g, b = r + (LIFT_G - r) * k, g + (LIFT_G - g) * k, b + (LIFT_G - b) * k
            po[x, y] = (int(round(r)), int(round(g)), int(round(b)), int(round(a)))
    return out


def icon(rgba):
    img = reduce_alpha(rgba)
    q = img.quantize(colors=16, method=Image.Quantize.FASTOCTREE)
    pal = q.getpalette(rawmode='RGBA')
    idx = list(q.tobytes())
    used = sorted(set(idx))
    remap = {o: n for n, o in enumerate(used)}
    idx = [remap[v] for v in idx]
    cols = []
    for o in used:
        a = pal[4 * o + 3]
        cols.append((rgb565(pal[4 * o], pal[4 * o + 1], pal[4 * o + 2]), 0 if a < 8 else a))
    packed = bytearray()
    for k in range(0, len(idx), 2):
        packed.append((idx[k] << 4) | idx[k + 1])
    rle = bytearray()
    k = 0
    while k < len(idx):
        j = k
        while j < len(idx) and idx[j] == idx[k] and j - k < 16:
            j += 1
        rle.append(((j - k - 1) << 4) | idx[k])
        k = j
    use_rle = len(rle) < len(packed)
    out = bytearray([(0x80 if use_rle else 0) | (len(cols) - 1)])
    for c, a in cols:
        out += bytes((c & 255, c >> 8, a))
    out += rle if use_rle else packed
    return out


def glyph(rgba):
    """znak nakladki: 2:1 ze srednia z alfa (premultiplied); bajt = jasnosc 4 bity | alfa 4 bity, przyciety do ramki"""
    px = rgba.load()
    n = SZ // OUT_SZ
    cells = {}
    for y in range(OUT_SZ):
        for x in range(OUT_SZ):
            a_sum = c_sum = 0
            for dy in range(n):
                for dx in range(n):
                    r, g, b, a = px[x * n + dx, y * n + dy]
                    a_sum += a
                    c_sum += a * (r + g + b) / 3.0
            a = a_sum / (n * n)
            lum = c_sum / a_sum if a_sum else 0
            a4 = int(round(a / 17.0))
            if a4:
                cells[(x, y)] = (int(round(lum / 17.0)) << 4) | a4
    if not cells:
        return bytearray([0, 0, 0, 0])
    x0 = min(x for x, y in cells)
    x1 = max(x for x, y in cells) + 1
    y0 = min(y for x, y in cells)
    y1 = max(y for x, y in cells) + 1
    out = bytearray([x0, y0, x1 - x0, y1 - y0])
    for y in range(y0, y1):
        for x in range(x0, x1):
            out.append(cells.get((x, y), 0))
    return out


def carr(name, ctype, data, per_line=24):
    lines = []
    for k in range(0, len(data), per_line):
        lines.append('    ' + ', '.join(str(v) for v in data[k:k + per_line]) + ',')
    return 'static const %s %s[%d] PROGMEM = {\n%s\n};\n' % (ctype, name, len(data), '\n'.join(lines))


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else 'symbole_png'
    out_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(__file__), '..', 'src', 'aprs_sym_data.h')
    dat, off = bytearray(), []
    for t in (0, 1):
        sh = sheet(src, t)
        for i in range(94):
            off.append(len(dat))
            dat += icon(cell(sh, i))
    off.append(len(dat))
    ovl, ooff = bytearray(), []
    sh2 = sheet(src, 2)
    for ch in OVL:
        ooff.append(len(ovl))
        ovl += glyph(cell(sh2, ord(ch) - 33))
    ooff.append(len(ovl))
    with open(out_path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('/* Symbole APRS (aprs.fi high-resolution symbol set, Heikki Hannikainen OH7LZB,\n'
                ' * https://github.com/hessu/aprs-symbols) - plik generowany: narzedzia/symbole_aprs.py (SP9TKN 2026).\n'
                ' * Ikony 24x24 z alfa: [naglowek: bit7 RLE, bity 0-3 = kolorow-1][paleta: RGB565 LE + alfa 0-255][dane:\n'
                ' * RLE bajt = (dlugosc-1)<<4 | indeks, albo 4 bity/piksel - starszy polbajt pierwszy]; 0-93 tablica "/",\n'
                ' * 94-187 tablica "\\\\". Nakladki 0-9 A-Z: [x0 y0 w h][w*h bajtow: jasnosc<<4 | alfa] (24x24).\n'
                ' */\n#pragma once\n#include <stdint.h>\n#ifdef ARDUINO\n#include <pgmspace.h>\n#else\n#define PROGMEM\n#endif\n\n')
        f.write(carr('APRS_SYM_OFF', 'uint16_t', off, 16))
        f.write(carr('APRS_SYM_DAT', 'uint8_t', dat))
        f.write(carr('APRS_OVL_OFF', 'uint16_t', ooff, 16))
        f.write(carr('APRS_OVL_DAT', 'uint8_t', ovl))
    print('ikony %d B, nakladki %d B -> %s' % (len(dat), len(ovl), out_path))


if __name__ == '__main__':
    main()
