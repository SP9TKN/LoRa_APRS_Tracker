"""Mapa T-Decka: TDMAP01/02 -> TDMAP03 (22.11, SP9TKN). Ta sama tresc, mniej miejsca we flashu.

TDMAP03 = TDMAP02 z innym zapisem linii w kaflach:
  linia:        klasa u8 (bit 7 = 0), L varint (bajty dalej do konca rekordu - szybkie pomijanie klasy),
                x0 varint, y0 varint, potem pary roznic (zigzag varint) az do konca rekordu;
                wspolrzedne kafla (0..65535) skwantowane: q = (v + pol kroku) >> przesuniecie poziomu,
                kolejne identyczne punkty po kwantyzacji usuniete
  miejscowosc:  bez zmian (0x80|klasa u8, x u16, y u16, dl u8, nazwa)
Naglowek 128 B jak TDMAP02 (poziomy 0/1 pod 24/40, poziom 2 lokalny pod 64, atrybucja i data pod 56) +
  pod 88: przesuniecia kwantyzacji poziomow 0, 1, 2 (u8 x 3) i wersja zapisu (u8 = 1); CRC-32 od bajtu 128.
Kwantyzacja: poziom 0 (przeglad, rysowany > 128 m/px) 16 jedn. = ok. 27 m; poziom 1 (drogi glowne) 4 jedn. =
  ok. 0,7 m; poziom 2 (drogi lokalne, kafel 1,1 km) 32 jedn. = ok. 0,5 m. Blad najwyzej pol kroku.

Uzycie:
  python mapa_tdmap03.py wejscie.bin wyjscie.bin [--offset 0x400000]
      wejscie = mapa.bin albo kopia calego flasha (wtedy --offset = adres starej partycji mapy)
  Po zapisie plik jest dekodowany z powrotem i porownywany z wejsciem (kazdy punkt i kazda miejscowosc).
"""
import struct
import sys
import zlib

SHIFT = (4, 2, 5)
HDR = 128
FMT_VER = 1


def uv(v, out):
    while v >= 0x80:
        out.append((v & 0x7F) | 0x80)
        v >>= 7
    out.append(v)


def zz(v):
    return (v << 1) if v >= 0 else ((-v << 1) - 1)


def rv(b, p):
    v = s = 0
    while True:
        x = b[p]
        p += 1
        v |= (x & 0x7F) << s
        s += 7
        if not x & 0x80:
            return v, p


def rz(b, p):
    v, p = rv(b, p)
    return (v >> 1) ^ -(v & 1), p


def parse_v2(buf, off=0):
    """TDMAP01/02 -> slownik z poziomami i rekordami kafli"""
    magic = bytes(buf[off:off + 8])
    if magic not in (b'TDMAP01\x00', b'TDMAP02\x00'):
        raise SystemExit('to nie jest mapa TDMAP01/02: %r' % magic)
    total = struct.unpack_from('<I', buf, off + 8)[0]
    m = bytes(buf[off:off + total])
    crc = struct.unpack_from('<I', m, 12)[0]
    hl = 128 if magic == b'TDMAP02\x00' else 64
    if zlib.crc32(m[hl:]) & 0xFFFFFFFF != crc:
        raise SystemExit('CRC wejscia sie nie zgadza')
    lat0, lon0 = struct.unpack_from('<ii', m, 16)
    attr, built = struct.unpack_from('<II', m, 56)
    lv = []
    for i in range(2):
        dlat, dlon, nx, ny, idx = struct.unpack_from('<iiHHI', m, 24 + 16 * i)
        lv.append(dict(lat0=lat0, lon0=lon0, dlat=dlat, dlon=dlon, nx=nx, ny=ny, idx=idx))
    if magic == b'TDMAP02\x00':
        la2, lo2, dla2, dlo2, nx2, ny2, idx2 = struct.unpack_from('<iiiiHHI', m, 64)
        lv.append(dict(lat0=la2, lon0=lo2, dlat=dla2, dlon=dlo2, nx=nx2, ny=ny2, idx=idx2))
    body0 = total
    for L in lv:
        nT = L['nx'] * L['ny']
        offs = struct.unpack_from('<%dI' % (nT + 1), m, L['idx'])
        body0 = min(body0, offs[0])
        tiles = []
        for t in range(nT):
            a, e = offs[t], offs[t + 1]
            recs = []
            p = a
            while p < e:
                c = m[p]
                if c & 0x80:
                    ln = m[p + 5]
                    recs.append(('T', m[p:p + 6 + ln]))
                    p += 6 + ln
                else:
                    n = struct.unpack_from('<H', m, p + 1)[0]
                    recs.append(('L', c, struct.unpack_from('<%dH' % (2 * n), m, p + 3)))
                    p += 3 + 4 * n
            if p != e:
                raise SystemExit('kafel %d: rekordy nie koncza sie na granicy kafla' % t)
            tiles.append(recs)
        L['tiles'] = tiles
    return dict(magic=magic, total=total, lat0=lat0, lon0=lon0, built=built, attr=m[attr:body0], lv=lv)


def quant(c, xy, s):
    h = (1 << s) >> 1
    q = [(v + h) >> s for v in xy]
    pts = list(zip(q[0::2], q[1::2]))
    ded = pts[:1]
    for p in pts[1:]:
        if p != ded[-1]:
            ded.append(p)
    if len(pts) >= 2 and len(ded) == 1:         # linia krotsza niz krok: zostaje odcinek zerowy (jak byl - niewidoczny)
        ded.append(ded[0])
    return ded


def enc_line(c, xy, s):
    ded = quant(c, xy, s)
    body = bytearray()
    uv(ded[0][0], body)
    uv(ded[0][1], body)
    for i in range(1, len(ded)):
        uv(zz(ded[i][0] - ded[i - 1][0]), body)
        uv(zz(ded[i][1] - ded[i - 1][1]), body)
    out = bytearray([c])
    uv(len(body), out)
    return out + body


def write_v3(mp, shifts=SHIFT):
    lv = mp['lv']
    if len(lv) < 3:                             # TDMAP01: bez poziomu lokalnego (pusty)
        lv = lv + [dict(lat0=0, lon0=0, dlat=0, dlon=0, nx=0, ny=0, tiles=[])]
    off = HDR
    idx_off = []
    for L in lv:
        idx_off.append(off)
        off += (L['nx'] * L['ny'] + 1) * 4
    attr_off = off
    off += len(mp['attr'])
    body = bytearray()
    idxs = []
    for li, L in enumerate(lv):
        idx = []
        for recs in L['tiles']:
            idx.append(off + len(body))
            for r in recs:
                body += r[1] if r[0] == 'T' else enc_line(r[1], r[2], shifts[li])
        idx.append(off + len(body))
        idxs.append(idx)
    data = bytearray()
    for idx in idxs:
        data += struct.pack('<%dI' % len(idx), *idx)
    data += mp['attr']
    data += body
    total = HDR + len(data)
    h = bytearray(b'TDMAP03\x00')
    h += struct.pack('<IIii', total, zlib.crc32(data) & 0xFFFFFFFF, mp['lat0'], mp['lon0'])
    for li in range(2):
        L = lv[li]
        h += struct.pack('<iiHHI', L['dlat'], L['dlon'], L['nx'], L['ny'], idx_off[li])
    h += struct.pack('<II', attr_off, mp['built'])
    L = lv[2]
    h += struct.pack('<iiiiHHI', L['lat0'], L['lon0'], L['dlat'], L['dlon'], L['nx'], L['ny'], idx_off[2])
    h += bytes(shifts) + bytes([FMT_VER])
    h += b'\x00' * (HDR - len(h))
    return bytes(h) + bytes(data)


def check_v3(out, mp):
    """dekodowanie TDMAP03 tak jak na T-Decku i porownanie z wejsciem - kazdy punkt, kazda miejscowosc"""
    assert out[:8] == b'TDMAP03\x00'
    total, crc = struct.unpack_from('<II', out, 8)
    assert total == len(out) and zlib.crc32(out[HDR:]) & 0xFFFFFFFF == crc, 'naglowek / CRC'
    shifts = out[88:91]
    descs = [struct.unpack_from('<iiHHI', out, 24 + 16 * i) for i in range(2)]
    descs.append(struct.unpack_from('<iiiiHHI', out, 64)[4:])
    lv = mp['lv']
    stat = dict(lines=0, towns=0, pts=0, maxerr=[0, 0, 0])
    for li, L in enumerate(lv):
        nx, ny, idx = descs[li][-3], descs[li][-2], descs[li][-1]
        assert (nx, ny) == (L['nx'], L['ny'])
        s = shifts[li]
        offs = struct.unpack_from('<%dI' % (nx * ny + 1), out, idx)
        for t, recs in enumerate(L['tiles']):
            p, e = offs[t], offs[t + 1]
            for r in recs:
                assert p < e, 'za malo rekordow w kaflu %d' % t
                c = out[p]
                if r[0] == 'T':
                    ln = out[p + 5]
                    assert out[p:p + 6 + ln] == r[1], 'miejscowosc'
                    p += 6 + ln
                    stat['towns'] += 1
                    continue
                assert c == r[1], 'klasa'
                n, q = rv(out, p + 1)
                re_ = q + n
                x, q = rv(out, q)
                y, q = rv(out, q)
                got = [(x, y)]
                while q < re_:
                    dx, q = rz(out, q)
                    dy, q = rz(out, q)
                    x += dx
                    y += dy
                    got.append((x, y))
                assert q == re_, 'dlugosc rekordu'
                assert got == quant(c, r[2], s), 'punkty linii (kafel %d)' % t
                for i in range(0, len(r[2]), 2):        # blad kazdego oryginalnego punktu wzgledem najblizszego zapisanego
                    v = (r[2][i], r[2][i + 1])
                    err = min(max(abs((gx << s) - v[0]), abs((gy << s) - v[1])) for gx, gy in got)
                    stat['maxerr'][li] = max(stat['maxerr'][li], err)
                p = re_
                stat['lines'] += 1
                stat['pts'] += len(got)
            assert p == e, 'nadmiarowe bajty w kaflu %d' % t
    return stat


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    off = 0
    if '--offset' in sys.argv:
        off = int(sys.argv[sys.argv.index('--offset') + 1], 0)
        args = [a for a in args if a != sys.argv[sys.argv.index('--offset') + 1]]
    src, dst = args[0], args[1]
    buf = open(src, 'rb').read()
    mp = parse_v2(buf, off)
    out = write_v3(mp)
    open(dst, 'wb').write(out)
    st = check_v3(out, mp)
    unit = []
    for li, L in enumerate(mp['lv']):
        unit.append(max(L['dlat'] * 1e-5 * 111132.0, L['dlon'] * 1e-5 * 111320.0 * 0.62) / 65536.0)
    print('wejscie %s: %s %d B (%.2f MB)' % (src, mp['magic'][:7].decode(), mp['total'], mp['total'] / 1048576))
    print('wyjscie %s: TDMAP03 %d B (%.2f MB), %.1f %% wejscia' % (dst, len(out), len(out) / 1048576, 100.0 * len(out) / mp['total']))
    print('sprawdzone: linii %d, punktow po kwantyzacji %d, miejscowosci %d' % (st['lines'], st['pts'], st['towns']))
    for li, e in enumerate(st['maxerr']):
        if li < len(mp['lv']):
            print('  poziom %d: krok %d jedn. (%.2f m), najwiekszy blad punktu %d jedn. = %.2f m' % (
                li, 1 << SHIFT[li], unit[li] * (1 << SHIFT[li]), e, unit[li] * e))


if __name__ == '__main__':
    main()
