# Pobranie danych OSM (Overpass) do mapy T-Decka: Polska + margines, kafle 2 x 3 stopnie.
# Wynik: raw/k_<lat>_<lon>.json (pelne geometrie drog, kolei, rzek, granic, wybrzeza, wod i miejscowosci).
import json, os, sys, time
import requests

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'raw')
os.makedirs(OUT, exist_ok=True)
URLS = ['https://overpass-api.de/api/interpreter', 'https://overpass.kumi.systems/api/interpreter']
UA = {'User-Agent': 'tdeck-offline-map-builder/1.0'}

Q = '''[out:json][timeout:300][maxsize:268435456][bbox:{s},{w},{n},{e}];
area["ISO3166-1"="PL"][admin_level=2]->.pl;
(
  way["highway"~"^(motorway|trunk|primary)$"];
  way["highway"="secondary"](area.pl);
  way["railway"="rail"][!"service"];
  way["waterway"="river"];
  way["natural"="coastline"];
  way["boundary"="administrative"]["admin_level"="2"];
  way["natural"="water"]["name"];
  node["place"~"^(city|town)$"];
  node["place"="village"](area.pl);
);
out geom qt;'''

tiles = []                                  # kafle 1 x 1,5 stopnia (mniejsze zapytania)
for i in range(7):
    for j in range(8):
        s, w = 48.5 + i * 1.0, 13.5 + j * 1.5
        tiles.append((s, w, s + 1.0, w + 1.5))

# 14.11: wnetrze Polski z wyciagu Geofabrik (wyciag_pbf.py); z Overpass tylko pas przygraniczny
BRZEG = {(52.5, 13.5), (53.5, 13.5), (54.5, 13.5), (51.5, 22.5), (52.5, 22.5), (53.5, 22.5), (54.5, 22.5), (50.5, 24.0),
         (51.5, 24.0), (52.5, 24.0), (53.5, 24.0), (54.5, 24.0), (54.5, 19.5), (54.5, 21.0)}
if 'brzeg' in sys.argv:
    tiles = [t for t in tiles if (t[0], t[1]) in BRZEG]
PART = int(sys.argv[1]) if len(sys.argv) > 1 else -1   # 0/1: co drugi kafel, kazdy proces na innym serwerze
if PART == 1:
    URLS = URLS[::-1]
for ti, (s, w, n, e) in enumerate(tiles):
    if PART >= 0 and ti % 2 != PART:
        continue
    fn = os.path.join(OUT, 'k_%.1f_%.1f.json' % (s, w))
    if os.path.exists(fn) and os.path.getsize(fn) > 100:
        print('jest', fn, flush=True)
        continue
    q = Q.format(s=s, w=w, n=n, e=e)
    for attempt in range(40):
        url = URLS[attempt % len(URLS)]
        try:
            t0 = time.time()
            r = requests.post(url, data={'data': q}, headers=UA, timeout=420)
            if r.status_code == 200 and r.text.lstrip().startswith('{'):
                d = r.json()
                if d.get('remark') and 'error' in d.get('remark', '').lower():
                    raise RuntimeError(d['remark'][:200])
                with open(fn, 'w', encoding='utf-8') as f:
                    f.write(r.text)
                print('OK %s: %d elementow, %.1f MB, %.0f s (%s)' % (fn, len(d.get('elements', [])), len(r.content) / 1e6,
                                                                    time.time() - t0, url), flush=True)
                break
            print('blad %s HTTP %d: %s' % (url, r.status_code, r.text[:200].replace('\n', ' ')), flush=True)
        except Exception as ex:
            print('wyjatek %s: %s' % (url, ex), flush=True)
        time.sleep(min(120, 20 * (attempt + 1)))
    else:
        print('NIEUDANE', fn, flush=True)
        sys.exit(1)
    time.sleep(3)
print('KONIEC', flush=True)
