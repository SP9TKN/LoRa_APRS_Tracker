# Drogi powiatowe (highway=tertiary, tertiary_link) z calego pliku OSM PBF (14.11) - do poziomu 1 mapy (cala Polska).
# Zapis jak Overpass JSON (raw/pbf_powiatowe.json) - buduj_mape.py czyta wszystkie raw/*.json.
# Wymaga pyosmium. Uzycie: python drogi_powiatowe_pbf.py poland.osm.pbf raw/pbf_powiatowe.json
import json, sys, time
import osmium

src, dst = sys.argv[1], sys.argv[2]
t0 = time.time()
n = npt = 0
flt = osmium.filter.TagFilter(('highway', 'tertiary'), ('highway', 'tertiary_link'))
with open(dst, 'w', encoding='utf-8') as f:
    f.write('{"elements":[\n')
    first = True
    for w in osmium.FileProcessor(src).with_locations().with_filter(osmium.filter.EntityFilter(osmium.osm.WAY)).with_filter(flt):
        if w.tags.get('area') == 'yes':
            continue
        geom = [{'lat': round(x.location.lat, 7), 'lon': round(x.location.lon, 7)} for x in w.nodes if x.location.valid()]
        if len(geom) < 2:
            continue
        e = {'type': 'way', 'id': w.id, 'tags': {'highway': w.tags.get('highway')}, 'geometry': geom}
        f.write(('' if first else ',\n') + json.dumps(e, separators=(',', ':')))
        first = False
        n += 1
        npt += len(geom)
    f.write('\n]}\n')
print('drogi powiatowe: %d, punktow %d, %.0f s -> %s' % (n, npt, time.time() - t0, dst))
