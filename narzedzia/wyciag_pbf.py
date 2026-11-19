# Wyciag z pliku OSM PBF (np. Geofabrik poland-latest.osm.pbf) tych samych elementow co zapytanie Overpass
# w pobierz_osm.py, zapis w formacie Overpass JSON (raw/pbf_<nazwa>.json) - buduj_mape.py czyta oba zrodla.
# Wymaga pyosmium (pip install osmium). Uzycie: python wyciag_pbf.py poland.osm.pbf raw/pbf_polska.json
import json, sys, time
import osmium

src, dst = sys.argv[1], sys.argv[2]
KEEP = ('highway', 'railway', 'service', 'waterway', 'natural', 'boundary', 'admin_level', 'name', 'name:pl', 'name:en', 'int_name',
        'place', 'population', 'water')
flt = osmium.filter.TagFilter(('highway', 'motorway'), ('highway', 'trunk'), ('highway', 'primary'), ('highway', 'secondary'),
                              ('railway', 'rail'), ('waterway', 'river'), ('natural', 'coastline'), ('natural', 'water'),
                              ('boundary', 'administrative'), ('place', 'city'), ('place', 'town'), ('place', 'village'))
t0 = time.time()
nw = nn = 0
with open(dst, 'w', encoding='utf-8') as f:
    f.write('{"elements":[\n')
    first = True
    for o in osmium.FileProcessor(src).with_locations().with_filter(flt):
        tags = {k: o.tags[k] for k in KEEP if k in o.tags}
        if o.is_node():
            if tags.get('place') not in ('city', 'town', 'village') or 'name' not in tags or not o.location.valid():
                continue
            e = {'type': 'node', 'id': o.id, 'lat': o.location.lat, 'lon': o.location.lon, 'tags': tags}
            nn += 1
        elif o.is_way():
            if tags.get('railway') == 'rail' and 'service' in tags:
                continue
            if tags.get('natural') == 'water' and 'name' not in tags:
                continue
            if tags.get('boundary') == 'administrative' and tags.get('admin_level') != '2':
                continue
            if tags.get('boundary') and not (tags.get('highway') or tags.get('railway') or tags.get('waterway') or tags.get('natural')) \
                    and tags.get('admin_level') != '2':
                continue
            geom = [{'lat': round(n.location.lat, 7), 'lon': round(n.location.lon, 7)} for n in o.nodes if n.location.valid()]
            if len(geom) < 2:
                continue
            e = {'type': 'way', 'id': o.id, 'tags': tags, 'geometry': geom}
            nw += 1
        else:
            continue
        f.write(('' if first else ',\n') + json.dumps(e, ensure_ascii=False, separators=(',', ':')))
        first = False
    f.write('\n]}\n')
print('linie %d, miejscowosci %d, %.0f s -> %s' % (nw, nn, time.time() - t0, dst))
