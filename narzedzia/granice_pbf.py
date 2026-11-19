# Granice panstw z relacji (boundary=administrative, admin_level=2) w pliku OSM PBF: wiekszosc odcinkow granicy
# nie ma wlasnych tagow, granice opisuje dopiero relacja. Zapis jako linie z tagami granicy (format Overpass JSON).
# Uzycie: python granice_pbf.py poland.osm.pbf raw/pbf_granice.json
import json, sys, time
import osmium

src, dst = sys.argv[1], sys.argv[2]
t0 = time.time()
ids = set()
for r in osmium.FileProcessor(src, osmium.osm.RELATION).with_filter(osmium.filter.TagFilter(('boundary', 'administrative'))):
    if r.tags.get('admin_level') == '2':
        for m in r.members:
            if m.type == 'w':
                ids.add(m.ref)
print('relacje granic: %d odcinkow (%.0f s)' % (len(ids), time.time() - t0), flush=True)
n = 0
with open(dst, 'w', encoding='utf-8') as f:
    f.write('{"elements":[\n')
    first = True
    for w in osmium.FileProcessor(src).with_locations().with_filter(osmium.filter.EntityFilter(osmium.osm.WAY)) \
                                       .with_filter(osmium.filter.IdFilter(ids)):
        geom = [{'lat': round(x.location.lat, 7), 'lon': round(x.location.lon, 7)} for x in w.nodes if x.location.valid()]
        if len(geom) < 2:
            continue
        e = {'type': 'way', 'id': w.id, 'tags': {'boundary': 'administrative', 'admin_level': '2'}, 'geometry': geom}
        f.write(('' if first else ',\n') + json.dumps(e, separators=(',', ':')))
        first = False
        n += 1
    f.write('\n]}\n')
print('granice: %d odcinkow, %.0f s -> %s' % (n, time.time() - t0, dst))
