"""Kopia zapasowa i wgrywanie T-Deck Plus bez utraty ustawien (SP9TKN 2026).

22.11: adresy brane z tablicy partycji (urzadzenia i nowego partitions.bin), nie wpisane na sztywno. Przy zmianie ukladu
(22.11: program 3 -> 5,75 MB, SPIFFS 0x310000 -> 0x5D0000, mapa 0x400000 -> 0x6C0000) "wgraj" sam przenosi obraz SPIFFS
bajt w bajt pod nowy adres (ten sam rozmiar), czysci nowy obszar zrzutu awarii i wymaga pliku mapy dla nowego miejsca.
NVS (0x9000) zostaje na miejscu - ustawienia zostaja.

Uzycie (python z esptool, np. ~/.platformio/penv/Scripts/python.exe):
  kopia_tdeck.py kopia COM23 [folder]          tablica partycji + wszystko do poczatku mapy (program, NVS, SPIFFS)
  kopia_tdeck.py kopia16 COM23 [folder]        caly flash 16 MB (z mapa; ok. 3,5 min) - do powrotu bajt w bajt
  kopia_tdeck.py przywroc-ustawienia COM23 F   z kopii F tylko NVS i SPIFFS (pod adresy z OBECNEJ tablicy urzadzenia)
  kopia_tdeck.py przywroc-calosc COM23 F       z kopii F wszystko, co skopiowano (kopia16 = caly flash, takze mapa)
  kopia_tdeck.py wgraj COM23 [firmware.bin] [partitions.bin] [mapa.bin] [bootloader.bin]
                                               najpierw kopia; bootloader 0x0 + tablica 0x8000 + program 0x10000 +
                                               mapa pod adres partycji "mapa" z nowej tablicy; przy zmianie ukladu
                                               tez SPIFFS pod nowy adres i czysty obszar zrzutu
Po kazdym polaczeniu esptool klawiatura T-Decka moze wymagac wylaczenia i wlaczenia zasilania.
"""
import os
import struct
import subprocess
import sys
import tempfile
import time

BAUD  = '921600'
HERE  = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, '..', '.pio', 'build', 'ttgo_t_deck_plus')
FLASH = 0x1000000


def esptool(port, *args):
    try:
        import esptool  # noqa: F401
        cmd = [sys.executable, '-m', 'esptool']
    except ImportError:
        tool = os.path.expanduser('~/.platformio/packages/tool-esptoolpy/esptool.py')
        cmd = [sys.executable, tool]
    cmd += ['--chip', 'esp32s3', '--port', port, '--baud', BAUD] + list(args)
    print('>', ' '.join(cmd), flush=True)
    r = subprocess.run(cmd)
    if r.returncode:
        sys.exit('esptool zakonczyl sie bledem %d' % r.returncode)


def parse_table(b):
    """partitions.bin -> {nazwa: (typ, podtyp, adres, rozmiar)}"""
    t = {}
    for i in range(0, min(len(b), 0xC00), 32):
        e = b[i:i + 32]
        if e[:2] != b'\xaa\x50':
            break
        name = e[12:28].rstrip(b'\0').decode('ascii', 'replace')
        t[name] = (e[2], e[3], struct.unpack_from('<I', e, 4)[0], struct.unpack_from('<I', e, 8)[0])
    if 'nvs' not in t or 'spiffs' not in t or 'app0' not in t:
        sys.exit('tablica partycji bez nvs / spiffs / app0: %s' % t)
    return t


def read_table(port, folder):
    f = os.path.join(folder, 'tablica_0x8000.bin')
    esptool(port, '--before', 'default_reset', '--after', 'no_reset', 'read_flash', '0x8000', '0xC00', f)
    return parse_table(open(f, 'rb').read())


def kopia(port, folder=None, caly=False):
    if not folder:
        folder = os.path.join(os.getcwd(), 'kopia_%s_%s' % (port, time.strftime('%Y%m%d_%H%M%S')))
    os.makedirs(folder, exist_ok=True)
    t = read_table(port, folder)
    end = FLASH if caly else (t['mapa'][2] if 'mapa' in t else FLASH)
    full = os.path.join(folder, 'pelna_0x000000.bin')
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'read_flash', '0x0', hex(end), full)
    data = open(full, 'rb').read()
    if len(data) != end:
        sys.exit('kopia niepelna: %d B z %d' % (len(data), end))
    for name in ('nvs', 'spiffs'):
        a, n = t[name][2], t[name][3]
        open(os.path.join(folder, '%s_0x%06X.bin' % (name, a)), 'wb').write(data[a:a + n])
    print('KOPIA GOTOWA (%d B): %s' % (end, folder))
    return folder, t, data


def _part_file(folder, name):
    fs = [f for f in os.listdir(folder) if f.startswith(name + '_0x') and f.endswith('.bin')]
    if len(fs) != 1:
        sys.exit('w kopii %s brak jednoznacznego pliku %s_0x*.bin' % (folder, name))
    return os.path.join(folder, fs[0])


def przywroc_ustawienia(port, folder):
    tmp = tempfile.mkdtemp()
    t = read_table(port, tmp)                   # adresy z OBECNEJ tablicy urzadzenia
    args = []
    for name in ('nvs', 'spiffs'):
        f = _part_file(folder, name)
        if os.path.getsize(f) != t[name][3]:
            sys.exit('%s: rozmiar kopii %d, partycja %d' % (f, os.path.getsize(f), t[name][3]))
        args += [hex(t[name][2]), f]
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'write_flash', *args)
    print('USTAWIENIA PRZYWROCONE z', folder)


def przywroc_calosc(port, folder):
    full = os.path.join(folder, 'pelna_0x000000.bin')
    if not os.path.exists(full):
        sys.exit('brak pliku %s' % full)
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'write_flash', '0x0', full)
    print('PRZYWROCONO CALOSC z', folder, '(%d B)' % os.path.getsize(full))


def wgraj(port, fw=None, part=None, mapa=None, boot=None):
    fw   = fw or os.path.join(BUILD, 'firmware.bin')
    part = part or os.path.join(BUILD, 'partitions.bin')
    boot = boot or os.path.join(BUILD, 'bootloader.bin')
    for f in (fw, part, boot) + ((mapa,) if mapa else ()):
        if not os.path.exists(f):
            sys.exit('brak pliku %s' % f)
    new = parse_table(open(part, 'rb').read())
    if os.path.getsize(fw) > new['app0'][3]:
        sys.exit('program %d B nie miesci sie w app0 %d B' % (os.path.getsize(fw), new['app0'][3]))
    folder, old, data = kopia(port)
    args = ['0x0', boot, '0x8000', part, '0x10000', fw]
    tmp = tempfile.mkdtemp()
    moved = old['spiffs'][2] != new['spiffs'][2]
    if moved:                                   # SPIFFS pod nowy adres (ten sam rozmiar = obraz dziala bez zmian)
        if old['spiffs'][3] != new['spiffs'][3]:
            sys.exit('SPIFFS zmienia rozmiar (%d -> %d) - przeniesienie bajt w bajt niemozliwe' % (old['spiffs'][3], new['spiffs'][3]))
        sp = os.path.join(folder, 'spiffs_0x%06X.bin' % old['spiffs'][2])
        args += [hex(new['spiffs'][2]), sp]
        print('SPIFFS: 0x%06X -> 0x%06X' % (old['spiffs'][2], new['spiffs'][2]))
    if 'coredump' in new and (moved or old.get('coredump', (0, 0, 0, 0))[2] != new['coredump'][2]):
        cd = os.path.join(tmp, 'zrzut_pusty.bin')
        open(cd, 'wb').write(b'\xff' * new['coredump'][3])
        args += [hex(new['coredump'][2]), cd]
    if 'mapa' in new:
        if mapa:
            if os.path.getsize(mapa) > new['mapa'][3]:
                sys.exit('mapa %d B nie miesci sie w partycji %d B' % (os.path.getsize(mapa), new['mapa'][3]))
            args += [hex(new['mapa'][2]), mapa]
        elif 'mapa' not in old or old['mapa'][2] != new['mapa'][2]:
            sys.exit('partycja mapy zmienia adres - podaj plik mapy (narzedzia/mapa_tdmap03.py)')
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'write_flash', '-z', *args)
    print('WGRANE. Ustawienia: NVS na miejscu%s. Kopia sprzed: %s' % (', SPIFFS przeniesiony' if moved else '', folder))
    print('Wylacz i wlacz T-Decka, jesli klawiatura nie dziala.')


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) >= 2 and a[0] == 'kopia':
        kopia(a[1], a[2] if len(a) > 2 else None)
    elif len(a) >= 2 and a[0] == 'kopia16':
        kopia(a[1], a[2] if len(a) > 2 else None, caly=True)
    elif len(a) == 3 and a[0] == 'przywroc-ustawienia':
        przywroc_ustawienia(a[1], a[2])
    elif len(a) == 3 and a[0] == 'przywroc-calosc':
        przywroc_calosc(a[1], a[2])
    elif len(a) >= 2 and a[0] == 'wgraj':
        wgraj(a[1], *(a[2:6] + [None] * 4)[:4])
    else:
        print(__doc__)
        sys.exit(1)
