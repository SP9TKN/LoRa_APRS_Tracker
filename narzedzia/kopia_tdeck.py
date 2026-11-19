"""Kopia zapasowa i wgrywanie T-Deck Plus bez utraty ustawien (SP9TKN 2026).

Uklad flasha (partitions_mapa.csv): ustawienia w NVS 0x9000 (0x5000) i SPIFFS 0x310000 (0xE0000) - te same adresy
co w poprzedniej tablicy partycji, wiec wgranie tablicy partycji + programu + mapy ich nie rusza.

Uzycie (python z esptool, np. ~/.platformio/penv/Scripts/python.exe):
  kopia_tdeck.py kopia COM23 [folder]          pelna kopia 0x000000-0x400000 (program + ustawienia) do folderu
  kopia_tdeck.py przywroc-ustawienia COM23 F   z kopii F tylko NVS i SPIFFS (ustawienia, wiadomosci)
  kopia_tdeck.py przywroc-calosc COM23 F       z kopii F wszystko (poprzedni program razem z ustawieniami)
  kopia_tdeck.py wgraj COM23 [firmware.bin] [partitions.bin] [mapa.bin] [bootloader.bin]
                                               bootloader 0x0 + tablica partycji 0x8000 + program 0x10000 +
                                               mapa 0x400000 (do 12 MB; bootloader z naglowkiem flash 16MB - bez
                                               niego mapa powyzej 8 MB niewidoczna); najpierw robi kopie; obrazu
                                               FULL nie uzywa - ustawienia zostaja
Po kazdym polaczeniu esptool klawiatura T-Decka moze wymagac wylaczenia i wlaczenia zasilania.
"""
import os, subprocess, sys, time

NVS    = (0x9000, 0x5000)
SPIFFS = (0x310000, 0xE0000)
FULL   = (0x0, 0x400000)
BAUD   = '921600'
HERE   = os.path.dirname(os.path.abspath(__file__))
BUILD  = os.path.join(HERE, '..', '.pio', 'build', 'ttgo_t_deck_plus')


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


def kopia(port, folder=None):
    if not folder:
        folder = os.path.join(os.getcwd(), 'kopia_%s_%s' % (port, time.strftime('%Y%m%d_%H%M%S')))
    os.makedirs(folder, exist_ok=True)
    full = os.path.join(folder, 'pelna_0x000000.bin')
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'read_flash', hex(FULL[0]), hex(FULL[1]), full)
    data = open(full, 'rb').read()
    if len(data) != FULL[1]:
        sys.exit('kopia niepelna: %d B' % len(data))
    for name, (a, n) in (('nvs_0x009000.bin', NVS), ('spiffs_0x310000.bin', SPIFFS)):
        open(os.path.join(folder, name), 'wb').write(data[a:a + n])
    print('KOPIA GOTOWA:', folder)
    return folder


def przywroc_ustawienia(port, folder):
    nvs = os.path.join(folder, 'nvs_0x009000.bin')
    spf = os.path.join(folder, 'spiffs_0x310000.bin')
    for f, (a, n) in ((nvs, NVS), (spf, SPIFFS)):
        if not os.path.exists(f) or os.path.getsize(f) != n:
            sys.exit('brak albo zly plik %s' % f)
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'write_flash', hex(NVS[0]), nvs, hex(SPIFFS[0]), spf)
    print('USTAWIENIA PRZYWROCONE z', folder)


def przywroc_calosc(port, folder):
    full = os.path.join(folder, 'pelna_0x000000.bin')
    if not os.path.exists(full) or os.path.getsize(full) != FULL[1]:
        sys.exit('brak albo zly plik %s' % full)
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'write_flash', '0x0', full)
    print('PRZYWROCONO CALOSC z', folder)


def wgraj(port, fw=None, part=None, mapa=None, boot=None):
    fw   = fw or os.path.join(BUILD, 'firmware.bin')
    part = part or os.path.join(BUILD, 'partitions.bin')
    boot = boot or os.path.join(BUILD, 'bootloader.bin')
    args = ['0x0', boot, '0x8000', part, '0x10000', fw]
    if mapa:
        args += ['0x400000', mapa]
    for f in args[1::2]:
        if not os.path.exists(f):
            sys.exit('brak pliku %s' % f)
    kopia(port)
    esptool(port, '--before', 'default_reset', '--after', 'hard_reset', 'write_flash', '-z', *args)
    print('WGRANE (ustawienia nietkniete). Wylacz i wlacz T-Decka, jesli klawiatura nie dziala.')


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) >= 2 and a[0] == 'kopia':
        kopia(a[1], a[2] if len(a) > 2 else None)
    elif len(a) == 3 and a[0] == 'przywroc-ustawienia':
        przywroc_ustawienia(a[1], a[2])
    elif len(a) == 3 and a[0] == 'przywroc-calosc':
        przywroc_calosc(a[1], a[2])
    elif len(a) >= 2 and a[0] == 'wgraj':
        wgraj(a[1], *(a[2:6] + [None] * 4)[:4])
    else:
        print(__doc__)
        sys.exit(1)
