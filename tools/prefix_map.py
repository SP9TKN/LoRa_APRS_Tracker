# Skraca sciezki w __FILE__ (komunikaty assert) - bez nazwy uzytkownika i katalogu projektu w programie.
# GCC na Windows zapisuje sciezki z "/", dlatego sciezki zamieniane sa tutaj, a nie w build_flags.
Import("env")

def fwd(path):
    return path.replace("\\", "/")

for prefix, name in ((env.subst("$PROJECT_PACKAGES_DIR"), "pio"), (env.subst("$PROJECT_DIR"), "src")):
    for p in {prefix, fwd(prefix)}:
        env.Append(CCFLAGS=["-fmacro-prefix-map=%s=%s" % (p, name)])
