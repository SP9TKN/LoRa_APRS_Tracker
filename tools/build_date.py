# Data kompilacji na ekran startowy (14.11): include/build_date.h z BUILD_DATE_PL "dd.mm.rr", zapis tylko po zmianie daty
# (bez wymuszania pelnej przebudowy przy kazdej kompilacji tego samego dnia).
Import("env")
import datetime, os

path = os.path.join(env.subst("$PROJECT_DIR"), "include", "build_date.h")
text = ("// generowane przez tools/build_date.py przed kompilacja - data ostatniej kompilacji na ekranie startowym\n"
        "#define BUILD_DATE_PL \"%s\"\n" % datetime.date.today().strftime("%d.%m.%y"))
old = open(path, encoding="utf-8").read() if os.path.exists(path) else ""
if old != text:
    open(path, "w", encoding="utf-8", newline="\n").write(text)
