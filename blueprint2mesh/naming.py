"""Brand and title from a drawing's file name."""
import re
BRANDS = {"mercedes-benz": "Mercedes-Benz", "alfa-romeo": "Alfa Romeo", "land-rover": "Land Rover", "aston-martin": "Aston Martin", "rolls-royce": "Rolls-Royce", "austin-healey": "Austin-Healey",
          "de-tomaso": "De Tomaso", "general-motors": "General Motors", "great-wall": "Great Wall", "magirus-deutz": "Magirus-Deutz", "kr-az": "KrAZ", "azlk": "Moskvich", "moskvich": "Moskvich", "bmw": "BMW", "gaz": "GAZ", "uaz": "UAZ",
          "ural": "Ural", "ifa": "IFA", "gmc": "GMC", "mg": "MG", "tvr": "TVR", "vaz": "Lada", "amc": "AMC", "kia": "Kia", "seat": "SEAT", "ds": "DS", "daf": "DAF", "man": "MAN", "maz": "MAZ", "zil": "ZIL", "byd": "BYD", "ktm": "KTM"}
OTHERS = {"other-tam": "TAM", "zastava-yugo": "Zastava", "yugo": "Zastava"}


def describe(stem: str) -> dict:
    """`001_golf2__volkswagen-golf-ii-hatchback-1983` -> {"brand": "Volkswagen", "title": "Golf II Hatchback 1983"}."""
    s = stem.split("__", 1)[-1].lower(); y = re.match(r"(19|20)\d\d-", s); year = y.group()[:-1] if y else ""; s = s[5:] if y else s
    for k, b in [*OTHERS.items(), *sorted(BRANDS.items(), key=lambda q: -len(q[0]))]:
        if s == k or s.startswith(k + "-"): s = s[len(k):].strip("-"); break
    else: b, _, s = s.partition("-"); b = b.capitalize()
    up = lambda w: w.capitalize() if w in ("tow", "up", "cab", "van", "bus", "box", "new", "old", "mid", "sky", "top", "one", "ace", "fox", "ram", "fit", "and", "de", "la") else w.upper() if len(w) <= 3 or re.search(r"\d", w) or re.fullmatch(r"[ivx]+", w) else w.capitalize()
    t = " ".join(up(w) for w in s.split("-") if w)
    return dict(brand=b, title=(t + (" " + year if year else "")).strip())
