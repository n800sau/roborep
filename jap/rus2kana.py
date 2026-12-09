#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Transliterate Russian text into hiragana/katakana by sound similarity.

Kana are literal UTF-8 characters.

Usage:
    ./rus2kana.py -i input.txt -o output.txt
    ./rus2kana.py -i input.txt -o output.txt -s kana.txt
    echo "text" | ./rus2kana.py -        # stdin/stdout still works
"""
import argparse
import random
import sys

# ---- Kana tables -----------------------------------------------------------
# Explicit hiragana per row: [a, i, u, e, o].
# (Unicode gojuon block interleaves voiced kana, so strides differ per row.)
ROWS = {
    "ka": ["か", "き", "く", "け", "こ"],
    "ga": ["が", "ぎ", "ぐ", "げ", "ご"],
    "sa": ["さ", "し", "す", "せ", "そ"],
    "za": ["ざ", "じ", "ず", "ぜ", "ぞ"],
    "ta": ["た", "ち", "つ", "て", "と"],
    "da": ["だ", "ぢ", "づ", "で", "ど"],
    "na": ["な", "に", "ぬ", "ね", "の"],
    "ha": ["は", "ひ", "ふ", "へ", "ほ"],
    "ba": ["ば", "び", "ぶ", "べ", "ぼ"],
    "pa": ["ぱ", "ぴ", "ぷ", "ぺ", "ぽ"],
    "ma": ["ま", "み", "む", "め", "も"],
    "ya": ["や", None, "ゆ", None, "よ"],
    "ra": ["ら", "り", "る", "れ", "ろ"],
    "wa": ["わ", None, None, None, "を"],
}

# Russian consonant -> approximate Japanese gojuon row
CONS_ROW = {
    "к": "ka", "г": "ga",
    "с": "sa", "з": "za",
    "т": "ta", "д": "da",
    "н": "na",
    "п": "pa", "б": "ba",
    "м": "ma",
    "л": "ra", "р": "ra",
    "ф": "ha", "в": "ba",   # approximations: ф~h, в~b/w
    "х": "ha",
    "й": "ya",
}

# "Husher" consonants approximated by a base kana + optional small-kana suffix.
# base kana, and per-vowel suffix key (absent vowel = drop the vowel).
HUSHER = {
    # ч -> chi (chi + ya/yu/yo approximates cha/chu/cho)
    "ч": ("ち", {"а": "ya", "я": "ya", "у": "yu", "ю": "yu",
                 "о": "yo", "ё": "yo", "е": "e", "э": "e"}),
    # ц -> approximated on the chi base as well
    "ц": ("ち", {"а": "ya", "я": "ya", "у": "yu", "ю": "yu",
                 "о": "yo", "ё": "yo", "е": "e", "э": "e"}),
    # ш -> shi
    "ш": ("し", {"а": "ya", "я": "ya", "у": "yu", "ю": "yu",
                 "о": "yo", "ё": "yo", "е": "e", "э": "e"}),
    # щ -> approximated same as ш
    "щ": ("し", {"а": "ya", "я": "ya", "у": "yu", "ю": "yu",
                 "о": "yo", "ё": "yo", "е": "e", "э": "e"}),
    # ж -> ji (ji + suffix approximates zha/zhu/zho)
    "ж": ("じ", {"а": "ya", "я": "ya", "у": "yu", "ю": "yu",
                 "о": "yo", "ё": "yo", "е": "e", "э": "e"}),
}

COL_IDX = {"a": 0, "i": 1, "u": 2, "e": 3, "o": 4}

VOW_CODE = {"a": "あ", "i": "い", "u": "う", "e": "え", "o": "お"}
# Russian vowel -> canonical column
VOWEL_COL = {
    "а": "a", "и": "i", "у": "u", "э": "e", "о": "o",
    "ы": "i", "е": "e", "ё": "o", "ю": "u", "я": "a",
}
# vowels that imply palatalization of the preceding consonant
SOFT_VOWELS = {"е", "ё", "ю", "я"}
# suffix small-kana for palatalized (soft) consonant + vowel
SOFT_SUFFIX = {"е": "ぇ", "ё": "ょ", "ю": "ゅ", "я": "ゃ"}
# small-kana suffixes for hushers
SMALL = {"ya": "ゃ", "yu": "ゅ", "yo": "ょ", "e": "ぇ", "i": "ぃ"}

CYR_VOWELS = set("аеёиоуыэюя")
CYR_CONS = set("бвгджзйклмнпрстфхцчшщ")

# ---- Kana subset ------------------------------------------------------------
# -s FILE: UTF-8 file listing the hiragana/katakana characters allowed in
# output; the output may mix both scripts. If both the hiragana and
# katakana form of a sound are listed, one is chosen at random.
# Characters outside the set cause the corresponding Russian
# character(s) to pass through unchanged.


def load_kana_set(path):
    """Read allowed kana chars from a UTF-8 file (both scripts accepted)."""
    with open(path, encoding="utf-8") as f:
        return set(f.read())


def resolve_kana(kana_str, allowed_set):
    """Map each kana to an allowed script form, chosen at random.
    Returns the resolved string, or None if any char is not allowed."""
    out = []
    for c in kana_str:
        o = ord(c)
        options = []
        if c in allowed_set:
            options.append(c)
        if 0x3041 <= o <= 0x3096:                      # hiragana -> katakana
            kt = chr(o + 0x60)
            if kt in allowed_set:
                options.append(kt)
        elif 0x30A1 <= o <= 0x30F6:                    # katakana -> hiragana
            hg = chr(o - 0x60)
            if hg in allowed_set:
                options.append(hg)
        if not options:
            return None
        out.append(random.choice(options))
    return "".join(out)


def row_kana(row, col):
    return ROWS[row][COL_IDX[col]] or ""


def cons_kana(cons, col):
    """Kana for a plain consonant + vowel column."""
    row = CONS_ROW.get(cons)
    if row == "ya" and ROWS["ya"][COL_IDX[col]] is None:
        # й + и/е approximated by plain vowel
        return VOW_CODE[col]
    if row in ROWS:
        return row_kana(row, col)
    return VOW_CODE.get(col, "あ")


def cons_soft_kana(cons, vowel):
    """Palatalized consonant + soft vowel -> i-col kana + small suffix."""
    row = CONS_ROW.get(cons)
    if row in ROWS and ROWS[row][1] is not None:
        base = ROWS[row][1]
    elif row == "ya":
        base = ROWS["ya"][0]
    else:
        base = ""
    return base + SOFT_SUFFIX[vowel]


def cons_alone(cons):
    row = CONS_ROW.get(cons)
    if row == "ya":
        return ROWS["ya"][0]
    if row in ROWS:
        return row_kana(row, "a") or VOW_CODE["a"]
    return ""


def vowel_alone(v):
    if v in ("е", "ё", "ю", "я"):
        # word-initial soft vowels ~ y-glide + vowel approximations
        return {"е": "え", "ё": "よ", "ю": "ゆ", "я": "や"}[v]
    return VOW_CODE[VOWEL_COL[v]]


def husher_kana(cons, vowel):
    """Base kana + optional small-kana suffix for hushers."""
    base, suffix_map = HUSHER[cons]
    out = base
    if vowel is not None:
        s = suffix_map.get(vowel)
        if s:
            out += SMALL[s]
        # vowels not in suffix_map (и, ы, etc.) are absorbed
    return out


def transliterate(text, allowed_set=None):
    """allowed_set: set of permitted kana chars, or None for unrestricted.
    Kana outside the set pass through as the original Russian characters.
    """
    out = []
    i, n = 0, len(text)

    def emit(kana, start, end):
        """Append kana resolved to allowed scripts, else Russian slice."""
        src = text[start:end]
        resolved = kana if allowed_set is None else resolve_kana(kana, allowed_set)
        out.append(src if resolved is None else resolved)

    while i < n:
        ch = text[i].lower()
        start = i

        if ch.isspace():
            out.append(" ")
            i += 1
            continue
        if ch in "ьъ":
            i += 1
            continue
        if ch in CYR_VOWELS:
            emit(vowel_alone(ch), start, i + 1)
            i += 1
            continue

        nxt = text[i + 1].lower() if i + 1 < n else ""

        # digraph щ written as сч
        if ch == "с" and nxt == "ч":
            i += 2
            if i < n and text[i].lower() in CYR_VOWELS:
                emit(husher_kana("щ", text[i].lower()), start, i + 1)
                i += 1
            else:
                emit(husher_kana("щ", None), start, i)
            continue

        if ch in HUSHER:
            if i + 1 < n and text[i + 1].lower() in CYR_VOWELS:
                emit(husher_kana(ch, text[i + 1].lower()), start, i + 2)
                i += 2
            else:
                emit(husher_kana(ch, None), start, i + 1)
                i += 1
            continue

        if ch in CYR_CONS:
            if i + 1 < n and text[i + 1].lower() in CYR_VOWELS:
                v = text[i + 1].lower()
                if v in SOFT_VOWELS:
                    emit(cons_soft_kana(ch, v), start, i + 2)
                else:
                    emit(cons_kana(ch, VOWEL_COL[v]), start, i + 2)
                i += 2
            else:
                emit(cons_alone(ch), start, i + 1)
                i += 1
            continue

        out.append(ch)
        i += 1

    return "".join(out)


def main():
    p = argparse.ArgumentParser(description="Russian -> kana transliteration")
    p.add_argument("text", nargs="?", help="Russian text (or '-' for stdin)")
    p.add_argument("-s", "--set", metavar="FILE",
                   help="UTF-8 file listing allowed hiragana/katakana "
                        "characters; unmappable chars stay Russian")
    p.add_argument("-i", "--input", metavar="FILE",
                   help="read Russian text from FILE (UTF-8); "
                        "default: text arg, or stdin with '-'")
    p.add_argument("-o", "--output", metavar="FILE",
                   help="write result to FILE (UTF-8); default: stdout")
    args = p.parse_args()

    if args.input:
        with open(args.input, encoding="utf-8") as f:
            text = f.read()
    elif args.text in (None, "-"):
        text = sys.stdin.read()
    else:
        text = args.text

    allowed_set = load_kana_set(args.set) if args.set else None
    result = transliterate(text.strip(), allowed_set=allowed_set)

    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            f.write(result + "\n")
    else:
        print(result)


if __name__ == "__main__":
    main()
