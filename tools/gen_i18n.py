#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Régénère src/i18n.rs (textes FR/EN/DE/ZH) depuis les sources C++ d'OctreeViewer.

Usage (depuis la racine du projet OctreeRust) :
    py tools/gen_i18n.py [--cpp CHEMIN] [--traductions CHEMIN] [--out CHEMIN]

Sans argument, les chemins par défaut sont relatifs à la racine du projet,
déduite de l'emplacement de ce script ; plusieurs dispositions sont essayées
(le projet peut être dans Octree\ ou déplacé sous Programmation\Rust\) :
    <projet>/../src/main_octree.cpp              appels Tr(L"français", L"english")
    <projet>/../../Octree/src/main_octree.cpp    (repli si projet sous Rust\)
    <projet>/../inc/Traductions.h                table { anglais (clé), allemand, chinois }
    <projet>/../../Octree/inc/Traductions.h      (repli si projet sous Rust\)
    <projet>/src/i18n.rs                         fichier généré

Les échappements Unicode du C++ (\\uXXXX) sont décodés en vraie unicode UTF-8
dans le fichier Rust généré.
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent  # racine du projet OctreeRust

# Un littéral chaîne large C++ : L"..." (contenu capturé, échappements \" et \\ gérés).
CPP_STR = r'L"((?:[^"\\]|\\.)*)"'
# Même motif sans groupe capturant, pour l'imbriquer dans d'autres expressions régulières.
CPP_STR_NC = r'L"(?:[^"\\]|\\.)*"'
LIT_RE = re.compile(CPP_STR, re.DOTALL)

# Appel Tr(fr, en) : deux arguments, chacun = un ou plusieurs littéraux L"..."
# concaténés (le C++ colle les littéraux adjacents, même sur plusieurs lignes).
TR_RE = re.compile(
    r"\bTr\(\s*((?:" + CPP_STR_NC + r"\s*)+),\s*((?:" + CPP_STR_NC + r"\s*)+)\)",
    re.DOTALL,
)

# Entrée de la table de Traductions.h : { L"en", L"de", L"zh" } (sur plusieurs lignes).
ENTRY_RE = re.compile(
    r"\{\s*" + CPP_STR + r"\s*,\s*" + CPP_STR + r"\s*,\s*" + CPP_STR + r"\s*\}",
    re.DOTALL,
)  # 3 groupes capturants : en, de, zh

_ESCAPES = {
    "n": "\n", "t": "\t", "r": "\r", "0": "\0",
    "\\": "\\", '"': '"', "'": "'", "?": "?",
}


def decode_cpp(s: str) -> str:
    """Décode les échappements C++ d'un littéral : \\uXXXX, \\\\, \\", \\n, \\t, \\r, \\0."""
    def repl(m: re.Match) -> str:
        esc = m.group(1)
        if esc.startswith("u"):
            return chr(int(esc[1:], 16))
        return _ESCAPES.get(esc, esc)
    out = re.sub(r"\\(u[0-9A-Fa-f]{4}|.)", repl, s, flags=re.DOTALL)
    # Combine d'éventuelles paires de substituts (caractères hors BMP en \uXXXX\uXXXX).
    res, i = [], 0
    while i < len(out):
        c = ord(out[i])
        if 0xD800 <= c <= 0xDBFF and i + 1 < len(out) and 0xDC00 <= ord(out[i + 1]) <= 0xDFFF:
            res.append(chr(0x10000 + ((c - 0xD800) << 10) + (ord(out[i + 1]) - 0xDC00)))
            i += 2
        else:
            res.append(out[i])
            i += 1
    return "".join(res)


def rust_str(s: str) -> str:
    """Échappe une chaîne décodée pour en faire un littéral Rust "..."."""
    out = (s.replace("\\", "\\\\").replace('"', '\\"')
            .replace("\n", "\\n").replace("\t", "\\t")
            .replace("\r", "\\r").replace("\0", "\\0"))
    return '"' + out + '"'


def parse_tr_calls(text: str) -> list:
    """Retourne la liste des paires (français, anglais) des appels Tr(fr, en), dans l'ordre."""
    pairs = []
    for m in TR_RE.finditer(text):
        fr = "".join(decode_cpp(g) for g in LIT_RE.findall(m.group(1)))
        en = "".join(decode_cpp(g) for g in LIT_RE.findall(m.group(2)))
        pairs.append((fr, en))
    return pairs


def parse_traductions(text: str) -> list:
    """Retourne la liste des triplets (anglais, allemand, chinois) de tr::kTable."""
    start = text.index("kTable")
    end = text.index("};", start)
    entries = []
    for m in ENTRY_RE.finditer(text[start:end]):
        en, de, zh = (decode_cpp(g) for g in m.groups())
        entries.append((en, de, zh))
    return entries


# ---------------------------------------------------------------------------
# Parties fixes du fichier généré (doc de tête, énumération, fonctions).
# ---------------------------------------------------------------------------

HEADER = r'''//! Textes de l'interface (français / anglais / allemand / chinois).
//!
//! Fichier GÉNÉRÉ par `tools/gen_i18n.py` depuis les sources C++ d'OctreeViewer :
//! - les appels `Tr(L"fr", L"en")` de `src/main_octree.cpp` (paires FR/EN, voir [`TR_PAIRS`]) ;
//! - la table `tr::kTable` de `inc/Traductions.h` (allemand / chinois, voir [`TABLE`]).
//! Ne pas éditer à la main : modifier les sources C++ puis relancer `py tools/gen_i18n.py`.
//!
//! Port de la gestion des langues d'OctreeViewer (D. Chablat, LS2N) :
//! - [`Lang`] reprend l'ordre de `g_lang` du C++ (0 = FR, 1 = EN, 2 = DE, 3 = ZH) ;
//! - [`tr`] est le port de `Tr(fr, en)` : le français et l'anglais sont pris directement
//!   dans les arguments, l'allemand et le chinois sont cherchés dans [`TABLE`] avec le
//!   texte anglais comme clé, avec repli sur l'anglais si absent (comme `tr::Lookup`) ;
//! - [`detect_windows_lang`] est le port de la détection de langue de `LoadLanguage`
//!   (`GetUserDefaultUILanguage`), utilisée au premier lancement.
//!
//! Différences assumées avec le C++ :
//! - la persistance du choix de langue (registre `HKCU\Software\OctreeViewer` en C++) est
//!   confiée à `main.rs` (fichier `settings.txt`) : ce module ne lit ni n'écrit de configuration ;
//! - `SetLanguage` (reconstruction des menus à chaud) et les IDs de menu `ID_LANG_*` restent
//!   dans `main.rs` ;
//! - les textes sont des `&str` UTF-8 au lieu de `const wchar_t*` ; les échappements `\uXXXX`
//!   des sources C++ sont décodés en vraie unicode à la génération ;
//! - la recherche dans la table se fait par dichotomie sur un tableau trié par clé anglaise,
//!   au lieu d'une `std::unordered_map`.
//!
//! Les marqueurs de format `%d`, `%ls`, `%zu`, `%g`... sont conservés tels quels : le
//! formatage est assuré côté appelant avec les macros Rust (`format!`). Les `&` (raccourcis
//! de menu Win32) et les suffixes `\t` (raccourcis affichés) sont également conservés.'''

LANG_ENUM = '''
/// Langue de l'interface (mêmes valeurs que `g_lang` du C++ : 0 = FR, 1 = EN, 2 = DE, 3 = ZH).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Lang {
    Fr = 0,
    En = 1,
    De = 2,
    Zh = 3,
}

/// Nombre de langues (même valeur que `kLangCount` du C++).
pub const LANG_COUNT: usize = 4;

/// Entrée de la table des traductions : texte anglais (clé), allemand, chinois.
#[derive(Clone, Copy, Debug)]
pub struct Entry {
    /// Texte anglais, identique au 2e argument de `Tr(fr, en)` : clé de recherche.
    pub en: &'static str,
    /// Traduction allemande.
    pub de: &'static str,
    /// Traduction chinoise (simplifiée).
    pub zh: &'static str,
}
'''

FOOTER = '''
/// Cherche le texte anglais `en` dans [`TABLE`] (recherche dichotomique, table triée par clé).
/// Retourne `None` si la clé est absente : l'appelant replie alors sur l'anglais, comme le C++.
pub fn lookup(en: &str) -> Option<&'static Entry> {
    TABLE
        .binary_search_by(|e| e.en.cmp(en))
        .ok()
        .map(|i| &TABLE[i])
}

/// Texte dans la langue donnée : port de `Tr(fr, en)` du C++.
///
/// - [`Lang::Fr`] retourne `fr`, [`Lang::En`] retourne `en` ;
/// - [`Lang::De`] / [`Lang::Zh`] cherchent `en` dans [`TABLE`] et retournent la traduction,
///   avec repli sur `en` si la clé est absente (comme `tr::Lookup`).
pub fn tr<'a>(lang: Lang, fr: &'a str, en: &'a str) -> &'a str {
    match lang {
        Lang::Fr => fr,
        Lang::En => en,
        Lang::De => match lookup(en) {
            Some(e) => e.de,
            None => en,
        },
        Lang::Zh => match lookup(en) {
            Some(e) => e.zh,
            None => en,
        },
    }
}

// Constantes de winnt.h, recopiées ici car windows-sys ne les expose que via la feature
// Win32_System_SystemServices, non déclarée dans Cargo.toml. PRIMARYLANGID(lgid) = lgid & 0x3ff.
#[cfg(windows)]
const PRIMARYLANGID_MASK: u16 = 0x3ff;
#[cfg(windows)]
const LANG_ENGLISH: u16 = 0x09;
#[cfg(windows)]
const LANG_FRENCH: u16 = 0x0c;
#[cfg(windows)]
const LANG_GERMAN: u16 = 0x07;
#[cfg(windows)]
const LANG_CHINESE: u16 = 0x04;

/// Langue de l'interface Windows au premier lancement : port de la détection de
/// `LoadLanguage` du C++ (`PRIMARYLANGID(GetUserDefaultUILanguage())`) — français,
/// allemand ou chinois si c'est la langue de Windows, anglais sinon (dont LANG_ENGLISH).
///
/// La persistance du choix (registre en C++, fichier `settings.txt` en Rust) et
/// l'application à chaud (`SetLanguage`) sont gérées par `main.rs`, pas par ce module.
#[cfg(windows)]
pub fn detect_windows_lang() -> Lang {
    // SAFETY : GetUserDefaultUILanguage n'a aucun prérequis d'appel.
    let id = unsafe { windows_sys::Win32::Globalization::GetUserDefaultUILanguage() };
    match id & PRIMARYLANGID_MASK {
        LANG_FRENCH => Lang::Fr,
        LANG_GERMAN => Lang::De,
        LANG_CHINESE => Lang::Zh,
        LANG_ENGLISH => Lang::En,
        _ => Lang::En,
    }
}

/// Hors Windows : anglais par défaut (comportement de repli du C++).
#[cfg(not(windows))]
pub fn detect_windows_lang() -> Lang {
    Lang::En
}
'''


def _first_existing(candidates) -> Path:
    """Premier chemin existant parmi les candidats (sinon le premier)."""
    for c in candidates:
        if c.is_file():
            return c
    return candidates[0]


def _default_cpp() -> Path:
    return _first_existing([
        ROOT.parent / "src" / "main_octree.cpp",                  # projet dans Octree\
        ROOT.parent.parent / "Octree" / "src" / "main_octree.cpp",  # projet sous Rust\
    ])


def _default_traductions() -> Path:
    return _first_existing([
        ROOT.parent / "inc" / "Traductions.h",
        ROOT.parent.parent / "Octree" / "inc" / "Traductions.h",
    ])


def main() -> int:
    # Console Windows : affichage UTF-8 pour les textes accentués / chinois.
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")

    ap = argparse.ArgumentParser(
        description="Régénère src/i18n.rs depuis main_octree.cpp et Traductions.h.")
    ap.add_argument("--cpp", default=str(_default_cpp()),
                    help="source C++ contenant les appels Tr(fr, en)")
    ap.add_argument("--traductions", default=str(_default_traductions()),
                    help="en-tête C++ contenant la table { anglais, allemand, chinois }")
    ap.add_argument("--out", default=str(ROOT / "src" / "i18n.rs"),
                    help="fichier Rust à régénérer")
    args = ap.parse_args()

    cpp_path = Path(args.cpp)
    tr_path = Path(args.traductions)
    out_path = Path(args.out)
    for p in (cpp_path, tr_path):
        if not p.is_file():
            print(f"ERREUR : fichier introuvable : {p}", file=sys.stderr)
            return 1

    # utf-8-sig : accepte les fichiers avec ou sans BOM (les sources C++ sont en ASCII).
    cpp_text = cpp_path.read_text(encoding="utf-8-sig")
    tr_text = tr_path.read_text(encoding="utf-8-sig")

    pairs = parse_tr_calls(cpp_text)
    entries = parse_traductions(tr_text)
    if not pairs:
        print(f"ERREUR : aucun appel Tr(L\\\"fr\\\", L\\\"en\\\") trouvé dans {cpp_path}",
              file=sys.stderr)
        return 1
    if not entries:
        print(f"ERREUR : aucune entrée de table trouvée dans {tr_path}", file=sys.stderr)
        return 1

    # Clés dupliquées dans Traductions.h : la première occurrence gagne (comme emplace en C++).
    seen = {}
    for e in entries:
        seen.setdefault(e[0], e)
    if len(seen) != len(entries):
        print(f"AVERTISSEMENT : {len(entries) - len(seen)} clé(s) dupliquée(s) dans "
              f"{tr_path}, première occurrence conservée.", file=sys.stderr)
    table = sorted(seen.values(), key=lambda e: e[0])  # tri par clé pour la dichotomie

    # Paires FR/EN dédupliquées, dans l'ordre de première apparition.
    seen_pairs = set()
    unique_pairs = []
    for p in pairs:
        if p not in seen_pairs:
            seen_pairs.add(p)
            unique_pairs.append(p)

    # Vérifications croisées (le C++ replie sur l'anglais si une traduction manque).
    keys = set(seen)
    missing = sorted({en for _, en in unique_pairs if en not in keys})
    unused = sorted(keys - {en for _, en in unique_pairs})
    for en in missing:
        print(f"AVERTISSEMENT : clé absente de Traductions.h (repli anglais) : {en!r}",
              file=sys.stderr)
    if unused:
        print(f"INFO : {len(unused)} entrée(s) de Traductions.h non utilisée(s) "
              f"par les appels Tr du C++.")

    # ------------------------------------------------------------------ génération
    lines = [HEADER, LANG_ENUM]
    lines.append(f'''
/// Table des traductions allemandes / chinoises, générée depuis `inc/Traductions.h`
/// ({len(table)} entrées), triée par clé anglaise pour la recherche dichotomique de [`lookup`].
/// Un texte anglais absent de cette table est affiché tel quel (repli anglais, comme le C++).
pub static TABLE: &[Entry] = &[''')
    for en, de, zh in table:
        lines.append(f"    Entry {{ en: {rust_str(en)}, de: {rust_str(de)}, zh: {rust_str(zh)} }},")
    lines.append("];")
    lines.append(f'''
/// Paires (français, anglais) de tous les appels `Tr(fr, en)` de `main_octree.cpp`
/// ({len(unique_pairs)} paires uniques, ordre de première apparition, doublons supprimés).
/// Table de référence pour les appelants Rust : les échappements `\\uXXXX` du C++ y sont
/// décodés. Le texte anglais sert de clé dans [`TABLE`] pour l'allemand et le chinois.
pub static TR_PAIRS: &[(&str, &str)] = &[''')
    for fr, en in unique_pairs:
        lines.append(f"    ({rust_str(fr)}, {rust_str(en)}),")
    lines.append("];")
    lines.append(FOOTER)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))

    print(f"OK : {len(table)} traductions DE/ZH et {len(unique_pairs)} paires FR/EN "
          f"({len(pairs)} appels Tr) écrites dans {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
