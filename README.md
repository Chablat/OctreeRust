# OctreeViewerRust

Port Rust d'**Octree Viewer** (D. Chablat, LS2N) — visionneuse d'octrees
multi-couches. L'original est une application Windows (Win32 + Direct3D 11) ;
cette version utilise **egui/eframe** (GUI multiplateforme) avec un rendu 3D
reproduit par projection logicielle (mêmes matrices que le shader Direct3D
original). C'est le pendant octree de **QuadtreeRust** (port du QuadtreeViewer),
avec le même état d'esprit : fidélité algorithmique au bit près quand c'est
possible, différences assumées documentées.

## Compiler et lancer

```bash
cargo build --release
./target/release/OctreeViewerRust.exe     # Windows
```

Utiliser `--release` : la génération de la démo (792 000 points) et les gros
arbres sont nettement plus lents en debug.

## Structure

| Fichier | Rôle | Origine C++ |
|---|---|---|
| `src/octree.rs` | cœur algorithmique : noeuds N/B/G **+ codes demi-cubes C/D/E/F/H/I**, insertion, fusion, `simplifie`, `simplifie_plus`, `complique`, union / intersection / soustraction, `coupe`, `section`, boîtes / segments, volume, voisins, test d'appartenance, `octree_profondeur_fichier` | `robot_octree.h/.cpp` |
| `src/view.rs` | géométrie (pavés pleins + arêtes, demi-cubes), format de fichier NBG (`.oct`, en-tête « T3 »), import de nuages de points, démo (tore + boule + cube), exports SVG et STL | `OctreeView.h` |
| `src/recherche.rs` | plus grand cube / carré / parallélépipède noir (grille de voxels 256³ max + programmation dynamique, demi-cubes rasterisés) | `recherche_octree.h/.cpp` |
| `src/domains.rs` | domaines connexes (6/26-connexité, union-find), remplissage de boîte, calculs cube / pavé optimal, simplification, position de coupe | `main_octree.cpp` (algorithmes) |
| `src/math3d.rs` | matrices 4x4 convention DirectXMath, caméra perspective / orthographique, 6 vues standard, rotation souris | `main_octree.cpp` (DirectXMath) |
| `src/render.rs` | projection 3D → écran, primitives triées (algorithme du peintre), rasterisation logicielle pour l'export d'image | `main_octree.cpp` (`DrawScene`, `ExportImage`) |
| `src/i18n.rs` | textes FR / EN / DE / ZH — **généré** par `tools/gen_i18n.py` | `main_octree.cpp` (`Tr`) + `Traductions.h` |
| `src/main.rs` | application egui : menus, couches (64 max), dialogues, exports, persistance | `main_octree.cpp` (Win32) |
| `tests/core_tests.rs` | tests de validation croisée contre le C++ original | — |
| `tests/reference/` | sorties de référence générées par le harnais C++ compilé avec MSVC (`bench/harness_cpp.cpp`) | — |
| `src/bin/bench.rs`, `bench/` | benchmarks C++ vs Rust (charges strictement identiques) | — |

## Validation

```bash
cargo test --release
```

18 tests : 8 unitaires (modules) + 10 de validation croisée. Les tests comparent
le port Rust au C++ d'origine **au bit près** (arbres de test à coordonnées
dyadiques + même LCG entier des deux côtés, donc décisions et arbres identiques) :
insertion, `simplifie`, `complique`, `simplifie_plus` (codes C/D/E/F/H/I), union /
intersection / soustraction, `coupe` / `section` (y compris sur arbres à codes),
`ajouter_boite` / `ajouter_segment`, aller-retour de fichier `.oct`, export STL
(**octets identiques**), export SVG (**texte identique**, formats `%.1f` MSVC
reproduits), volumes, résultats de `recherche` (centre + côté en bits) et
`octree_profondeur_fichier`.

Régénérer les références C++ puis relancer les tests :

```bash
cmd //c bench\build_harness_cpp.bat     # compile le harnais MSVC + régénère tests/reference/
cargo test --release
```

**Divergences du C++ original documentées** (validées par propriétés des deux
côtés, sources C++ non modifiées) :

- `test_nouveau_point` boucle infiniment sur un arbre contenant des codes
  demi-cubes (switch sans `case` dans le C++) ;
- `union_arbre` / `difference_arbre` déréférencent NULL sur arbres à codes
  (crash C++) — l'intersection, elle, est sûre et comparée au bit près ;
- `recherche_niveau_grille` sur arbre vide : C++ retourne `min(prof, 8)`, Rust −1 ;
- octet NUL dans `octree_profondeur_fichier` : accepté par le C++ (effet de bord
  de `strchr`), refusé par Rust (`Err(-2)`) ;
- opérations booléennes à dimensions différentes : le C++ calcule quand même,
  Rust retourne `None` ;
- `plus_grand_carre_xy_noir` : lecture hors bornes C++ si la bande z fait moins
  d'un voxel en haut (`k0 == nz`) — paramètres de test bornés des deux côtés ;
- la démo utilise un RNG différent (voir ci-dessous) : arbres différents,
  formes équivalentes.

## Benchmarks (vitesse / mémoire vs C++ original)

Mesures sur Windows 11 x64, MSVC 19.44 `/O2` vs `cargo build --release`,
médiane de 3 passages. Reproductible avec :

```bash
cmd //c bench\build_bench_cpp.bat && bench\bench_cpp.exe     # côté C++
cargo run --release --bin bench                               # côté Rust
```

Charge strictement identique des deux côtés (même LCG entier, coordonnées
dyadiques, profondeur 10, 1 M de points) : les arbres produits sont **identiques
au bit près** (862 214 cellules / 7 621 593 noeuds, mêmes géométries, même STL).

| Opération | C++ `/O2` | Rust release | Écart |
|---|---|---|---|
| Insertion 1 M de points (profondeur 10) | 2 201,7 ms | 945,1 ms | Rust **2,3× plus rapide** |
| Géométrie d'affichage (profondeur 8) | 68,0 ms | 28,3 ms | Rust 2,4× plus rapide |
| Sauvegarde `.oct` | 832,5 ms | 175,3 ms | Rust 4,7× plus rapide |
| Chargement `.oct` | 1 162,3 ms | 403,5 ms | Rust 2,9× plus rapide |
| Export STL (3 320 376 triangles) | 518,8 ms | 296,5 ms | Rust 1,75× plus rapide |
| Recherche cube optimal (grille 256³) | 76,1 ms | 56,4 ms | Rust 1,35× plus rapide |
| Génération démo (792 000 points)* | 321,6 ms | 204,3 ms | Rust 1,6× plus rapide |
| Mémoire pic (working set / commit) | 925,3 / 985,5 Mo | 513,6 / 535,7 Mo | Rust **−44 / −46 %** |

\* La démo utilise un RNG différent de chaque côté (documenté plus bas) : les
arbres diffèrent, le coût du RNG est inclus dans la mesure.

Explications probables de l'avance Rust : une seule allocation par noeud GRIS
(enfants stockés inline dans un `Box<[Noeud; 8]>`) contre ~5 allocations tas
dans le C++ (noeud + holder `noeud_fils` + 8 enfants), pas de vtable (les appels
`change_fils`/`couleur_fils` sont virtuels en C++), meilleure localité cache.

## Différences assumées avec l'original

- GUI egui au lieu de Win32 ; dialogues fichier via `rfd`, fenêtres de dialogue
  egui **non modales**, sélecteur de couleur egui.
- Rendu par projection logicielle + tri du plus loin au plus proche (peintre)
  avec mélange alpha au lieu du z-buffer Direct3D et de sa pre-passe de
  transparence : un octree transparent peut paraître plus opaque ; les
  primitives derrière le plan proche sont ignorées au lieu d'être clippées.
- Export d'image par rasterisation logicielle (même chaîne de projection, fond
  et éclairage de l'original) au lieu d'un rendu hors écran D3D + WIC ; sans
  extension reconnue, le format PNG est choisi (l'original suit l'index du
  filtre, que `rfd` ne remonte pas).
- Paramètres (langue, 15 fichiers récents, profondeur d'import, niveau de
  transparence) dans `%APPDATA%\OctreeViewerRust\config\settings.txt` au lieu
  du registre ; langue par défaut = langue de l'interface Windows (comme
  l'original).
- La démo utilise `StdRng` (seed 42) au lieu de `mt19937` + distributions MSVC :
  la suite de points diffère, les formes sont équivalentes (tore, boule, cube).
- Le nom de la carte graphique n'est pas affiché dans le titre (non exposé par
  eframe) ; les icônes des MessageBox ne sont pas distinguées.
- `couleur` des noeuds est un `i32` (les codes demi-cubes C/D/E/F/H/I = 15, 240,
  51, 204, 170, 85 vivent dans le même champ, comme dans le C++) ; l'insertion
  est réécrite récursivement sans le tableau `lien[]` du C++ — la profondeur
  `MAX_PROF` (15) est donc sûre en Rust, mais le viewer conserve le clamp
  `[1, MAX_PROF-1]` de l'original par fidélité.
- `frontiere`, `ecrit_fichier_min_max`, les routines d'E/S fichier de
  `arbre_octree` (`ecrit_fichier`, `lecture_fichier`, ...) et les `affiche`
  à `printf` ne sont pas portés : inutilisés par la visionneuse (les E/S
  utilisent le format NBG de `view.rs`), comme dans QuadtreeRust.
- Textes i18n : la clé `'Half-spaces (X, Y, Z)'` est absente de `Traductions.h`
  (repli anglais, comme en C++) ; l'entrée `'Sections (X, Y, Z)'` y est
  inutilisée et son allemand (« Halbräume (X, Y, Z) ») ressemble à une coquille
  de la source C++ — à signaler à l'auteur, non modifiée ici.

## Régénérer les textes i18n

Après modification des appels `Tr(...)` dans `main_octree.cpp` ou de
`Traductions.h` :

```bash
py tools/gen_i18n.py
# options : --cpp <main_octree.cpp> --traductions <Traductions.h> --out <i18n.rs>
```

Les chemins par défaut sont déduits de l'emplacement du script : le script
essaie `<projet>/../src` puis `<projet>/../../Octree/src` (disposition du
projet dans `Octree\` ou déplacé sous `Programmation\Rust\`) ; les options
permettent de les surcharger.

## Contrôles

- Souris : bouton gauche = rotation | bouton droit ou milieu = déplacement | molette = zoom
- Clavier : `Ctrl+N` démo, `Ctrl+O` ouvrir, `Ctrl+1..6` vues standard
  (face, derrière, droite, gauche, dessus, dessous)

## Build Windows + macOS (GitHub Actions)

Le meme code compile pour Windows x64 et `aarch64-apple-darwin` (verifie par
`cargo check --target aarch64-apple-darwin`). Le workflow
[`.github/workflows/build.yml`](.github/workflows/build.yml) comporte deux jobs :

- **`build-windows`** (runner `windows-latest`, MSVC x64) : compile l'exe release,
  execute les tests, publie l'artefact `OctreeViewerRust-windows-x64` (exe + zip) ;
- **`build-macos-arm64`** (runner `macos-latest`, Apple M1 arm64) : compile le
  binaire release, assemble un bundle `.app` (`packaging/macos/Info.plist`),
  publie l'artefact `OctreeViewerRust-macos-arm64` (binaire + .app zippé).

Pour comparer la compilation GitHub a la compilation locale Windows :
`cargo build --release` dans le dossier du projet produit
`target\release\OctreeViewerRust.exe` ; telechargez l'artefact
`OctreeViewerRust-windows-x64` depuis l'onglet Actions et comparez tailles /
empreintes (`certutil -hashfile <exe> SHA256`). Les empreintes peuvent differer
(car chemins de build embarques) ; pour des binaires reproductibles au bit pres,
ajouter `--remap-path-prefix` cote local et CI.

Telechargement : onglet **Actions** → ouvrir le run → section **Artifacts** →
cliquer sur l'artefact voulu (connexion GitHub requise). Sur le Mac, l'app n'etant
pas signee/notariee, Gatekeeper peut demander une confirmation au premier lancement :
clic droit → **Ouvrir**, ou `xattr -cr OctreeViewerRust.app`.
