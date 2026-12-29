//! Port Rust des algorithmes « métiers » de `src/main_octree.cpp` (OctreeViewer, D. Chablat,
//! LS2N) : boîtes entières et domaines connexes, remplissage de boîte, calcul du cube /
//! parallélépipède optimal, simplification par domaines connexes, position de coupe.
//!
//! # Contenu porté (partie algorithmique pure uniquement)
//!
//! - [`IBox`], [`child_origin`], [`cube_box`], [`code_box`], [`overlap`] — `IBox`,
//!   `ChildOrigin`, `CubeBox`, `CodeBox`, `Overlap` (l. ~1675-1696) : boîtes en coordonnées
//!   entières, unité = cellule du niveau le plus fin (profondeur P), origine = coin minimal
//!   du cube racine ;
//! - [`DomCtx`], [`dom_collect`], [`dom_query`] — `DomCtx`, `DomCollect`, `DomQuery`
//!   (l. ~1699-1736) : collecte des feuilles NOIRES / demi-cubes et recherche de celles dont
//!   la boîte coupe une boîte donnée ;
//! - [`uf_find`] — `UfFind` (l. ~1738) : union-find avec compression de chemin ;
//! - [`connected_domains`] — `ConnectedDomains` (l. ~1741) : étiquetage des feuilles en
//!   domaines connexes (6 ou 26-connexité) par union-find ;
//! - [`insert_box`], [`tree_from_boxes`] — `InsertBox`, `TreeFromBoxes` (l. ~1782-1810) :
//!   construction d'un nouvel arbre à partir des boîtes de feuilles ;
//! - [`fill_box`], [`fill_box_noeud`] — `FillBox` (l. ~1463) : marque NOIRES les cellules
//!   dont le centre est dans la boîte [mn, mx] ;
//! - [`add_result_layer`] — partie calcul de `AddResultLayer` (l. ~1120) ;
//! - [`CalcParams`], [`CalcResult`], [`CalcError`], [`run_calc_calc`] — partie calcul de
//!   `RunCalc` (l. ~1384) ; [`GridInfo`], [`calc_grid_info`] — données de `CalcDlgInfo` ;
//! - [`SimplifyParams`], [`SimplifyResult`], [`SimplifyError`], [`run_simplify_calc`] —
//!   partie calcul de `RunSimplify` (l. ~1987) ;
//! - [`cut_position`] — `CutPosition` (l. ~2101).
//!
//! # Volontairement omis (repris par la GUI egui dans `main.rs`)
//!
//! - les boîtes de dialogue Win32 (`CalcDialog`, `SimpDialog`, dialogue de coupes) et la
//!   validation de saisie (`CalcDlgAccept`, `SimpDlgAccept`) ;
//! - la gestion des couches (`Layer`, `AddLayer`, `g_layers`, `kMaxLayers` = 64, couleurs,
//!   visibilité, transparence, `keepSource`) : [`run_simplify_calc`] reçoit `max_sorties`
//!   (places libres dans la liste) en paramètre et les fonctions renvoient des **données**,
//!   jamais du texte mis en forme — les textes `Tr(fr, en)` du C++ sont cités dans la
//!   documentation des types pour être repris tels quels via `crate::i18n::tr` ;
//! - les préférences persistantes (`g_calcDz`, `g_calcAutoZ`, `g_simpMaxCells`...) ; la
//!   valeur de ΔZ proposée par défaut par le C++ est `dimension[0].z * 0.25`
//!   (voir [`CalcParams::dz`]).
//!
//! # Différences assumées par rapport au C++
//!
//! - la table `id` de [`DomCtx`] est indexée par la **position entière** d'une feuille
//!   (origine, côté, indice de fils) et non par le pointeur `const noeud*` du C++ :
//!   comportement identique (la position identifie un noeud de façon unique) sans contrainte
//!   de durée de vie ;
//! - [`IBox`] renomme les champs `a` / `b` du C++ en `mn` / `mx` (toujours `[mn, mx[`) ;
//! - [`fill_box`] part de la racine de l'arbre passé en paramètre (seul usage du C++) ; les
//!   workers récursifs [`fill_box_noeud`] et [`insert_box`] reçoivent `dimension` (et
//!   `profondeur`) séparément, comme les helpers de `octree.rs` (`coupe_noeud`,
//!   `section_noeud`...) : le C++ passait `arbre_octree&` + `noeud*`, double emprunt
//!   impossible en Rust sur un même arbre ;
//! - [`connected_domains`] prend `ctx: &mut DomCtx` en paramètre de sortie (comme le
//!   `DomCtx&` du C++) : le créer neuf avec [`DomCtx::default`] pour chaque arbre ;
//! - [`run_calc_calc`] / [`run_simplify_calc`] renvoient des `Result` typés au lieu
//!   d'afficher des `MessageBox` ; [`run_simplify_calc`] renvoie plusieurs arbres (un par
//!   domaine) et non un seul ;
//! - indices en `usize` / `i32` ; [`IBox`] est `Copy`.
//!
//! # API pour la GUI (egui)
//!
//! - **Calcul > Cube optimal / Parallélépipède optimal** (`RunCalc`) : valider la saisie
//!   comme `CalcDlgAccept` (ΔZ strictement positif, ΔZ ≤ hauteur de l'octree, bande
//!   [Zc - ΔZ/2 ; Zc + ΔZ/2] dans l'octree si position imposée), appeler [`run_calc_calc`],
//!   afficher le texte documenté sur la variante d'[`CalcError`] en cas d'échec, sinon
//!   ajouter `result.arbre` en nouvelle couche (jaune : `kResultColor` = (1.0, 0.85, 0.10)
//!   en C++), rendre la couche source transparente et afficher les informations documentées
//!   sur [`CalcResult`]. [`calc_grid_info`] fournit la ligne d'info du dialogue
//!   (`CalcDlgInfo`).
//! - **Calcul > Simplification** (`RunSimplify`) : appeler [`run_simplify_calc`] avec
//!   `max_sorties` = 64 - nombre de couches + (conserver la source ? 0 : 1) ; textes
//!   d'erreur documentés sur [`SimplifyError`] ; si `arbres` est vide, message « rien n'a
//!   été modifié » (voir [`SimplifyResult`]) ; sinon ajouter les arbres (noms C++ documentés
//!   sur [`SimplifyResult`]) et masquer ou supprimer la source selon `keepSource`.
//! - **Coupes** : position du curseur `pct` (0..100) sur l'axe `axe` → [`cut_position`],
//!   puis `ArbreOctree::coupe(axe, pos)` ; réunir les axes par `ArbreOctree::addition`.

use std::collections::HashMap;

use crate::octree::{fils_noeud, is_code, ArbreOctree, Noeud, Point, GRIS, MAX, MAX_PROF, NOIR};
use crate::recherche::{
    meilleur_carre_xy_noir, plus_grand_carre_xy_noir, plus_grand_cube_noir,
    recherche_niveau_grille,
};
use crate::view::{new_tree, stats};

// ---------------------------------------------------------------- Boîtes entières

/// Boîte en coordonnées entières (`IBox` en C++) : `[mn, mx[` sur chaque axe.
///
/// Unité = cellule du niveau le plus fin (profondeur P de l'arbre) ; origine = coin minimal
/// du cube racine. `mn` / `mx` correspondent aux `a` / `b` du C++.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IBox {
    /// Coin minimal (inclus).
    pub mn: [i32; 3],
    /// Coin maximal (exclu).
    pub mx: [i32; 3],
}

/// `ChildOrigin` : origine (coin minimal) du fils `i` d'un cube d'origine `o` et de côté `s`.
///
/// Même convention que `fils_noeud` / `view::child_centre` : bit 0 -> moitié +x, bit 1 ->
/// moitié -y, bit 2 -> moitié -z.
pub fn child_origin(i: usize, o: [i32; 3], s: i32) -> [i32; 3] {
    let h = s / 2;
    [
        o[0] + if i & 1 != 0 { h } else { 0 },
        o[1] + if i & 2 != 0 { 0 } else { h },
        o[2] + if i & 4 != 0 { 0 } else { h },
    ]
}

/// `CubeBox` : boîte du cube d'origine `o` et de côté `s`.
pub fn cube_box(o: [i32; 3], s: i32) -> IBox {
    IBox {
        mn: o,
        mx: [o[0] + s, o[1] + s, o[2] + s],
    }
}

/// `CodeBox` : boîte couvrant les fils du masque `mask` (demi-cube C..I), dans le cube
/// `(o, s)` du **père** — le C++ l'appelle avec les coordonnées du père, pas celles du fils
/// porteur. Un masque nul donne une boîte inversée (qui ne chevauche rien), comme en C++.
pub fn code_box(mask: i32, o: [i32; 3], s: i32) -> IBox {
    let mut r = IBox {
        mn: [i32::MAX; 3],
        mx: [i32::MIN; 3],
    };
    for j in 0..MAX {
        if (mask >> j) & 1 == 0 {
            continue;
        }
        let c = child_origin(j, o, s);
        for k in 0..3 {
            r.mn[k] = r.mn[k].min(c[k]);
            r.mx[k] = r.mx[k].max(c[k] + s / 2);
        }
    }
    r
}

/// `Overlap` : vrai si les deux boîtes se chevauchent (strictement) sur les 3 axes.
/// Des boîtes qui se touchent par une face ne se chevauchent **pas**.
pub fn overlap(u: &IBox, v: &IBox) -> bool {
    (0..3).all(|k| u.mx[k] > v.mn[k] && v.mx[k] > u.mn[k])
}

// ---------------------------------------------------------------- Domaines connexes

/// Clé d'identification d'une feuille dans la table `id` de [`DomCtx`] — remplace le pointeur
/// `const noeud*` du C++ :
/// - feuille NOIRE : le noeud lui-même -> `(origine, côté, -1)` ;
/// - demi-cube (code C..I) : le fils porteur dans son père -> `(origine du père, côté du
///   père, indice du fils)`.
///
/// La position entière identifie un noeud de l'arbre de façon unique.
type CleFeuille = ([i32; 3], i32, i32);

/// Contexte de collecte des domaines (`DomCtx` en C++) : boîtes des feuilles NOIRES et
/// demi-cubes, et table feuille -> indice dans [`DomCtx::boxes`].
///
/// Créer un contexte **neuf** ([`DomCtx::default`]) pour chaque arbre : comme en C++, la
/// collecte ajoute à `boxes` sans vider le contexte. Le C++ y stockait aussi la grille, le
/// niveau et les dimensions dans des variables locales de `ConnectedDomains` ; ici elles sont
/// recalculées à partir de l'arbre (voir [`connected_domains`]).
#[derive(Debug, Default)]
pub struct DomCtx {
    /// Boîtes des feuilles NOIRES et des demi-cubes, dans l'ordre de collecte (parcours en
    /// profondeur depuis la racine).
    pub boxes: Vec<IBox>,
    /// Feuille -> indice dans `boxes` (clé = position entière, voir [`CleFeuille`]).
    id: HashMap<CleFeuille, usize>,
}

/// `DomCollect` : collecte récursivement les feuilles NOIRES et les demi-cubes du sous-arbre
/// de `n` (cube d'origine entière `o` et de côté `s`) dans `ctx`.
///
/// Appel initial : `dom_collect(&mut ctx, &t.arbre, [0, 0, 0], 1 << t.profondeur)`. Les
/// demi-cubes sont enregistrés avec la boîte [`code_box`] calculée dans le cube du **père**
/// (comme le C++). Un noeud GRIS de côté < 2 n'est pas descendu (défensif, comme le C++).
pub fn dom_collect(ctx: &mut DomCtx, n: &Noeud, o: [i32; 3], s: i32) {
    if n.couleur == NOIR {
        ctx.id.insert((o, s, -1), ctx.boxes.len());
        ctx.boxes.push(cube_box(o, s));
        return;
    }
    if n.couleur != GRIS || s < 2 {
        return;
    }
    for i in 0..MAX {
        let Some(ch) = n.child(i) else { continue };
        if is_code(ch.couleur) {
            ctx.id.insert((o, s, i as i32), ctx.boxes.len());
            ctx.boxes.push(code_box(ch.couleur, o, s));
            continue;
        }
        let co = child_origin(i, o, s);
        dom_collect(ctx, ch, co, s / 2);
    }
}

/// `DomQuery` : ajoute dans `out` les indices (dans [`DomCtx::boxes`]) des feuilles collectées
/// dont la boîte coupe la boîte `q`.
///
/// `n` / `o` / `s` décrivent le sous-arbre parcouru (appel initial : racine, origine
/// `[0, 0, 0]`, côté `1 << profondeur`). Seules les feuilles présentes dans la table `id`
/// (collectées par [`dom_collect`] sur le même arbre) sont retournées.
pub fn dom_query(ctx: &DomCtx, n: &Noeud, o: [i32; 3], s: i32, q: &IBox, out: &mut Vec<usize>) {
    if !overlap(&cube_box(o, s), q) {
        return;
    }
    if n.couleur == NOIR {
        if let Some(&idx) = ctx.id.get(&(o, s, -1)) {
            out.push(idx);
        }
        return;
    }
    if n.couleur != GRIS || s < 2 {
        return;
    }
    for i in 0..MAX {
        let Some(ch) = n.child(i) else { continue };
        if is_code(ch.couleur) {
            if overlap(&code_box(ch.couleur, o, s), q) {
                if let Some(&idx) = ctx.id.get(&(o, s, i as i32)) {
                    out.push(idx);
                }
            }
            continue;
        }
        let co = child_origin(i, o, s);
        dom_query(ctx, ch, co, s / 2, q, out);
    }
}

/// `UfFind` : racine de `x` dans l'union-find `p`, avec compression de chemin
/// (`p[x] = p[p[x]]` à chaque étape, comme le C++).
pub fn uf_find(p: &mut [usize], x: usize) -> usize {
    let mut x = x;
    while p[x] != x {
        p[x] = p[p[x]];
        x = p[x];
    }
    x
}

/// `ConnectedDomains` : étiquette les feuilles NOIRES / demi-cubes de `t` en domaines
/// connexes par union-find.
///
/// - `conn26 = false` : connexité **6** — deux feuilles sont liées si elles se touchent par
///   une **face** (contact sur exactement 1 axe, recouvrement sur les 2 autres) ;
/// - `conn26 = true` : connexité **26** — le contact par une arête ou un coin suffit (toute
///   feuille dont la boîte coupe la boîte voisine élargie d'une cellule).
///
/// `ctx` est un paramètre de **sortie** (comme le `DomCtx&` du C++) : il doit être neuf
/// ([`DomCtx::default`]). Après l'appel, `ctx.boxes[k]` est la boîte de la feuille `k` et le
/// résultat liste, pour chaque domaine, les indices de ses feuilles. L'ordre des domaines est
/// celui de première apparition en parcourant les feuilles dans l'ordre de collecte ; l'ordre
/// des feuilles dans un domaine est croissant.
pub fn connected_domains(t: &ArbreOctree, ctx: &mut DomCtx, conn26: bool) -> Vec<Vec<usize>> {
    // Côté du cube racine en cellules : 2^profondeur (profondeur <= MAX_PROF = 15).
    let n_cote: i32 = 1i32 << t.profondeur;
    let o0 = [0i32; 3];
    dom_collect(ctx, &t.arbre, o0, n_cote);
    let n = ctx.boxes.len();
    let mut parent: Vec<usize> = (0..n).collect();
    let mut cand: Vec<usize> = Vec::new();
    for k in 0..n {
        let b = ctx.boxes[k];
        // Boîte élargie d'une cellule : feuilles en contact (face, arête ou coin).
        let mut q = b;
        for a in 0..3 {
            q.mn[a] -= 1;
            q.mx[a] += 1;
        }
        cand.clear();
        dom_query(ctx, &t.arbre, o0, n_cote, &q, &mut cand);
        for &j in &cand {
            if j <= k {
                continue;
            }
            let v = ctx.boxes[j];
            if !conn26 {
                // Connexité 6 : contact sur 1 axe, recouvrement sur les 2 autres.
                let mut touch = 0;
                let mut over = 0;
                for a in 0..3 {
                    let ov = b.mx[a].min(v.mx[a]) - b.mn[a].max(v.mn[a]);
                    if ov == 0 {
                        touch += 1;
                    } else if ov > 0 {
                        over += 1;
                    }
                }
                if !(touch == 1 && over == 2) {
                    continue;
                }
            }
            let ra = uf_find(&mut parent, k);
            let rb = uf_find(&mut parent, j);
            if ra != rb {
                parent[rb] = ra;
            }
        }
    }
    // Regroupement par racine, dans l'ordre de première apparition.
    let mut root_idx: HashMap<usize, usize> = HashMap::new();
    let mut doms: Vec<Vec<usize>> = Vec::new();
    for k in 0..n {
        let r = uf_find(&mut parent, k);
        match root_idx.get(&r) {
            Some(&i) => doms[i].push(k),
            None => {
                root_idx.insert(r, doms.len());
                doms.push(vec![k]);
            }
        }
    }
    doms
}

// ---------------------------------------------------------------- Construction d'arbres

/// `InsertBox` : marque NOIRE la boîte `b` (alignée sur la grille entière) dans le sous-arbre
/// de `n` (cube d'origine `o` et de côté `s`), en subdivisant si besoin.
///
/// `dim` est le tableau des dimensions de l'arbre (passé séparément, comme les helpers de
/// `octree.rs` — le C++ passait `arbre_octree&` pour `fils_noeud`). Appel initial :
/// `insert_box(&t.dimension, &mut t.arbre, [0, 0, 0], 1 << t.profondeur, b)` — en pratique
/// passer par [`tree_from_boxes`].
pub fn insert_box(dim: &[Point; MAX_PROF + 1], n: &mut Noeud, o: [i32; 3], s: i32, b: &IBox) {
    if !overlap(&cube_box(o, s), b) || n.couleur == NOIR {
        return;
    }
    let mut inside = true;
    for k in 0..3 {
        if o[k] < b.mn[k] || o[k] + s > b.mx[k] {
            inside = false;
        }
    }
    if inside || s < 2 {
        if n.couleur == GRIS {
            n.done_fils();
        }
        n.couleur = NOIR;
        return;
    }
    if n.couleur != GRIS {
        n.couleur = GRIS;
        fils_noeud(dim, n);
    }
    for i in 0..MAX {
        let co = child_origin(i, o, s);
        // Un noeud GRIS possède toujours 8 fils (créés ci-dessus ou déjà présents).
        if let Some(f) = n.child_mut(i) {
            insert_box(dim, f, co, s / 2, b);
        }
    }
}

/// `TreeFromBoxes` : nouvel arbre (même centre, mêmes dimensions et profondeur que `src`)
/// contenant les boîtes des feuilles `leaves` (indices dans [`DomCtx::boxes`]), puis
/// simplifié (`simplifie`).
///
/// Utilisé par [`run_simplify_calc`] pour construire un octree par domaine connexe.
pub fn tree_from_boxes(src: &ArbreOctree, ctx: &DomCtx, leaves: &[usize]) -> ArbreOctree {
    let mut t = new_tree(
        src.centre.x,
        src.centre.y,
        src.centre.z,
        src.dimension[0].x,
        src.dimension[0].y,
        src.dimension[0].z,
        src.profondeur as i32,
    );
    let o0 = [0i32; 3];
    let n_cote: i32 = 1i32 << src.profondeur;
    // Copie du tableau (Point est Copy) : évite le conflit d'emprunt avec &mut t.arbre.
    let dim = t.dimension;
    for &k in leaves {
        insert_box(&dim, &mut t.arbre, o0, n_cote, &ctx.boxes[k]);
    }
    t.simplifie();
    t
}

// ---------------------------------------------------------------- Remplissage de boîte

/// `FillBox` (l. ~1463) : marque NOIRES les cellules de `t` dont le **centre** est dans la
/// boîte [mn, mx], en ne subdivisant que les cubes coupés par le bord de la boîte (beaucoup
/// plus rapide que `ajouter_boite`). Appliqué à la racine — seul usage du C++
/// (`AddResultLayer`). Voir [`fill_box_noeud`] pour le worker récursif.
pub fn fill_box(t: &mut ArbreOctree, mn: [f32; 3], mx: [f32; 3]) {
    let dim = t.dimension;
    let profondeur = t.profondeur;
    fill_box_noeud(&dim, profondeur, &mut t.arbre, mn, mx);
}

/// Worker récursif de [`fill_box`] (`FillBox` en C++) : descend le sous-arbre de `n`.
///
/// - cube entièrement hors de [mn, mx] (à `tol` près) : inchangé ;
/// - cube entièrement dedans, ou cellule au niveau `profondeur` dont le centre est dedans :
///   NOIR ;
/// - sinon : subdivision (GRIS) et descente dans les 8 fils.
///
/// `tol` = 1e-4 * plus petite dimension de la cellule de niveau `profondeur` (comme le C++).
/// `dim` / `profondeur` sont passés séparément (règles d'emprunt Rust, voir le //! de tête).
pub fn fill_box_noeud(
    dim: &[Point; MAX_PROF + 1],
    profondeur: usize,
    n: &mut Noeud,
    mn: [f32; 3],
    mx: [f32; 3],
) {
    let d = dim[n.niveau as usize];
    let c = [n.centre.x, n.centre.y, n.centre.z];
    let h = [d.x * 0.5, d.y * 0.5, d.z * 0.5];
    let dp = dim[profondeur];
    let tol = 1e-4f32 * dp.x.min(dp.y).min(dp.z);
    let mut inside = true;
    let mut outside = false;
    let mut centre_in = true;
    for k in 0..3 {
        if c[k] - h[k] < mn[k] - tol || c[k] + h[k] > mx[k] + tol {
            inside = false;
        }
        if c[k] + h[k] <= mn[k] + tol || c[k] - h[k] >= mx[k] - tol {
            outside = true;
        }
        if c[k] < mn[k] || c[k] > mx[k] {
            centre_in = false;
        }
    }
    if outside {
        return; // reste BLANC
    }
    if inside || n.niveau as usize >= profondeur {
        if inside || centre_in {
            n.couleur = NOIR;
        }
        return;
    }
    n.couleur = GRIS;
    fils_noeud(dim, n);
    for i in 0..MAX {
        if let Some(f) = n.child_mut(i) {
            fill_box_noeud(dim, profondeur, f, mn, mx);
        }
    }
}

// ---------------------------------------------------------------- Calcul cube / pavé optimal

/// Paramètres du calcul « cube / parallélépipède optimal » (partie calcul de `CalcParams`
/// en C++ ; le champ `layer` — choix de l'octree dans la liste — reste à la GUI, qui passe
/// l'arbre directement à [`run_calc_calc`]).
#[derive(Clone, Copy, Debug)]
pub struct CalcParams {
    /// true = parallélépipède à base carrée (x, y) d'épaisseur ΔZ, false = cube.
    pub pave: bool,
    /// Épaisseur ΔZ (seulement si `pave`) ; doit être strictement positive. Valeur proposée
    /// par défaut par le C++ : `dimension[0].z * 0.25`.
    pub dz: f32,
    /// true = meilleure position de la bande Z (`meilleur_carre_xy_noir`), false = centre
    /// imposé (`zc`, via `plus_grand_carre_xy_noir`).
    pub auto_z: bool,
    /// Centre de la bande Z si `auto_z` est false.
    pub zc: f32,
}

impl Default for CalcParams {
    /// Mêmes valeurs par défaut que le `CalcParams` C++ (pave = false, dz = 0, autoZ = true,
    /// zc = 0) ; la GUI remplace `dz` par `dimension[0].z * 0.25` si besoin.
    fn default() -> Self {
        Self {
            pave: false,
            dz: 0.0,
            auto_z: true,
            zc: 0.0,
        }
    }
}

/// Erreur de [`run_calc_calc`] — les textes C++ à afficher via `tr()` sont cités sur chaque
/// variante.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalcError {
    /// La recherche n'a rien trouvé (arbre vide ou entièrement BLANC, ΔZ invalide ou bande
    /// hors de l'arbre). C++ : `pave` ? Tr("Aucun parallélépipède de cette épaisseur n'est
    /// inclus dans l'octree.", "No box of this thickness fits inside the octree.") :
    /// Tr("Aucun cube trouvé (octree vide ?).", "No cube found (empty octree?).").
    RienTrouve,
    /// Le pavé trouvé est plus fin qu'une cellule de l'arbre résultat ([`fill_box`] n'a rien
    /// marqué). C++ : Tr("Le résultat est plus fin qu'une cellule de l'octree.",
    /// "The result is smaller than one octree cell.").
    PlusFinQuUneCellule,
}

/// Résultat de [`run_calc_calc`] — les données du message d'information du C++ (`RunCalc`).
#[derive(Clone, Debug)]
pub struct CalcResult {
    /// Arbre résultat (même racine que la source, profondeur = niveau de la grille de calcul),
    /// déjà simplifié — à ajouter en nouvelle couche (jaune `kResultColor` en C++) ; la GUI
    /// rend la couche source transparente.
    pub arbre: ArbreOctree,
    /// Centre du pavé trouvé (sortie directe de la recherche).
    pub centre: Point,
    /// Côté retourné par la recherche (sert à calculer `n_cellules`).
    pub cote: f32,
    /// Nombre de cellules de la grille de calcul sur x et y (et en z pour un cube) :
    /// `max(1, round(cote / cellule.x))`.
    pub n_cellules: i32,
    /// Étendues du pavé : `n_cellules * cellule` en x et y, `dz` (pavé) ou
    /// `n_cellules * cellule.z` (cube) en z. Le message C++ affiche `extents[0]` comme
    /// « côté » et `volume` = produit des trois.
    pub extents: [f32; 3],
    /// Boîte [mn, mx] remplie dans l'arbre résultat (pour un pavé : `mn[2]` / `mx[2]` sont
    /// les « z de … à … » du message C++).
    pub mn: [f32; 3],
    /// Coin maximal de la boîte remplie (voir [`CalcResult::mn`]).
    pub mx: [f32; 3],
    /// Niveau de la grille de calcul (`recherche_niveau_grille`).
    pub grid_level: i32,
    /// true si l'arbre source est plus profond que la grille : résultat garanti inclus mais
    /// peut-être un peu sous-optimal (note du message C++).
    pub sous_optimal: bool,
    /// Volume du pavé (`extents[0] * extents[1] * extents[2]`).
    pub volume: f32,
}

/// Données de la ligne d'info du dialogue de calcul (`CalcDlgInfo` en C++).
#[derive(Clone, Copy, Debug)]
pub struct GridInfo {
    /// Niveau de la grille de calcul (`recherche_niveau_grille`).
    pub niveau: i32,
    /// Nombre de voxels par axe (`1 << niveau`).
    pub voxels_par_axe: i32,
    /// Taille d'une cellule de la grille (`dimension[niveau]`).
    pub cellule: Point,
    /// Bornes z de l'octree (`centre.z ∓ dimension[0].z / 2`).
    pub z0: f32,
    /// Borne z haute de l'octree (voir [`GridInfo::z0`]).
    pub z1: f32,
    /// true si l'arbre est plus profond que la grille (note « résultat garanti inclus mais
    /// peut-être sous-optimal » du C++).
    pub plus_profond: bool,
}

/// `CalcDlgInfo` (partie données) : informations sur la grille de calcul de `t`.
/// Renvoie None si l'arbre est vide (niveau < 0), comme le C++ qui vide le texte.
pub fn calc_grid_info(t: &ArbreOctree) -> Option<GridInfo> {
    let lvl = recherche_niveau_grille(t);
    if lvl < 0 {
        return None;
    }
    let cellule = t.dimension[lvl as usize];
    let z0 = t.centre.z - t.dimension[0].z * 0.5;
    let z1 = t.centre.z + t.dimension[0].z * 0.5;
    Some(GridInfo {
        niveau: lvl,
        voxels_par_axe: 1i32 << lvl,
        cellule,
        z0,
        z1,
        plus_profond: lvl < t.profondeur as i32,
    })
}

/// Partie calcul de `AddResultLayer` (l. ~1120) : construit l'arbre résultat (même centre et
/// dimensions que `src`, profondeur = `max(1, grid_level)`) en remplissant la boîte
/// [mn, mx] ([`fill_box`]) puis en simplifiant.
///
/// Renvoie None si le résultat est vide — cas « Le résultat est plus fin qu'une cellule de
/// l'octree. » du C++ (qui n'ajoute alors pas de couche). Sinon la GUI ajoute l'arbre en
/// nouvelle couche avec la couleur `kResultColor` = (1.0, 0.85, 0.10).
pub fn add_result_layer(
    src: &ArbreOctree,
    mn: [f32; 3],
    mx: [f32; 3],
    grid_level: i32,
) -> Option<ArbreOctree> {
    let mut t = new_tree(
        src.centre.x,
        src.centre.y,
        src.centre.z,
        src.dimension[0].x,
        src.dimension[0].y,
        src.dimension[0].z,
        grid_level.max(1),
    );
    fill_box(&mut t, mn, mx);
    t.simplifie();
    let (cells, _nodes) = stats(&t.arbre);
    if cells == 0 {
        return None;
    }
    Some(t)
}

/// Partie calcul de `RunCalc` (l. ~1384) : recherche du plus grand cube (ou parallélépipède
/// à base carrée d'épaisseur `params.dz`) entièrement NOIR de `t`, puis construction de
/// l'arbre résultat via [`add_result_layer`].
///
/// - `!params.pave` → [`plus_grand_cube_noir`] ;
/// - `params.pave && params.auto_z` → [`meilleur_carre_xy_noir`] (meilleure position en Z) ;
/// - `params.pave && !params.auto_z` → [`plus_grand_carre_xy_noir`] (bande centrée sur
///   `params.zc`).
///
/// La validation de la saisie (ΔZ > 0, ΔZ ≤ hauteur, bande dans l'octree) est celle de
/// `CalcDlgAccept`, côté GUI ; les fonctions de recherche renvoient None sur une entrée
/// invalide, d'où [`CalcError::RienTrouve`]. En cas de succès, la GUI ajoute
/// `result.arbre` en nouvelle couche (jaune) et rend la source transparente, puis affiche
/// les informations de [`CalcResult`] (textes C++ : centre, côté `extents[0]`,
/// `n_cellules` cellules, volume, niveau de grille, note si `sous_optimal` ; pour un pavé :
/// ΔZ, base `extents[0] x extents[1]`, z de `mn[2]` à `mx[2]`, position « meilleure » ou
/// « imposée »).
pub fn run_calc_calc(t: &ArbreOctree, params: &CalcParams) -> Result<CalcResult, CalcError> {
    let trouve = if !params.pave {
        plus_grand_cube_noir(t)
    } else if params.auto_z {
        meilleur_carre_xy_noir(t, params.dz)
    } else {
        plus_grand_carre_xy_noir(t, params.zc, params.dz)
    };
    let (centre, cote) = trouve.ok_or(CalcError::RienTrouve)?;

    // Pavé trouvé : n cellules de la grille de calcul en x et y (et en z pour le cube).
    let lvl = recherche_niveau_grille(t);
    if lvl < 0 {
        // Impossible si la recherche a réussi (la grille a dû être construite) : sécurité.
        return Err(CalcError::RienTrouve);
    }
    let cell = t.dimension[lvl as usize];
    // lroundf C++ = arrondi au plus proche, moitiés éloignées de zéro, comme f32::round.
    let n = ((cote / cell.x).round() as i32).max(1);
    let nf = n as f32;
    let e = [
        nf * cell.x,
        nf * cell.y,
        if params.pave { params.dz } else { nf * cell.z },
    ];
    let ctr = [centre.x, centre.y, centre.z];
    let mut mn = [0.0f32; 3];
    let mut mx = [0.0f32; 3];
    for k in 0..3 {
        mn[k] = ctr[k] - e[k] * 0.5;
        mx[k] = ctr[k] + e[k] * 0.5;
    }

    let arbre = add_result_layer(t, mn, mx, lvl).ok_or(CalcError::PlusFinQuUneCellule)?;
    Ok(CalcResult {
        arbre,
        centre,
        cote,
        n_cellules: n,
        extents: e,
        mn,
        mx,
        grid_level: lvl,
        sous_optimal: lvl < t.profondeur as i32,
        volume: e[0] * e[1] * e[2],
    })
}

// ---------------------------------------------------------------- Simplification

/// Paramètres du calcul de simplification par domaines connexes (partie calcul de
/// `SimpParams` en C++ ; `layer` et `keepSource` — gestion de la liste des couches — restent
/// à la GUI).
#[derive(Clone, Copy, Debug)]
pub struct SimplifyParams {
    /// Côté maximal (en cellules) d'un cube isolé pour être effacé : un domaine formé d'une
    /// seule feuille dont le plus grand côté vaut au plus `max_cells` est supprimé
    /// (0 = ne rien effacer). Validation de la saisie (entier 0..65536) côté GUI
    /// (`SimpDlgAccept`).
    pub max_cells: i32,
    /// true = un octree par domaine connexe (dans la limite de `max_sorties`), false = un
    /// seul octree regroupant tous les domaines conservés.
    pub per_domain: bool,
    /// true = connexité 26 (arêtes et coins), false = connexité 6 (faces).
    pub conn26: bool,
    /// Nombre maximum d'octrees résultat que la GUI peut ajouter — `freeSlots` du C++ :
    /// `kMaxLayers` (64) - nombre de couches + (conserver la source ? 0 : 1). Au-delà, les
    /// plus petits domaines sont regroupés dans un dernier octree.
    pub max_sorties: usize,
}

impl Default for SimplifyParams {
    /// Valeurs par défaut du C++ (`maxCells` = 1, `perDomain` = true, `conn26` = false) ;
    /// `max_sorties` = sans limite (la GUI le remplace par le vrai nombre de places libres).
    fn default() -> Self {
        Self {
            max_cells: 1,
            per_domain: true,
            conn26: false,
            max_sorties: usize::MAX,
        }
    }
}

/// Erreur de [`run_simplify_calc`] — textes C++ à afficher via `tr()` cités sur chaque
/// variante.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SimplifyError {
    /// Profondeur > MAX_PROF - 1. C++ : Tr("Octree trop profond pour la simplification.",
    /// "Octree too deep for simplification.").
    TropProfond,
    /// Aucune place pour un octree résultat (`max_sorties` < 1, soit `freeSlots` < 1 en
    /// C++). C++ : Tr("Nombre maximum d'octrees atteint.", "Maximum number of octrees
    /// reached.").
    PasDePlace,
}

/// Résultat de [`run_simplify_calc`] — les données du message d'information du C++
/// (`RunSimplify`) : « Domaines connexes (connexité 6/26) : `nb_domaines` ; Cubes isolés
/// effacés (côté ≤ `max_cells` cellule(s)) : `effaces` ; Domaines conservés : `conserves` ;
/// Octrees créés : `arbres.len()` ».
#[derive(Clone, Debug)]
pub struct SimplifyResult {
    /// Octrees résultats (déjà simplifiés), par volume de domaine décroissant. Vide si tous
    /// les domaines étaient des cubes isolés effacés — cas C++ « %zu domaine(s) connexe(s),
    /// tous formés d'un seul petit cube : rien n'a été modifié. ».
    pub arbres: Vec<ArbreOctree>,
    /// Nombre de domaines connexes trouvés (avant effacement des cubes isolés).
    pub nb_domaines: usize,
    /// Nombre de cubes isolés effacés (domaine d'une seule feuille de côté ≤ `max_cells`).
    pub effaces: usize,
    /// Nombre de domaines conservés.
    pub conserves: usize,
    /// true si des domaines ont dû être regroupés (trop de domaines pour `max_sorties`) :
    /// le dernier arbre regroupe les plus petits — note C++ « (trop de domaines : les plus
    /// petits sont regroupés dans un même octree) ».
    pub regroupes: bool,
}

/// Partie calcul de `RunSimplify` (l. ~1987) : découpe `t` en domaines connexes
/// ([`connected_domains`]), efface les cubes isolés de côté ≤ `params.max_cells`, trie les
/// domaines conservés par volume décroissant et construit les octrees résultats
/// ([`tree_from_boxes`]).
///
/// Nommage des couches côté GUI (textes C++) : si `!params.per_domain`, un seul arbre
/// nommé « <source> - simplifié » ; sinon `arbres[i]` = « <source> - domaine i+1 » et, si
/// `regroupes`, le dernier = « <source> - autres domaines (K) » avec
/// K = `conserves` - (`arbres.len()` - 1). La GUI masque la source (`keepSource`) ou la
/// supprime, puis affiche le message documenté sur [`SimplifyResult`].
pub fn run_simplify_calc(
    t: &ArbreOctree,
    params: &SimplifyParams,
) -> Result<SimplifyResult, SimplifyError> {
    if t.profondeur > MAX_PROF - 1 {
        return Err(SimplifyError::TropProfond);
    }
    let mut ctx = DomCtx::default();
    let doms = connected_domains(t, &mut ctx, params.conn26);
    let nb_domaines = doms.len();

    // Classement : domaines conservés (avec leur volume) / cubes isolés effacés — même
    // calcul que le C++ (volume et côté max en unités de cellules).
    struct DomaineConserve {
        feuilles: Vec<usize>,
        volume: f64,
    }
    let mut conserves: Vec<DomaineConserve> = Vec::new();
    let mut effaces = 0usize;
    for d in doms {
        let mut volume = 0.0f64;
        let mut cote = 0i32;
        for &k in &d {
            let b = &ctx.boxes[k];
            volume += (b.mx[0] - b.mn[0]) as f64
                * (b.mx[1] - b.mn[1]) as f64
                * (b.mx[2] - b.mn[2]) as f64;
            cote = cote
                .max(b.mx[0] - b.mn[0])
                .max(b.mx[1] - b.mn[1])
                .max(b.mx[2] - b.mn[2]);
        }
        if d.len() == 1 && cote <= params.max_cells {
            effaces += 1;
            continue;
        }
        conserves.push(DomaineConserve {
            feuilles: d,
            volume,
        });
    }
    // Tri stable par volume décroissant (std::stable_sort du C++).
    conserves.sort_by(|a, b| b.volume.total_cmp(&a.volume));
    let nb_conserves = conserves.len();

    if conserves.is_empty() {
        // C++ : « tous formés d'un seul petit cube : rien n'a été modifié » (pas d'erreur).
        return Ok(SimplifyResult {
            arbres: Vec::new(),
            nb_domaines,
            effaces,
            conserves: 0,
            regroupes: false,
        });
    }
    if params.max_sorties < 1 {
        return Err(SimplifyError::PasDePlace);
    }

    // Regroupement des feuilles en groupes (un groupe par octree résultat) — même logique
    // que le C++ : un par domaine dans la limite des places libres, le reste regroupé dans
    // un dernier octree.
    let mut groupes: Vec<Vec<usize>> = Vec::new();
    let mut regroupes = false;
    if !params.per_domain {
        let mut toutes = Vec::new();
        for d in &conserves {
            toutes.extend_from_slice(&d.feuilles);
        }
        groupes.push(toutes);
    } else {
        let n_sep = if conserves.len() <= params.max_sorties {
            conserves.len()
        } else {
            params.max_sorties - 1
        };
        for d in conserves.iter().take(n_sep) {
            groupes.push(d.feuilles.clone());
        }
        if n_sep < conserves.len() {
            regroupes = true;
            let mut reste = Vec::new();
            for d in &conserves[n_sep..] {
                reste.extend_from_slice(&d.feuilles);
            }
            groupes.push(reste);
        }
    }

    let arbres = groupes
        .iter()
        .map(|g| tree_from_boxes(t, &ctx, g))
        .collect();

    Ok(SimplifyResult {
        arbres,
        nb_domaines,
        effaces,
        conserves: nb_conserves,
        regroupes,
    })
}

// ---------------------------------------------------------------- Coupe

/// `CutPosition` (l. ~2101) : coordonnée le long de l'axe `axe` (0 = X, 1 = Y, 2 = Z)
/// correspondant au pourcentage `pct` (0..100) du curseur de coupe :
/// `centre[axe] - dimension[0][axe] / 2 + dimension[0][axe] * pct / 100`.
///
/// 100 % donne le bord haut du cube (la dernière tranche, ramenée par
/// `ArbreOctree::coupe`). `axe` doit valoir 0, 1 ou 2.
pub fn cut_position(t: &ArbreOctree, axe: usize, pct: i32) -> f32 {
    let c = [t.centre.x, t.centre.y, t.centre.z];
    let d = [
        t.dimension[0].x,
        t.dimension[0].y,
        t.dimension[0].z,
    ];
    c[axe] - d[axe] * 0.5 + d[axe] * pct as f32 / 100.0
}

// ---------------------------------------------------------------- Tests

#[cfg(test)]
mod tests {
    use super::*;
    use crate::octree::CODE_C;

    /// Arbre de profondeur 3 sur le cube [-4, 4]³ : les cellules de niveau 3 sont des cubes
    /// unité de centres (-3.5 + i, -3.5 + j, -3.5 + k), i, j, k = 0..7.
    fn arbre_cellules(points: &[[f32; 3]]) -> ArbreOctree {
        let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 3);
        for p in points {
            t.nouveau_noeud(Point::new(p[0], p[1], p[2]));
        }
        t
    }

    #[test]
    fn boites_entieres() {
        // ChildOrigin : bit 0 -> +x, bit 1 -> -y, bit 2 -> -z.
        assert_eq!(child_origin(0, [0, 0, 0], 8), [0, 4, 4]);
        assert_eq!(child_origin(6, [0, 0, 0], 8), [0, 0, 0]);
        assert_eq!(child_origin(7, [0, 0, 0], 8), [4, 0, 0]);

        let b = cube_box([0, 0, 0], 8);
        assert_eq!(b.mn, [0, 0, 0]);
        assert_eq!(b.mx, [8, 8, 8]);

        // CODE_C (masque 15 = fils 0..3) : moitié z haute du cube père (bit 2 clair -> +z).
        let c = code_box(CODE_C, [0, 0, 0], 8);
        assert_eq!(c.mn, [0, 0, 4]);
        assert_eq!(c.mx, [8, 8, 8]);

        // Chevauchement strict : des boîtes qui se touchent par une face ne se chevauchent pas.
        assert!(!overlap(&cube_box([0, 0, 0], 4), &cube_box([4, 0, 0], 4)));
        assert!(overlap(&cube_box([0, 0, 0], 4), &cube_box([3, 0, 0], 4)));
    }

    #[test]
    fn union_find_compression() {
        let mut p: Vec<usize> = (0..8).collect();
        p[1] = 0;
        p[2] = 1; // 2 -> 1 -> 0
        assert_eq!(uf_find(&mut p, 2), 0);
        assert_eq!(p[2], 0); // compression de chemin
    }

    #[test]
    fn domaines_connexes_6_et_26() {
        // Deux cellules adjacentes par une face (x) + une cellule isolée.
        let t = arbre_cellules(&[
            [-3.5, -3.5, -3.5],
            [-2.5, -3.5, -3.5],
            [3.5, 3.5, 3.5],
        ]);
        let mut ctx = DomCtx::default();
        let doms = connected_domains(&t, &mut ctx, false);
        assert_eq!(ctx.boxes.len(), 3);
        assert_eq!(doms.len(), 2);
        let mut tailles: Vec<usize> = doms.iter().map(|d| d.len()).collect();
        tailles.sort();
        assert_eq!(tailles, vec![1, 2]);

        // Contact par une arête seulement : séparés en connexité 6, réunis en 26.
        let t = arbre_cellules(&[[-3.5, -3.5, -3.5], [-2.5, -2.5, -3.5]]);
        let mut ctx = DomCtx::default();
        assert_eq!(connected_domains(&t, &mut ctx, false).len(), 2);
        let mut ctx = DomCtx::default();
        assert_eq!(connected_domains(&t, &mut ctx, true).len(), 1);
    }

    #[test]
    fn fill_box_et_add_result_layer() {
        let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 3);
        fill_box(&mut t, [-4.0, -4.0, -4.0], [0.0, 0.0, 0.0]);
        // L'octant [-4, 0]³ est exactement une cellule de niveau 1 : 1 feuille NOIRE, volume 64.
        let (cells, _) = stats(&t.arbre);
        assert_eq!(cells, 1);
        assert_eq!(t.calcul_volume(), 64.0);

        let src = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 3);
        let r = add_result_layer(&src, [-4.0, -4.0, -4.0], [0.0, 0.0, 0.0], 3);
        assert!(r.is_some());
        assert_eq!(r.unwrap().calcul_volume(), 64.0);
        // Boîte ne contenant aucun centre de cellule : résultat vide (None).
        assert!(add_result_layer(&src, [0.1, 0.1, 0.1], [0.2, 0.2, 0.2], 3).is_none());
    }

    #[test]
    fn run_calc_cube_optimal() {
        // Octant [-4, 0]³ plein dans un cube [-4, 4]³ de profondeur 3.
        let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 3);
        fill_box(&mut t, [-4.0, -4.0, -4.0], [0.0, 0.0, 0.0]);
        t.simplifie();

        let params = CalcParams {
            pave: false,
            ..Default::default()
        };
        let r = run_calc_calc(&t, &params).expect("cube trouvé");
        assert_eq!(r.centre, Point::new(-2.0, -2.0, -2.0));
        assert_eq!(r.n_cellules, 4);
        assert_eq!(r.extents, [4.0, 4.0, 4.0]);
        assert_eq!(r.mn, [-4.0, -4.0, -4.0]);
        assert_eq!(r.mx, [0.0, 0.0, 0.0]);
        assert_eq!(r.grid_level, 3);
        assert!(!r.sous_optimal);
        assert_eq!(r.volume, 64.0);
        assert_eq!(r.arbre.calcul_volume(), 64.0);

        // Arbre jamais rempli : rien trouvé.
        let vide = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 3);
        assert!(matches!(
            run_calc_calc(&vide, &params),
            Err(CalcError::RienTrouve)
        ));
    }

    #[test]
    fn run_calc_pave_optimal() {
        // Même octant plein ; pavé d'épaisseur ΔZ = 2, meilleure position en Z.
        let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 3);
        fill_box(&mut t, [-4.0, -4.0, -4.0], [0.0, 0.0, 0.0]);
        t.simplifie();

        let params = CalcParams {
            pave: true,
            dz: 2.0,
            auto_z: true,
            zc: 0.0,
        };
        let r = run_calc_calc(&t, &params).expect("pavé trouvé");
        assert_eq!(r.centre, Point::new(-2.0, -2.0, -3.0));
        assert_eq!(r.n_cellules, 4);
        assert_eq!(r.extents, [4.0, 4.0, 2.0]);
        assert_eq!(r.mn, [-4.0, -4.0, -4.0]);
        assert_eq!(r.mx, [0.0, 0.0, -2.0]);
        assert_eq!(r.volume, 32.0);
        assert_eq!(r.arbre.calcul_volume(), 32.0);
    }

    #[test]
    fn run_simplify_domaines() {
        let t = arbre_cellules(&[
            [-3.5, -3.5, -3.5],
            [-2.5, -3.5, -3.5],
            [3.5, 3.5, 3.5],
        ]);
        // max_cells = 1 : le cube isolé (cellule unité) est effacé.
        let p = SimplifyParams {
            max_cells: 1,
            per_domain: true,
            conn26: false,
            max_sorties: 64,
        };
        let r = run_simplify_calc(&t, &p).expect("simplification");
        assert_eq!(r.nb_domaines, 2);
        assert_eq!(r.effaces, 1);
        assert_eq!(r.conserves, 1);
        assert!(!r.regroupes);
        assert_eq!(r.arbres.len(), 1);
        assert_eq!(r.arbres[0].calcul_volume(), 2.0);

        // max_cells = 0 : rien effacé, un arbre par domaine.
        let p0 = SimplifyParams {
            max_cells: 0,
            ..p
        };
        let r = run_simplify_calc(&t, &p0).expect("simplification");
        assert_eq!(r.effaces, 0);
        assert_eq!(r.conserves, 2);
        assert_eq!(r.arbres.len(), 2);

        // Une seule place et per_domain : tout est regroupé dans un dernier octree.
        let p1 = SimplifyParams {
            max_sorties: 1,
            ..p0
        };
        let r = run_simplify_calc(&t, &p1).expect("simplification");
        assert_eq!(r.arbres.len(), 1);
        assert!(r.regroupes);

        // Arbre trop profond (profondeur > MAX_PROF - 1).
        let profond = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, MAX_PROF as i32);
        assert!(matches!(
            run_simplify_calc(&profond, &p0),
            Err(SimplifyError::TropProfond)
        ));
    }

    #[test]
    fn position_coupe() {
        let t = ArbreOctree::new(1.0, 2.0, 3.0, 8.0, 8.0, 8.0, 3);
        assert_eq!(cut_position(&t, 0, 0), -3.0);
        assert_eq!(cut_position(&t, 0, 50), 1.0);
        assert_eq!(cut_position(&t, 0, 100), 5.0);
        assert_eq!(cut_position(&t, 2, 25), 1.0);
    }
}
