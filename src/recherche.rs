//! Port Rust de `recherche_octree.h` / `recherche_octree.cpp` (D. Chablat, LS2N) :
//! recherche du plus grand cube (ou parallélépipède à base carrée) NOIR d'un octree,
//! c'est-à-dire inclus dans l'UNION des feuilles NOIRES. Le résultat peut donc être à
//! cheval sur plusieurs noeuds.
//!
//! Méthode (identique au C++) : les feuilles NOIRES et les demi-cubes (codes C/D/E/F/H/I
//! produits par `simplifie_plus`) sont rasterisés dans une grille de voxels régulière au
//! niveau `min(profondeur, NIVEAU_MAX_GRILLE)` (au plus 2^8 = 256 voxels par axe), puis on
//! cherche le plus grand cube (resp. carré) noir par programmation dynamique. Si l'arbre
//! est plus profond que la grille, un noeud GRIS du niveau de la grille est considéré
//! comme NON noir (choix prudent) : le résultat reste entièrement NOIR, mais peut être un
//! peu plus petit que l'optimum exact.
//!
//! Contenu porté (rien n'est omis) :
//! - [`NIVEAU_MAX_GRILLE`] et [`recherche_niveau_grille`] ;
//! - [`plus_grand_cube_noir`] (cas 1 : « cube optimal »), [`plus_grand_carre_xy_noir`]
//!   (cas 2 : bande z imposée) et [`meilleur_carre_xy_noir`] (cas 3 : « parallélépipède
//!   optimal », toutes les positions de bande testées pas à pas d'une cellule) ;
//! - les helpers privés `GrilleVoxels` (`grille_voxels`), `marquer_boite`,
//!   `marquer_noeud`, `remplir_noeud`, `preparer_grille` et `plus_grand_carre_2d`, avec
//!   les récurrences de DP exactes du C++ (mêmes parcours en ordre décroissant, même
//!   sentinelle `m = nx`, même min sur le bloc 2x2x2 / 2x2 « arrière »).
//!
//! Différences assumées par rapport au C++ :
//! - le C++ retourne TRUE/FALSE avec `centre`/`cote` en paramètres de sortie ; Rust
//!   retourne `Option<(Point, f32)>` (`None` = FALSE) ;
//! - le cas « arbre vide » du C++ (`l_arbre == NULL` ou `l_arbre->arbre == NULL`, d'où
//!   `recherche_niveau_grille` = -1) n'existerait pas en Rust où la référence et la
//!   racine sont toujours présentes : on l'assimile à une racine BLANC **sans fils**
//!   (rien n'a jamais été inséré). Un arbre entièrement BLANC mais structuré (racine
//!   GRIS) donne un niveau >= 0 et les recherches renvoient `None` via la DP
//!   (`best == 0`), comme le C++ ;
//! - `delta_z <= 0` (ou NaN) renvoie `None`, comme le `!(l_delta_z > 0.0f)` du C++ ;
//! - dans [`plus_grand_carre_xy_noir`], le C++ peut lire hors du vecteur `vox` dans un
//!   cas limite (bande très fine chevauchant la face supérieure, `k0 == nz`) :
//!   comportement indéfini en C++, Rust borne `k0` à `nz - 1` ;
//! - un fils absent (`None`) est ignoré là où le C++ déréférencerait un pointeur nul
//!   (impossible en pratique : un noeud GRIS possède toujours 8 fils) ;
//! - `est_demi_cube` n'est pas redéfini : [`crate::octree::is_code`] est réutilisé ;
//! - les indices de grille sont des `usize`/`i32` Rust au lieu de `int` C++, sans effet
//!   sur les calculs (grille bornée à 256 voxels par axe).
//!
//! Convention des codes demi-cubes (identique à `simplifie_noeud_plus` et à
//! [`crate::view::child_centre`]) : la valeur du code est le masque des fils du père qui
//! sont pleins, bit j = fils j (bit 0 = x >= centre, bit 1 = y <= centre, bit 2 = z <=
//! centre). La rasterisation d'un demi-cube marque la boîte de chaque fils j du masque,
//! lue dans le noeud fils (centre et niveau stockés) : les centres n'ont pas à être
//! recalculés.

use crate::octree::{is_code, puissance, ArbreOctree, Noeud, Point, BLANC, GRIS, MAX, NOIR};

/// Niveau maximal de la grille de voxels de recherche (`NIVEAU_MAX_GRILLE` en C++) :
/// au plus 2^8 = 256 voxels par axe.
pub const NIVEAU_MAX_GRILLE: i32 = 8;

/// Grille de voxels régulière (`grille_voxels` en C++).
/// `vox[(k * ny + j) * nx + i] = 1` si le voxel (i, j, k) est entièrement contenu dans
/// une feuille NOIRE.
struct GrilleVoxels {
    vox: Vec<u8>,
    nx: usize,
    ny: usize,
    nz: usize,
    /// Niveau de l'arbre correspondant à un voxel.
    niveau: i32,
    cellx: f32,
    celly: f32,
    cellz: f32,
    minx: f32,
    miny: f32,
    minz: f32,
}

/// Niveau de la grille de voxels utilisée pour la recherche
/// (`min(profondeur, NIVEAU_MAX_GRILLE)`), -1 si l'arbre est vide.
///
/// Différence avec le C++ : le cas -1 y correspond à un pointeur nul (arbre ou racine) ;
/// en Rust on renvoie -1 si la racine est BLANC sans fils (arbre jamais rempli). Voir la
/// documentation du module.
pub fn recherche_niveau_grille(t: &ArbreOctree) -> i32 {
    if t.arbre.couleur == BLANC && t.arbre.child(0).is_none() {
        return -1;
    }
    let mut p = t.profondeur as i32;
    if p > NIVEAU_MAX_GRILLE {
        p = NIVEAU_MAX_GRILLE;
    }
    if p < 0 {
        p = 0;
    }
    p
}

/// Marque NOIRS les voxels de la boîte [x0,x1] x [y0,y1] x [z0,z1].
/// Les bornes d'une feuille de niveau <= `g.niveau` tombent sur la grille : on arrondit
/// à l'indice entier le plus proche (même calcul qu'en C++).
#[allow(clippy::too_many_arguments)]
fn marquer_boite(g: &mut GrilleVoxels, x0: f32, x1: f32, y0: f32, y1: f32, z0: f32, z1: f32) {
    let mut i0 = ((x0 - g.minx) / g.cellx + 0.5).floor() as i32;
    let mut i1 = ((x1 - g.minx) / g.cellx + 0.5).floor() as i32 - 1;
    let mut j0 = ((y0 - g.miny) / g.celly + 0.5).floor() as i32;
    let mut j1 = ((y1 - g.miny) / g.celly + 0.5).floor() as i32 - 1;
    let mut k0 = ((z0 - g.minz) / g.cellz + 0.5).floor() as i32;
    let mut k1 = ((z1 - g.minz) / g.cellz + 0.5).floor() as i32 - 1;
    if i0 < 0 {
        i0 = 0;
    }
    if j0 < 0 {
        j0 = 0;
    }
    if k0 < 0 {
        k0 = 0;
    }
    if i1 >= g.nx as i32 {
        i1 = g.nx as i32 - 1;
    }
    if j1 >= g.ny as i32 {
        j1 = g.ny as i32 - 1;
    }
    if k1 >= g.nz as i32 {
        k1 = g.nz as i32 - 1;
    }
    // Si la boîte est vide (i0 > i1, etc.) les boucles ne s'exécutent pas, comme en C++.
    for k in k0..=k1 {
        for j in j0..=j1 {
            for i in i0..=i1 {
                g.vox[((k * g.ny as i32 + j) * g.nx as i32 + i) as usize] = 1;
            }
        }
    }
}

/// Marque la boîte d'un noeud (cube de niveau `n.niveau`).
fn marquer_noeud(g: &mut GrilleVoxels, n: &Noeud, t: &ArbreOctree) {
    let d = t.dimension[n.niveau as usize];
    marquer_boite(
        g,
        n.centre.x - d.x / 2.0,
        n.centre.x + d.x / 2.0,
        n.centre.y - d.y / 2.0,
        n.centre.y + d.y / 2.0,
        n.centre.z - d.z / 2.0,
        n.centre.z + d.z / 2.0,
    );
}

/// Rasterise récursivement le sous-arbre de `n` dans la grille (`remplir_noeud` en C++).
fn remplir_noeud(g: &mut GrilleVoxels, n: Option<&Noeud>, t: &ArbreOctree) {
    let Some(n) = n else { return };
    if n.couleur == BLANC {
        return;
    }
    if n.couleur == NOIR {
        marquer_noeud(g, n, t);
        return;
    }
    if n.couleur != GRIS {
        return; // demi-cube isolé (traité par le père)
    }
    // Noeud GRIS plus fin que la grille : ses voxels ne sont que partiellement NOIRS,
    // on les laisse BLANCS (choix prudent).
    if n.niveau as i32 >= g.niveau {
        return;
    }
    for i in 0..MAX {
        let fils = n.child(i);
        match fils {
            Some(f) if is_code(f.couleur) => {
                // Demi-cube : union des fils j du masque (frères de f). Bit j = fils j
                // du père (même convention que simplifie_noeud_plus).
                for j in 0..MAX {
                    if (f.couleur >> j) & 1 == 1 {
                        // Le C++ déréférence n->change_fils(j) sans test ; en Rust un
                        // fils absent est ignoré (impossible : un noeud GRIS a 8 fils).
                        if let Some(fj) = n.child(j) {
                            marquer_noeud(g, fj, t);
                        }
                    }
                }
            }
            _ => remplir_noeud(g, fils, t),
        }
    }
}

/// Construit la grille de voxels de l'arbre (`preparer_grille` en C++) ; None si l'arbre
/// est vide (niveau < 0).
fn preparer_grille(t: &ArbreOctree) -> Option<GrilleVoxels> {
    let p = recherche_niveau_grille(t);
    if p < 0 {
        return None;
    }
    let n = puissance(2, p as u32) as usize;
    let mut g = GrilleVoxels {
        vox: vec![0u8; n * n * n],
        nx: n,
        ny: n,
        nz: n,
        niveau: p,
        cellx: t.dimension[p as usize].x,
        celly: t.dimension[p as usize].y,
        cellz: t.dimension[p as usize].z,
        minx: t.centre.x - t.dimension[0].x / 2.0,
        miny: t.centre.y - t.dimension[0].y / 2.0,
        minz: t.centre.z - t.dimension[0].z / 2.0,
    };
    remplir_noeud(&mut g, Some(&t.arbre), t);
    Some(g)
}

/// Cas 1 : plus grand cube 3D entièrement NOIR de l'octree (« cube optimal »), c'est-à-
/// dire inclus dans l'union des feuilles NOIRES (le résultat peut être à cheval sur
/// plusieurs noeuds).
///
/// Programmation dynamique classique : `dp[i,j,k] = 0` si le voxel est BLANC, sinon
/// `1 + min` des `dp` des 7 voisins « arrières » (le min sur tout le bloc 2x2x2 arrière
/// garantit un CUBE). `dp[i,j,k]` est la taille du plus grand cube NOIR dont (i,j,k) est
/// le coin de plus petits indices.
///
/// Retourne `Some((centre, cote))` si un cube NOIR a été trouvé, `None` si l'arbre est
/// vide ou entièrement BLANC (le C++ retourne TRUE/FALSE avec centre/cote en paramètres
/// de sortie).
pub fn plus_grand_cube_noir(t: &ArbreOctree) -> Option<(Point, f32)> {
    let g = preparer_grille(t)?;
    let (nx, ny, nz) = (g.nx, g.ny, g.nz);
    let mut dp = vec![0i32; nx * ny * nz];
    let mut best = 0i32;
    let (mut bi, mut bj, mut bk) = (0usize, 0usize, 0usize);

    for k in (0..nz).rev() {
        for j in (0..ny).rev() {
            for i in (0..nx).rev() {
                if g.vox[(k * ny + j) * nx + i] == 0 {
                    continue;
                }
                let m = if i + 1 >= nx || j + 1 >= ny || k + 1 >= nz {
                    1 // au bord de la grille
                } else {
                    let mut m = nx as i32;
                    let v = dp[((k + 1) * ny + j) * nx + i];
                    if v < m {
                        m = v;
                    }
                    let v = dp[(k * ny + (j + 1)) * nx + i];
                    if v < m {
                        m = v;
                    }
                    let v = dp[(k * ny + j) * nx + (i + 1)];
                    if v < m {
                        m = v;
                    }
                    let v = dp[((k + 1) * ny + (j + 1)) * nx + i];
                    if v < m {
                        m = v;
                    }
                    let v = dp[((k + 1) * ny + j) * nx + (i + 1)];
                    if v < m {
                        m = v;
                    }
                    let v = dp[(k * ny + (j + 1)) * nx + (i + 1)];
                    if v < m {
                        m = v;
                    }
                    let v = dp[((k + 1) * ny + (j + 1)) * nx + (i + 1)];
                    if v < m {
                        m = v;
                    }
                    m + 1
                };
                dp[(k * ny + j) * nx + i] = m;
                if m > best {
                    best = m;
                    bi = i;
                    bj = j;
                    bk = k;
                }
            }
        }
    }
    if best == 0 {
        return None;
    }
    // le cube couvre 'best' voxels à partir de (bi, bj, bk)
    let b = best as f32;
    let centre = Point::new(
        g.minx + (bi as f32 + b / 2.0) * g.cellx,
        g.miny + (bj as f32 + b / 2.0) * g.celly,
        g.minz + (bk as f32 + b / 2.0) * g.cellz,
    );
    Some((centre, b * g.cellx))
}

/// DP 2D : plus grand carré de 1 dans un plan (nx x ny) (`plus_grand_carre_2d` en C++).
/// Retourne la taille (en voxels) et le coin (bi, bj) — les paramètres de sortie du C++.
/// `dp` est une zone de travail de `nx * ny` cases, réinitialisée ici.
fn plus_grand_carre_2d(plan: &[u8], nx: usize, ny: usize, dp: &mut [i32]) -> (i32, usize, usize) {
    dp.fill(0);
    let mut best = 0i32;
    let (mut bi, mut bj) = (0usize, 0usize);
    for j in (0..ny).rev() {
        for i in (0..nx).rev() {
            if plan[j * nx + i] == 0 {
                continue;
            }
            let m = if i + 1 >= nx || j + 1 >= ny {
                1
            } else {
                let mut m = nx as i32;
                let v = dp[(j + 1) * nx + i];
                if v < m {
                    m = v;
                }
                let v = dp[j * nx + (i + 1)];
                if v < m {
                    m = v;
                }
                let v = dp[(j + 1) * nx + (i + 1)];
                if v < m {
                    m = v;
                }
                m + 1
            };
            dp[j * nx + i] = m;
            if m > best {
                best = m;
                bi = i;
                bj = j;
            }
        }
    }
    (best, bi, bj)
}

/// Cas 2 : plus grand carré (x, y) tel que le prisme
/// [carré] x [axez - delta_z/2, axez + delta_z/2] soit entièrement NOIR.
/// La bande z est imposée.
///
/// 1) les voxels k dont la tranche z intersecte la bande (k0..k1) garantissent que tout
///    le prisme est NOIR ; 2) `plan2d[j][i] = 1` si TOUS les voxels de la colonne (i, j)
///    sur k0..k1 sont NOIRS ; 3) DP 2D du plus grand carré noir dans `plan2d`.
///
/// Retourne `Some((centre, cote))` avec `centre.z = axez`, `None` si `delta_z <= 0`, si
/// la bande est hors de l'arbre ou si aucun carré noir n'existe.
pub fn plus_grand_carre_xy_noir(
    t: &ArbreOctree,
    axez: f32,
    delta_z: f32,
) -> Option<(Point, f32)> {
    if !(delta_z > 0.0) {
        return None;
    }
    let g = preparer_grille(t)?;
    let (nx, ny, nz) = (g.nx, g.ny, g.nz);

    // Bande z en unités de voxel ; elle doit rester dans l'arbre (au-delà, l'espace
    // n'est pas NOIR).
    let f0 = (axez - delta_z / 2.0 - g.minz) / g.cellz;
    let f1 = (axez + delta_z / 2.0 - g.minz) / g.cellz;
    let tol = 1.0e-4f32;
    if f0 < -tol || f1 > nz as f32 + tol {
        return None;
    }
    let mut k0 = (f0 + tol).floor() as i32;
    let mut k1 = (f1 - tol).ceil() as i32 - 1;
    if k0 < 0 {
        k0 = 0;
    }
    // Différence avec le C++ : on borne aussi k0 à nz - 1 (le C++ lit hors du vecteur
    // vox dans le cas limite k0 == nz, comportement indéfini).
    if k0 > nz as i32 - 1 {
        k0 = nz as i32 - 1;
    }
    if k1 > nz as i32 - 1 {
        k1 = nz as i32 - 1;
    }
    if k1 < k0 {
        k1 = k0;
    }

    // Plan 2D : colonne NOIRE si toute la colonne k0..k1 est NOIRE.
    let mut plan2d = vec![1u8; nx * ny];
    for k in k0..=k1 {
        for j in 0..ny {
            for i in 0..nx {
                if g.vox[(k as usize * ny + j) * nx + i] == 0 {
                    plan2d[j * nx + i] = 0;
                }
            }
        }
    }

    let mut dp = vec![0i32; nx * ny];
    let (best, bi, bj) = plus_grand_carre_2d(&plan2d, nx, ny, &mut dp);
    if best == 0 {
        return None;
    }
    let b = best as f32;
    let centre = Point::new(
        g.minx + (bi as f32 + b / 2.0) * g.cellx,
        g.miny + (bj as f32 + b / 2.0) * g.celly,
        axez,
    );
    Some((centre, b * g.cellx))
}

/// Cas 3 : « parallélépipède optimal » d'épaisseur `delta_z`. Même recherche que le cas
/// 2, mais la position de la bande z est choisie automatiquement : toutes les positions
/// sont testées (pas d'une cellule) et on garde celle qui donne le plus grand carré.
///
/// La bande occupe `m = ceil(delta_z / cellz)` voxels ; on la fait glisser de k0 = 0 à
/// nz - m. Pour chaque colonne (i, j), `cnt[j][i]` = nombre de voxels NOIRS dans
/// k0..k0+m-1 (mis à jour en ajoutant la tranche entrante et en retirant la sortante) :
/// la colonne est NOIRE si `cnt == m`. Puis DP 2D. Coût total : O(n^3).
///
/// Retourne `Some((centre, cote))` avec `centre.z` = centre de la bande retenue, `None`
/// si `delta_z <= 0`, si `delta_z` est plus grand que l'arbre ou si aucun prisme noir
/// n'existe.
pub fn meilleur_carre_xy_noir(t: &ArbreOctree, delta_z: f32) -> Option<(Point, f32)> {
    if !(delta_z > 0.0) {
        return None;
    }
    let g = preparer_grille(t)?;
    let (nx, ny, nz) = (g.nx, g.ny, g.nz);

    let mut m = (delta_z / g.cellz - 1.0e-4f32).ceil() as i32;
    if m < 1 {
        m = 1;
    }
    if m > nz as i32 {
        return None; // bande plus épaisse que l'arbre
    }
    let m = m as usize;
    let plane = nx * ny;

    // Comptage initial : tranches 0..m-1.
    let mut cnt = vec![0i32; plane];
    for k in 0..m {
        for idx in 0..plane {
            cnt[idx] += g.vox[k * plane + idx] as i32;
        }
    }

    let mut plan2d = vec![0u8; plane];
    let mut dp = vec![0i32; plane];
    let mut best = 0i32;
    let (mut bi, mut bj, mut bk) = (0usize, 0usize, 0usize);
    for k0 in 0..=(nz - m) {
        if k0 > 0 {
            // la bande avance d'une tranche : on ajoute la tranche entrante et on
            // retire la sortante.
            for idx in 0..plane {
                cnt[idx] += g.vox[(k0 + m - 1) * plane + idx] as i32
                    - g.vox[(k0 - 1) * plane + idx] as i32;
            }
        }
        for idx in 0..plane {
            plan2d[idx] = if cnt[idx] == m as i32 { 1 } else { 0 };
        }
        let (b, ci, cj) = plus_grand_carre_2d(&plan2d, nx, ny, &mut dp);
        if b > best {
            best = b;
            bi = ci;
            bj = cj;
            bk = k0;
        }
    }
    if best == 0 {
        return None;
    }
    let b = best as f32;
    let centre = Point::new(
        g.minx + (bi as f32 + b / 2.0) * g.cellx,
        g.miny + (bj as f32 + b / 2.0) * g.celly,
        // bande centrée dans les m voxels retenus (tous NOIRS)
        g.minz + (bk as f32 + m as f32 / 2.0) * g.cellz,
    );
    Some((centre, b * g.cellx))
}
