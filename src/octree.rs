//! Port Rust de `robot_octree.h` / `robot_octree.cpp` (structure de données octree de
//! D. Chablat) : le cœur algorithmique utilisé par la visionneuse OctreeViewer.
//!
//! Contenu porté :
//! - les couleurs BLANC/NOIR/GRIS et les codes « demi-cubes » C/D/E/F/H/I produits par
//!   `simplifie_plus`, stockés dans le même champ entier `couleur` qu'en C++ (la valeur
//!   d'un code est le masque des fils du père qui sont pleins : bit j = fils j) ;
//! - l'insertion de points ([`ArbreOctree::nouveau_noeud`]), la simplification
//!   ([`simplifie_noeud`], [`simplifie_noeud_plus`]), [`complique_noeud`], [`dupliquer`] ;
//! - les opérations booléennes ([`union_arbre`]/[`ArbreOctree::addition`],
//!   [`inter_arbre`]/[`ArbreOctree::intersection`],
//!   [`difference_arbre`]/[`ArbreOctree::soustraction`]) — le C++ octree boucle bien sur
//!   les 8 fils dans `inter_arbre`, contrairement au bug du quadtree ;
//! - [`ArbreOctree::remplir`], [`ArbreOctree::ajouter_boite`],
//!   [`ArbreOctree::ajouter_segment`] (parcours de grille type DDA),
//!   [`calcul_volume_arbre`]/[`ArbreOctree::calcul_volume`] ;
//! - [`ArbreOctree::coupe`]/[`coupe_noeud`] et [`ArbreOctree::section`]/[`section_noeud`],
//!   avec la gestion exacte des codes demi-cubes du C++ ;
//! - [`ArbreOctree::trouver_noeud_contient`],
//!   [`ArbreOctree::obtenir_voisins`]/[`collecter_voisins`] (pour A*) ;
//! - [`test_nouveau`]/[`ArbreOctree::test_nouveau_point`], [`puissance`],
//!   [`octree_profondeur_fichier`].
//!
//! Volontairement omis (inutilisés par la visionneuse, qui utilise le format NBG de
//! `view.rs`) :
//! - `frontiere` (~400 lignes) ainsi que `miroir_X/Y/Z`, `test_X_plus`...`test_Z_moins`
//!   et `valeur`, qui ne servent qu'à elle (vérifié par grep : aucun appel hors de
//!   `robot_octree.cpp`) ;
//! - `ecrit_fichier`/`ecrit_noeud`, `lecture_fichier`/`lire_arbre`,
//!   `lecture_fichier_points`, `ecrit_fichier_min_max`/`ecrit_noeud_min_max` ;
//! - `affiche` et les `printf` de debug (seuls les messages d'erreur sont conservés,
//!   sur `eprintln!`) ;
//! - la hiérarchie de classes `noeud`/`noeud_fils`/`noeud_couleur`, remplacée par la
//!   structure unique [`Noeud`] avec enfants optionnels (`Option<Box<[Noeud; MAX]>>`) ;
//! - les membres `courant` et `lien[]` (état de parcours du C++) : l'insertion est
//!   réécrite récursivement, il n'y a donc plus de tableau `lien[]` ni de débordement
//!   possible — la profondeur `MAX_PROF` est sûre ici, alors que la visionneuse C++ la
//!   limite à `MAX_PROF - 1` à cause de `lien[]` (voir `OctreeView.h`).
//!
//! Différences assumées par rapport au C++ :
//! - la couleur est un `i32` (constantes [`BLANC`], [`NOIR`], [`GRIS`] et codes
//!   [`CODE_C`] à [`CODE_I`]) et non un enum fermé, pour accueillir les codes demi-cubes ;
//! - [`ArbreOctree::addition`], [`ArbreOctree::intersection`] et
//!   [`ArbreOctree::soustraction`] renvoient `None` si les dimensions diffèrent
//!   (le C++ affiche l'erreur mais calcule quand même l'arbre résultat) ;
//! - là où le C++ déréférence un pointeur nul (fils absent, noeud porteur d'un code
//!   traité comme GRIS dans les opérations booléennes), Rust ignore l'opération
//!   ([`Noeud::child`] renvoie `None`) ;
//! - un noeud porteur d'un code demi-cube est traité comme NOIR dans
//!   [`ArbreOctree::nouveau_noeud`] et [`test_nouveau`] (le `switch` C++ n'a aucun `case`
//!   pour ces valeurs : boucle infinie) ; c'est sémantiquement correct car le fils
//!   porteur d'un code est toujours l'un des fils de son masque (donc NOIR) ;
//! - [`dupliquer`] ne préserve pas les codes demi-cubes des fils (branche `else` du
//!   C++ : ils deviennent BLANC) — fidèle au C++ ;
//! - [`calcul_volume_arbre`] ignore les codes demi-cubes (le `switch` C++ n'a pas de
//!   `case` pour eux) ;
//! - [`ArbreOctree::obtenir_voisins`] renvoie des références `&Noeud` empruntées à
//!   `&self` au lieu de pointeurs `noeud*` dans l'arbre ;
//! - [`octree_profondeur_fichier`] renvoie un `Result` : `Err(-1)` si le fichier ne
//!   s'ouvre pas, `Err(-2)` s'il est mal formé (codes de retour du C++).

/// Nombre de fils d'un noeud (2x2x2), `MAX_DIM` en C++.
pub const MAX: usize = 8;
/// Profondeur maximale de l'arbre ; `dimension` et les niveaux vont de 0 à `MAX_PROF`
/// inclus (`MAX_PROF + 1` cases, comme le C++).
pub const MAX_PROF: usize = 15;

/// Cube entièrement libre.
pub const BLANC: i32 = 10;
/// Cube entièrement occupé (obstacle).
pub const NOIR: i32 = 20;
/// Cube mixte, subdivisé en 8 fils.
pub const GRIS: i32 = 30;

/// Code « demi-cube » C (masque 15 = fils 0,1,2,3 pleins), produit par `simplifie_plus`.
pub const CODE_C: i32 = 15;
/// Code « demi-cube » D (masque 240 = fils 4,5,6,7 pleins).
pub const CODE_D: i32 = 240;
/// Code « demi-cube » E (masque 51 = fils 0,1,4,5 pleins).
pub const CODE_E: i32 = 51;
/// Code « demi-cube » F (masque 204 = fils 2,3,6,7 pleins).
pub const CODE_F: i32 = 204;
/// Code « demi-cube » H (masque 170 = fils 1,3,5,7 pleins).
pub const CODE_H: i32 = 170;
/// Code « demi-cube » I (masque 85 = fils 0,2,4,6 pleins).
pub const CODE_I: i32 = 85;

/// Pas d'erreur (`OCTREE_OK`).
pub const OCTREE_OK: i32 = 0;
/// Profondeur hors de [0, MAX_PROF] : ramenée dans l'intervalle.
pub const OCTREE_ERR_PROFONDEUR: i32 = 1;
/// Fichier impossible à ouvrir.
pub const OCTREE_ERR_FICHIER: i32 = 2;
/// Fichier tronqué, ou plus profond que l'arbre : lecture arrêtée.
pub const OCTREE_ERR_FORMAT: i32 = 3;

/// Vrai si `c` est un code « demi-cube » (C, D, E, F, H, I) produit par `simplifie_plus`
/// (`est_demi_cube` en C++). La valeur du code est le masque des fils du père pleins.
pub fn is_code(c: i32) -> bool {
    c == CODE_C || c == CODE_D || c == CODE_E || c == CODE_F || c == CODE_H || c == CODE_I
}

/// Puissance d'un nombre entier (`puissance` en C++) : x^n, 1 si n = 0.
pub fn puissance(x: i32, n: u32) -> i32 {
    let mut p = 1;
    for _ in 1..=n {
        p *= x;
    }
    p
}

/// Profondeur d'un fichier octree (format N/B/G + codes C/D/E/F/H/I), sans construire
/// l'arbre (`octree_profondeur_fichier` en C++).
///
/// Parcourt le fichier itérativement : `pile` contient, pour chaque noeud GRIS en cours,
/// le nombre de fils restant à lire ; le niveau d'un noeud est la taille de la pile au
/// moment où il est lu. Retourne `Ok((profondeur, noeuds, noirs))` où `profondeur` est le
/// niveau de la feuille la plus profonde (profondeur minimale de l'arbre pour le relire),
/// `noeuds` le nombre total de noeuds et `noirs` le nombre de feuilles noires (N et codes
/// demi-cubes). `Err(-1)` si le fichier ne s'ouvre pas, `Err(-2)` s'il est mal formé
/// (tronqué, caractère inconnu, ou plus de 64 niveaux) — mêmes codes que le C++.
///
/// Différence mineure : un octet NUL est rejeté (le C++ l'acceptait par effet de bord de
/// `strchr`).
pub fn octree_profondeur_fichier(nom: &str) -> Result<(i32, i64, i64), i32> {
    let contenu = match std::fs::read(nom) {
        Ok(c) => c,
        Err(_) => return Err(-1),
    };
    let mut pile: Vec<i32> = Vec::new();
    let mut n: i64 = 0;
    let mut nn: i64 = 0;
    let mut niveau_max: i32 = 0;
    let mut fini = false;
    let mut mal_forme = false;
    for &c in contenu.iter() {
        if fini {
            break; // racine complète : on ignore la suite (comme le C++)
        }
        if c == b' ' || c == b'\n' || c == b'\r' || c == b'\t' {
            continue;
        }
        if !b"NBGCDEFHI".contains(&c) {
            mal_forme = true;
            break;
        }
        n += 1;
        if c != b'B' && c != b'G' {
            nn += 1;
        }
        niveau_max = niveau_max.max(pile.len() as i32);
        if c == b'G' {
            if pile.len() >= 64 {
                // Plus de 64 niveaux : fichier aberrant.
                mal_forme = true;
                break;
            }
            pile.push(MAX as i32);
            continue;
        }
        // Feuille : elle complète un fils de son père ; un père complété remonte au
        // grand-père, etc.
        loop {
            if pile.is_empty() {
                break;
            }
            let dernier = pile.len() - 1;
            pile[dernier] -= 1;
            if pile[dernier] > 0 {
                break;
            }
            pile.pop();
        }
        if pile.is_empty() {
            fini = true; // racine complète
        }
    }
    if mal_forme || !fini {
        return Err(-2);
    }
    Ok((niveau_max, n, nn))
}

/// Point de l'espace 3D (`point` en C++).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Point {
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }
}

/// Noeud de l'arbre. Un noeud GRIS possède toujours 8 fils ; un noeud BLANC/NOIR (ou
/// porteur d'un code demi-cube) n'en a pas (comme dans le C++ où `change_fils` n'est
/// appelé que sur des noeuds GRIS).
#[derive(Clone, Debug)]
pub struct Noeud {
    /// BLANC, NOIR, GRIS ou un code demi-cube (CODE_C..CODE_I).
    pub couleur: i32,
    /// Profondeur du noeud (0 = racine).
    pub niveau: u8,
    /// Centre du cube.
    pub centre: Point,
    fils: Option<Box<[Noeud; MAX]>>,
}

impl Noeud {
    pub fn new(centre: Point, niveau: u8, couleur: i32) -> Self {
        Self {
            couleur,
            niveau,
            centre,
            fils: None,
        }
    }

    /// Indice (0 à 7) du fils contenant le point, identique à `noeud::fils()` en C++ :
    /// `index = (p.z <= centre.z ? 4 : 0) | (p.y <= centre.y ? 2 : 0) | (p.x >= centre.x ? 1 : 0)`.
    /// - bit 2 (valeur 4) : moitié basse (z <= centre.z) ; sinon moitié haute (fils 0 à 3) ;
    /// - bit 1 (valeur 2) : y <= centre.y ;
    /// - bit 0 (valeur 1) : x >= centre.x.
    pub fn fils_index(&self, p: Point) -> usize {
        (if p.z <= self.centre.z { 4 } else { 0 })
            | (if p.y <= self.centre.y { 2 } else { 0 })
            | (if p.x >= self.centre.x { 1 } else { 0 })
    }

    /// i-ème fils (`change_fils`), None si le noeud n'a pas de fils.
    pub fn child(&self, i: usize) -> Option<&Noeud> {
        self.fils.as_ref().map(|f| &f[i])
    }

    /// i-ème fils mutable, None si le noeud n'a pas de fils.
    pub fn child_mut(&mut self, i: usize) -> Option<&mut Noeud> {
        self.fils.as_mut().map(|f| &mut f[i])
    }

    /// Couleur du i-ème fils, BLANC si absent (`noeud_couleur::couleur_fils` ; le C++
    /// déréférence un pointeur nul dans ce cas, Rust renvoie BLANC comme quadtree.rs).
    pub fn couleur_fils(&self, i: usize) -> i32 {
        self.fils.as_ref().map_or(BLANC, |f| f[i].couleur)
    }

    /// Crée le tableau de fils si besoin puis le i-ème fils (BLANC, niveau + 1),
    /// comme `noeud_couleur::creer_fils`.
    pub fn creer_fils(&mut self, centre: Point, index: usize) {
        if self.fils.is_none() {
            let niveau = self.niveau + 1;
            self.fils = Some(Box::new(std::array::from_fn(|_| {
                Noeud::new(Point::default(), niveau, BLANC)
            })));
        }
        let niveau = self.niveau + 1;
        self.fils.as_mut().unwrap()[index] = Noeud::new(centre, niveau, BLANC);
    }

    /// Supprime les fils (`done_fils`).
    pub fn done_fils(&mut self) {
        self.fils = None;
    }
}

/// Crée les 8 fils d'un noeud avec leurs centres calculés (`arbre_octree::fils_noeud`).
/// Le centre du fils i = centre du père + signe * dimension[niveau du père] / 4, avec
/// XPM = [-1, 1, -1, 1] et YPM = [1, 1, -1, -1] indexés par i % 4, ZPM = [1, -1] indexé
/// par i / 4 (mêmes tables que le constructeur C++ ; même numérotation que
/// [`Noeud::fils_index`]). `dim` = tableau des dimensions de l'arbre
/// (dimension[n] = taille d'un cube de niveau n).
pub fn fils_noeud(dim: &[Point; MAX_PROF + 1], noeud: &mut Noeud) {
    const XPM: [f32; 4] = [-1.0, 1.0, -1.0, 1.0];
    const YPM: [f32; 4] = [1.0, 1.0, -1.0, -1.0];
    const ZPM: [f32; 2] = [1.0, -1.0];
    for i in 0..MAX {
        let d = dim[noeud.niveau as usize];
        let centre = Point::new(
            noeud.centre.x + XPM[i % 4] * d.x / 4.0,
            noeud.centre.y + YPM[i % 4] * d.y / 4.0,
            noeud.centre.z + ZPM[i / 4] * d.z / 4.0,
        );
        noeud.creer_fils(centre, i);
    }
}

/// Fusionne un noeud GRIS dont les 8 fils sont NOIR : il devient NOIR et perd ses fils.
/// Un code demi-cube n'est pas égal à NOIR : il empêche la fusion (comme le C++).
fn try_merge(n: &mut Noeud) {
    if n.couleur == GRIS && (0..MAX).all(|i| n.couleur_fils(i) == NOIR) {
        n.done_fils();
        n.couleur = NOIR;
    }
}

/// Insertion récursive d'un point. Renvoie `true` si un noeud BLANC situé à la profondeur
/// maximale est devenu NOIR, ce qui déclenche la fusion remontante des ancêtres — exactement
/// le rôle de la boucle `while (lien[niveau]->couleur == NOIR ...)` du C++ : celle-ci ne
/// fusionne que les ancêtres dont les 8 fils sont NOIR et s'arrête au premier qui ne l'est
/// pas, or un ancêtre au-dessus d'un noeud non fusionné ne peut pas être tout NOIR non plus
/// (il a un fils GRIS). Parcourir tous les ancêtres ou s'arrêter au premier échec est donc
/// équivalent. En Rust il n'y a plus de tableau `lien[]` : pas de débordement possible, la
/// profondeur `MAX_PROF` est sûre (la visionneuse C++ la limite à `MAX_PROF - 1` à cause de
/// `lien[]`, voir `OctreeView.h`).
fn insert_rec(dim: &[Point; MAX_PROF + 1], profondeur: usize, n: &mut Noeud, p: Point) -> bool {
    if n.couleur == NOIR {
        // Déjà occupé : rien à ajouter.
        false
    } else if n.couleur == BLANC {
        if n.niveau as usize == profondeur {
            // Plus petite cellule atteinte : elle devient un obstacle, puis fusion
            // éventuelle avec ses frères en remontant.
            n.couleur = NOIR;
            true
        } else {
            // Cube libre trop gros : on le subdivise (GRIS) et on descend.
            n.couleur = GRIS;
            fils_noeud(dim, n);
            let i = n.fils_index(p);
            let changed = match n.child_mut(i) {
                Some(f) => insert_rec(dim, profondeur, f, p),
                None => false,
            };
            if changed {
                try_merge(n);
            }
            changed
        }
    } else if n.couleur == GRIS {
        if (n.niveau as usize) < profondeur {
            // Déjà subdivisé : on descend simplement dans le bon fils.
            let i = n.fils_index(p);
            let changed = match n.child_mut(i) {
                Some(f) => insert_rec(dim, profondeur, f, p),
                None => false,
            };
            if changed {
                try_merge(n);
            }
            changed
        } else {
            // Le C++ descend une dernière fois puis sort de la boucle sans rien modifier.
            false
        }
    } else {
        // Code demi-cube (C..I) : aucun `case` dans le `switch` C++ (boucle infinie).
        // Le fils porteur d'un code est toujours l'un des fils de son masque (NOIR) :
        // on traite le noeud comme NOIR, rien à ajouter.
        false
    }
}

/// `arbre_octree::simplifie_noeud` : regroupe les 8 fils NOIR d'un noeud GRIS
/// (récursivement d'abord dans les fils GRIS).
pub fn simplifie_noeud(n: &mut Noeud) {
    if n.couleur != GRIS {
        return;
    }
    let mut all_noir = true;
    for i in 0..MAX {
        if n.couleur_fils(i) == GRIS {
            if let Some(f) = n.child_mut(i) {
                simplifie_noeud(f);
            }
        }
        if n.couleur_fils(i) != NOIR {
            all_noir = false;
        }
    }
    if all_noir {
        n.couleur = NOIR;
        n.done_fils();
    }
}

/// `arbre_octree::simplifie_noeud_plus` : simplification étendue en demi-cubes.
///
/// Pour un noeud GRIS, on calcule le masque `simplifie` des fils NOIR (bit i = 2^i) après
/// avoir récursé dans les fils GRIS. Si le masque vaut 255, le noeud devient NOIR. Sinon,
/// la première condition vérifiée parmi C, D, E, F, H, I (dans cet ordre, comme le C++)
/// s'applique : le fils « porteur » reçoit le code et ses frères du masque sont mis BLANC
/// (le code, stocké dans le fils porteur, indique que tous les fils du masque sont pleins).
/// `nombre_cube` est incrémenté à chaque fusion, comme le membre C++ du même nom.
pub fn simplifie_noeud_plus(n: &mut Noeud, nombre_cube: &mut i64) {
    if n.couleur != GRIS {
        return;
    }
    let mut simplifie: i32 = 0;
    for i in 0..MAX {
        if n.couleur_fils(i) == GRIS {
            if let Some(f) = n.child_mut(i) {
                simplifie_noeud_plus(f, nombre_cube);
            }
        }
        if n.couleur_fils(i) == NOIR {
            simplifie += puissance(2, i as u32);
        }
    }
    if simplifie == 255 {
        *nombre_cube += 1;
        n.couleur = NOIR;
        n.done_fils();
    } else if (simplifie & CODE_C) == CODE_C {
        *nombre_cube += 1;
        if let Some(f) = n.child_mut(0) {
            f.couleur = CODE_C;
        }
        for j in [1usize, 2, 3] {
            if let Some(f) = n.child_mut(j) {
                f.couleur = BLANC;
            }
        }
    } else if (simplifie & CODE_D) == CODE_D {
        *nombre_cube += 1;
        if let Some(f) = n.child_mut(4) {
            f.couleur = CODE_D;
        }
        for j in [5usize, 6, 7] {
            if let Some(f) = n.child_mut(j) {
                f.couleur = BLANC;
            }
        }
    } else if (simplifie & CODE_E) == CODE_E {
        *nombre_cube += 1;
        if let Some(f) = n.child_mut(0) {
            f.couleur = CODE_E;
        }
        for j in [1usize, 4, 5] {
            if let Some(f) = n.child_mut(j) {
                f.couleur = BLANC;
            }
        }
    } else if (simplifie & CODE_F) == CODE_F {
        *nombre_cube += 1;
        if let Some(f) = n.child_mut(2) {
            f.couleur = CODE_F;
        }
        for j in [3usize, 6, 7] {
            if let Some(f) = n.child_mut(j) {
                f.couleur = BLANC;
            }
        }
    } else if (simplifie & CODE_H) == CODE_H {
        *nombre_cube += 1;
        if let Some(f) = n.child_mut(1) {
            f.couleur = CODE_H;
        }
        for j in [3usize, 5, 7] {
            if let Some(f) = n.child_mut(j) {
                f.couleur = BLANC;
            }
        }
    } else if (simplifie & CODE_I) == CODE_I {
        *nombre_cube += 1;
        if let Some(f) = n.child_mut(0) {
            f.couleur = CODE_I;
        }
        for j in [2usize, 4, 6] {
            if let Some(f) = n.child_mut(j) {
                f.couleur = BLANC;
            }
        }
    }
}

/// `arbre_octree::complique` : descend un noeud NOIR jusqu'à la profondeur max
/// (le noeud devient GRIS et ses fils NOIR, récursivement). BLANC et codes demi-cubes :
/// rien (aucun `case` pour les codes dans le `switch` C++).
pub fn complique_noeud(dim: &[Point; MAX_PROF + 1], profondeur: usize, n: &mut Noeud) {
    if n.couleur == BLANC {
        // Rien.
    } else if n.couleur == GRIS {
        if (n.niveau as usize) < profondeur {
            for i in 0..MAX {
                if let Some(f) = n.child_mut(i) {
                    complique_noeud(dim, profondeur, f);
                }
            }
        }
    } else if n.couleur == NOIR {
        if (n.niveau as usize) < profondeur {
            n.couleur = GRIS;
            fils_noeud(dim, n);
            for i in 0..MAX {
                if let Some(f) = n.child_mut(i) {
                    f.couleur = NOIR;
                    complique_noeud(dim, profondeur, f);
                }
            }
        }
    }
    // Codes demi-cubes : rien (comme le C++).
}

/// `arbre_octree::dupliquer` : copie le contenu de `src` dans `dst`.
///
/// Fidèle au C++ : la couleur est copiée telle quelle (un code demi-cube est donc copié
/// sur le noeud lui-même), mais si `src` est GRIS, les fils porteurs d'un code tombent
/// dans la branche `else` du C++ et deviennent BLANC dans la copie (les codes des fils
/// ne sont pas préservés).
pub fn dupliquer(dim: &[Point; MAX_PROF + 1], src: &Noeud, dst: &mut Noeud) {
    dst.couleur = src.couleur;
    if src.couleur == GRIS {
        fils_noeud(dim, dst);
        for i in 0..MAX {
            let cf = src.couleur_fils(i);
            if cf == GRIS {
                if let (Some(s), Some(d)) = (src.child(i), dst.child_mut(i)) {
                    dupliquer(dim, s, d);
                }
            } else if cf == NOIR {
                if let Some(d) = dst.child_mut(i) {
                    d.couleur = NOIR;
                }
            } else {
                // BLANC, ou code demi-cube : branche `else` du C++ -> BLANC.
                if let Some(d) = dst.child_mut(i) {
                    d.couleur = BLANC;
                }
            }
        }
    }
}

/// `arbre_octree::union_arbre` : n3 = n1 UNION n2.
///
/// Fidèle au C++ y compris pour les codes demi-cubes : un noeud porteur d'un code qui
/// arrive dans la branche « les deux GRIS » y est traité comme un GRIS ; comme il n'a pas
/// de fils, `child` renvoie None et la récursion est ignorée (le C++ déréférencerait un
/// pointeur nul).
pub fn union_arbre(dim: &[Point; MAX_PROF + 1], n1: &Noeud, n2: &Noeud, n3: &mut Noeud) {
    if n1.couleur == NOIR {
        n3.couleur = NOIR;
    } else if n2.couleur == NOIR {
        n3.couleur = NOIR;
    } else if n1.couleur == BLANC {
        dupliquer(dim, n2, n3);
    } else if n2.couleur == BLANC {
        dupliquer(dim, n1, n3);
    } else {
        // C++ : « Noeud 1 et 2 GRIS » (en pratique toute couleur non BLANC/NOIR).
        n3.couleur = GRIS;
        fils_noeud(dim, n3);
        let mut tout_noir = true;
        for i in 0..MAX {
            if let (Some(a), Some(b), Some(c)) = (n1.child(i), n2.child(i), n3.child_mut(i)) {
                union_arbre(dim, a, b, c);
            }
            if n3.couleur_fils(i) != NOIR {
                tout_noir = false;
            }
        }
        if tout_noir {
            n3.done_fils();
            n3.couleur = NOIR;
        }
    }
}

/// `arbre_octree::inter_arbre` : n3 = n1 INTER n2. Le C++ octree boucle bien sur les
/// 8 fils (contrairement au bug du quadtree, qui bouclait sur 8 avec MAX = 4).
///
/// Comme le C++, deux noeuds de même couleur (y compris deux codes identiques) donnent
/// NOIR, et un code face à un GRIS donne une copie de l'autre noeud.
pub fn inter_arbre(dim: &[Point; MAX_PROF + 1], n1: &Noeud, n2: &Noeud, n3: &mut Noeud) {
    if n1.couleur == GRIS && n2.couleur == GRIS {
        n3.couleur = GRIS;
        fils_noeud(dim, n3);
        let mut tout_blanc = true;
        for i in 0..MAX {
            if let (Some(a), Some(b), Some(c)) = (n1.child(i), n2.child(i), n3.child_mut(i)) {
                inter_arbre(dim, a, b, c);
            }
            if n3.couleur_fils(i) != BLANC {
                tout_blanc = false;
            }
        }
        if tout_blanc {
            // Le C++ ne libère pas les fils ici ; sans effet observable (un noeud BLANC
            // est traité comme une feuille partout), on les libère (comme quadtree.rs).
            n3.couleur = BLANC;
            n3.done_fils();
        }
    } else if n1.couleur == BLANC || n2.couleur == BLANC {
        n3.couleur = BLANC;
    } else if n1.couleur == n2.couleur {
        n3.couleur = NOIR;
    } else if n1.couleur == GRIS {
        dupliquer(dim, n1, n3);
    } else {
        dupliquer(dim, n2, n3);
    }
}

/// `arbre_octree::difference_arbre` : n3 = n1 - n2.
pub fn difference_arbre(dim: &[Point; MAX_PROF + 1], n1: &Noeud, n2: &Noeud, n3: &mut Noeud) {
    if n1.couleur == BLANC {
        n3.couleur = BLANC;
    } else if n2.couleur == BLANC {
        if n1.couleur == NOIR {
            n3.couleur = NOIR;
        } else {
            // n1 GRIS (ou code demi-cube : dupliquer copie la couleur telle quelle).
            dupliquer(dim, n1, n3);
        }
    } else if n1.couleur == GRIS || n2.couleur == GRIS {
        n3.couleur = GRIS;
        fils_noeud(dim, n3);
        let mut tout_blanc = true;
        for i in 0..MAX {
            if n1.couleur == NOIR {
                if let (Some(b), Some(c)) = (n2.child(i), n3.child_mut(i)) {
                    difference_arbre(dim, n1, b, c);
                }
            } else if n2.couleur == NOIR {
                if let (Some(a), Some(c)) = (n1.child(i), n3.child_mut(i)) {
                    difference_arbre(dim, a, n2, c);
                }
            } else if let (Some(a), Some(b), Some(c)) = (n1.child(i), n2.child(i), n3.child_mut(i))
            {
                // Tous les deux gris.
                difference_arbre(dim, a, b, c);
            }
            if n3.couleur_fils(i) != BLANC {
                tout_blanc = false;
            }
        }
        if tout_blanc {
            n3.couleur = BLANC;
            n3.done_fils();
        }
    } else {
        // Tous les deux NOIR (ou codes) : la différence est vide.
        n3.couleur = BLANC;
    }
}

/// `arbre_octree::test_nouveau` : descend depuis `courant` et retourne true si le point
/// est dans une cellule NOIRE. Un noeud porteur d'un code demi-cube est traité comme
/// NOIR (le `switch` C++ n'a aucun `case` pour ces valeurs : boucle infinie ; or le fils
/// porteur d'un code est toujours dans le masque, donc NOIR).
pub fn test_nouveau(profondeur: usize, courant: &Noeud, p: Point) -> bool {
    let mut n = courant;
    while (n.niveau as usize) <= profondeur {
        if n.couleur == NOIR {
            return true;
        } else if n.couleur == BLANC {
            return false;
        } else if n.couleur == GRIS {
            match n.child(n.fils_index(p)) {
                Some(suiv) => n = suiv,
                None => return false,
            }
        } else {
            // Code demi-cube : voir la doc de la fonction.
            return true;
        }
    }
    false
}

/// `arbre_octree::calcul_volume_arbre` : ajoute à `volume` le volume des feuilles NOIRES
/// du sous-arbre. Les codes demi-cubes ne contribuent pas (le `switch` C++ n'a pas de
/// `case` pour eux).
pub fn calcul_volume_arbre(dim: &[Point; MAX_PROF + 1], courant: &Noeud, volume: &mut f32) {
    if courant.couleur == NOIR {
        let d = dim[courant.niveau as usize];
        *volume += d.x * d.y * d.z;
    } else if courant.couleur == GRIS {
        for i in 0..MAX {
            if let Some(f) = courant.child(i) {
                calcul_volume_arbre(dim, f, volume);
            }
        }
    }
    // BLANC et codes demi-cubes : rien.
}

/// Coordonnée de `p` le long de `axe` (0 = X, 1 = Y, 2 = Z) — `coordonnee` en C++.
fn coordonnee(p: Point, axe: usize) -> f32 {
    match axe {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}

/// Parcours récursif utilisé par [`ArbreOctree::coupe`] (`coupe_noeud` en C++).
///
/// `src` : noeud de l'arbre d'origine (ou son ancêtre NOIR) ; `dst` : noeud correspondant
/// du nouvel arbre ; `couleur` : couleur effective de `dst` dans l'arbre d'origine
/// (BLANC, NOIR ou GRIS) ; `axe` : 0 = X, 1 = Y, 2 = Z ; `k` : indice de la tranche le
/// long de l'axe ; `cmin` : coordonnée du coin minimal du cube racine le long de l'axe ;
/// `cellule` : côté d'une plus petite cellule le long de l'axe.
///
/// Les codes demi-cubes sont gérés exactement comme le C++ : les fils du masque d'un code
/// sont NOIRS, et un code retrouvé dans les couleurs effectives est converti en NOIR.
#[allow(clippy::too_many_arguments)]
pub fn coupe_noeud(
    dim: &[Point; MAX_PROF + 1],
    profondeur: usize,
    src: &Noeud,
    dst: &mut Noeud,
    couleur: i32,
    axe: usize,
    k: i32,
    cmin: f32,
    cellule: f32,
) {
    if couleur == BLANC {
        dst.couleur = BLANC;
        return;
    }
    if dst.niveau as usize >= profondeur {
        dst.couleur = NOIR; // plus petite cellule de la tranche
        return;
    }

    // Couleur effective des 8 fils : fils d'un cube NOIR = NOIR ;
    // demi-cube (C..I de simplifie_plus) = les fils de son masque sont NOIRS.
    let mut eff = [0i32; MAX];
    for i in 0..MAX {
        eff[i] = if couleur == NOIR {
            NOIR
        } else {
            src.couleur_fils(i)
        };
    }
    if couleur == GRIS {
        for i in 0..MAX {
            let c = src.couleur_fils(i);
            if is_code(c) {
                for j in 0..MAX {
                    if (c >> j) & 1 == 1 {
                        eff[j] = NOIR;
                    }
                }
            }
        }
        for i in 0..MAX {
            if is_code(eff[i]) {
                eff[i] = NOIR;
            }
        }
    }

    dst.couleur = GRIS;
    fils_noeud(dim, dst);
    let mut tout_blanc = true;
    for i in 0..MAX {
        // Indices [a, a + taille[ des plus petites cellules couvertes par le fils,
        // le long de l'axe.
        let (f_niveau, f_centre) = match dst.child(i) {
            Some(f) => (f.niveau, f.centre),
            None => continue,
        };
        let taille = puissance(2, (profondeur - f_niveau as usize) as u32);
        let a = ((coordonnee(f_centre, axe) - cmin) / cellule - taille as f32 / 2.0 + 0.5).floor()
            as i32;
        if k < a || k >= a + taille {
            // Hors de la tranche.
            if let Some(f) = dst.child_mut(i) {
                f.couleur = BLANC;
            }
            continue;
        }
        let child_src = if eff[i] == GRIS { src.child(i) } else { Some(src) };
        if let (Some(s), Some(f)) = (child_src, dst.child_mut(i)) {
            coupe_noeud(dim, profondeur, s, f, eff[i], axe, k, cmin, cellule);
        }
        if dst.couleur_fils(i) != BLANC {
            tout_blanc = false;
        }
    }
    if tout_blanc {
        dst.done_fils();
        dst.couleur = BLANC;
    }
}

/// Parcours récursif utilisé par [`ArbreOctree::section`] (`section_noeud` en C++).
///
/// `src` : noeud de l'arbre d'origine (ou son ancêtre NOIR) ; `dst` : noeud correspondant
/// du nouvel arbre ; `couleur` : couleur effective de `dst` dans l'arbre d'origine ;
/// `axe` : 0 = X, 1 = Y, 2 = Z ; `limite` : coordonnée du plan de section le long de
/// l'axe ; `sens` : 0 = côté - (coordonnée <= limite), 1 = côté + (>= limite).
///
/// Toute cellule entière du côté gardé est conservée telle quelle (pas de subdivision) ;
/// seules les cellules coupées par le plan sont descendues jusqu'à la profondeur. Gestion
/// des codes demi-cubes identique à [`coupe_noeud`].
#[allow(clippy::too_many_arguments)]
pub fn section_noeud(
    dim: &[Point; MAX_PROF + 1],
    profondeur: usize,
    src: &Noeud,
    dst: &mut Noeud,
    couleur: i32,
    axe: usize,
    limite: f32,
    sens: i32,
) {
    if couleur == BLANC {
        dst.couleur = BLANC;
        return;
    }

    // Cellule de dst le long de l'axe : [c_dst - h_dst, c_dst + h_dst].
    let c_dst = coordonnee(dst.centre, axe);
    let h_dst = coordonnee(dim[dst.niveau as usize], axe) / 2.0;
    let (tout_garde, tout_perdu) = if sens == 0 {
        // Côté - : on garde coordonnée <= limite.
        (c_dst + h_dst <= limite, c_dst - h_dst > limite)
    } else {
        // Côté + : on garde coordonnée >= limite.
        (c_dst - h_dst >= limite, c_dst + h_dst < limite)
    };
    if tout_garde {
        if couleur == GRIS {
            dupliquer(dim, src, dst); // cellule entière du côté gardé : sous-arbre copié tel quel
        } else {
            dst.couleur = NOIR; // cellule NOIR entière du côté gardé
        }
        return;
    }
    if tout_perdu {
        dst.couleur = BLANC; // hors du demi-espace
        return;
    }
    if dst.niveau as usize >= profondeur {
        // Cellule finale coupée par le plan : on garde selon son centre.
        dst.couleur = if sens == 0 {
            if c_dst <= limite {
                NOIR
            } else {
                BLANC
            }
        } else if c_dst >= limite {
            NOIR
        } else {
            BLANC
        };
        return;
    }

    // Le plan coupe la cellule : même calcul des couleurs effectives que coupe_noeud().
    let mut eff = [0i32; MAX];
    for i in 0..MAX {
        eff[i] = if couleur == NOIR {
            NOIR
        } else {
            src.couleur_fils(i)
        };
    }
    if couleur == GRIS {
        for i in 0..MAX {
            let c = src.couleur_fils(i);
            if is_code(c) {
                for j in 0..MAX {
                    if (c >> j) & 1 == 1 {
                        eff[j] = NOIR;
                    }
                }
            }
        }
        for i in 0..MAX {
            if is_code(eff[i]) {
                eff[i] = NOIR;
            }
        }
    }

    dst.couleur = GRIS;
    fils_noeud(dim, dst);
    let mut tout_blanc = true;
    for i in 0..MAX {
        let child_src = if eff[i] == GRIS { src.child(i) } else { Some(src) };
        if let (Some(s), Some(f)) = (child_src, dst.child_mut(i)) {
            section_noeud(dim, profondeur, s, f, eff[i], axe, limite, sens);
        }
        if dst.couleur_fils(i) != BLANC {
            tout_blanc = false;
        }
    }
    if tout_blanc {
        dst.done_fils();
        dst.couleur = BLANC;
    }
}

/// Parcours récursif utilisé par [`ArbreOctree::obtenir_voisins`] (`collecter_voisins`
/// en C++) : ajoute dans `voisins` les feuilles qui partagent une face (surface > 0)
/// avec le cube [smin, smax] du noeud source.
///
/// Pour chaque cube visité, on calcule sur chaque axe le recouvrement avec le cube
/// source : négatif = cubes séparés (on élage toute la branche), ~0 = cubes qui se
/// touchent, > 0 = cubes qui se chevauchent. Un voisin par une face touche sur 1 axe et
/// se chevauche sur les 2 autres (un contact par une arête ou un coin seul n'est pas
/// retenu). `eps` est la tolérance numérique sur les flottants. Comme le C++, tous les
/// types de feuilles sont retournés (BLANC, NOIR, codes) : l'appelant filtre.
pub fn collecter_voisins<'a>(
    dim: &[Point; MAX_PROF + 1],
    courant: &'a Noeud,
    source: &Noeud,
    smin: &[f32; 3],
    smax: &[f32; 3],
    eps: f32,
    voisins: &mut Vec<&'a Noeud>,
) {
    let d = dim[courant.niveau as usize];
    let cmin = [
        courant.centre.x - d.x / 2.0,
        courant.centre.y - d.y / 2.0,
        courant.centre.z - d.z / 2.0,
    ];
    let cmax = [
        courant.centre.x + d.x / 2.0,
        courant.centre.y + d.y / 2.0,
        courant.centre.z + d.z / 2.0,
    ];

    // Recouvrement sur chaque axe (négatif = les cubes sont séparés).
    let mut ov = [0.0f32; 3];
    for k in 0..3 {
        ov[k] = smax[k].min(cmax[k]) - smin[k].max(cmin[k]);
        if ov[k] < -eps {
            return; // trop loin : on élage toute la branche
        }
    }

    if courant.couleur == GRIS {
        // Cube subdivisé : on cherche les voisins parmi ses 8 fils.
        for i in 0..MAX {
            if let Some(f) = courant.child(i) {
                collecter_voisins(dim, f, source, smin, smax, eps, voisins);
            }
        }
        return;
    }

    if std::ptr::eq(courant, source) {
        return; // un noeud n'est pas son propre voisin
    }

    // Voisin par une face : contact sur 1 axe, recouvrement sur les 2 autres.
    let mut touche = 0;
    let mut chevauche = 0;
    for k in 0..3 {
        if ov[k].abs() <= eps {
            touche += 1;
        } else if ov[k] > eps {
            chevauche += 1;
        }
    }
    if touche == 1 && chevauche == 2 {
        voisins.push(courant);
    }
}

/// Arbre octree (`arbre_octree` en C++).
#[derive(Clone, Debug)]
pub struct ArbreOctree {
    /// Niveau des plus petites cellules.
    pub profondeur: usize,
    /// Centre du cube racine.
    pub centre: Point,
    /// dimension[n] = taille (x, y, z) d'un cube de niveau n (racine = 0), divisée par 2
    /// à chaque niveau ; MAX_PROF + 1 cases (niveaux 0..=MAX_PROF), comme le C++.
    pub dimension: [Point; MAX_PROF + 1],
    /// Racine de l'arbre.
    pub arbre: Noeud,
    /// Cubes comptés lors d'une simplification étendue / écriture (64 bits).
    pub nombre_cube: i64,
    /// OCTREE_OK, ou code de la dernière erreur (OCTREE_ERR_...).
    pub erreur: i32,
}

impl ArbreOctree {
    /// Constructeur (`arbre_octree::arbre_octree`). `profondeur` hors de
    /// [0, MAX_PROF] est ramenée dans l'intervalle et `erreur` vaut
    /// [`OCTREE_ERR_PROFONDEUR`] (le C++ affiche le message et continue, sans exit()).
    /// La racine est un noeud BLANC de niveau 0.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        x: f32,
        y: f32,
        z: f32,
        cotex: f32,
        cotey: f32,
        cotez: f32,
        profondeur: i32,
    ) -> Self {
        let mut erreur = OCTREE_OK;
        let mut prof = profondeur;
        if prof < 0 || prof > MAX_PROF as i32 {
            eprintln!("Profondeur d'arbre {} invalide (0 a {}) ", prof, MAX_PROF);
            erreur = OCTREE_ERR_PROFONDEUR;
            prof = if prof < 0 { 0 } else { MAX_PROF as i32 };
        }
        let profondeur = prof as usize;
        // dimension[n] = taille d'un cube au niveau n : on divise par 2 à chaque niveau.
        let mut dimension = [Point::default(); MAX_PROF + 1];
        dimension[0] = Point::new(cotex, cotey, cotez);
        for i in 1..=MAX_PROF {
            dimension[i] = Point::new(
                dimension[i - 1].x / 2.0,
                dimension[i - 1].y / 2.0,
                dimension[i - 1].z / 2.0,
            );
        }
        let centre = Point::new(x, y, z);
        Self {
            profondeur,
            centre,
            dimension,
            arbre: Noeud::new(centre, 0, BLANC),
            nombre_cube: 0,
            erreur,
        }
    }

    /// Insertion d'un point (`nouveau_noeud`) : marque NOIR la plus petite cellule
    /// contenant le point, en subdivisant les cubes BLANC rencontrés (BLANC -> GRIS),
    /// puis fusionne en remontant les pères dont les 8 fils sont NOIR. Voir
    /// [`insert_rec`] pour l'équivalence avec la boucle `lien[]` du C++.
    pub fn nouveau_noeud(&mut self, p: Point) {
        insert_rec(&self.dimension, self.profondeur, &mut self.arbre, p);
    }

    /// Regroupe les 8 fils NOIR (`simplifie`, appliqué à la racine).
    pub fn simplifie(&mut self) {
        simplifie_noeud(&mut self.arbre);
    }

    /// Simplification étendue en demi-cubes (`simplifie_plus`, appliqué à la racine) :
    /// réinitialise `nombre_cube` puis compte les fusions (le `printf` du C++ n'est pas
    /// porté).
    pub fn simplifie_plus(&mut self) {
        self.nombre_cube = 0;
        simplifie_noeud_plus(&mut self.arbre, &mut self.nombre_cube);
    }

    /// Descend les noeuds NOIR jusqu'à la profondeur max (`complique`, appliqué à la
    /// racine).
    pub fn complique(&mut self) {
        complique_noeud(&self.dimension, self.profondeur, &mut self.arbre);
    }

    /// Appartient le point à l'arbre ? (`test_nouveau_point`, depuis la racine).
    pub fn test_nouveau_point(&self, p: Point) -> bool {
        test_nouveau(self.profondeur, &self.arbre, p)
    }

    /// Volume total des feuilles NOIRES (`calcul_volume` ; les `printf` du C++ ne sont
    /// pas portés).
    pub fn calcul_volume(&self) -> f32 {
        let mut volume = 0.0;
        calcul_volume_arbre(&self.dimension, &self.arbre, &mut volume);
        volume
    }

    /// Rend tout le cube plein : la racine devient NOIRE sans fils (`remplir`).
    pub fn remplir(&mut self) {
        self.arbre.done_fils();
        self.arbre.couleur = NOIR;
    }

    /// Marque NOIRES toutes les cellules dont le centre est dans la boite [pmin, pmax]
    /// (`ajouter_boite`). On calcule directement les indices de cellules concernées sur
    /// chaque axe (au lieu de balayer toutes les cellules de l'arbre).
    pub fn ajouter_boite(&mut self, pmin: Point, pmax: Point) {
        let pas = self.dimension[self.profondeur];
        let n = puissance(2, self.profondeur as u32); // nombre de cellules par côté : 2^profondeur

        // Centre de la cellule (0,0,0) = coin minimal du cube racine + une demi-cellule.
        let origine = Point::new(
            self.centre.x - self.dimension[0].x / 2.0 + pas.x / 2.0,
            self.centre.y - self.dimension[0].y / 2.0 + pas.y / 2.0,
            self.centre.z - self.dimension[0].z / 2.0 + pas.z / 2.0,
        );

        // Indices min/max des cellules dont le centre est dans la boite, limités au cube.
        let i0 = (((pmin.x - origine.x) / pas.x).ceil() as i32).max(0);
        let i1 = (((pmax.x - origine.x) / pas.x).floor() as i32).min(n - 1);
        let j0 = (((pmin.y - origine.y) / pas.y).ceil() as i32).max(0);
        let j1 = (((pmax.y - origine.y) / pas.y).floor() as i32).min(n - 1);
        let k0 = (((pmin.z - origine.z) / pas.z).ceil() as i32).max(0);
        let k1 = (((pmax.z - origine.z) / pas.z).floor() as i32).min(n - 1);

        for i in i0..=i1 {
            for j in j0..=j1 {
                for k in k0..=k1 {
                    let p = Point::new(
                        origine.x + i as f32 * pas.x,
                        origine.y + j as f32 * pas.y,
                        origine.z + k as f32 * pas.z,
                    );
                    self.nouveau_noeud(p);
                }
            }
        }
    }

    /// Marque NOIRES toutes les cellules traversées par le segment [a, b]
    /// (`ajouter_segment`). Parcours de grille 3D (type DDA) : on part de la cellule de
    /// `a` et, à chaque étape, on passe dans la cellule voisine (par une face) que le
    /// segment atteint en premier, jusqu'à la cellule de `b`. Deux cellules consécutives
    /// se touchent donc toujours par une face : aucun trou.
    pub fn ajouter_segment(&mut self, a: Point, b: Point) {
        const INFINI: f32 = 1.0e30;
        let pas = self.dimension[self.profondeur];
        let n = puissance(2, self.profondeur as u32); // nombre de cellules par côté
        let cmin = Point::new(
            self.centre.x - self.dimension[0].x / 2.0,
            self.centre.y - self.dimension[0].y / 2.0,
            self.centre.z - self.dimension[0].z / 2.0,
        );

        // Coordonnées des extrémités en unités de cellule, dans [0, n].
        let pa = [
            (a.x - cmin.x) / pas.x,
            (a.y - cmin.y) / pas.y,
            (a.z - cmin.z) / pas.z,
        ];
        let d = [
            (b.x - cmin.x) / pas.x - pa[0],
            (b.y - cmin.y) / pas.y - pa[1],
            (b.z - cmin.z) / pas.z - pa[2],
        ];

        // Indice de la cellule de départ et de la cellule d'arrivée (limités au cube).
        let mut idx = [0i32; 3];
        let mut fin = [0i32; 3];
        for k in 0..3 {
            idx[k] = (pa[k].floor() as i32).clamp(0, n - 1);
            fin[k] = ((pa[k] + d[k]).floor() as i32).clamp(0, n - 1);
        }

        // Pour chaque axe : sens de déplacement, paramètre t (0 à 1 le long du segment)
        // auquel on franchit la prochaine face, et variation de t pour une cellule entière.
        let mut sens = [0i32; 3];
        let mut tmax = [0.0f32; 3];
        let mut tdelta = [0.0f32; 3];
        let mut etapes = 0i32;
        for k in 0..3 {
            sens[k] = if fin[k] > idx[k] {
                1
            } else if fin[k] < idx[k] {
                -1
            } else {
                0
            };
            etapes += (fin[k] - idx[k]).abs();
            if d[k] != 0.0 {
                let dep = if sens[k] >= 0 {
                    (idx[k] + 1) as f32 - pa[k]
                } else {
                    pa[k] - idx[k] as f32
                };
                tmax[k] = dep / d[k].abs();
                tdelta[k] = 1.0 / d[k].abs();
            } else {
                tmax[k] = INFINI;
                tdelta[k] = INFINI;
            }
        }

        // On fait exactement `etapes` pas : un par changement de cellule nécessaire, ce
        // qui garantit d'arriver à la cellule finale même avec les arrondis.
        let mut e = 0;
        while e <= etapes {
            // Centre de la cellule courante.
            let p = Point::new(
                cmin.x + (idx[0] as f32 + 0.5) * pas.x,
                cmin.y + (idx[1] as f32 + 0.5) * pas.y,
                cmin.z + (idx[2] as f32 + 0.5) * pas.z,
            );
            self.nouveau_noeud(p);

            if e == etapes {
                break;
            }

            // Axe dont la prochaine face est atteinte en premier, parmi ceux où il
            // reste du chemin à faire.
            let mut axe: i32 = -1;
            for k in 0..3 {
                if idx[k] != fin[k] && (axe < 0 || tmax[k] < tmax[axe as usize]) {
                    axe = k as i32;
                }
            }
            if axe < 0 {
                break; // impossible : `etapes` garantit qu'il reste un axe à parcourir
            }
            let ax = axe as usize;
            idx[ax] += sens[ax];
            tmax[ax] += tdelta[ax];
            e += 1;
        }
    }

    /// Union de deux arbres (`addition`). None si les dimensions diffèrent.
    pub fn addition(&self, autre: &ArbreOctree) -> Option<ArbreOctree> {
        self.combine(autre, union_arbre)
    }

    /// Intersection de deux arbres (`intersection`). None si les dimensions diffèrent.
    pub fn intersection(&self, autre: &ArbreOctree) -> Option<ArbreOctree> {
        self.combine(autre, inter_arbre)
    }

    /// Différence de deux arbres (`soustraction`). None si les dimensions diffèrent.
    pub fn soustraction(&self, autre: &ArbreOctree) -> Option<ArbreOctree> {
        self.combine(autre, difference_arbre)
    }

    /// Facteur commun des opérations booléennes : vérifie les dimensions, crée l'arbre
    /// résultat (même centre, mêmes dimensions, même profondeur) et applique `op`.
    fn combine(
        &self,
        autre: &ArbreOctree,
        op: fn(&[Point; MAX_PROF + 1], &Noeud, &Noeud, &mut Noeud),
    ) -> Option<ArbreOctree> {
        if self.dimension[0].x != autre.dimension[0].x
            || self.dimension[0].y != autre.dimension[0].y
            || self.dimension[0].z != autre.dimension[0].z
        {
            eprintln!("Erreur: les dimensions sont différentes !!!");
            return None;
        }
        let mut m = ArbreOctree::new(
            self.centre.x,
            self.centre.y,
            self.centre.z,
            self.dimension[0].x,
            self.dimension[0].y,
            self.dimension[0].z,
            self.profondeur as i32,
        );
        op(&self.dimension, &self.arbre, &autre.arbre, &mut m.arbre);
        Some(m)
    }

    /// Coupe : nouvel arbre (même racine, même profondeur) contenant les cellules NOIRES
    /// de la tranche perpendiculaire à l'axe `axe` (0 = X, 1 = Y, 2 = Z) qui contient
    /// `position`. Épaisseur de la tranche = côté du plus petit cube élémentaire (niveau
    /// `profondeur`). Une position hors de l'arbre est ramenée à la première / dernière
    /// tranche. Un `axe` hors de [0, 2] donne un arbre vide (`coupe` en C++).
    pub fn coupe(&self, axe: usize, position: f32) -> ArbreOctree {
        let mut m = ArbreOctree::new(
            self.centre.x,
            self.centre.y,
            self.centre.z,
            self.dimension[0].x,
            self.dimension[0].y,
            self.dimension[0].z,
            self.profondeur as i32,
        );
        if axe > 2 {
            return m; // arbre vide (C++ : axe < 0 || axe > 2)
        }
        let n = puissance(2, self.profondeur as u32);
        let cmin = coordonnee(self.centre, axe) - coordonnee(self.dimension[0], axe) / 2.0;
        let cellule = coordonnee(self.dimension[self.profondeur], axe);
        let mut k = ((position - cmin) / cellule).floor() as i32;
        if k < 0 {
            k = 0;
        }
        if k > n - 1 {
            k = n - 1;
        }
        coupe_noeud(
            &self.dimension,
            self.profondeur,
            &self.arbre,
            &mut m.arbre,
            self.arbre.couleur,
            axe,
            k,
            cmin,
            cellule,
        );
        m
    }

    /// Section : nouvel arbre (même racine, même profondeur) contenant les cellules
    /// NOIRES situées d'un seul côté du plan perpendiculaire à l'axe `axe`
    /// (0 = X, 1 = Y, 2 = Z) passant par `position` : `sens` = 0 -> côté -
    /// (coordonnée <= position), non nul -> côté + (>= position). Toute cellule entière
    /// du côté gardé est conservée telle quelle (pas de subdivision) ; seules les
    /// cellules coupées par le plan sont descendues jusqu'à la profondeur. Une position
    /// hors de l'arbre donne un arbre plein (sens du côté hors arbre) ou vide
    /// (`section` en C++).
    pub fn section(&self, axe: usize, position: f32, sens: i32) -> ArbreOctree {
        let mut m = ArbreOctree::new(
            self.centre.x,
            self.centre.y,
            self.centre.z,
            self.dimension[0].x,
            self.dimension[0].y,
            self.dimension[0].z,
            self.profondeur as i32,
        );
        if axe > 2 {
            return m; // arbre vide (C++ : axe < 0 || axe > 2)
        }
        section_noeud(
            &self.dimension,
            self.profondeur,
            &self.arbre,
            &mut m.arbre,
            self.arbre.couleur,
            axe,
            position,
            if sens != 0 { 1 } else { 0 },
        );
        m
    }

    /// Feuille de l'arbre contenant le point (utilisé par A*, `trouver_noeud_contient`) :
    /// descend de la racine en suivant à chaque noeud GRIS le fils qui contient le point,
    /// jusqu'à une feuille (BLANCHE, NOIRE ou porteuse d'un code). Retourne None si le
    /// point est hors du cube racine.
    pub fn trouver_noeud_contient(&self, p: Point) -> Option<&Noeud> {
        // Test d'appartenance au cube racine : distance au centre <= demi-côté, sur chaque axe.
        if (p.x - self.centre.x).abs() > self.dimension[0].x / 2.0
            || (p.y - self.centre.y).abs() > self.dimension[0].y / 2.0
            || (p.z - self.centre.z).abs() > self.dimension[0].z / 2.0
        {
            return None;
        }
        let mut n = &self.arbre;
        while n.couleur == GRIS {
            // Une feuille n'est jamais GRISE : la boucle se termine.
            match n.child(n.fils_index(p)) {
                Some(suiv) => n = suiv,
                None => break,
            }
        }
        Some(n)
    }

    /// Voisins d'un noeud (utilisé par A*, `obtenir_voisins`) : feuilles partageant une
    /// face avec le cube du noeud `node` (6-connexité), qui doit appartenir à cet arbre
    /// (typiquement obtenu par [`ArbreOctree::trouver_noeud_contient`]).
    ///
    /// Différence avec le C++ : au lieu de pointeurs `noeud*` dans l'arbre, on renvoie
    /// des références `&Noeud` empruntées à `&self`. Le résultat peut contenir des cubes
    /// de tailles différentes et de toutes couleurs (l'appelant filtre).
    pub fn obtenir_voisins<'a>(&'a self, node: &Noeud) -> Vec<&'a Noeud> {
        let mut voisins = Vec::new();
        let dim = self.dimension[node.niveau as usize];
        let smin = [
            node.centre.x - dim.x / 2.0,
            node.centre.y - dim.y / 2.0,
            node.centre.z - dim.z / 2.0,
        ];
        let smax = [
            node.centre.x + dim.x / 2.0,
            node.centre.y + dim.y / 2.0,
            node.centre.z + dim.z / 2.0,
        ];

        // Tolérance numérique = 1/1000 de la plus petite cellule, sans descendre sous
        // l'erreur d'arrondi des float (relative au cube racine) aux grandes profondeurs.
        let dprof = self.dimension[self.profondeur];
        let mut eps = 1.0e-3f32 * dprof.x.min(dprof.y.min(dprof.z));
        eps = eps.max(
            1.0e-6f32 * self.dimension[0].x.max(self.dimension[0].y.max(self.dimension[0].z)),
        );

        collecter_voisins(
            &self.dimension,
            &self.arbre,
            node,
            &smin,
            &smax,
            eps,
            &mut voisins,
        );
        voisins
    }
}
