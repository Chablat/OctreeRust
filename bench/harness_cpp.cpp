// harness_cpp.cpp — Harnais de reference C++ pour la validation croisee du port Rust
// (OctreeRust). Compile avec MSVC /O2 (voir build_harness_cpp.bat) a partir des sources
// originales : robot_octree.cpp, recherche_octree.cpp et OctreeView.h (header-only).
//
// Le harnais construit des arbres de test DETERMINISTES a coordonnees dyadiques (exactes
// en float) : les deux implementations prennent les memes decisions et doivent produire
// des resultats identiques au bit pres. Les memes arbres sont reconstruits cote Rust
// (tests/core_tests.rs) avec les memes grilles et le meme LCG entier 32 bits
// (s = s * 1664525 + 1013904223, debordement wrapping), comme dans QuadtreeRust.
//
// Sorties (ecrites dans le repertoire courant, qui doit etre tests/reference/) :
//   ref_insert.txt, t1.oct          : insertion, simplifie, complique (arbre A sans codes)
//   ref_plus.txt, t1plus.oct/.nbg   : simplifie_plus (codes demi-cubes C/D/E/F/H/I),
//                                     coupes/sections/intersections sur arbre a codes
//   ref_ops.txt                     : union / intersection / soustraction (arbres A et B)
//   ref_boites.txt                  : ajouter_boite / ajouter_segment
//   ref_coupes.txt                  : coupe / section (arbre A sans codes)
//   ref_stl.txt + ref_test.stl, ref_test.svg, ref_test_t.svg, ref_plus.stl, ref_plus.svg
//   ref_roundtrip.txt, ref_roundtrip.oct : Load(t1.oct) -> Save
//   ref_recherche.txt               : plus_grand_cube_noir / plus_grand_carre_xy_noir /
//                                     meilleur_carre_xy_noir (arbres A, B, A+ codes, vide)
//   ref_profondeur.txt              : octree_profondeur_fichier sur les fichiers produits
//   ref_profondeur_nul.txt          : cas de l'octet NUL (divergence documentee)
//
// LIMITES VOLONTAIRES (comportements C++ non comparables, documentes dans les tests Rust) :
//   - test_nouveau_point sur un arbre contenant des codes demi-cubes : le switch C++ n'a
//     aucun case pour ces valeurs -> BOUCLE INFINIE. Jamais appele ici sur un arbre a
//     codes (uniquement sur arbres sans codes et sur les RESULTATS de coupe/section,
//     qui ne contiennent pas de codes).
//   - addition (union_arbre) et soustraction (difference_arbre) sur des arbres a codes :
//     le C++ dereference change_fils() sur des feuilles (enfants == NULL) -> crash.
//     Uniquement appelees ici sur les arbres A et B sans codes. L'intersection
//     (inter_arbre) est sure avec les codes des deux cotes : comparee aussi en mode plus.
//     Ses RESULTATS peuvent toutefois contenir des codes (copies par dupliquer) :
//     la grille de test y est desactivee par la garde has_code() (idem cote Rust).
//   - plus_grand_carre_xy_noir avec une bande plus fine qu'un voxel au bord superieur
//     (k0 == nz) : lecture hors du vecteur vox en C++. Les parametres de test utilisent
//     delta_z >= taille d'une cellule, ce qui garantit k0 <= nz - 1.
//   - octree_profondeur_fichier sur un octet NUL : le C++ l'accepte (effet de bord de
//     strchr qui trouve le terminateur), le Rust le rejette -> isole dans
//     ref_profondeur_nul.txt (divergence documentee dans octree.rs).
//   - recherche_niveau_grille sur un arbre vide : le C++ retourne min(profondeur, 8)
//     (un arbre alloue a toujours une racine), le Rust retourne -1 (divergence
//     documentee dans recherche.rs). L'arbre vide n'a donc pas de ligne niveau_grille
//     dans ref_recherche.txt (test Rust dedie).
//   - operations booleennes avec dimensions differentes : le C++ affiche l'erreur mais
//     calcule quand meme, le Rust renvoie None (divergence documentee dans octree.rs) ;
//     non compare ici (test Rust dedie).

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>

#include "robot_octree.h"
#include "OctreeView.h"
#include "recherche_octree.h"

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static uint32_t fbits(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}

// Positions de coupe / section (dyadiques exactes) : dans l'arbre, aux bords, dehors.
static const float POS[] = {-2.5f, -1.5f, -0.5f, 0.0f, 0.03125f, 0.5f, 1.5f, 2.5f};
static const int NP = (int)(sizeof(POS) / sizeof(POS[0]));

// ---------------------------------------------------------------------------
// Arbres de test (strictement identiques a tests/core_tests.rs cote Rust)
// ---------------------------------------------------------------------------

// Arbre A : sphere pleine r < 1 (grille 32^3 des centres de cellules de niveau 6 dans
// [-1,1]^3) + cube plein [1.25,1.75]^3 (8^3 centres) + 3 points isoles.
// Racine : cube 4x4x4 centre en (0,0,0), profondeur 6. Toutes les coordonnees sont
// dyadiques (multiples de 2^-5) : exactes en float, decisions identiques au Rust.
static void build_tree_a(arbre_octree& t) {
    for (int i = 0; i < 32; ++i)
        for (int j = 0; j < 32; ++j)
            for (int k = 0; k < 32; ++k) {
                float x = -0.96875f + (float)i * 0.0625f;
                float y = -0.96875f + (float)j * 0.0625f;
                float z = -0.96875f + (float)k * 0.0625f;
                if (x * x + y * y + z * z < 1.0f)
                    t.nouveau_noeud(point{x, y, z});
            }
    for (int i = 0; i < 8; ++i)
        for (int j = 0; j < 8; ++j)
            for (int k = 0; k < 8; ++k) {
                float x = 1.28125f + (float)i * 0.0625f;
                float y = 1.28125f + (float)j * 0.0625f;
                float z = 1.28125f + (float)k * 0.0625f;
                t.nouveau_noeud(point{x, y, z});
            }
    t.nouveau_noeud(point{-1.5f, 1.5f, 0.25f});
    t.nouveau_noeud(point{0.125f, -1.875f, 0.0625f});
    t.nouveau_noeud(point{1.875f, -1.5f, -1.25f});
}

// Arbre B : boite pleine [-1,0]x[0,1]x[0,1] (16^3 centres) + boite pleine [0.75,1.5]^3
// (12^3 centres) + bande/cube via grille grossiere 16^3 (pas 0.25) + 4096 points
// disperses par LCG entier (memes suites des deux cotes).
static void build_tree_b(arbre_octree& t) {
    for (int i = 0; i < 16; ++i)
        for (int j = 0; j < 16; ++j)
            for (int k = 0; k < 16; ++k) {
                float x = -0.96875f + (float)i * 0.0625f;
                float y = 0.03125f + (float)j * 0.0625f;
                float z = 0.03125f + (float)k * 0.0625f;
                t.nouveau_noeud(point{x, y, z});
            }
    for (int i = 0; i < 12; ++i)
        for (int j = 0; j < 12; ++j)
            for (int k = 0; k < 12; ++k) {
                float x = 0.78125f + (float)i * 0.0625f;
                float y = 0.78125f + (float)j * 0.0625f;
                float z = 0.78125f + (float)k * 0.0625f;
                t.nouveau_noeud(point{x, y, z});
            }
    for (int i = 0; i < 16; ++i)
        for (int j = 0; j < 16; ++j)
            for (int k = 0; k < 16; ++k) {
                float x = (float)i * 0.25f - 2.0f;
                float y = (float)j * 0.25f - 2.0f;
                float z = (float)k * 0.25f - 2.0f;
                if ((x > -0.5f && x < 0.5f && y > -0.5f && y < 0.5f) ||
                    (z > 1.0f && z < 1.5f && x > 1.0f && x < 1.5f))
                    t.nouveau_noeud(point{x, y, z});
            }
    // LCG entier 32 bits identical au Rust : s = s * 1664525 + 1013904223 (wrapping).
    // Coordonnee = (s >> 8) * 2^-24 * 4 - 2 : multiplications par des puissances de 2
    // (exactes en f32) puis soustraction exacte -> meme bits des deux cotes.
    uint32_t s = 12345u;
    for (int i = 0; i < 4096; ++i) {
        float xyz[3];
        for (int k = 0; k < 3; ++k) {
            s = s * 1664525u + 1013904223u;
            xyz[k] = (float)(s >> 8) * (1.0f / 16777216.0f) * 4.0f - 2.0f;
        }
        t.nouveau_noeud(point{xyz[0], xyz[1], xyz[2]});
    }
}

// ---------------------------------------------------------------------------
// Rapport (meme format que tests/core_tests.rs cote Rust)
// ---------------------------------------------------------------------------

// Grille de test de test_nouveau_point : 8^3 centres de cellules de niveau 3 + points
// speciaux (ties sur les plans medians, coins, hors racine). Uniquement sur des arbres
// SANS codes demi-cubes (boucle infinie C++ sinon, voir en-tete).
static void dump_test_grid(const char* tag, arbre_octree& t, FILE* out) {
    fprintf(out, "%s test:", tag);
    for (int i = 0; i < 8; ++i)
        for (int j = 0; j < 8; ++j)
            for (int k = 0; k < 8; ++k) {
                float x = -2.0f + 0.5f * (float)i + 0.25f;
                float y = -2.0f + 0.5f * (float)j + 0.25f;
                float z = -2.0f + 0.5f * (float)k + 0.25f;
                fprintf(out, " %d", t.test_nouveau_point(point{x, y, z}));
            }
    static const float SP[][3] = {
        {0.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}, {-1.0f, 1.0f, 0.0f},
        {2.0f, 2.0f, 2.0f}, {-2.0f, -2.0f, -2.0f}, {3.0f, 3.0f, 3.0f}, {-3.0f, 0.0f, 0.0f},
        {0.03125f, 0.03125f, 0.03125f}, {-1.5f, 1.5f, 0.25f}, {0.125f, -1.875f, 0.0625f},
        {1.875f, -1.5f, -1.25f}, {0.0f, 0.0f, 1.96875f}, {0.0f, 0.0f, -2.03125f},
        {1.0f, 1.0f, 1.0f}, {-1.0f, -1.0f, -1.0f},
    };
    for (int i = 0; i < (int)(sizeof(SP) / sizeof(SP[0])); ++i)
        fprintf(out, " %d", t.test_nouveau_point(point{SP[i][0], SP[i][1], SP[i][2]}));
    fprintf(out, "\n");
}

// Un arbre contient-il des codes demi-cubes ? (meme parcours cote Rust). Sert a
// desactiver la grille de test sur ces arbres : test_nouveau_point C++ boucle à
// l'infini sur un code (switch sans case), et certains resultats d'operations
// (ex. intersection qui copie un code par dupliquer) peuvent en contenir.
static bool has_code(noeud* n) {
    if (!n) return false;
    if (ov::IsCode(n->couleur)) return true;
    if (n->couleur == GRIS)
        for (int i = 0; i < MAX_DIM; ++i)
            if (has_code(n->change_fils(i)))
                return true;
    return false;
}

static void dump_stats(const char* tag, arbre_octree& t, FILE* out, bool with_test) {
    size_t cells = 0, nodes = 0;
    ov::Stats(t.arbre, cells, nodes);
    int depth = ov::Depth(t.arbre, 0);
    fprintf(out, "%s cells=%zu nodes=%zu depth=%d\n", tag, cells, nodes, depth);
    for (int d = 1; d <= 8; ++d) {
        ov::Geometry G;
        float color[3] = {1.0f, 1.0f, 1.0f};
        ov::BuildGeometry(t, d, color, G);
        fprintf(out, "%s geo_d%d solid=%zu grey=%zu\n", tag, d, G.solid.size(), G.grey.size());
    }
    // calcul_volume() affiche deux lignes sur stdout (printf du C++) : sans effet sur
    // le rapport. Le volume est compare au bit pres (memes additions dans le meme ordre).
    fprintf(out, "%s vol=%08x\n", tag, fbits(t.calcul_volume()));
    if (with_test && !has_code(t.arbre))
        dump_test_grid(tag, t, out);
}

// NBG = contenu exact du fichier produit par ov::Save ("T3" + preordre), en ligne.
static void dump_nbg(const char* tag, arbre_octree& t, FILE* out) {
    const char* tmp = "harness_tmp_nbg.oct";
    ov::Save(t, std::wstring(tmp, tmp + strlen(tmp)));
    FILE* f = fopen(tmp, "rb");
    if (!f) {
        fprintf(out, "%s nbg=<ERREUR>\n", tag);
        return;
    }
    fprintf(out, "%s nbg=", tag);
    int c;
    while ((c = fgetc(f)) != EOF)
        fputc(c, out);
    fprintf(out, "\n");
    fclose(f);
    remove(tmp);
}

// Resultats de recherche (centre + cote compares au bit pres). with_niveau = false
// pour l'arbre vide (divergence documentee de recherche_niveau_grille).
static void dump_recherche(const char* tag, arbre_octree& t, FILE* out, bool with_niveau) {
    if (with_niveau)
        fprintf(out, "%s niveau_grille=%d\n", tag, recherche_niveau_grille(&t));
    point c = {0.0f, 0.0f, 0.0f};
    float cote = 0.0f;
    int ok = plus_grand_cube_noir(&t, &c, &cote);
    fprintf(out, "%s cube ok=%d centre=%08x,%08x,%08x cote=%08x\n", tag, ok,
            fbits(c.x), fbits(c.y), fbits(c.z), fbits(cote));
    // Cas 2 : bande z imposee. delta_z >= cellule (0.0625 au niveau 6) pour rester
    // dans les cas surs du C++ (pas de lecture hors bornes k0 == nz, voir en-tete).
    static const float CAS2[][2] = {
        {-1.0f, 0.25f}, {0.0f, 0.0625f}, {0.5f, 0.125f}, {1.0f, 0.5f},
        {0.0f, -0.5f},  // delta_z <= 0 : FALSE des deux cotes
        {0.0f, 0.0f},   // delta_z = 0 : FALSE
        {10.0f, 0.5f},  // bande hors de l'arbre : FALSE
        {-10.0f, 0.5f}, // bande hors de l'arbre : FALSE
    };
    for (int i = 0; i < (int)(sizeof(CAS2) / sizeof(CAS2[0])); ++i) {
        c = point{0.0f, 0.0f, 0.0f};
        cote = 0.0f;
        ok = plus_grand_carre_xy_noir(&t, CAS2[i][0], CAS2[i][1], &c, &cote);
        fprintf(out, "%s carre axez=%08x dz=%08x ok=%d centre=%08x,%08x,%08x cote=%08x\n",
                tag, fbits(CAS2[i][0]), fbits(CAS2[i][1]), ok,
                fbits(c.x), fbits(c.y), fbits(c.z), fbits(cote));
    }
    // Cas 3 : position de bande automatique.
    static const float DZ3[] = {0.0625f, 0.125f, 0.25f, 0.5f, 1.0f, 4.0f, 8.0f, -1.0f, 0.0f};
    for (int i = 0; i < (int)(sizeof(DZ3) / sizeof(DZ3[0])); ++i) {
        c = point{0.0f, 0.0f, 0.0f};
        cote = 0.0f;
        ok = meilleur_carre_xy_noir(&t, DZ3[i], &c, &cote);
        fprintf(out, "%s meilleur dz=%08x ok=%d centre=%08x,%08x,%08x cote=%08x\n",
                tag, fbits(DZ3[i]), ok, fbits(c.x), fbits(c.y), fbits(c.z), fbits(cote));
    }
}

// Camera SVG fixee en dur, IDENTIQUE cote Rust (tests/core_tests.rs) : projection
// orthographique le long de z, mv = translation (0,0,-10), mvp = diag(0.25, 0.25, 0, 1).
// Toutes les valeurs sont dyadiques exactes ; les seuls calculs non exacts (sqrt,
// divisions IEEE) sont correctly rounded des deux cotes.
static ov::SvgCam make_test_cam() {
    ov::SvgCam cam;
    const float mv[16] = {1.0f, 0.0f, 0.0f, 0.0f,
                          0.0f, 1.0f, 0.0f, 0.0f,
                          0.0f, 0.0f, 1.0f, 0.0f,
                          0.0f, 0.0f, -10.0f, 1.0f};
    const float mvp[16] = {0.25f, 0.0f, 0.0f, 0.0f,
                           0.0f, 0.25f, 0.0f, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f,
                           0.0f, 0.0f, 0.0f, 1.0f};
    memcpy(cam.mv, mv, sizeof(mv));
    memcpy(cam.mvp, mvp, sizeof(mvp));
    cam.eye[0] = 0.0f; cam.eye[1] = 0.0f; cam.eye[2] = 10.0f;
    cam.W = 800; cam.H = 600;
    cam.ortho = true;
    cam.dir[0] = 1.0f; cam.dir[1] = 1.0f; cam.dir[2] = 1.0f;
    return cam;
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------

static int mode_insert(FILE* out) {
    arbre_octree t(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(t);
    ov::Save(t, L"t1.oct");
    dump_stats("t1", t, out, true);
    dump_nbg("t1", t, out);
    t.simplifie();
    dump_stats("t1s", t, out, true);
    dump_nbg("t1s", t, out);
    t.complique(t.arbre);
    dump_stats("t1c", t, out, true);
    dump_nbg("t1c", t, out);
    t.simplifie();
    dump_stats("t1cs", t, out, true);
    dump_nbg("t1cs", t, out);
    return 0;
}

static int mode_plus(FILE* out) {
    arbre_octree t(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(t);
    t.simplifie_plus(); // printf "Nombre de cubes" sur stdout : sans effet sur le rapport
    fprintf(out, "plus nombre_cube=%lld\n", t.nombre_cube);
    dump_stats("plus", t, out, false); // PAS de grille : codes -> boucle infinie C++
    dump_nbg("plus", t, out);
    ov::Save(t, L"t1plus.oct");
    // NBG sans en-tete "T3" (pour octree_profondeur_fichier, mode prof)
    {
        FILE* f = fopen("t1plus.nbg", "wb");
        if (f) {
            ov::WriteNode(f, t.arbre);
            fclose(f);
        }
    }
    // Coupes / sections sur l'arbre a codes : sures en C++ (codes traites explicitements) ;
    // les resultaats ne contiennent pas de codes -> grille de test autorisee.
    fprintf(out, "-- coupes (arbre a codes) --\n");
    for (int axe = 0; axe < 3; ++axe)
        for (int p = 0; p < NP; ++p) {
            arbre_octree* c = t.coupe(axe, POS[p]);
            char tag[64];
            snprintf(tag, sizeof(tag), "plusc%d_%08x", axe, fbits(POS[p]));
            dump_stats(tag, *c, out, true);
            dump_nbg(tag, *c, out);
            delete c;
        }
    fprintf(out, "-- sections (arbre a codes) --\n");
    for (int axe = 0; axe < 3; ++axe)
        for (int sens = 0; sens < 2; ++sens)
            for (int p = 0; p < NP; ++p) {
                arbre_octree* s = t.section(axe, POS[p], sens);
                char tag[64];
                snprintf(tag, sizeof(tag), "pluss%d_%d_%08x", axe, sens, fbits(POS[p]));
                dump_stats(tag, *s, out, true);
                dump_nbg(tag, *s, out);
                delete s;
            }
    // Intersection sur arbres a codes : inter_arbre est SURE en C++ avec les codes
    // (contrairement a union_arbre / difference_arbre qui dereferencent null) et le
    // port Rust reproduit exactement les memes branches -> comparable au bit pres.
    fprintf(out, "-- intersections (arbres a codes) --\n");
    {
        arbre_octree* i1 = t.intersection(&t);
        dump_stats("plusinter", *i1, out, true);
        dump_nbg("plusinter", *i1, out);
        delete i1;
        arbre_octree a(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
        build_tree_a(a);
        arbre_octree* i2 = a.intersection(&t);
        dump_stats("ainter", *i2, out, true);
        dump_nbg("ainter", *i2, out);
        delete i2;
    }
    dump_recherche("plus", t, out, true);
    return 0;
}

static int mode_ops(FILE* out) {
    arbre_octree a(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    arbre_octree b(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(a);
    build_tree_b(b);
    dump_stats("a", a, out, true);
    dump_nbg("a", a, out);
    dump_stats("b", b, out, true);
    dump_nbg("b", b, out);
    fprintf(out, "-- union --\n");
    {
        arbre_octree* u = a.addition(&b);
        dump_stats("union", *u, out, true);
        dump_nbg("union", *u, out);
        delete u;
    }
    fprintf(out, "-- inter --\n");
    {
        arbre_octree* i = a.intersection(&b);
        dump_stats("inter", *i, out, true);
        dump_nbg("inter", *i, out);
        delete i;
    }
    fprintf(out, "-- diff --\n");
    {
        arbre_octree* d = a.soustraction(&b);
        dump_stats("diff", *d, out, true);
        dump_nbg("diff", *d, out);
        delete d;
    }
    return 0;
}

static int mode_boites(FILE* out) {
    arbre_octree t(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    dump_stats("vide", t, out, true);
    dump_nbg("vide", t, out);
    t.ajouter_boite(point{-1.0f, -1.0f, -1.0f}, point{1.0f, 1.0f, 1.0f});
    dump_stats("boite1", t, out, true);
    dump_nbg("boite1", t, out);
    t.ajouter_boite(point{0.5f, 0.5f, 0.5f}, point{1.5f, 1.5f, 1.5f});
    dump_stats("boite2", t, out, true);
    dump_nbg("boite2", t, out);
    t.ajouter_boite(point{1.875f, 1.875f, 1.875f}, point{3.0f, 3.0f, 3.0f}); // deboarde +
    dump_stats("boite3", t, out, true);
    dump_nbg("boite3", t, out);
    t.ajouter_boite(point{-3.0f, -3.0f, -3.0f}, point{-1.875f, -1.875f, -1.875f}); // deboarde -
    dump_stats("boite4", t, out, true);
    dump_nbg("boite4", t, out);

    arbre_octree s(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    s.ajouter_segment(point{-1.5f, 0.0f, 0.0f}, point{1.5f, 0.0f, 0.0f});
    dump_stats("seg1", s, out, true);
    dump_nbg("seg1", s, out);
    s.ajouter_segment(point{0.0f, -1.5f, 0.0f}, point{0.0f, 1.5f, 0.0f});
    s.ajouter_segment(point{0.0f, 0.0f, -1.5f}, point{0.0f, 0.0f, 1.5f});
    s.ajouter_segment(point{-1.5f, -1.5f, -1.5f}, point{1.5f, 1.5f, 1.5f});
    dump_stats("seg4", s, out, true);
    dump_nbg("seg4", s, out);
    s.ajouter_segment(point{1.5f, 1.5f, -1.5f}, point{-1.5f, -1.5f, 1.5f});
    s.ajouter_segment(point{-1.75f, 0.25f, 0.5f}, point{1.75f, -0.25f, -0.5f});
    s.ajouter_segment(point{3.0f, 3.0f, 3.0f}, point{-3.0f, -3.0f, -3.0f}); // hors racine : clamp
    s.ajouter_segment(point{0.03125f, 0.03125f, 0.03125f},
                      point{0.03125f, 0.03125f, 0.03125f}); // segment reduit a un point
    dump_stats("seg8", s, out, true);
    dump_nbg("seg8", s, out);
    return 0;
}

static int mode_coupes(FILE* out) {
    arbre_octree t(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(t);
    dump_stats("src", t, out, true);
    dump_nbg("src", t, out);
    fprintf(out, "-- coupes --\n");
    for (int axe = 0; axe < 3; ++axe)
        for (int p = 0; p < NP; ++p) {
            arbre_octree* c = t.coupe(axe, POS[p]);
            char tag[64];
            snprintf(tag, sizeof(tag), "c%d_%08x", axe, fbits(POS[p]));
            dump_stats(tag, *c, out, true);
            dump_nbg(tag, *c, out);
            delete c;
        }
    fprintf(out, "-- sections --\n");
    for (int axe = 0; axe < 3; ++axe)
        for (int sens = 0; sens < 2; ++sens)
            for (int p = 0; p < NP; ++p) {
                arbre_octree* s = t.section(axe, POS[p], sens);
                char tag[64];
                snprintf(tag, sizeof(tag), "s%d_%d_%08x", axe, sens, fbits(POS[p]));
                dump_stats(tag, *s, out, true);
                dump_nbg(tag, *s, out);
                delete s;
            }
    return 0;
}

static int mode_stl(FILE* out) {
    const float color[3] = {0.95f, 0.35f, 0.30f};
    arbre_octree t(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(t);
    ov::Geometry G;
    ov::BuildGeometry(t, 8, color, G);
    fprintf(out, "test solid=%zu grey=%zu\n", G.solid.size(), G.grey.size());
    std::vector<const ov::Geometry*> layers{&G};
    size_t nbTri = 0;
    bool ok = ov::WriteSTL(L"ref_test.stl", layers, &nbTri);
    fprintf(out, "stl ok=%d triangles=%zu\n", (int)ok, nbTri);
    ov::SvgCam cam = make_test_cam();
    bool ok1 = ov::WriteSVG(L"ref_test.svg", layers, cam, true, true, true,
                            std::vector<float>{1.0f}, true);
    fprintf(out, "svg ok=%d\n", (int)ok1);
    bool ok2 = ov::WriteSVG(L"ref_test_t.svg", layers, cam, true, true, true,
                            std::vector<float>{0.5f}, true);
    fprintf(out, "svg_t ok=%d\n", (int)ok2);

    // Arbre a codes (simplifie_plus) : chemin « demi-cube » de BuildRec.
    arbre_octree tp(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(tp);
    tp.simplifie_plus();
    ov::Geometry Gp;
    ov::BuildGeometry(tp, 8, color, Gp);
    fprintf(out, "plus solid=%zu grey=%zu\n", Gp.solid.size(), Gp.grey.size());
    std::vector<const ov::Geometry*> layersp{&Gp};
    size_t nbTriP = 0;
    bool okp = ov::WriteSTL(L"ref_plus.stl", layersp, &nbTriP);
    fprintf(out, "stl_plus ok=%d triangles=%zu\n", (int)okp, nbTriP);
    bool okpv = ov::WriteSVG(L"ref_plus.svg", layersp, cam, true, true, true,
                             std::vector<float>{1.0f}, true);
    fprintf(out, "svg_plus ok=%d\n", (int)okpv);
    return 0;
}

static int mode_roundtrip(FILE* out) {
    arbre_octree like(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, MAX_PROF);
    ov::Tree t = ov::Load(L"t1.oct", like);
    if (!t) {
        fprintf(out, "load=ECHEC\n");
        return 2;
    }
    fprintf(out, "load=OK\n");
    dump_stats("loaded", *t, out, true);
    dump_nbg("loaded", *t, out);
    ov::Save(*t, L"ref_roundtrip.oct");
    fprintf(out, "resaved=ref_roundtrip.oct\n");
    return 0;
}

static int mode_recherche(FILE* out) {
    arbre_octree a(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(a);
    arbre_octree b(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_b(b);
    arbre_octree ap(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    build_tree_a(ap);
    ap.simplifie_plus();
    arbre_octree vide(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
    dump_recherche("a", a, out, true);
    dump_recherche("b", b, out, true);
    dump_recherche("ap", ap, out, true);
    // Arbre vide : pas de ligne niveau_grille (divergence documentee C++ min(prof,8)
    // vs Rust -1) ; les trois recherches renvoient FALSE/None des deux cotes.
    dump_recherche("vide", vide, out, false);
    return 0;
}

static void prof_one(const char* logical, const char* path, FILE* out) {
    long long n = -1, nn = -1;
    int ret = octree_profondeur_fichier(path, &n, &nn);
    // Les compteurs partiels du C++ en cas d'erreur ne sont pas comparables (le Rust
    // renvoie Err sans compteurs) : on ne les imprime que si ret >= 0.
    if (ret >= 0)
        fprintf(out, "prof %s ret=%d noeuds=%lld noirs=%lld\n", logical, ret, n, nn);
    else
        fprintf(out, "prof %s ret=%d\n", logical, ret);
}

static int mode_prof(FILE* out) {
    // Fichiers produits par les modes precedents (repertoire courant = tests/reference).
    prof_one("t1.oct", "t1.oct", out);                         // en-tete T3 : rejete des deux cotes
    prof_one("t1plus.oct", "t1plus.oct", out);                 // idem
    prof_one("ref_roundtrip.oct", "ref_roundtrip.oct", out);    // idem
    prof_one("t1plus.nbg", "t1plus.nbg", out);                 // NBG sans en-tete, avec codes : valide
    // Fichiers auxiliaires au contenu fixe (recrees a l'identique cote Rust).
    {
        arbre_octree t(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
        build_tree_a(t);
        FILE* f = fopen("t1.nbg", "wb");
        if (f) {
            ov::WriteNode(f, t.arbre);
            fclose(f);
        }
        prof_one("t1.nbg", "t1.nbg", out);
    }
    {
        FILE* f = fopen("tronque.nbg", "wb");
        if (f) { fputs("GGB", f); fclose(f); }
        prof_one("tronque.nbg", "tronque.nbg", out);
    }
    {
        FILE* f = fopen("invalide.nbg", "wb");
        if (f) { fputs("X", f); fclose(f); }
        prof_one("invalide.nbg", "invalide.nbg", out);
    }
    {
        FILE* f = fopen("vide.nbg", "wb");
        if (f) { fclose(f); }
        prof_one("vide.nbg", "vide.nbg", out);
    }
    {
        FILE* f = fopen("profond.nbg", "wb");
        if (f) {
            for (int i = 0; i < 70; ++i) fputc('G', f);
            fclose(f);
        }
        prof_one("profond.nbg", "profond.nbg", out);
    }
    {
        FILE* f = fopen("racine_code.nbg", "wb");
        if (f) { fputs("C", f); fclose(f); }
        prof_one("racine_code.nbg", "racine_code.nbg", out);
    }
    prof_one("inexistant.nbg", "inexistant.nbg", out); // -1 des deux cotes
    // Cas de l'octet NUL : divergence DOCUMENTEe (le C++ l'accepte par effet de bord de
    // strchr, le Rust le rejette). Isole dans un rapport separe, non compare au bit pres.
    {
        FILE* f = fopen("octet_nul.nbg", "wb");
        if (f) {
            fputc('G', f);
            for (int i = 0; i < 8; ++i) fputc(0, f);
            fclose(f);
        }
        FILE* out2 = fopen("ref_profondeur_nul.txt", "wb");
        if (out2) {
            prof_one("octet_nul.nbg", "octet_nul.nbg", out2);
            fclose(out2);
        }
    }
    return 0;
}

// ---------------------------------------------------------------------------

int main(int argc, char** argv) {
    if (argc < 3) {
        printf("usage: harness_cpp.exe <mode> <rapport.txt>\n");
        printf("modes: insert plus ops boites coupes stl roundtrip recherche prof\n");
        return 1;
    }
    std::string mode = argv[1];
    FILE* out = fopen(argv[2], "wb"); // binaire : '\n' sans translation CR
    if (!out) {
        printf("cannot open output\n");
        return 1;
    }
    int rc = 0;
    if (mode == "insert") rc = mode_insert(out);
    else if (mode == "plus") rc = mode_plus(out);
    else if (mode == "ops") rc = mode_ops(out);
    else if (mode == "boites") rc = mode_boites(out);
    else if (mode == "coupes") rc = mode_coupes(out);
    else if (mode == "stl") rc = mode_stl(out);
    else if (mode == "roundtrip") rc = mode_roundtrip(out);
    else if (mode == "recherche") rc = mode_recherche(out);
    else if (mode == "prof") rc = mode_prof(out);
    else {
        printf("mode inconnu: %s\n", mode.c_str());
        rc = 1;
    }
    fclose(out);
    return rc;
}
