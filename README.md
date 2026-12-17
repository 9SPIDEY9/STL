# Mazda MX-5 RF — modèle 3D imprimable

- `mazda_mx5_rf_150mm.stl` : STL binaire prêt à trancher/imprimer.
  - Longueur 150 mm (≈ échelle 1/26 ; un vrai 1/18 donnerait 217 mm), largeur 70,6 mm, hauteur 46,5 mm
  - 10 520 triangles, coque fermée étanche (0 arête non-manifold)
  - Passages de roues découpés, roues pneus + jantes, rétroviseurs
  - Base à z = 0 : posable directement sur le plateau
- `model_mx5.py` : script Python paramétrique qui génère le STL (numpy requis) — modifiez les profils (Z_TOP, HALF_W, etc.) puis relancez `python3 model_mx5.py`.
