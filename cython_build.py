"""Helper de build Cython partagé par les setup.py des paquets CDR2026.

Objectif : livrer le code Python sensible en .so compilés (illisibles) au lieu
de .py. Chaque setup.py de paquet appelle `cython_setup(...)`.

Tu continues d'écrire tes modules en `match/case` (style lisible) : comme Cython
ne sait pas (encore) compiler le `match`, ce helper DÉSUCRE automatiquement au
build les `match/case` en `if/elif` AVANT de passer à Cython. Le .py source
(match/case) reste ta seule vérité éditable ; la version if/elif est générée à
la volée dans build/ et n'est jamais livrée.

Usage dans un setup.py :

    import os, sys
    sys.path.insert(0, os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..')))   # racine du workspace
    from cython_build import cython_setup
    from setuptools import setup

    package_name = 'mon_paquet'
    setup(
        name=package_name, version='1.0.0',
        data_files=[...], entry_points={...},
        **cython_setup(package_name, ['module_a', 'module_b']),
    )

Contraintes :
  - Plus de `colcon build --symlink-install` pour ces paquets (le symlink
    pointerait le .py) -> `colcon build` normal.
  - .so spécifique à l'architecture -> compiler sur le Pi (ARM64).
  - Données via __file__ (txt/, img/) : passer `package_data` (le build normal
    ne symlinke pas le paquet).
  - Ne JAMAIS livrer src/ ni build/ (ils contiennent les .py et le .c généré).
"""
import ast
import contextlib
import os
import sys

from setuptools import find_packages, Extension
from setuptools.command.build_py import build_py as _build_py
from setuptools.command.build_ext import build_ext as _build_ext
from Cython.Build import cythonize


# ── Désucrage match/case -> if/elif ─────────────────────────────────────────
class _MatchDesugar(ast.NodeTransformer):
    """Convertit les `match` (motifs valeur littérale/dotted + wildcard `_`) en
    `if/elif`. Lève sur tout motif non géré (capture, classe, séquence, garde)
    pour échouer franchement plutôt que de mal traduire."""

    def __init__(self):
        self.n = 0

    def visit_Match(self, node):
        self.generic_visit(node)                 # désucre d'abord les match imbriqués
        self.n += 1
        tmp = f"__match_subject_{self.n}"
        clauses, default = [], None
        for case in node.cases:
            if case.guard is not None:
                raise NotImplementedError("match avec garde non supporté")
            pat = case.pattern
            if isinstance(pat, ast.MatchAs) and pat.pattern is None and pat.name is None:
                default = case.body
            elif isinstance(pat, ast.MatchValue):
                clauses.append((pat.value, case.body))
            elif isinstance(pat, ast.MatchSingleton):
                clauses.append((ast.Constant(pat.value), case.body))
            else:
                raise NotImplementedError(f"motif match non supporté: {ast.dump(pat)}")
        orelse = default if default is not None else [ast.Pass()]
        for value, body in reversed(clauses):
            test = ast.Compare(left=ast.Name(tmp, ast.Load()), ops=[ast.Eq()],
                               comparators=[value])
            orelse = [ast.If(test=test, body=body, orelse=orelse)]
        assign = ast.Assign(targets=[ast.Name(tmp, ast.Store())], value=node.subject)
        return [ast.copy_location(s, node) for s in ([assign] + orelse)]


def _desugar(text):
    tree = _MatchDesugar().visit(ast.parse(text))
    ast.fix_missing_locations(tree)
    return ast.unparse(tree)


def _has_match(text):
    return any(isinstance(n, ast.Match) for n in ast.walk(ast.parse(text)))


# ── Construction des kwargs setup() ─────────────────────────────────────────
def cython_setup(package_name, protected, package_data=None):
    """kwargs setup() pour compiler `protected` en .so (nom nu, sans .py livré).

    package_name : nom du paquet (= dossier des sources).
    protected    : modules à protéger (sans .py ni __init__).
    package_data : données embarquées à installer DANS le paquet (ex. ['txt/**/*']).
    """
    protected_py = [os.path.join(package_name, m + '.py') for m in protected]
    protected_norm = {os.path.normpath(p) for p in protected_py}

    # Désucrage : les modules contenant un match sont régénérés en if/elif dans
    # build/desugared/ ; les autres sont compilés directement depuis la source.
    gen_root = os.path.join('build', 'desugared')
    extensions = []
    for mod in protected:
        src_path = os.path.join(package_name, mod + '.py')
        with open(src_path, encoding='utf-8') as f:
            src = f.read()
        if _has_match(src):
            gen_path = os.path.join(gen_root, package_name, mod + '.py')
            os.makedirs(os.path.dirname(gen_path), exist_ok=True)
            with open(gen_path, 'w', encoding='utf-8') as f:
                f.write(_desugar(src))
            extensions.append(Extension(f"{package_name}.{mod}", [gen_path]))
        else:
            extensions.append(Extension(f"{package_name}.{mod}", [src_path]))

    class build_py(_build_py):
        """N'installe pas les .py protégés : seul le .so est livré."""

        def find_package_modules(self, package, package_dir):
            return [(pkg, mod, f) for (pkg, mod, f)
                    in super().find_package_modules(package, package_dir)
                    if os.path.normpath(f) not in protected_norm]

    class build_ext(_build_ext):
        """Nomme les .so SANS le tag ABI (command.so, pas
        command.cpython-312-aarch64-linux-gnu.so) pour ne pas trahir la compilation."""

        def get_ext_filename(self, ext_name):
            return os.path.join(*ext_name.split('.')) + '.so'

    # cythonize() écrit sur stdout ; or colcon introspecte setup.py en parsant
    # stdout comme un dict -> on renvoie ce bavardage vers stderr.
    # build_dir : les .c générés vont sous build/ (et PAS à côté des .py dans le
    # dossier du module, où ils polluaient l'arbre source).
    with contextlib.redirect_stdout(sys.stderr):
        ext_modules = cythonize(
            extensions,
            build_dir=os.path.join('build', 'cython'),
            quiet=True,
            compiler_directives={'language_level': '3', 'annotation_typing': False},
        )

    kwargs = dict(
        packages=find_packages(exclude=['test']),
        ext_modules=ext_modules,
        cmdclass={'build_py': build_py, 'build_ext': build_ext},
        zip_safe=False,
    )
    if package_data:
        kwargs['package_data'] = {package_name: package_data}
        kwargs['include_package_data'] = True
    return kwargs
