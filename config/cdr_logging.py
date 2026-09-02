"""Rend le logger rclpy compatible avec les nœuds compilés en .so (Cython).

Problème : rclpy identifie chaque appel de log par son emplacement source
(CallerId = fonction + fichier + numéro de ligne, via les frames Python). Dans un
module compilé Cython, les frames ne portent pas de numéro de ligne distinct par
appel : deux logs de sévérités différentes (ex. info puis error dans la même
fonction) obtiennent le MÊME CallerId, et rclpy lève alors
« Logger severity cannot be changed between calls ». Les nœuds .so crasheraient
au démarrage dès qu'ils logguent à plusieurs niveaux.

Correctif : on rend RcutilsLogger.log tolérant — sur cette collision précise, on
purge le cache de contextes (aucun filtre once/throttle n'est utilisé dans ce
projet, donc sans effet de bord) et on réémet. Coût nul hors collision.

Appelé en tête des modules-nœuds : `from cdr_logging import patch_rclpy_logging; patch_rclpy_logging()`.
"""
_PATCHED = False


def patch_rclpy_logging():
    global _PATCHED
    if _PATCHED:
        return
    try:
        from rclpy.impl.rcutils_logger import RcutilsLogger
    except Exception:
        return

    _orig_log = RcutilsLogger.log

    def _log(self, message, severity, **kwargs):
        try:
            return _orig_log(self, message, severity, **kwargs)
        except ValueError as exc:
            if 'changed between calls' not in str(exc):
                raise
            # CallerId collapsé (module Cython) : on oublie le contexte mis en
            # cache pour ce site et on réémet avec la nouvelle sévérité.
            self.contexts.clear()
            return _orig_log(self, message, severity, **kwargs)

    RcutilsLogger.log = _log
    _PATCHED = True
