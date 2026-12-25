"""amaranth_ieee802154: deprecated old name of amaranth_zigbee, kept for one release (removed in 0.2.0).

Importing it warns once (DeprecationWarning) and makes every submodule an alias: `amaranth_ieee802154.rx` is the
module object `amaranth_zigbee.rx`, so classes compare identical under either name. Submodules load on first import,
as they do under the new name. Change imports to `amaranth_zigbee`.
"""
import importlib
import importlib.abc
import importlib.util
import sys
import warnings

_OLD = __name__
_NEW = "amaranth_zigbee"


def _caller_stacklevel():
    # Point the warning at the importing line, past the import machinery's frozen frames.
    frame, level = sys._getframe(1), 1
    while frame is not None and frame.f_code.co_filename.startswith("<frozen importlib"):
        frame, level = frame.f_back, level + 1
    return level + 1


warnings.warn(f"{_OLD} is renamed {_NEW}; the old name is removed in 0.2.0", DeprecationWarning,
              stacklevel=_caller_stacklevel())


class _AliasFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    """Resolves `amaranth_ieee802154.X` to the already-imported (or newly imported) `amaranth_zigbee.X`."""

    def find_spec(self, fullname, path, target=None):
        if fullname.startswith(_OLD + "."):
            if importlib.util.find_spec(_NEW + fullname[len(_OLD):]) is None:
                return None
            return importlib.util.spec_from_loader(fullname, self)
        return None

    def create_module(self, spec):
        return importlib.import_module(_NEW + spec.name[len(_OLD):])

    def exec_module(self, module):
        pass


if not any(isinstance(f, _AliasFinder) for f in sys.meta_path):
    sys.meta_path.append(_AliasFinder())

from amaranth_zigbee import __version__  # noqa: E402,F401
