# Lets you import classes using `from bline.<folder> import <class>` instead of `from bline.<folder>.<class> import <class>`

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from . import bline_field as BLineField
    from . import flipping_util as FlippingUtil

__all__ = [
    "BLineField",
    "FlippingUtil",
]

# Map public_name -> (relative_module_path, attribute_name_or_None)
_LAZY_IMPORTS: dict[str, tuple[str, str | None]] = {
    "BLineField": (".bline_field", None),
    "FlippingUtil": (".flipping_util", None),
}


def __getattr__(name: str):
    if name in _LAZY_IMPORTS:
        module_path, attr_name = _LAZY_IMPORTS[name]
        module = importlib.import_module(module_path, __name__)
        value = module if attr_name is None else getattr(module, attr_name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    return sorted(set(globals().keys()) | set(__all__))
