"""Test package.

An explicit ``__init__.py`` makes the module identity unambiguous: without it the
shared helpers in :mod:`tests.fixtures` would be importable both as ``conftest`` /
``fixtures`` and as ``tests.conftest`` / ``tests.fixtures``, which pytest tolerates
but static analysis does not.
"""
