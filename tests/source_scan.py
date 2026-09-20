"""Shared source-scanning helpers for the test suite (Phase 5 consolidation).

WHY THIS MODULE EXISTS
----------------------
Several tests assert **structural properties of source code** rather than behaviour:
"the controllers do not import the parameter loader", "the outer loop uses no Euler
angles", "the verification harness calls the frozen entry points". Those checks need the
code with its **docstrings removed**, and that logic had been written out independently
**six times** across the suite (five named helpers plus two inline copies).

The duplication was not merely untidy: each copy was a place for the *rule* to drift.
This module is the single implementation.

WHY DOCSTRINGS MUST GO
----------------------
A text search over raw source flags the very documentation that *states* the
prohibition. The controller docstrings say "no ParamLoader" and "no Euler angles" to
explain why those things are absent - an honest comment that a naive scan rejects. That
false positive happened twice during Phases 4-5 and 4-6 and was fixed by switching to
AST-based scanning. Stripping docstrings and unparsing leaves only what actually runs.

WHAT THIS IS NOT
----------------
It is not a general utility library and it makes no judgement about what a test should
look for. It answers exactly one question - "what does this file execute?" - so that the
caller can ask its own question of the answer.
"""

from __future__ import annotations

import ast
from pathlib import Path

__all__ = ["executable_source", "executable_tree", "has_stub_body", "imported_modules"]


def executable_tree(path: str | Path) -> ast.Module:
    """Parse ``path`` and drop every docstring node, in place.

    Docstrings are removed from modules, classes, functions and async functions, which
    are the four places a bare string statement can be documentation rather than code.
    """
    tree = ast.parse(Path(path).read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            body = node.body
            if (
                body
                and isinstance(body[0], ast.Expr)
                and isinstance(body[0].value, ast.Constant)
                and isinstance(body[0].value.value, str)
            ):
                node.body = body[1:]
    return tree


def executable_source(path: str | Path) -> str:
    """The source of ``path`` with docstrings removed, as unparsed code.

    Suitable for name-based scans (``"ParamLoader" not in ...``) and for lowercase
    keyword checks, without the docstring false positives described in the module
    docstring.
    """
    return ast.unparse(executable_tree(path))


def imported_modules(path: str | Path, *, runtime_only: bool = False) -> set[str]:
    """Every module name ``path`` imports, at any nesting depth.

    Both ``import a.b`` and ``from a.b import c`` are recorded as ``"a.b"``. Nested
    imports inside functions are included on purpose: a deferred import is still a
    dependency, and a scan that missed it would be trivially evaded.

    ``runtime_only=True`` excludes imports guarded by ``if TYPE_CHECKING:``. That
    distinction matters for layer rules: a type-only import still creates a static
    dependency that mypy will enforce, but it does **not** put the module on the runtime
    import graph, and the project's layering rules are about the latter (see ``P5-O-1``,
    where a controller importing the parameter loader at run time was the actual defect).
    """
    tree = ast.parse(Path(path).read_text(encoding="utf-8"))

    guarded: set[int] = set()
    if runtime_only:
        for node in ast.walk(tree):
            if isinstance(node, ast.If) and getattr(node.test, "id", None) == "TYPE_CHECKING":
                guarded.update(id(inner) for inner in ast.walk(node))

    names: set[str] = set()
    for node in ast.walk(tree):
        if runtime_only and id(node) in guarded:
            continue
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
    return names


def has_stub_body(node: ast.FunctionDef | ast.AsyncFunctionDef) -> bool:
    """True when a function body is a bare ``...`` placeholder.

    Used to assert that no public method was left unimplemented. Written as a helper
    rather than an inline nested ``if`` because the lint and type rules in this project
    disagree about how to express the combined isinstance test.
    """
    if not node.body:
        return False
    first = node.body[0]
    if not (isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant)):
        return False
    return first.value.value is Ellipsis
