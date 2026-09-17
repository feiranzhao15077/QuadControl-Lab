"""Minimal environment checks for QuadControl Lab."""

import importlib
import platform
import sys


def report(check_name: str, passed: bool, detail: str) -> bool:
    """Print a human-readable check result and return its status."""
    status = "PASS" if passed else "FAIL"
    print(f"[{status}] {check_name}: {detail}")
    return passed


def check_python() -> bool:
    """Report the active Python interpreter and a supported baseline version."""
    version = platform.python_version()
    implementation = platform.python_implementation()
    supported = sys.version_info >= (3, 8)
    detail = f"{implementation} {version}; executable={sys.executable}"
    if not supported:
        detail += "; Python >= 3.8 is required"
    return report("Python environment", supported, detail)


def check_import(package_name: str) -> bool:
    """Check whether a package can be imported in the active environment."""
    try:
        package = importlib.import_module(package_name)
        version = getattr(package, "__version__", "version unavailable")
        return report(package_name, True, f"imported successfully; version={version}")
    except Exception as exc:  # Import errors can originate in package dependencies.
        return report(package_name, False, f"import failed: {exc}")


def main() -> int:
    """Run all checks and return a process status suitable for CI."""
    results = [
        check_python(),
        check_import("numpy"),
        check_import("pybullet"),
    ]
    passed = all(results)
    overall_status = "PASS" if passed else "FAIL"
    print(f"\nEnvironment check: {overall_status}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
