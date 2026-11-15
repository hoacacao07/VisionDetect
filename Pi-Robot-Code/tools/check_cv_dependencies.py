"""Validate the CV dependency graph without unrelated Debian package metadata.

Pi camera bindings require --system-site-packages. A global pip check can then
report missing editor typing stubs or Debian helpers that the CV never uses.
Walk the installed CV roots instead; reject missing/incompatible requirements
in their actual dependency graph. Hardware camera imports are checked separately.
"""

# Local project helper; API/dependency references: docs/CODE_SOURCES.md.

from importlib import metadata
from packaging.requirements import Requirement
from packaging.utils import canonicalize_name


def check_dependencies(roots=("ultralytics", "opencv-python", "torch", "torchvision")):
    """Return visited distribution versions and relevant dependency errors."""
    queue = list(roots)
    visited = {}
    errors = []
    while queue:
        name = queue.pop()
        normalized = canonicalize_name(name)
        if normalized in visited:
            continue
        try:
            distribution = metadata.distribution(name)
        except metadata.PackageNotFoundError:
            errors.append(f"Required CV package is missing: {name}")
            visited[normalized] = None
            continue
        visited[normalized] = distribution.version
        for text in distribution.requires or []:
            requirement = Requirement(text)
            if requirement.marker and not requirement.marker.evaluate({"extra": ""}):
                continue
            try:
                installed = metadata.version(requirement.name)
            except metadata.PackageNotFoundError:
                errors.append(f"{name} requires missing {requirement}")
                continue
            if requirement.specifier and not requirement.specifier.contains(
                installed, prereleases=True
            ):
                errors.append(f"{name} requires {requirement}; found {installed}")
            queue.append(requirement.name)
    return visited, sorted(set(errors))


if __name__ == "__main__":
    versions, errors = check_dependencies()
    if errors:
        print("\n".join(errors))
        raise SystemExit(1)
    print(f"CV dependency graph valid: {len(versions)} distributions checked.")
