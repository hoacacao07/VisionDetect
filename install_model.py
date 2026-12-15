"""Restore an unchanged release model into a GitHub source checkout.

Standard-library helper only: it never imports AI libraries, runs the model,
opens hardware or sends motor commands. Provenance stays in the component
package's source credits. Hashes use https://docs.python.org/3/library/hashlib.html.
The GitHub packager copies this helper to the distribution root as install_model.py.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile


def fingerprint(path):
    """Read in bounded chunks so checking a model needs little additional RAM."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def install_model(root, source):
    """Verify the exact shared checkpoint, then atomically place it at its old path."""
    root = Path(root).resolve()
    manifest = json.loads((root / "MODEL_MANIFEST.json").read_text(encoding="utf-8"))
    record = manifest["models"][0]
    relative = Path(record["path"])
    destination = (root / relative).resolve()
    if relative.is_absolute() or not destination.is_relative_to(root):
        raise ValueError("Model destination must stay inside this extracted project")
    if (
        destination.is_file()
        and destination.stat().st_size == record["size_bytes"]
        and fingerprint(destination) == record["sha256"]
    ):
        return destination  # Re-running setup never rewrites an already correct model.
    if source is None:
        raise ValueError(
            "Download the prepared outdoor_detector_small.pt from this project's "
            "GitHub Release, then run: python install_model.py PATH_TO_DOWNLOADED_MODEL"
        )
    source = Path(source).expanduser().resolve()
    if not source.is_file():
        raise ValueError("The supplied model file does not exist")
    if (
        source.stat().st_size != record["size_bytes"]
        or fingerprint(source) != record["sha256"]
    ):
        raise ValueError(
            "Model verification failed. Use the exact prepared checkpoint shipped "
            "with this project, not a base YOLOE checkpoint renamed to match."
        )
    destination.parent.mkdir(parents=True, exist_ok=True)
    # Copy beside the final target; a failed/interrupted copy cannot replace a
    # working model with a partial file. Do not delete or modify the source file.
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=".model-", dir=destination.parent
    )
    temporary = Path(temporary_name)
    os.close(descriptor)
    try:
        shutil.copyfile(source, temporary)
        if fingerprint(temporary) != record["sha256"]:
            raise ValueError(
                "Copied model verification failed; original destination kept"
            )
        os.replace(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)
    return destination


def main():
    """Offer one local-file command that works on Windows and Raspberry Pi OS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model_file", nargs="?", type=Path)
    args = parser.parse_args()
    try:
        installed = install_model(Path(__file__).resolve().parent, args.model_file)
    except (OSError, ValueError, KeyError, IndexError) as error:
        parser.exit(1, f"Model not installed: {error}\n")
    print(f"Exact prepared model verified and ready: {installed}")


if __name__ == "__main__":
    main()
