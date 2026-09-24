"""Check that the original firmware files are unchanged from before project creation."""
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
original = HERE.parent.parent / 'firmware'
expected = json.loads((HERE / 'original_firmware_sha256.json').read_text())
actual = {
    p.relative_to(original).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
    for p in original.rglob('*')
    if p.is_file() and not any(part in ('.pio', '.git', '.vscode')
                              for part in p.relative_to(original).parts)
}
changed = sorted(key for key in expected if actual.get(key) != expected[key])
added = sorted(set(actual) - set(expected))
if changed or added:
    raise SystemExit(f'Original firmware differs: changed/missing={changed}; added={added}')
print(f'Original firmware unchanged: all {len(expected)} file hashes match; no added source files.')

