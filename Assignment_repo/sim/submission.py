"""Builds the encrypted submission code.  PROVIDED to students - do not edit.

The code is encrypted to the INSTRUCTOR's public key (X25519 + AES-256-GCM), so
only the instructor's private key can open it.  It contains the result, the
attempt number and fingerprints of the files that were run.
"""
import base64
import hashlib
import json
import os
import platform
import secrets
import sys
import time
import zlib
from pathlib import Path

from . import k26_pub

FORMAT_VERSION = 1
INFO = b"K26-submission-v1"


# ----------------------------------------------------------------- hashing --
def file_hash(path):
    """SHA-256 of a file with line endings normalised (Windows/Linux give the same hash)."""
    data = Path(path).read_bytes().replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def fingerprints(root):
    """Hashes of student.py and every provided file (the simulator + launchers)."""
    root = Path(root)
    names = ["student.py", "run_mission.py", "self_test.py", "submit.py"]
    names += sorted(f"sim/{p.name}" for p in (root / "sim").glob("*.py"))
    return {n: file_hash(root / n)[:24] for n in names if (root / n).exists()}


# ------------------------------------------------------------ attempt state --
def _state_paths(root):
    return [Path.home() / ".k26_state.json", Path(root) / ".k26_state.json"]


def _load_states(root):
    out = []
    for p in _state_paths(root):
        try:
            out.append(json.loads(p.read_text()))
        except Exception:
            pass
    return out


def begin_attempt(root, ask=input):
    """Return (identity, attempt_number, previous_run_id) and persist the new count.
    The count is kept in two places (home folder + project folder) and the larger
    value wins, so deleting one file does not reset it."""
    key = k26_pub.ASSIGNMENT
    states = _load_states(root)
    ident = {}
    for st in states:
        ident = st.get("identity") or ident
    attempts = max([st.get(key, {}).get("attempts", 0) for st in states] or [0])
    prev = next((st[key]["last_run_id"] for st in states
                 if key in st and st[key].get("attempts") == attempts), "")
    first = min([st.get(key, {}).get("first_ts") for st in states if st.get(key, {}).get("first_ts")] or [int(time.time())])
    codes = max([st.get(key, {}).get("codes", []) for st in states] or [[]], key=len)
    if not ident.get("name") or not ident.get("roll"):
        print("\nFirst graded run - please enter your details (they go into your submission code).")
        ident = {"name": ask("  Full name : ").strip(), "roll": ask("  Roll no / ID : ").strip()}
    run_id = secrets.token_hex(6)
    new = {"identity": ident, key: {"attempts": attempts + 1, "last_run_id": run_id, "first_ts": first, "codes": codes}}
    for p in _state_paths(root):
        try:
            cur = json.loads(p.read_text()) if p.exists() else {}
        except Exception:
            cur = {}
        cur["identity"] = ident
        cur[key] = new[key]
        try:
            p.write_text(json.dumps(cur))
        except Exception:
            pass
    return ident, attempts + 1, prev, run_id, first


def record_code(root, code):
    """Append this attempt's code to the hidden backup (home + project folder) and return the
    list of ALL codes so far.  submit.py rewrites submission_code.txt from this list, so deleting
    old blocks from the visible file does not lose them."""
    key = k26_pub.ASSIGNMENT
    states = _load_states(root)
    codes = list(max([st.get(key, {}).get("codes", []) for st in states] or [[]], key=len))
    codes.append(code)
    for p in _state_paths(root):
        try:
            cur = json.loads(p.read_text()) if p.exists() else {}
        except Exception:
            cur = {}
        cur.setdefault(key, {})["codes"] = codes
        try:
            p.write_text(json.dumps(cur))
        except Exception:
            pass
    return codes


# -------------------------------------------------------------- encryption --
def encrypt_payload(payload: dict) -> bytes:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    from cryptography.hazmat.primitives.kdf.hkdf import HKDF
    recipient = X25519PublicKey.from_public_bytes(bytes.fromhex(k26_pub.PUBLIC_KEY_HEX))
    eph = X25519PrivateKey.generate()
    shared = eph.exchange(recipient)
    key = HKDF(algorithm=hashes.SHA256(), length=32, salt=None, info=INFO).derive(shared)
    nonce = secrets.token_bytes(12)
    aad = f"K26|{k26_pub.ASSIGNMENT}".encode()
    ct = AESGCM(key).encrypt(nonce, zlib.compress(json.dumps(payload, separators=(",", ":")).encode(), 9), aad)
    eph_pub = eph.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)
    return eph_pub + nonce + ct


def format_code(blob: bytes) -> str:
    body = base64.urlsafe_b64encode(blob).decode().rstrip("=")
    lines = [body[i:i + 64] for i in range(0, len(body), 64)]
    return f"K26-{k26_pub.ASSIGNMENT}-v{FORMAT_VERSION}\n" + "\n".join(lines) + "\nK26-END"


def build_code(root, ident, attempt, prev_run_id, run_id, first_ts, result, student_file=None):
    payload = {
        "v": FORMAT_VERSION,
        "assignment": k26_pub.ASSIGNMENT,
        "name": ident["name"], "roll": ident["roll"],
        "attempt": attempt, "run_id": run_id, "prev_run_id": prev_run_id,
        "ts": int(time.time()), "first_ts": first_ts,
        "score": result["score"], "total": result["total"],
        "items": [{"part": i["part"], "label": i["label"], "got": i["got"], "max": i["max"],
                   "status": i["status"]} for i in result["items"]],
        "mission": result.get("mission", []),
        "files": fingerprints(root),
        "env": {"python": platform.python_version(), "os": platform.platform()},
    }
    return format_code(encrypt_payload(payload)), payload
