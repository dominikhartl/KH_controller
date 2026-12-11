"""
PlatformIO extra_scripts: preserve history files across LittleFS uploads
and pre-compress web assets for faster page loads.

Downloads history CSVs from the device into data/history/ BEFORE the LittleFS
image is built, so they are included. Also gzips web assets (HTML/JS/CSS) and
removes originals so ESPAsyncWebServer serves compressed versions (it only
serves .gz when the original file is absent). Restores originals after upload.

Key: the download runs at script load time (during SCons configuration),
not as a pre-action callback. Pre-actions on "uploadfs" run AFTER the
littlefs.bin dependency is already built — too late.
"""
import os
import gzip
import shutil
import subprocess
import atexit
import tempfile
import json
import urllib.error
from SCons.Script import COMMAND_LINE_TARGETS

Import("env")

HISTORY_FILES = ["kh.csv", "ph.csv", "gran.csv", "precision.csv", "last_titration.prog", "attempts.csv"]
DATA_DIR = os.path.join(env.subst("$PROJECT_DIR"), "data", "history")
DIAGNOSTICS_DIR = os.path.join(env.subst("$PROJECT_DIR"), "data", "diagnostics")
WWW_DIR = os.path.join(env.subst("$PROJECT_DIR"), "data", "www")
# Serial upload ports are device paths, not HTTP hosts. Allow the backup
# endpoint to be selected independently for serial and OTA deployments.
upload_port = env.subst("$UPLOAD_PORT")
serial_port = upload_port.startswith("/") or (
    upload_port.upper().startswith("COM") and upload_port[3:].isdigit())
DEVICE_HOST = os.environ.get("KH_BACKUP_HOST") or (
    upload_port if upload_port and not serial_port else "khpro.local")

# Web assets to gzip (source files kept in git, .gz generated at build time)
GZIP_EXTENSIONS = (".html", ".js", ".css")

# Track which originals were backed up so we can restore them
_backed_up = {}  # fname -> backup_path


def gzip_web_assets():
    """Compress web assets and remove originals for LittleFS build."""
    for fname in os.listdir(WWW_DIR):
        if any(fname.endswith(ext) for ext in GZIP_EXTENSIONS):
            src = os.path.join(WWW_DIR, fname)
            dst = src + ".gz"
            # Regenerate if source is newer than .gz or .gz doesn't exist
            if not os.path.exists(dst) or os.path.getmtime(src) > os.path.getmtime(dst):
                with open(src, "rb") as f_in:
                    with gzip.open(dst, "wb", compresslevel=9) as f_out:
                        f_out.write(f_in.read())
                orig = os.path.getsize(src)
                comp = os.path.getsize(dst)
                print(f"  Gzipped {fname}: {orig} -> {comp} bytes ({100-comp*100//orig}% smaller)")

    # Back up originals outside data/ dir, then remove — ESPAsyncWebServer only
    # serves .gz when original is absent. Backups go to build dir so they don't
    # get included in the LittleFS image.
    bak_dir = os.path.join(env.subst("$BUILD_DIR"), "www_bak")
    os.makedirs(bak_dir, exist_ok=True)
    for fname in list(os.listdir(WWW_DIR)):
        if any(fname.endswith(ext) for ext in GZIP_EXTENSIONS):
            src = os.path.join(WWW_DIR, fname)
            gz_path = src + ".gz"
            if os.path.exists(gz_path):
                bak = os.path.join(bak_dir, fname)
                shutil.copy2(src, bak)
                os.remove(src)
                _backed_up[fname] = bak
    if _backed_up:
        print(f"  Removed originals for build: {', '.join(_backed_up.keys())}")


def restore_originals():
    """Restore original web assets from backups after upload."""
    for fname, bak in _backed_up.items():
        dst = os.path.join(WWW_DIR, fname)
        if os.path.exists(bak):
            shutil.move(bak, dst)
    if _backed_up:
        print(f"  Restored originals: {', '.join(_backed_up.keys())}")


def cleanup_after_upload(source, target, env):
    """Remove data/history/ and restore web assets after upload."""
    if os.path.exists(DATA_DIR):
        shutil.rmtree(DATA_DIR)
        print("  Cleaned up data/history/")
    if os.path.exists(DIAGNOSTICS_DIR): shutil.rmtree(DIAGNOSTICS_DIR)
    restore_originals()


def backup_fault_evidence(host, staging):
    import urllib.request
    try:
        with urllib.request.urlopen(f"http://{host}/api/recovery-files", timeout=15) as response:
            if response.status != 200: raise RuntimeError(f"HTTP {response.status}")
            manifest = json.loads(response.read(4096))
    except urllib.error.HTTPError as error:
        if error.code != 404: raise
        # A missing endpoint alone is not authoritative absence. Verify a known older firmware.
        with urllib.request.urlopen(f"http://{host}/api/diagnostics", timeout=15) as response:
            legacy = json.loads(response.read())
        if legacy.get("firmware") not in ("0.6.2", "0.6.3", "0.6.4"):
            raise RuntimeError("Cannot verify optional diagnostic-file absence") from error
        return []
    names = manifest.get("files")
    if manifest.get("schema") != 1 or not isinstance(names, list) or len(names) != len(set(names)) or any(n not in ("faults-a.bin", "faults-b.bin", "attempt_sources.csv") for n in names):
        raise RuntimeError("Invalid recovery file manifest")
    for name in names:
        folder = "history" if name == "attempt_sources.csv" else "diagnostics"
        with urllib.request.urlopen(f"http://{host}/{folder}/{name}", timeout=15) as response:
            if response.status != 200: raise RuntimeError(f"HTTP {response.status}")
            data = response.read() if name == "attempt_sources.csv" else response.read(8193)
        if name != "attempt_sources.csv" and (not data or len(data)>8192): raise RuntimeError("Invalid fault snapshot size")
        with open(os.path.join(staging,name),"wb") as output: output.write(data)
    return names


# Fail closed before modifying assets or constructing a filesystem image.
if "uploadfs" in COMMAND_LINE_TARGETS:
    import urllib.request
    print("Backing up ALL retained files before filesystem build...")
    backup_dir = os.path.join(env.subst("$BUILD_DIR"), "history_backup")
    os.makedirs(backup_dir, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="kh-backup-") as staging:
        for name in HISTORY_FILES:
            url = f"http://{DEVICE_HOST}/history/{name}"
            try:
                with urllib.request.urlopen(url, timeout=15) as response:
                    if response.status != 200:
                        raise RuntimeError(f"HTTP {response.status}")
                    data = response.read()
                with open(os.path.join(staging, name), "wb") as output:
                    output.write(data)
            except Exception as error:
                raise RuntimeError(f"Filesystem upload cancelled: could not preserve {name}: {error}") from error
        try:
            diagnostic_names = backup_fault_evidence(DEVICE_HOST, staging)
        except Exception as error:
            raise RuntimeError(f"Filesystem upload cancelled: could not preserve fault evidence: {error}") from error
        os.makedirs(DIAGNOSTICS_DIR, exist_ok=True)
        for name in ("faults-a.bin", "faults-b.bin"):
            stale = os.path.join(DIAGNOSTICS_DIR, name)
            if os.path.exists(stale): os.remove(stale)
        os.makedirs(DATA_DIR, exist_ok=True)
        provenance=os.path.join(DATA_DIR,"attempt_sources.csv")
        if os.path.exists(provenance): os.remove(provenance)
        for name in diagnostic_names:
            destination=DATA_DIR if name=="attempt_sources.csv" else DIAGNOSTICS_DIR
            shutil.copy2(os.path.join(staging,name),os.path.join(destination,name))
            shutil.copy2(os.path.join(staging,name),os.path.join(backup_dir,name))
        os.makedirs(DATA_DIR, exist_ok=True)
        for name in HISTORY_FILES:
            shutil.copy2(os.path.join(staging, name), os.path.join(backup_dir, name))
            shutil.copy2(os.path.join(staging, name), os.path.join(DATA_DIR, name))
            print(f"  Preserved {name}")
    atexit.register(restore_originals)
    gzip_web_assets()
    img = os.path.join(env.subst("$BUILD_DIR"), "littlefs.bin")
    if os.path.exists(img):
        os.remove(img)

env.AddPostAction("uploadfs", cleanup_after_upload)
