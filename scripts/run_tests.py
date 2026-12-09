#!/usr/bin/env python3
"""Run the evaluation suite with real WPILib jars; no WPILib mocks or Gradle install.

Requires Python 3 and a JDK >=17 (the sources are compiled with --release 17).
Downloads public, pinned dependencies once, then uses the cached jars.
This is a standalone evaluation runner, not a replacement for your vendordep build.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".deps"
BUILD = ROOT / "build"
WPI_VERSION = "2026.2.2"
MAVEN = "https://repo.maven.apache.org/maven2"
WPI = "https://frcmaven.wpi.edu/artifactory/api/download/release"


def artifact(base, group, name, version, suffix=".jar"):
    filename = f"{name}-{version}{suffix}"
    return filename, f"{base}/{group.replace('.', '/')}/{name}/{version}/{filename}"


def jars():
    result = []
    for component in ("wpimath", "wpiutil", "wpiunits", "wpilibj", "wpilibNewCommands", "hal", "ntcore", "wpinet", "cscore", "cameraserver"):
        result.append(artifact(WPI, f"edu.wpi.first.{component}", f"{component}-java", WPI_VERSION))
    for name in ("jackson-annotations", "jackson-core", "jackson-databind"):
        result.append(artifact(MAVEN, "com.fasterxml.jackson.core", name, "2.19.2"))
    for name in ("ejml-simple", "ejml-core", "ejml-ddense", "ejml-fdense", "ejml-cdense", "ejml-zdense", "ejml-dsparse", "ejml-fsparse"):
        result.append(artifact(MAVEN, "org.ejml", name, "0.44.0"))
    result.append(artifact(MAVEN, "us.hebi.quickbuf", "quickbuf-runtime", "1.4"))
    result.append(artifact(MAVEN, "org.junit.platform", "junit-platform-console-standalone", "1.13.4"))
    return result


def download(item):
    filename, url = item
    path = CACHE / filename
    if not path.exists():
        request = urllib.request.Request(url, headers={"User-Agent": "QELib-Evaluation/1.0"})
        with urllib.request.urlopen(request, timeout=45) as response:
            data = response.read()
        if not data.startswith(b"PK"):
            raise RuntimeError(f"Expected a ZIP/JAR from {url}, received a non-archive response")
        temp = path.with_suffix(path.suffix + ".part")
        temp.write_bytes(data)
        temp.replace(path)
    if not zipfile.is_zipfile(path):
        raise RuntimeError(f"Invalid archive: {path}")
    return {"name": filename, "url": url, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def native_libraries():
    if platform.system() != "Linux" or platform.machine().lower() not in ("x86_64", "amd64"):
        raise RuntimeError("This convenience native runner supports Linux x86-64 only; use a release-matched GradleRIO example for other hosts")
    items = [artifact(WPI, f"edu.wpi.first.{name}", f"{name}-cpp", WPI_VERSION,
                      "-linuxx86-64.zip") for name in ("wpiutil", "wpinet", "ntcore", "hal")]
    records = []
    destination = BUILD / "native"
    destination.mkdir(parents=True, exist_ok=True)
    for item in items:
        records.append(download(item))
        with zipfile.ZipFile(CACHE / item[0]) as archive:
            for info in archive.infolist():
                # Flatten only shared-library entries, never archive-provided filesystem paths.
                if "/shared/" in info.filename and info.filename.endswith(".so"):
                    (destination / Path(info.filename).name).write_bytes(archive.read(info))
    return destination, records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--download-only", action="store_true")
    parser.add_argument("--with-hal", action="store_true", help="Include native HAL/CommandScheduler tests on Linux x86-64")
    args = parser.parse_args()
    CACHE.mkdir(parents=True, exist_ok=True)
    BUILD.mkdir(parents=True, exist_ok=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        records = list(pool.map(download, jars()))
    native_dir = None
    if args.with_hal:
        native_dir, native_records = native_libraries()
        records.extend(native_records)
    (BUILD / "dependency-manifest.json").write_text(json.dumps(records, indent=2) + "\n")
    if args.download_only:
        print(f"Prepared {len(records)} pinned dependencies")
        return 0
    java = shutil.which("java")
    if java is None:
        raise RuntimeError("A JDK >=17 is required")
    # Avoid stale classes from a previous run or deleted test file.
    classes = BUILD / "classes"
    if classes.exists():
        shutil.rmtree(classes)
    classes.mkdir()
    sources = []
    for directory in (ROOT / "src/main/java", ROOT / "baseline/java", ROOT / "src/test/java"):
        sources.extend(sorted(directory.rglob("*.java")))
    if args.with_hal:
        sources.extend(sorted((ROOT / "src/halTest/java").rglob("*.java")))
    classpath = os.pathsep.join(str(CACHE / name) for name, _ in jars())
    compiler_entry = [java, "-m", "jdk.compiler/com.sun.tools.javac.Main"]
    help_result = subprocess.run(compiler_entry + ["--help"], capture_output=True, text=True, check=True)
    release_lines = re.findall(r"Supported releases:([^\n]*)", help_result.stdout)
    has_release_17 = any("17" in re.findall(r"\d+", line) for line in release_lines)
    language_options = ["--release", "17"] if has_release_17 else ["--source", "17", "--target", "17"]
    if not has_release_17:
        print("Note: this JDK lacks release symbol tables. Using Java 17 source/bytecode targets; "
              "the Java 17 standard-library API surface is not checked on this host.", flush=True)
    compiler = compiler_entry + language_options + [
                "-encoding", "UTF-8", "-classpath", classpath, "-d", str(classes)]
    core_sources = sorted((ROOT / "src/main/java/com/qelib/core").rglob("*.java"))
    core_sources += [ROOT / f"src/main/java/com/qelib/adaptive/{name}.java"
                     for name in ("ReferenceGovernor", "CurrentBudgetAllocator", "PhaseEventLedger")]
    core_classes = BUILD / "core-only"
    empty_classpath = BUILD / "empty-classpath"
    if core_classes.exists():
        shutil.rmtree(core_classes)
    core_classes.mkdir()
    empty_classpath.mkdir(exist_ok=True)
    subprocess.run(compiler_entry + language_options + ["-encoding", "UTF-8", "-classpath",
                   str(empty_classpath), "-d", str(core_classes)] + [str(p) for p in core_sources],
                   check=True, cwd=ROOT)
    print("Pure Java core compiled with an empty dependency classpath.", flush=True)
    subprocess.run(compiler + [str(p) for p in sources], check=True, cwd=ROOT)
    console = CACHE / "junit-platform-console-standalone-1.13.4.jar"
    command = [java, "-ea"]
    environment = os.environ.copy()
    if native_dir:
        command.append(f"-Djava.library.path={native_dir}")
        environment["LD_LIBRARY_PATH"] = str(native_dir) + os.pathsep + environment.get("LD_LIBRARY_PATH", "")
    reports_dir = BUILD / "test-results"
    if reports_dir.exists():
        shutil.rmtree(reports_dir)
    command += ["-jar", str(console), "execute", "--class-path", str(classes) + os.pathsep + classpath,
                "--scan-class-path", "--fail-if-no-tests", "--disable-ansi-colors", "--details", "summary",
                "--reports-dir", str(reports_dir)]
    result = subprocess.run(command, cwd=ROOT, env=environment, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    (BUILD / "test-run.txt").write_text(result.stdout)
    java_version = subprocess.run([java, "-version"], capture_output=True, text=True).stderr.strip()
    verification = {
        "testProcessExitCode": result.returncode,
        "wpilibVersion": WPI_VERSION,
        "withNativeHal": args.with_hal,
        "os": platform.system(),
        "architecture": platform.machine(),
        "javaVersion": java_version,
        "compilerOptions": language_options,
        "pureCoreCompiledWithoutExternalDependencies": True,
        "sourceSha256": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                         for p in sources},
    }
    (BUILD / "verification.json").write_text(json.dumps(verification, indent=2) + "\n")
    print(result.stdout, end="")
    return result.returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"Evaluation runner failed: {exc}", file=sys.stderr)
        sys.exit(1)
