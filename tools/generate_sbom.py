#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# generate_sbom.py: SPDX 2.3 bill of materials of this repository
#
# Usage:  python3 tools/generate_sbom.py            write sbom/safety-supervisor.spdx.json
#         python3 tools/generate_sbom.py --check    exit code 1 if it differs from the source tree
#
# It lists every file of the repository with its checksums (OpenChain ISO/IEC 5230, 3.3.1). The
# version comes from CMakeLists.txt. The CI job supply-chain-compliance runs the check.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
from __future__ import annotations

import datetime
import hashlib
import json
import pathlib
import re
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parent.parent
SBOM = ROOT / "sbom" / "safety-supervisor.spdx.json"
OTHER_FOLDERS = {".git", "build", "sbom", "__pycache__"}
LICENSE = "LicenseRef-norxs-RI-1.0"
COPYRIGHT = "Copyright (c) 2026 norxs Technology LLC. All rights reserved."
URL = "https://github.com/norxs-tech/safety-supervisor"


def project_version() -> str:
    """The version in the project() call of CMakeLists.txt."""
    found = re.search(r"project\([^)]*?VERSION\s+([0-9.]+)", (ROOT / "CMakeLists.txt").read_text(encoding="utf-8"))
    if found is None:
        sys.exit("CMakeLists.txt: no version")
    return found[1]


def file_entries() -> list[dict[str, Any]]:
    """Every file with its checksums, in the order of the names."""
    names = sorted(
        path.relative_to(ROOT).as_posix()
        for path in ROOT.rglob("*")
        if path.is_file() and not OTHER_FOLDERS.intersection(path.relative_to(ROOT).parts)
    )
    entries = []
    for number, name in enumerate(names):
        content = (ROOT / name).read_bytes()
        checksums = [
            {"algorithm": "SHA1", "checksumValue": hashlib.sha1(content, usedforsecurity=False).hexdigest()},
            {"algorithm": "SHA256", "checksumValue": hashlib.sha256(content).hexdigest()},
        ]
        entries.append(
            {
                "fileName": f"./{name}",
                "SPDXID": f"SPDXRef-File-{number:03d}",
                "checksums": checksums,
                "licenseConcluded": LICENSE,
                "licenseInfoInFiles": [LICENSE],
                "copyrightText": COPYRIGHT,
            }
        )
    return entries


def document(created: str) -> dict[str, Any]:
    """The bill of materials of the source tree."""
    version = project_version()
    files = file_entries()
    # SPDX 2.3, 7.9: the SHA-1 over the sorted SHA-1 values of the files
    sums = "".join(sorted(entry["checksums"][0]["checksumValue"] for entry in files))
    package = "SPDXRef-Package-SafetySupervisor"
    return {
        "spdxVersion": "SPDX-2.3",
        "dataLicense": "CC0-1.0",
        "SPDXID": "SPDXRef-DOCUMENT",
        "name": f"norxs-safety-supervisor-{version}",
        "documentNamespace": f"https://www.norxs.com/spdx/safety-supervisor-{version}",
        "creationInfo": {
            "created": created,
            "creators": ["Organization: norxs Technology LLC", "Tool: tools/generate_sbom.py"],
            "licenseListVersion": "3.23",
        },
        "documentDescribes": [package],
        "packages": [
            {
                "name": "safety-supervisor",
                "SPDXID": package,
                "versionInfo": version,
                "supplier": "Organization: norxs Technology LLC",
                "originator": "Organization: norxs Technology LLC",
                "downloadLocation": URL,
                "homepage": "https://www.norxs.com/",
                "filesAnalyzed": True,
                "packageVerificationCode": {
                    "packageVerificationCodeValue": hashlib.sha1(sums.encode(), usedforsecurity=False).hexdigest()
                },
                "licenseConcluded": LICENSE,
                "licenseDeclared": LICENSE,
                "licenseInfoFromFiles": [LICENSE],
                "copyrightText": COPYRIGHT,
                "description": "Safety supervisor for the driving commands of an automated vehicle, developed as a "
                "safety element out of context in the style of AUTOSAR R25-11, for the Cortex-M7 of the NXP S32G. "
                "No third-party runtime dependencies.",
                "primaryPackagePurpose": "FIRMWARE",
                "hasFiles": [entry["SPDXID"] for entry in files],
                "externalRefs": [
                    {
                        "referenceCategory": "PACKAGE-MANAGER",
                        "referenceType": "purl",
                        "referenceLocator": f"pkg:github/norxs-tech/safety-supervisor@v{version}",
                    }
                ],
            }
        ],
        "files": files,
        "hasExtractedLicensingInfos": [
            {
                "licenseId": LICENSE,
                "name": "norxs Reference Implementation License v1.0",
                "extractedText": "See LICENSE file in the repository root. Permits viewing, evaluation, citation with "
                "attribution, and contribution; commercial use requires a separate license agreement with norxs "
                "Technology LLC.",
                "seeAlsos": [f"{URL}/blob/main/LICENSE"],
            }
        ],
        "relationships": [
            {"spdxElementId": "SPDXRef-DOCUMENT", "relatedSpdxElement": package, "relationshipType": "DESCRIBES"},
            *(
                {"spdxElementId": package, "relatedSpdxElement": entry["SPDXID"], "relationshipType": "CONTAINS"}
                for entry in files
            ),
        ],
    }


def differences(old: dict[str, Any], new: dict[str, Any]) -> list[str]:
    """Names of the files that are missing, too many, or changed."""
    before = {entry["fileName"]: entry["checksums"] for entry in old.get("files", [])}
    after = {entry["fileName"]: entry["checksums"] for entry in new["files"]}
    return sorted(name for name in before.keys() | after.keys() if before.get(name) != after.get(name))


def main() -> int:
    try:
        old = json.loads(SBOM.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        old = {}
    new = document(old.get("creationInfo", {}).get("created", ""))

    if new == old:
        print(f"{SBOM.name} agrees with the source tree: version {project_version()}, {len(new['files'])} files")
        return 0
    if "--check" in sys.argv[1:]:
        for name in differences(old, new):
            print(f"  {name}")
        print(f"{SBOM.name} differs from the source tree. Run: python3 tools/generate_sbom.py")
        return 1
    new["creationInfo"]["created"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    SBOM.parent.mkdir(exist_ok=True)
    SBOM.write_text(json.dumps(new, indent=2) + "\n", encoding="utf-8")
    print(f"{SBOM.name} written: version {project_version()}, {len(new['files'])} files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
