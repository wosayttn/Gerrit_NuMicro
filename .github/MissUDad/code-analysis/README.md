# Code analysis (Linux)

Linux port of the internal Windows `CPPCHECK_MISRA` tool. It runs Cppcheck
with the MISRA-C:2012 addon in two stages and writes the same reports as the
Windows version:

- stage1: scope from `cppcheck-files.txt` (default `Library/StdDriver/`)
- stage2: every top-level `Library/` subdirectory except `CMSIS` and
  `StdDriver` (generated into `output/cppcheck-files-others.txt`)

Reports land in `<BSP>/output/` (`code-analysis-summary.html/.log`,
per-stage summaries, `cppcheck_html_stage1/2/`), and a failing stage also
packs `code-analysis-report_<timestamp>.zip` next to `output/`.

## Requirements

- Python 3.10+
- Cppcheck 2.23.0 with its addons and `cppcheck-htmlreport`, built from
  the official repository (the CI workflow does this and caches it):

```bash
git clone --depth 1 --branch 2.23.0 https://github.com/danmar/cppcheck.git
cmake -S cppcheck -B cppcheck/build -DCMAKE_BUILD_TYPE=Release \
  -DUSE_MATCHCOMPILER=ON -DHAVE_RULES=ON \
  -DCMAKE_INSTALL_PREFIX="$HOME/.local/cppcheck-2.23.0"
cmake --build cppcheck/build -j"$(nproc)"
cmake --install cppcheck/build
export PATH="$HOME/.local/cppcheck-2.23.0/bin:$PATH"
```

The Windows bundle (`cppcheck.exe`, DLLs, `cfg/`, `lang/`, `platforms/`,
`addons/`) is not needed: the installed package provides the binary, the
MISRA addon, and the HTML report generator. The MISRA rule-text file is not stored
in this repository; set `MISRA_RULE_TEXTS=/path/to/MISRA_C_2012_Rules.txt`
locally if full rule headings are wanted in the report. In CI the workflow
restores it from the base64-encoded `MISRA_RULE_TEXTS_B64` Actions secret
onto the runner only, so the file never appears in the repo.

## Run

```bash
python3 .github/MissUDad/code-analysis/code-analysis.py "$PWD"
```

Exit code is non-zero when Cppcheck reports violations
(`--error-exitcode=1`), matching the Windows tool.

Useful environment variables:

| Variable | Purpose |
| --- | --- |
| `CPPCHECK` | cppcheck executable path override |
| `CPPCHECK_MISRA_ADDON` | `misra.py` addon path override |
| `MISRA_RULE_TEXTS` | optional MISRA rule-text file |
| `CODE_ANALYSIS_JOBS` | cppcheck `-j` value (default: CPU count) |
| `CODE_ANALYSIS_STAGE` | `stage1`, `stage2`, or `both` (default) |
| `CODE_ANALYSIS_SCOPE_FILE` | stage1 scope file override (smoke tests) |
| `CODE_ANALYSIS_QUIET` | `1` prints only `n/total files checked` progress lines (CI) |

## Configuration

- `cppcheck-files.txt` — stage1 scope, paths relative to the BSP root.
- `suppressions.txt` — Cppcheck suppressions list.
- `cppcheck_cmsis_intrinsics.h` — force-included CMSIS intrinsic stubs.
- Suppressed MISRA rules live in `MISRA_SUPPRESS_RULES` in
  `code-analysis.py`, carried over from the Windows `cppcheck-misra.json`.
