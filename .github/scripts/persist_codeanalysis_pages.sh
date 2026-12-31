#!/usr/bin/env bash
# Persist one branch's CodeAnalysis summary to the gh-pages branch.
#
# Several branches run CodeAnalysis concurrently and all of them write to
# the same gh-pages branch (their own summary file plus the shared
# index.html / reports.json). A plain push races: whoever pushes second
# either gets rejected as non-fast-forward or, worse, publishes an index
# generated from a stale snapshot that drops the other branch's report.
#
# Protection: every attempt starts from a fresh clone of the latest
# gh-pages, copies in only this branch's summary, regenerates the index
# from all summaries present, and pushes. A rejected push retries from
# the new tip, so concurrent runs merge instead of overwriting.
#
# Usage: persist_codeanalysis_pages.sh <summary.html> <branch-name>
# Environment: GITHUB_REPOSITORY, GH_TOKEN (or PAGES_REPO_URL override).
set -u

SUMMARY_FILE="${1:-}"
BRANCH_NAME="${2:-unknown}"
REPO_URL="${PAGES_REPO_URL:-https://x-access-token:${GH_TOKEN:-}@github.com/${GITHUB_REPOSITORY:-}.git}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAX_ATTEMPTS=10

for attempt in $(seq 1 "$MAX_ATTEMPTS"); do
    WORK_DIR="$(mktemp -d)"
    REPO_DIR="$WORK_DIR/repo"

    if ! git clone --quiet --depth 1 --branch gh-pages "$REPO_URL" "$REPO_DIR" 2>/dev/null; then
        # gh-pages does not exist yet; start it as an orphan branch.
        git init --quiet "$REPO_DIR"
        git -C "$REPO_DIR" checkout --quiet --orphan gh-pages
        git -C "$REPO_DIR" remote add origin "$REPO_URL"
    fi

    mkdir -p "$REPO_DIR/codeanalysis"
    if [ -n "$SUMMARY_FILE" ] && [ -f "$SUMMARY_FILE" ]; then
        cp "$SUMMARY_FILE" "$REPO_DIR/codeanalysis/"
    fi
    python3 "$SCRIPT_DIR/generate_codeanalysis_index.py" \
        "$REPO_DIR/codeanalysis" > /dev/null

    git -C "$REPO_DIR" config user.name "github-actions[bot]"
    git -C "$REPO_DIR" config user.email \
        "41898282+github-actions[bot]@users.noreply.github.com"
    git -C "$REPO_DIR" add codeanalysis

    if git -C "$REPO_DIR" diff --cached --quiet; then
        echo "CodeAnalysis pages already up to date."
        rm -rf "$WORK_DIR"
        exit 0
    fi

    git -C "$REPO_DIR" commit --quiet \
        -m "deploy: CodeAnalysis summary for $BRANCH_NAME"

    if git -C "$REPO_DIR" push --quiet origin gh-pages 2>/dev/null; then
        echo "CodeAnalysis pages published (attempt $attempt)."
        rm -rf "$WORK_DIR"
        exit 0
    fi

    echo "gh-pages push rejected (attempt $attempt/$MAX_ATTEMPTS); retrying from latest tip."
    rm -rf "$WORK_DIR"
    sleep $((RANDOM % 7 + 2))
done

echo "Failed to publish CodeAnalysis pages after $MAX_ATTEMPTS attempts." >&2
exit 1
