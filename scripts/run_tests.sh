#!/usr/bin/env bash
# Run the test suite one file per pytest process.
#
#   scripts/run_tests.sh            # everything except the LLM test
#   scripts/run_tests.sh --india    # only test/india (the fork's tests, ~25 s)
#   WITH_LLM=1 scripts/run_tests.sh # also test/test_highenv_decider.py (calls the LLM)
#
# Why one process per file:
# - test/test_verifier.py calls matplotlib.use("TkAgg") at import; in a single
#   pytest run every later plt.show() would open a window and block.
# - the whole suite in one process hung twice at ~80 % (Phase 7, DEVLOG);
#   file by file it finishes in about a minute.
#
# Known failures (upstream, unrelated to the fork; see DEVLOG Phase 0):
#   test_verifier.py::test_verification_sonia   (verify_sonia now needs `rules`)
#   test_verifier.py::test_reactive_planning    (planner returns None for STOP)
#   test_highenv_decider.py (4 tests)            (configure() signature changed)
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh

if [ "${1:-}" = "--india" ]; then
    files=(test/india/test_*.py)
else
    files=(test/india/test_*.py test/test_*.py)
fi

pass=0; fail=0; failed_files=()
for f in "${files[@]}"; do
    if [ "$(basename "$f")" = "test_highenv_decider.py" ] && [ "${WITH_LLM:-0}" != 1 ]; then
        echo "SKIP  $f (calls the LLM; WITH_LLM=1 to run)"; continue
    fi
    out=$(timeout 900 python -m pytest -q -p no:cacheprovider "$f" 2>&1 | grep -E "(passed|failed|error|no tests ran)( |,|$)" | tail -1)
    echo "$(printf '%-45s' "$f") $out"
    p=$(echo "$out" | grep -oE '[0-9]+ passed' | cut -d' ' -f1); pass=$((pass + ${p:-0}))
    q=$(echo "$out" | grep -oE '[0-9]+ (failed|error)' | cut -d' ' -f1 | awk '{s+=$1} END {print s+0}'); fail=$((fail + ${q:-0}))
    [ "${q:-0}" -gt 0 ] && failed_files+=("$f")
done
echo
echo "Total: $pass passed, $fail failed/errors"
[ ${#failed_files[@]} -gt 0 ] && printf '  failures in %s\n' "${failed_files[@]}"
exit 0
