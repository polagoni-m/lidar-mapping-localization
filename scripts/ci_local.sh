#!/usr/bin/env bash
# Same checks as .github/workflows/ci.yml, run locally: format, build, unit tests, lint, pytest.
# Uses only the synthetic fixtures in tests/; no dataset is needed.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=${BUILD_DIR:-$ROOT/build-ci}
JOBS=${JOBS:-4}
cd "$ROOT"

echo "== clang-format"
CF=$(command -v clang-format-18 || command -v clang-format)
find include src apps tests -name '*.hpp' -o -name '*.cpp' | xargs "$CF" --dry-run --Werror

echo "== configure + build ($BUILD)"
cmake -S . -B "$BUILD" -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build "$BUILD" -j"$JOBS"

echo "== unit tests (gtest)"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-2} ctest --test-dir "$BUILD" --output-on-failure

PY=${PYTHON:-$ROOT/.venv/bin/python}
echo "== ruff"
"$PY" -m ruff check python scripts tests/python
"$PY" -m ruff format --check python scripts tests/python
echo "== pytest"
"$PY" -m pytest -q
echo "CI OK"
