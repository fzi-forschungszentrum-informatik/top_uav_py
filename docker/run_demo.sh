#!/bin/sh
# Runs the upstream pytest suite, then the headless demo (docker/run_demo.py).
set -u
cd /opt/top_uav_py || exit 1
echo "[demo] --- pytest -v tests.py"
python -m pytest -v -p no:cacheprovider tests.py
TEST_RC=$?
python docker/run_demo.py
DEMO_RC=$?
if [ "$TEST_RC" -ne 0 ]; then
  echo "[demo] pytest failed (exit $TEST_RC)"
  echo "[demo] RESULT: FAIL"
  exit 1
fi
exit "$DEMO_RC"
