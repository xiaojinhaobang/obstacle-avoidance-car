#!/usr/bin/env bash
OUT=${1:-/home/sunrise/console-run-H1Fdis}
echo "--- nav_after_freeze.log (last 60)"
tail -60 "$OUT/nav_after_freeze.log" 2>/dev/null || echo "(missing)"
echo "--- goal/controller/safety keywords"
grep -nE 'goal|Goal|abort|Abort|FAILED|failed|progress|collision|blocked|safety|reverse|stall' "$OUT/nav_after_freeze.log" 2>/dev/null | tail -40
