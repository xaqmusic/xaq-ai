#!/usr/bin/env bash
# crawl -- the live harness's laptop side (pi_host/tools/crawl/, plan docs/plans-and-designs/picrawler_live_harness_plan.md)
#   pi_host/tools/crawl.sh tap            record and watch
#   pi_host/tools/crawl.sh now | status | window | events | cam | mark | replay
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
py="$repo/.venv/bin/python"
[ -x "$py" ] || py=python3
PYTHONPATH="$here${PYTHONPATH:+:$PYTHONPATH}" exec "$py" -m crawl "$@"
