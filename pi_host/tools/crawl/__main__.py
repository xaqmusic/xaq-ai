"""`python -m crawl <command>` (run from pi_host/tools, or use pi_host/tools/crawl.sh)."""
import sys

from .cli import main

sys.exit(main(sys.argv[1:]))
