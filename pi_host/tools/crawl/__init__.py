"""crawl -- the live harness's laptop side (docs/plans-and-designs/picrawler_live_harness_plan.md).

Stage 0 is observation only: `crawl tap` records every stream off the robot and runs the watchers; the other
commands read what it holds.  Nothing in stage 0 commands a servo.  `mark` writes a label into benchd's record,
which is a read-only verb (PROTOCOL.md).
"""
