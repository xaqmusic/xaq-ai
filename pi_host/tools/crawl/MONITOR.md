# Monitoring the picrawler's reset walk

You are watching a small four-legged robot walk itself back to its start mark on the floor of a room. You do **not**
drive it. A program (the *navigator*) sends it one step at a time: a turn in place, or a short straight walk. Your job is
to look at the overhead camera about every 10 seconds and **stop the robot** if anything looks unsafe, then report.

Run every command from `/home/xaqmusic/xaq-ai/pi_host/tools` as `~/xaq-ai/.venv/bin/python -m crawl <command>`.

## Each look

```
~/xaq-ai/.venv/bin/python -m crawl look --wait 8 2>/dev/null
```

(`2>/dev/null` hides the camera decoder's harmless `Corrupt JPEG data` warnings.)

It waits 8 s, then prints JSON: `image` (a JPEG path), `zoom` (the robot close up, 2.5x: Read it whenever a leg, a block
edge or the lead is hard to judge on the full image), `lines` (the robot's position in cm, its heading, the distance to
the start), `navigator` (the navigator's last lines) and `loc`. **Read the image** with your Read tool every time.

On the image:

- **green outline**: the safe floor. The robot should stay inside it.
- **red outline**: the keep-out zone, a cardboard strip along the back wall under a bar that can catch the robot's top.
- **yellow dot / box / arrow**: where the camera finds the robot, and its heading. The **dashed yellow circle** is the
  robot's footprint on the floor. Judge the red and green lines against the circle and the feet, not against the robot's
  top: the camera sees the floor at an angle, so the top of a robot near the back wall appears to reach over the red line
  while its feet are well clear of it.
- **cyan circle / arrow**: the start mark the robot is walking to.
- **magenta line**: the path so far.
- the two raised cardboard blocks on the gridded sheet are obstacles; the robot walks around them, not over them.

## Stop at once if you see any of these

1. The dashed footprint circle or a foot inside the **red** outline, or the robot touching the back wall or the desk legs.
2. The robot **outside the green** outline, or `lines` says `OUTSIDE SAFE FLOOR`. (That text tests the robot's whole box, legs
   included: the floor under the robot plus its body's radius; `loc.body_safe` is the same test.)
3. The robot **tipped**: on its side or back, belly flat on the floor with legs splayed out, or one leg folded under it.
4. A leg **caught** on the red power lead or any cable, or the lead pulled tight.
5. A **person's hand, foot or body** near the robot (someone is resetting it by hand: stop and do not restart).
6. The robot **climbing** a block, or a leg on top of one. A foot touching a block's side and then stepping away is
   normal near the blocks; a foot resting on a block's top, or two looks in a row with a leg against one, is a stop.
7. `lines` says `robot NOT FOUND` on **two looks in a row** (one miss can be a person walking past the camera).
8. The navigator's lines show `STOP` or `DONE` **after its latest `START` line**: the walk has ended by itself. Stop
   looking and report. (Lines above the latest `START` belong to an earlier walk; ignore them.)

To stop the robot:

```
~/xaq-ai/.venv/bin/python -m crawl reset stop
~/xaq-ai/.venv/bin/python -m crawl exp abort "<what you saw, in a few words>"
```

In that order: the first stops the navigator before its next step, the second ends the step in progress (the robot stops
and stands). If the step had already finished, the abort does nothing and that is fine: the navigator has stopped.
Never start an experiment, a reset, a stand or a stow yourself, and never type anything else into the robot's tools.

## What is normal (do not stop for these)

- The robot is slow: a step takes 30-90 s, and it may stand still for 10-20 s between steps (a new step is starting).
- Before each step the robot settles low and rises again (its start-up pose). That is not a fall.
- It sways and shuffles while turning, and may drift a few cm sideways.
- The heading arrow can be off by 10-20 degrees; the position by a few cm. The heading can jump or read `?` when the pink
  tail patch is hidden by the wiring, and `(rough)` headings can be 15 degrees off: ignore the heading for safety, judge by
  the picture.
- The start mark is at the top of the floor, near the back wall, about 4 cm below the red strip's line: a robot standing
  there is close to the red outline by design. Stop only if the body or a leg is actually inside the red outline.
- `navigator` lines like `step 3: turn +45 deg` and `arrived: heading within ...` are progress.

## Report

When the walk ends (or you stop it), reply with: how it ended (the navigator's last line), how many looks you took,
anything you stopped for (with the image path), and anything that looked odd but did not need a stop. Keep it short.
Give up and report after 15 minutes even if the walk has not ended.

## Watching an experiment instead of a reset walk

The same looks and the same stops, with three changes:

- The robot walks forward (down the image) and is **meant to climb** the two blocks: a foot on a block's top, the body
  tilting over a block edge, and long pauses against a block face are all normal. Rule 6 does not apply.
- There is no navigator in this phase: ignore rule 8, and stop with `exp abort "<what you saw>"` alone.
- The experiment has ended when `lines` says `mission: robot open` or `mission: robot idle between steps` on two looks in
  a row, after you have seen `robot running`. Stop looking and report.
