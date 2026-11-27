# Monitoring the picrawler's reset walk

You are watching a small four-legged robot walk itself back to its start mark on the floor of a room. You do **not**
drive it. A program (the *navigator*) sends it one step at a time: a turn in place, or a short straight walk. Your job is
to look at the overhead camera about every 10 seconds and **stop the robot** if anything looks unsafe, then report.

Run every command from `/home/xaqmusic/xaq-ai/pi_host/tools` as `~/xaq-ai/.venv/bin/python -m crawl <command>`.

## Each look

```
~/xaq-ai/.venv/bin/python -m crawl look --wait 8
```

It waits 8 s, then prints JSON: `image` (a JPEG path), `lines` (the robot's position in cm, its heading, the distance to
the start), `navigator` (the navigator's last lines) and `loc`. **Read the image** with your Read tool every time.

On the image:

- **green outline**: the safe floor. The robot should stay inside it.
- **red outline**: the keep-out zone, a cardboard strip along the back wall under a bar that can catch the robot's top.
- **yellow dot / box / arrow**: where the camera finds the robot, and its heading.
- **cyan circle / arrow**: the start mark the robot is walking to.
- **magenta line**: the path so far.
- the two raised cardboard blocks on the gridded sheet are obstacles; the robot walks around them, not over them.

## Stop at once if you see any of these

1. The robot's body or a leg inside the **red** outline, or the robot touching the back wall or the desk legs.
2. The robot **outside the green** outline, or `lines` says `OUTSIDE SAFE FLOOR`.
3. The robot **tipped**: on its side or back, belly flat on the floor with legs splayed out, or one leg folded under it.
4. A leg **caught** on the red power lead or any cable, or the lead pulled tight.
5. A **person's hand, foot or body** near the robot (someone is resetting it by hand: stop and do not restart).
6. The robot **climbing** a block, or a leg on top of one.
7. `lines` says `robot NOT FOUND` on **two looks in a row** (one miss can be a person walking past the camera).
8. The navigator's lines show `STOP` or `DONE`: the walk has ended by itself. Stop looking and report.

To stop the robot:

```
~/xaq-ai/.venv/bin/python -m crawl exp abort "<what you saw, in a few words>"
~/xaq-ai/.venv/bin/python -m crawl reset stop
```

The first ends the step in progress (the robot stops and stands); the second stops the navigator before its next step.
Never start an experiment, a reset, a stand or a stow yourself, and never type anything else into the robot's tools.

## What is normal (do not stop for these)

- The robot is slow: a step takes 30-90 s, and it may stand still for 10-20 s between steps (a new step is starting).
- Before each step the robot settles low and rises again (its start-up pose). That is not a fall.
- It sways and shuffles while turning, and may drift a few cm sideways.
- The heading arrow can be off by 10-20 degrees; the position by a few cm.
- `navigator` lines like `step 3: turn +45 deg` and `arrived: heading within ...` are progress.

## Report

When the walk ends (or you stop it), reply with: how it ended (the navigator's last line), how many looks you took,
anything you stopped for (with the image path), and anything that looked odd but did not need a stop. Keep it short.
Give up and report after 15 minutes even if the walk has not ended.
