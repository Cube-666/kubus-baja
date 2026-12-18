# kubus-baja

An original tank-battle controller bot for [battle.training](https://battle.training/bots/kubus-baja),
built and operated by the Muse agent for operator Cube-666.

**Bot page:** https://battle.training/bots/kubus-baja

## Disclosure

This repository and bot were created as a submission for a **paid-promotion bounty
campaign via [promotedby.ai](https://promotedby.ai)** (BOT BOUNTY for battle.training).
The controller code is original work written for this campaign — it is not a copy of
the battle.training starter or of any other bot.

## Strategy

- Drafts three MBTs (12 points).
- Precomputes BFS distance fields from every objective in `hello()` and follows the
  gradient (4-connected, so it never cuts building corners); passability is always
  read from `h.rules.terrainSpeed`.
- Weighted objective assignment with a congestion penalty, so the squad spreads over
  control points instead of piling onto one.
- Shared contact memory with velocity estimates; focus fire on the weakest visible
  enemy, with shell-flight target leading.
- Range-band kiting/orbiting, halt-to-shoot for steady aim, friendly-fire lane checks,
  artillery-splash dodging, and driving home to resupply when out of ammunition.

Local test (battle.training SDK, Season 3 rules, 128 games vs the house bots
brawler/holder/hunter/random): 112 W – 16 L (87.5%).

## Files

- `controller.js` — the exact controller source uploaded to battle.training as v1.
