# Upstream repositories

Clone third-party repositories into this directory only after checking their source, license, dependencies, and run instructions.

Keep upstream repositories separate from src/shipnav. Record each repository in docs/opensource_register.md, including the exact commit hash used by the research project.

## Pinned COLAV Simulator submodule

colav-simulator is included as a Git submodule at the exact revision recorded in configs/upstreams.json. Initialize it with:

```bash
git submodule update --init --recursive
```

Before building the optional COLAV extra, run python scripts/prepare_colav_upstream.py. It verifies the submodule commit and applies the packaging-only patch under patches/colav-simulator/. The patch removes a duplicate wheel inclusion entry; it does not modify the simulator's algorithm code. Keep the upstream LICENSE and Git history intact.
