# Results that differ from Python on purpose

Rust results for the recorded cases that a fix changed, in the format of [the recordings](../fixtures/README.md) but without `t`. Each case and its reason is listed in `intended_change()` in `tests/replay_motion.rs`.

They only catch later regressions. After changing one on purpose, save the new results and check them against Python code with the same fix. From `hexapod-server/`:

```bash
UPDATE_EXPECTED=1 cargo test --test replay_motion
```

From the repository root:

```bash
.venv/bin/python hexapod-server/tools/check_fixes.py
```
